#include "GridRobotNavigator.h"
#include "GridChassisTest/Config.h"
#include "GridChassisTest/PositionConfig.h"
#include "PID.h"
#include <algorithm>
#include <cmath>

namespace GridRobot
{
namespace Grid = GridChassisTest;
namespace DriveConfig = GridChassisTest::Config;

bool Navigator::prepare(const Grid::Map &map, uint8_t zone)
{
    grid_ = nullptr;
    qrDepartureReplanned_ = false;
    const auto *grid = Grid::routeGridForZone(zone);
    if (!grid || !GridRobot::planMission(map, *grid, mission_)) return false;
    grid_ = grid;
    return true;
}

bool Navigator::replanQrDeparture(const Grid::Map &map, float x, float y)
{
    if (!planReady() || !std::isfinite(x) || !std::isfinite(y)) return false;
    const auto &qr = grid_->layout.workStops[0];
    const bool horizontal = Grid::directionOf(qr.facing).x != 0;
    const float coordinate = horizontal ? x : y;
    const int fixedAxis = horizontal ? qr.position.y : qr.position.x;
    if (fabsf((horizontal ? y : x) - fixedAxis) > 0.01f || coordinate < 0 || coordinate >= Grid::FIELD_MM)
        return false;

    const auto scanPoint = [horizontal, fixedAxis](int along) {
        return horizontal ? Grid::Point{along, fixedAxis} : Grid::Point{fixedAxis, along};
    };
    const auto lower = scanPoint(static_cast<int>(floorf(coordinate)));
    const auto upper = scanPoint(static_cast<int>(ceilf(coordinate)));
    const auto half = Grid::bodyHalfExtents(qr.facing);
    const auto &axis = horizontal ? grid_->x : grid_->y;
    int next = 0;
    while (next < axis.count && axis.values[next] < coordinate) ++next;

    const auto &raw = grid_->layout.workStops[FIRST_RAW_LEG];
    const auto target = Grid::nodeAtPosition(raw.position, raw.facing, *grid_);
    auto &path = mission_.legs[FIRST_RAW_LEG];
    Grid::Path candidate;
    float bestDistance = INFINITY;
    // 从轮组脉冲估算的停车点接入相邻规划线，选择总移动距离较短的一条。
    for (int index : {next, next - 1})
    {
        if (index < 0 || index >= axis.count) continue;
        const auto join = scanPoint(axis.values[index]);
        if (!map.translationClearBetween(lower, join, half) || !map.translationClearBetween(upper, join, half)) continue;
        if (!Grid::plan(map, Grid::nodeAtPosition(join, qr.facing, *grid_), target, candidate, *grid_)) continue;

        float distance = fabsf(axis.values[index] - coordinate);
        for (std::size_t i = 1; i < candidate.count; ++i)
        {
            const auto travel = Grid::travelBetween(candidate.nodes[i - 1], candidate.nodes[i], *grid_);
            distance += std::abs(travel.forwardMm) + std::abs(travel.leftMm);
        }
        if (distance >= bestDistance) continue;
        bestDistance = distance;
        std::copy_n(candidate.nodes.begin(), candidate.count, path.nodes.begin());
        path.count = candidate.count;
    }
    if (!std::isfinite(bestDistance)) return false;
    qrStartX_ = x;
    qrStartY_ = y;
    qrStartCorrectionLimitRad_ = 0;
    if (map.turnClearAt(lower) && map.turnClearAt(upper))
    {
        qrStartCorrectionLimitRad_ = Grid::PI_RAD;
    }
    else
    {
        const float trimLimit = QR_DEPARTURE_FINE_ADJUST_MAX_DEG * Grid::RADIANS_PER_DEGREE;
        // 相对工作朝向偏转 trimLimit 弧度时，半宽的增量至多为另一轴半长乘 trimLimit。
        const Grid::Point trimHalf{half.x + static_cast<int>(ceilf(half.y * trimLimit)),
                                    half.y + static_cast<int>(ceilf(half.x * trimLimit))};
        if (map.sweptTranslationClear(lower, upper, trimHalf)) qrStartCorrectionLimitRad_ = trimLimit;
    }
    qrDepartureReplanned_ = true;
    return true;
}

bool Navigator::startLeg(std::size_t leg, float x, float y, uint32_t sequence)
{
    if (!planReady() || leg >= mission_.legs.size() || mission_.legs[leg].count == 0) return false;
    const auto &path = mission_.legs[leg];
    const auto point = leg == 0 ? grid_->layout.parking : Grid::routePositionOf(path.nodes[0], *grid_);
    const bool qrDeparture = leg == FIRST_RAW_LEG && qrDepartureReplanned_;
    const float startX = qrDeparture ? qrStartX_ : point.x, startY = qrDeparture ? qrStartY_ : point.y;
    if (fabsf(x - startX) > 0.01f || fabsf(y - startY) > 0.01f) return false;
    leg_ = leg;
    pathIndex_ = 0;
    travelTurnConfirmed_ = false;
    Serial.print("GRID LEG "); Serial.print(leg_ + 1);
    Serial.print(" target_cell="); Serial.println(Grid::cellOf(path.nodes[path.count - 1], *grid_));
    if (leg_ == 0) shiftAtParking(true);
    else beginHeading(Grid::facingOf(path.nodes[0]), sequence, Phase::DepartureHeading);
    return true;
}

void Navigator::recordPosition(Grid::Point point, float &x, float &y)
{
    x = point.x;
    y = point.y;
}

void Navigator::shiftAtParking(bool departing)
{
    const auto parking = grid_->layout.parking;
    const auto &returnPath = mission_.legs[Grid::WORK_STOP_COUNT];
    const auto lane = departing ? mission_.departure : Grid::routePositionOf(returnPath.nodes[returnPath.count - 1], *grid_);
    Serial.println(departing ? "PARKING_SHIFT_OUT" : "PARKING_SHIFT_IN");
    const auto travel = departing ? Grid::travelBetween(parking, lane, Grid::START_FACING)
                                  : Grid::travelBetween(lane, parking, Grid::START_FACING);
    drive(travel, Grid::START_FACING);
    phase_ = departing ? Phase::DepartureShift : Phase::ParkingShift;
}

void Navigator::drive(Grid::Travel travel, Grid::Facing facing)
{
    chassis_.moveLocal(travel.forwardMm * Grid::PositionConfig::scaleFor(facing),
                       travel.leftMm * Grid::PositionConfig::lateralScaleFor(facing),
                       DriveConfig::MOVE_RPM, DriveConfig::ACCELERATION_TIME_S);
    phase_ = Phase::Drive;
}

void Navigator::beginHeading(Grid::Facing facing, uint32_t sequence, Phase phase, float plannedTurn)
{
    targetYaw_ = Grid::yawDeg(facing) * Grid::RADIANS_PER_DEGREE;
    plannedTurn_ = plannedTurn;
    turnTravel_ = 0;
    turnCommands_ = 0;
    turning_ = false;
    turnStartedAt_ = turnStoppedAt_ = millis();
    headingArrival_.reset(sequence);
    Rot_PID.PID_Init(DriveConfig::HEADING_PID_KP, DriveConfig::HEADING_PID_KI, DriveConfig::HEADING_PID_KD,
                     DriveConfig::HEADING_PID_MAX_I, DriveConfig::HEADING_PID_MAX_OUT);
    phase_ = phase;
}

Progress Navigator::serviceHeading(float yaw, uint32_t sequence, float correctionLimitRad)
{
    const uint32_t now = millis();
    if (now - turnStartedAt_ >= DriveConfig::TURN_TIMEOUT_MS)
    {
        Serial.println("GRID HEADING_TIMEOUT");
        return Progress::Fault;
    }
    if (turning_)
    {
        if (chassis_.isIdle())
        {
            turning_ = false;
            turnStoppedAt_ = now;
            headingArrival_.reset(sequence);
        }
        return Progress::Moving;
    }
    if (now - turnStoppedAt_ < DriveConfig::ROTATION_SETTLE_MS) return Progress::Moving;
    const float error = static_cast<float>(Grid::shortestAngle(targetYaw_ - yaw));
    const auto result = headingArrival_.observe(error, sequence, now, DriveConfig::FINAL_HEADING_TOLERANCE_RAD,
                                                DriveConfig::HEADING_STABLE_SAMPLES, DriveConfig::HEADING_STABLE_MS);
    if (result == Grid::HeadingResult::Waiting) return Progress::Moving;
    if (result == Grid::HeadingResult::Reached) return Progress::Arrived;
    if (fabsf(error) > correctionLimitRad) return Progress::Moving;

    const float remaining = DriveConfig::MAX_ROTATION_TRAVEL_RAD - turnTravel_;
    if (remaining <= 0.0001f)
    {
        Serial.println("GRID HEADING_CORRECTION_LIMIT");
        return Progress::Fault;
    }
    if (turnCommands_ >= 1 + DriveConfig::MAX_ROTATION_FINE_ADJUSTMENTS)
    {
        Rot_PID.PID_Init();
        turnCommands_ = 0;
    }
    float command = error;
    const bool usePlannedTurn = plannedTurn_ != 0.0f;
    if (usePlannedTurn)
    {
        // 拐点首次按理论角度转动，停车后用圆周最短角差做陀螺仪闭环微调。
        command = plannedTurn_;
        plannedTurn_ = 0.0f;
    }
    else if (turnCommands_ != 0)
    {
        Rot_PID.PID_Calc(yaw + error, yaw);
        command = Rot_PID.output;
        if (command * error <= 0) command = DriveConfig::HEADING_PID_KP * error;
    }
    command = std::clamp(command, -remaining, remaining);
    // 扫码停点只有微调净空时，把命令限制在实测朝向与目标朝向之间。
    if (correctionLimitRad < static_cast<float>(Grid::PI_RAD))
        command = std::clamp(command, std::min(0.0f, error), std::max(0.0f, error));
    const float errorMagnitude = usePlannedTurn ? fabsf(command) : fabsf(error);
    const float rpm = errorMagnitude < DriveConfig::ROTATION_SLOW_ERROR_RAD
        ? std::max(DriveConfig::ROTATION_MIN_RPM,
                   DriveConfig::ROTATE_RPM * errorMagnitude / DriveConfig::ROTATION_SLOW_ERROR_RAD)
        : DriveConfig::ROTATE_RPM;
    if (phase_ == Phase::DepartureHeading)
    {
        Serial.print("GRID DEPARTURE HEADING error_deg=");
        Serial.println(error / Grid::RADIANS_PER_DEGREE, 2);
    }
    chassis_.rotate(command, rpm, DriveConfig::ROTATION_ACCELERATION_TIME_S);
    turnTravel_ += fabsf(command);
    ++turnCommands_;
    turning_ = true;
    return Progress::Moving;
}

Progress Navigator::service(float yaw, uint32_t sequence, float &x, float &y)
{
    const auto &path = mission_.legs[leg_];
    switch (phase_)
    {
    case Phase::DepartureShift:
        if (!chassis_.isIdle()) return Progress::Moving;
        recordPosition(mission_.departure, x, y);
        if (mission_.directQrApproach)
        {
            drive(Grid::travelBetween(mission_.departure, grid_->layout.workStops[0].position, Grid::START_FACING),
                  Grid::START_FACING);
            return Progress::Moving;
        }
        phase_ = Phase::Dispatch;
        break;
    case Phase::Drive:
        if (!chassis_.isIdle()) return Progress::Moving;
        recordPosition(Grid::routePositionOf(path.nodes[pathIndex_], *grid_), x, y);
        phase_ = Phase::Dispatch;
        break;
    case Phase::ParkingShift:
        if (!chassis_.isIdle()) return Progress::Moving;
        recordPosition(grid_->layout.parking, x, y);
        return Progress::Arrived;
    case Phase::DepartureHeading:
    case Phase::Turn:
    {
        const bool qrDeparture = phase_ == Phase::DepartureHeading && leg_ == FIRST_RAW_LEG && qrDepartureReplanned_;
        // 各功能区均允许离站微调；去第二轮原料区仍沿原规划执行一次主转向。
        const float correctionLimit = qrDeparture ? qrStartCorrectionLimitRad_ : Grid::PI_RAD;
        const auto result = serviceHeading(yaw, sequence, correctionLimit);
        if (result != Progress::Arrived) return result;
        // 同一拐点可能有连续的转向节点，等车头对准下一段直线才报告转向完成。
        if (phase_ == Phase::Turn && pathIndex_ + 1 < path.count &&
            Grid::routeLocationOf(path.nodes[pathIndex_]) != Grid::routeLocationOf(path.nodes[pathIndex_ + 1]))
        {
            travelTurnConfirmed_ = true;
        }
        if (qrDeparture)
        {
            const auto join = Grid::routePositionOf(path.nodes[0], *grid_);
            const auto facing = Grid::facingOf(path.nodes[0]);
            const auto direction = Grid::directionOf(facing);
            float distance = (join.x - x) * direction.x + (join.y - y) * direction.y;
            if (fabsf(distance) > 0.01f)
            {
                // 两段在同一直线上同向时，直接驶过接入点。
                if (path.count > 1)
                {
                    const int next = Grid::forwardDistance(path.nodes[0], path.nodes[1], *grid_);
                    if (distance * next > 0)
                    {
                        distance += next;
                        ++pathIndex_;
                    }
                }
                chassis_.moveLocal(distance * Grid::PositionConfig::scaleFor(facing), 0.0f,
                                   DriveConfig::MOVE_RPM, DriveConfig::ACCELERATION_TIME_S);
                phase_ = Phase::Drive;
                return Progress::Moving;
            }
        }
        phase_ = Phase::Dispatch;
        break;
    }
    case Phase::StopHeading:
        // 第二轮原料区到站后也校正直行造成的残余角度，再允许机械臂作业。
        return serviceHeading(yaw, sequence);
    case Phase::Dispatch:
        break;
    }

    const auto current = path.nodes[pathIndex_];
    if (pathIndex_ + 1 == path.count)
    {
        if (leg_ == Grid::WORK_STOP_COUNT) shiftAtParking(false);
        else beginHeading(Grid::facingOf(current), sequence, Phase::StopHeading);
        return Progress::Moving;
    }
    const auto next = path.nodes[pathIndex_ + 1];
    if (Grid::routeLocationOf(current) == Grid::routeLocationOf(next))
    {
        const float plannedTurn = Grid::shortestAngle((Grid::yawDeg(Grid::facingOf(next)) -
            Grid::yawDeg(Grid::facingOf(current))) * Grid::RADIANS_PER_DEGREE);
        ++pathIndex_;
        beginHeading(Grid::facingOf(next), sequence, Phase::Turn, plannedTurn);
    }
    else
    {
        const auto travel = Grid::travelBetween(current, next, *grid_);
        if (!Grid::travelAllowed(travel)) return Progress::Fault;
        ++pathIndex_;
        drive(travel, Grid::facingOf(current));
    }
    return Progress::Moving;
}
}
