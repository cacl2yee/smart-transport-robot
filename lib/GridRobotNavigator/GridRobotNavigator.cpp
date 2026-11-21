#include "GridRobotNavigator.h"
#include "GridChassisTest/Config.h"
#include "GridChassisTest/PositionConfig.h"
#include "MotionConfig.h"
#include "PID.h"
#include <algorithm>
#include <cmath>

namespace GridRobot
{
namespace Grid = GridChassisTest;
namespace GridTiming = GridChassisTest::Config;
using namespace MotionConfig;

bool Navigator::prepare(const Grid::Map &map, Grid::Cell start)
{
    parking_ = Grid::NO_CELL;
    if (!GridRobot::planMission(map, start, mission_)) return false;
    parking_ = start;
    return true;
}

bool Navigator::startLeg(std::size_t leg, float x, float y, uint32_t sequence)
{
    if (!planReady() || leg >= mission_.legs.size() || mission_.legs[leg].count == 0) return false;
    const auto &path = mission_.legs[leg];
    const auto start = leg == 0 ? parking_ : Grid::cellOf(path.nodes[0]);
    const auto point = Grid::positionOf(start);
    if (fabsf(x - point.x) > 0.01f || fabsf(y - point.y) > 0.01f) return false;
    leg_ = leg;
    pathIndex_ = 0;
    Serial.print("GRID LEG "); Serial.print(leg_ + 1);
    Serial.print(" target_cell="); Serial.println(Grid::cellOf(path.nodes[path.count - 1]));
    if (leg_ == 0) shiftAtParking(true);
    else beginHeading(Grid::facingOf(path.nodes[0]), sequence, Phase::Turn);
    return true;
}

void Navigator::recordPosition(Grid::Cell cell, float &x, float &y)
{
    const auto point = Grid::positionOf(cell);
    x = point.x;
    y = point.y;
}

void Navigator::shiftAtParking(bool departing)
{
    const float left = departing ? Grid::PARKING_SIDE_SHIFT_MM : -Grid::PARKING_SIDE_SHIFT_MM;
    chassis_.moveLocal(0.0f, left * Grid::PositionConfig::POSITION_SCALE_X,
                       MOVE_RPM, GridTiming::ACCELERATION_TIME_S);
    phase_ = departing ? Phase::DepartureShift : Phase::ParkingShift;
}

void Navigator::beginHeading(Grid::Facing facing, uint32_t sequence, Phase phase)
{
    targetYaw_ = Grid::yawDeg(facing) * Grid::RADIANS_PER_DEGREE;
    turnTravel_ = 0;
    turnCommands_ = 0;
    turning_ = false;
    turnStartedAt_ = turnStoppedAt_ = millis();
    headingArrival_.reset(sequence);
    Rot_PID.PID_Init(HEADING_PID_KP, HEADING_PID_KI, HEADING_PID_KD,
                     HEADING_PID_MAX_I, HEADING_PID_MAX_OUT);
    phase_ = phase;
}

Progress Navigator::serviceHeading(float yaw, uint32_t sequence)
{
    const uint32_t now = millis();
    if (now - turnStartedAt_ >= GridTiming::TURN_TIMEOUT_MS)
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
    if (now - turnStoppedAt_ < ROTATION_SETTLE_MS) return Progress::Moving;
    const float error = static_cast<float>(Grid::shortestAngle(targetYaw_ - yaw));
    const auto result = headingArrival_.observe(error, sequence, now, FINAL_HEADING_TOLERANCE_RAD,
                                                HEADING_STABLE_SAMPLES, HEADING_STABLE_MS);
    if (result == Grid::HeadingResult::Waiting) return Progress::Moving;
    if (result == Grid::HeadingResult::Reached) return Progress::Arrived;

    const float remaining = MAX_ROTATION_TRAVEL_RAD - turnTravel_;
    if (remaining <= 0.0001f)
    {
        Serial.println("GRID HEADING_CORRECTION_LIMIT");
        return Progress::Fault;
    }
    if (turnCommands_ >= 1 + MAX_ROTATION_FINE_ADJUSTMENTS)
    {
        Rot_PID.PID_Init();
        turnCommands_ = 0;
    }
    float command = error;
    if (turnCommands_ != 0)
    {
        Rot_PID.PID_Calc(yaw + error, yaw);
        command = Rot_PID.output;
        if (command * error <= 0) command = HEADING_PID_KP * error;
    }
    command = std::clamp(command, -remaining, remaining);
    const float rpm = fabsf(error) < GridTiming::ROTATION_SLOW_ERROR_RAD
        ? std::max(GridTiming::ROTATION_MIN_RPM, ROTATE_RPM * fabsf(error) / GridTiming::ROTATION_SLOW_ERROR_RAD)
        : ROTATE_RPM;
    chassis_.rotate(command, rpm, GridTiming::ROTATION_ACCELERATION_TIME_S);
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
    case Phase::Drive:
        if (!chassis_.isIdle()) return Progress::Moving;
        recordPosition(Grid::cellOf(path.nodes[pathIndex_]), x, y);
        phase_ = Phase::Dispatch;
        break;
    case Phase::ParkingShift:
        if (!chassis_.isIdle()) return Progress::Moving;
        recordPosition(parking_, x, y);
        return Progress::Arrived;
    case Phase::Turn:
    {
        const auto result = serviceHeading(yaw, sequence);
        if (result != Progress::Arrived) return result;
        phase_ = Phase::Dispatch;
        break;
    }
    case Phase::StopHeading:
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
    if (Grid::cellOf(current) == Grid::cellOf(next))
    {
        ++pathIndex_;
        beginHeading(Grid::facingOf(next), sequence, Phase::Turn);
    }
    else
    {
        const int distance = Grid::forwardDistance(current, next);
        if (distance == 0) return Progress::Fault;
        const float scale = Grid::PositionConfig::scaleFor(Grid::facingOf(current));
        chassis_.moveLocal(distance * scale, 0.0f, MOVE_RPM, GridTiming::ACCELERATION_TIME_S);
        ++pathIndex_;
        phase_ = Phase::Drive;
    }
    return Progress::Moving;
}
}
