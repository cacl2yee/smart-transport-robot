// 使用生产控制核心做编译期回归检查；无需连接主控或电机。
#define DEG_TO_RAD 0.017453292519943295769
#include "OpsControlCore.h"
#include "OpsChassisTestRoute.h"
using namespace OpsTest;
constexpr bool near(float a, float b) { return absValue(a - b) < 0.001f; }
constexpr Limits limits{1, 2, 10, 1, 5, 0.5f, 0.1f, 0.01f};
constexpr int8_t signs[4] = {-1, 1, -1, 1};

constexpr bool startupContracts()
{
    StartupGate gate;
    gate.update(1000, 5, 100);
    if (gate.resetting() || gate.ready()) return false; // 没有按键就不能启动。
    gate.request(1000);
    if (!gate.resetting() || gate.ready()) return false;
    gate.update(1004, 5, 100);
    if (!gate.resetting() || gate.ready()) return false;
    gate.update(1005, 5, 100);
    if (gate.resetting() || gate.ready()) return false; // 已使能，但还须等待驱动器稳定。
    gate.update(1104, 5, 100);
    if (gate.ready()) return false;
    gate.update(1105, 5, 100);
    if (!gate.ready()) return false; // 从未提供OPS数据，驱动器就绪就允许出发。
    gate.update(60000, 5, 100);
    if (!gate.ready()) return false;
    gate.cancel();
    gate.update(60001, 5, 100);
    if (gate.ready()) return false;
    gate.request(70000);
    gate.cancel(); // 复位驱动器期间取消也不再启动。
    gate.update(80000, 5, 100);
    if (gate.resetting() || gate.ready()) return false;
    gate.request(90000);
    gate.update(91000, 5, 100); // loop迟到不能跳过真正使能后的等待。
    if (gate.resetting() || gate.ready()) return false;
    gate.update(91099, 5, 100);
    if (gate.ready()) return false;
    gate.update(91100, 5, 100);
    if (!gate.ready()) return false;
    gate.request(UINT32_MAX - 2);
    gate.update(1, 5, 100);
    if (!gate.resetting()) return false;
    gate.update(2, 5, 100);
    if (gate.resetting() || gate.ready()) return false;
    gate.update(102, 5, 100);
    return gate.ready();
}
static_assert(startupContracts(), "One-button startup, driver enable timing, cancellation or millis wrap failed");
constexpr uint8_t distinctGpio[] = {41, 40, 25, 28, 29, 31, 30, 75, 50, 73, 61, 1, 52, 71, 60, 81};
constexpr uint8_t overlappingGpio[] = {1, 9, 10, 1};
static_assert(distinctPins(distinctGpio) && !distinctPins(overlappingGpio), "Detect shared console and STEP pins");

constexpr bool hybridPoseContracts()
{
    HybridPose estimate;
    estimate.reset(OpsChassisTestRoute::START);
    constexpr WheelSteps forward100{{-1000, 1000, -1000, 1000}};
    estimate.predict(forward100, 10, 190, signs);
    if (!near(estimate.pose().x, 2220) || !near(estimate.pose().y, 2275)) return false;
    // 中途才有OPS：第一帧建立参照，不能把已走的100mm清掉。
    if (estimate.correct({100, -500, 0}) || !near(estimate.pose().y, 2275)) return false;
    estimate.predict(forward100, 10, 190, signs);
    if (!near(estimate.pose().y, 2375)) return false;
    if (!estimate.correct({180, -500, 0}) || !near(estimate.pose().y, 2355)) return false;
    // 无反馈时继续预测；恢复时沿用原OPS参照，纠正估算误差。
    estimate.predict(forward100, 10, 190, signs);
    if (!near(estimate.pose().y, 2455)) return false;
    if (!estimate.correct({260, -500, 0}) || !near(estimate.pose().y, 2435)) return false;
    estimate.reset({0, 0, 0});
    estimate.anchor({1000, 2000, 0});
    if (!estimate.correct({1050, 2020, 0}) || !near(estimate.pose().x, 50) ||
        !near(estimate.pose().y, 20)) return false;
    estimate.reset({0, 0, 0});
    if (estimate.correct({9000, -5000, 2}) || !near(estimate.pose().x, 0)) return false;
    constexpr Pose left = integrateWheelSteps({}, {{1000, 1000, -1000, -1000}}, 10, 190, signs);
    constexpr Pose backward = integrateWheelSteps({}, {{1000, -1000, 1000, -1000}}, 10, 190, signs);
    constexpr Pose turn = integrateWheelSteps({}, {{1900, 1900, 1900, 1900}}, 10, 190, signs);
    constexpr Pose still = integrateWheelSteps({10, 20, 1}, {}, 10, 190, signs);
    return near(left.x, 0) && near(left.y, 100) && near(left.yaw, 0) &&
        near(backward.x, -100) && near(backward.y, 0) && near(turn.x, 0) && near(turn.y, 0) &&
        near(turn.yaw, 1) && near(still.x, 10) && near(still.y, 20) && near(still.yaw, 1);
}
static_assert(hybridPoseContracts(), "Pulse odometry, late OPS alignment, correction or dropout continuity failed");

constexpr bool equalText(const char *a, const char *b)
{
    for (size_t i = 0;; ++i)
    {
        if (a[i] != b[i]) return false;
        if (a[i] == '\0') return true;
    }
}
static_assert(equalText(feedbackDisplayCommand(true), "run.t3.txt=\"123\"\xFF\xFF\xFF") &&
              equalText(feedbackDisplayCommand(false), "run.t3.txt=\"456\"\xFF\xFF\xFF"),
              "OPS mode must use QR text widget and exact TJC terminators");

constexpr bool packetContracts()
{
    PacketParser parser;
    uint8_t frame[28] = {0x0D, 0x0A};
    frame[2] = 0x42;
    frame[8] = 0x0D; frame[9] = 0x0A; // 帧头字节也可以出现在payload内。
    frame[26] = 0x0A; frame[27] = 0x0D;
    parser.push(0xFF); parser.push(0x0D); parser.push(0x23);
    for (size_t i = 0; i < 27; ++i) if (parser.push(frame[i])) return false;
    if (!parser.push(frame[27]) || parser.payload().bytes[0] != 0x42 ||
        parser.payload().bytes[6] != 0x0D) return false;
    // 连续两个完整帧分别发布一次。
    unsigned published = 0;
    for (uint8_t b : frame) if (parser.push(b)) ++published;
    if (published != 1) return false;
    // 错误帧尾不发布；随后完整帧可以重新同步。
    parser.reset();
    frame[27] = 0;
    for (uint8_t b : frame) if (parser.push(b)) return false;
    frame[27] = 0x0D;
    published = 0;
    for (uint8_t b : frame) if (parser.push(b)) ++published;
    if (published != 1) return false;
    // 断帧被重置后，不能拼接剩余半帧伪造完整帧。
    parser.reset();
    for (size_t i = 0; i < 10; ++i) parser.push(frame[i]);
    parser.reset();
    for (size_t i = 10; i < 28; ++i) if (parser.push(frame[i])) return false;
    return true;
}
static_assert(packetContracts(), "OPS framing, noise recovery or partial-frame handling failed");
static_assert(near(wrapAngle(181 * RADIANS_PER_DEGREE), -179 * RADIANS_PER_DEGREE), "Yaw wrap");
static_assert(near(wrapAngle(-181 * RADIANS_PER_DEGREE), 179 * RADIANS_PER_DEGREE), "Negative yaw wrap");

constexpr Transform meterTransform{1000, false, 1, 1, RADIANS_PER_DEGREE, 1, 0, 100, 0};
constexpr Pose transformed = toCenterWorld({1, 2, 90}, meterTransform);
static_assert(near(transformed.x, 1000) && near(transformed.y, 1900), "Units or sensor lever arm");
constexpr Transform swapped{1, true, -1, 1, RADIANS_PER_DEGREE, -1, 0, 0, 0};
constexpr Pose mapped = toCenterWorld({10, 20, 30}, swapped);
static_assert(near(mapped.x, -20) && near(mapped.y, 10) && near(mapped.yaw, -30 * RADIANS_PER_DEGREE), "Axis mapping");
constexpr Pose relative = relativePose({100, 300, PI_RAD / 2}, {100, 200, PI_RAD / 2});
static_assert(near(relative.x, 100) && near(relative.y, 0) && near(relative.yaw, 0), "Local origin rotation");

constexpr Pose mapAnchor = OpsChassisTestRoute::START;
constexpr Pose opsAnchor{100, -500, -30 * RADIANS_PER_DEGREE};
constexpr Pose mapStart = anchoredPose(opsAnchor, opsAnchor, mapAnchor);
static_assert(near(mapStart.x, 2220) && near(mapStart.y, 2175) && near(mapStart.yaw, PI_RAD / 2),
              "PB9 must align arbitrary OPS position/yaw to start zone 1");
constexpr Pose pushedForward = anchoredPose({100 + 100 * std::cos(opsAnchor.yaw),
    -500 + 100 * std::sin(opsAnchor.yaw), opsAnchor.yaw}, opsAnchor, mapAnchor);
static_assert(near(pushedForward.x, 2220) && near(pushedForward.y, 2275),
              "Forward from start zone 1 must increase map Y, not map X");
constexpr Pose pushedLeft = anchoredPose({100 - 100 * std::sin(opsAnchor.yaw),
    -500 + 100 * std::cos(opsAnchor.yaw), opsAnchor.yaw}, opsAnchor, mapAnchor);
static_assert(near(pushedLeft.x, 2120) && near(pushedLeft.y, 2175), "Left from start zone 1 decreases map X");
constexpr Pose mapTurned = anchoredPose({100, -500, 150 * RADIANS_PER_DEGREE}, opsAnchor, mapAnchor);
static_assert(near(mapTurned.yaw, -PI_RAD / 2), "Map alignment must wrap yaw after rotation");

constexpr bool routeContracts()
{
    namespace Route = OpsChassisTestRoute;
    if (Route::TARGET_COUNT != 14) return false;
    if (!near(Route::TARGETS[2].pose.x, 1220) || !near(Route::TARGETS[2].pose.y, 2065) ||
        !near(Route::TARGETS[3].pose.x, 1260) || !near(Route::TARGETS[3].pose.y, 400) ||
        !near(Route::TARGETS[5].pose.x, 420) || !near(Route::TARGETS[5].pose.y, 1180)) return false;
    // 两轮的原料、粗加工、粗加工到暂存拐点、暂存均引用同一套地图。
    for (size_t first = 2; first <= 5; ++first)
    {
        const auto &a = Route::TARGETS[first];
        const auto &b = Route::TARGETS[first + 5];
        if (!near(a.pose.x, b.pose.x) || !near(a.pose.y, b.pose.y) || !near(a.pose.yaw, b.pose.yaw) ||
            a.holdTravelHeading != b.holdTravelHeading || a.reverseOnDeparture != b.reverseOnDeparture ||
            a.alignOnArrival != b.alignOnArrival) return false;
    }
    if (!near(Route::TARGETS[6].pose.x, 400) || !near(Route::TARGETS[6].pose.y, 1880) ||
        !near(Route::TARGETS[9].pose.x, 440) || !near(Route::TARGETS[9].pose.y, 390)) return false;
    Pose current = Route::START;
    unsigned stages = 0, reverseCorners = 0;
    RouteLeg leg;
    for (size_t i = 0; i < Route::TARGET_COUNT; ++i)
    {
        const auto &node = Route::TARGETS[i];
        if (length(node.pose.x - Route::START.x, node.pose.y - Route::START.y) > 3000) return false;
        const bool reverse = i > 0 && Route::TARGETS[i - 1].reverseOnDeparture;
        leg.start(current, node, reverse);
        if (i < 2)
        {
            if (leg.phase() != LegPhase::Travel || !near(leg.goal().yaw, PI_RAD / 2)) return false;
        }
        else
        {
            if (leg.phase() != LegPhase::Departure || !near(leg.goal().x, current.x) ||
                !near(leg.goal().y, current.y)) return false;
            if (reverse)
            {
                // 拐点离开选择倒车，主转向应为顺时针。
                if (wrapAngle(leg.goal().yaw - current.yaw) >= 0) return false;
                ++reverseCorners;
            }
            current = leg.goal();
            leg.reached();
            ++stages;
        }
        if (leg.phase() != LegPhase::Travel || !near(leg.goal().x, node.pose.x) ||
            !near(leg.goal().y, node.pose.y) || !near(leg.goal().yaw, current.yaw)) return false;
        current = leg.goal();
        leg.reached();
        ++stages;
        if (node.alignOnArrival)
        {
            if (leg.phase() != LegPhase::Arrival || !near(leg.goal().x, current.x) ||
                !near(leg.goal().y, current.y) || !near(leg.goal().yaw, node.pose.yaw)) return false;
            current = leg.goal();
            leg.reached();
            ++stages;
        }
        if (leg.phase() != LegPhase::Dwell) return false;
        leg.reached(); // 停留阶段不能自行重启平移。
        if (leg.phase() != LegPhase::Dwell) return false;
    }
    return stages == 33 && reverseCorners == 3 && near(current.x, 2220) &&
        near(current.y, 2245) && near(current.yaw, PI_RAD / 2);
}
static_assert(routeContracts(), "Start1 shared map for both rounds, reverse corners, phase order or final parking pose");

// 无OPS模型：使用生产控制器、轮速解算和整数脉冲反解，完整走完14点。
// OPS帧序号始终为0；到位判稳必须使用控制周期，不能卡在第一个点等待反馈帧。
constexpr bool pulseOnlyRouteContract()
{
    constexpr Limits routeLimits{0.8f, 2, 80, 20 * RADIANS_PER_DEGREE, 150,
        40 * RADIANS_PER_DEGREE, 8, 1.5f * RADIANS_PER_DEGREE};
    Pose pose = OpsChassisTestRoute::START;
    PositionController controller;
    ArrivalGate gate;
    ProgressGuard progress;
    RouteLeg leg;
    uint32_t now = 0, sequence = 0;
    float remainder[4] = {};
    unsigned completedStages = 0;
    for (size_t node = 0; node < OpsChassisTestRoute::TARGET_COUNT; ++node)
    {
        const uint32_t nodeStart = now;
        leg.start(pose, OpsChassisTestRoute::TARGETS[node],
            node > 0 && OpsChassisTestRoute::TARGETS[node - 1].reverseOnDeparture);
        while (leg.phase() != LegPhase::Dwell)
        {
            controller.reset();
            gate.reset();
            progress.reset(length(leg.goal().x - pose.x, leg.goal().y - pose.y) +
                190 * absValue(wrapAngle(leg.goal().yaw - pose.yaw)), now);
            bool reached = false;
            for (unsigned tick = 0; tick < 3000; ++tick)
            {
                now += 20;
                ++sequence;
                if (now - nodeStart > 60000 || now > 600000) return false;
                const Pose goal = leg.goal();
                if (withinTolerance(pose, goal, routeLimits))
                {
                    controller.reset();
                    if (gate.update(true, sequence, now, 1, 200)) { reached = true; break; }
                    continue;
                }
                gate.reset();
                if (progress.stalled(length(goal.x - pose.x, goal.y - pose.y) +
                    190 * absValue(wrapAngle(goal.yaw - pose.yaw)), now, 3, 2000)) return false;
                const Velocity velocity = controller.update(pose, goal, 0.02f, routeLimits);
                const WheelRates rates = wheelRates(velocity, pose.yaw, 10, 190, 2500, signs);
                WheelSteps delta;
                for (size_t i = 0; i < 4; ++i)
                {
                    remainder[i] += rates.pps[i] * 0.02f;
                    delta.steps[i] = static_cast<int32_t>(remainder[i]);
                    remainder[i] -= delta.steps[i];
                }
                pose = integrateWheelSteps(pose, delta, 10, 190, signs);
            }
            if (!reached) return false;
            leg.reached();
            ++completedStages;
        }
        now += 500;
    }
    return completedStages == 33 && withinTolerance(pose, OpsChassisTestRoute::Map::FINISH, routeLimits);
}
static_assert(pulseOnlyRouteContract(), "No-OPS route must complete all 14 nodes and 33 phases using pulse odometry");

constexpr bool controlContracts()
{
    PositionController controller;
    Velocity command = controller.update({}, {60, 80, 0}, 1, limits);
    if (!near(command.x, 3) || !near(command.y, 4) || !near(length(command.x, command.y), 5)) return false;
    command = controller.update({}, {60, 80, 0}, 1, limits);
    if (!near(length(command.x, command.y), 10)) return false; // 向量限速，不逐轴限速。
    command = controller.update({}, {60, 80, 0}, 1, limits);
    if (!near(length(command.x, command.y), 10)) return false;
    controller.reset();
    command = controller.update({}, {-100, 0, 0}, 0.1f, limits);
    if (!near(command.x, -0.5f) || !near(command.y, 0)) return false;
    controller.reset();
    command = controller.update({0, 0, 179 * RADIANS_PER_DEGREE}, {0, 0, -179 * RADIANS_PER_DEGREE}, 1, limits);
    if (command.yaw <= 0 || command.yaw > 1) return false; // 跨±180度沿最短方向。
    controller.reset();
    command = controller.update({}, {}, 0.02f, limits);
    return near(command.x, 0) && near(command.y, 0) && near(command.yaw, 0);
}
static_assert(controlContracts(), "Position controller sign, speed or acceleration limit");
static_assert(withinTolerance({}, {0.05f, 0, 0.005f}, limits), "Position and angle tolerance");
static_assert(!withinTolerance({}, {0.05f, 0, 0.1f}, limits), "Yaw must also be within tolerance");

constexpr WheelRates forward = wheelRates({10, 0, 0}, 0, 10, 190, 2500, signs);
static_assert(near(forward.pps[0], -100) && near(forward.pps[1], 100) &&
              near(forward.pps[2], -100) && near(forward.pps[3], 100), "Forward wheel directions");
constexpr WheelRates left = wheelRates({0, 10, 0}, 0, 10, 190, 2500, signs);
static_assert(left.pps[0] > 0 && left.pps[1] > 0 && left.pps[2] < 0 && left.pps[3] < 0, "Lateral directions");
constexpr WheelRates rotate = wheelRates({0, 0, 1}, 0, 10, 190, 2500, signs);
static_assert(near(rotate.pps[0], 1900) && near(rotate.pps[1], 1900) &&
              near(rotate.pps[2], 1900) && near(rotate.pps[3], 1900), "Rotation wheel directions");
constexpr WheelRates scaled = wheelRates({100, 50, 0}, 0, 10, 190, 750, signs);
static_assert(near(scaled.pps[0], -250) && near(scaled.pps[1], 750) &&
              near(scaled.pps[2], -750) && near(scaled.pps[3], 250), "Wheel saturation must preserve ratios");
constexpr WheelRates rotatedFrame = wheelRates({0, 10, 0}, PI_RAD / 2, 10, 190, 2500, signs);
static_assert(near(rotatedFrame.pps[0], -100) && near(rotatedFrame.pps[1], 100), "Field-to-body velocity");

constexpr bool arrivalContracts()
{
    ArrivalGate gate;
    if (gate.update(true, 1, 0, 3, 200)) return false;
    if (gate.update(true, 1, 1000, 3, 200)) return false; // 同一帧重复读一秒也不算到位。
    if (gate.update(true, 2, 1010, 3, 200)) return false;
    if (!gate.update(true, 3, 1020, 3, 200)) return false;
    gate.update(false, 4, 1030, 3, 200);
    if (gate.update(true, 5, 1040, 3, 200)) return false;
    if (gate.update(true, 6, 1140, 3, 200)) return false;
    return gate.update(true, 7, 1240, 3, 200);
}
static_assert(arrivalContracts(), "Arrival needs fresh frames, elapsed stability and reset on leaving tolerance");
static_assert(!feedbackFresh(false, 10, 10, 300), "No data is never fresh");
static_assert(feedbackFresh(true, 300, 0, 300) && !feedbackFresh(true, 301, 0, 300), "Feedback timeout");
static_assert(feedbackFresh(true, 20, UINT32_MAX - 10, 40), "Millis wrap");
static_assert(plausibleChange({}, {20, 0, 0}, 0.02f, 1000, 1, 5, 0.1f), "Normal feedback motion");
static_assert(!plausibleChange({}, {200, 0, 0}, 0.02f, 1000, 1, 5, 0.1f), "Position jump");
static_assert(plausibleChange({0, 0, 179 * RADIANS_PER_DEGREE}, {0, 0, -179 * RADIANS_PER_DEGREE},
                             0, 1000, 1, 5, 5 * RADIANS_PER_DEGREE), "Wrapped yaw is not a jump");
constexpr bool progressContracts()
{
    ProgressGuard guard;
    guard.reset(300, 0);
    if (guard.stalled(299, 1000, 3, 2000)) return false;
    if (!guard.stalled(299, 2000, 3, 2000)) return false;
    guard.reset(300, 0);
    if (guard.stalled(295, 1000, 3, 2000)) return false;
    return !guard.stalled(295, 2999, 3, 2000) && guard.stalled(295, 3000, 3, 2000);
}
static_assert(progressContracts(), "No-progress watchdog and improvement reset");

// 对实际float解码函数的纯输入契约：测试runner核对优化后的返回值为常量0。
extern "C" __attribute__((flatten)) int ops_decode_contract()
{
    Payload payload{};
    // float32: yaw=90, x=100, y=-50。
    payload.bytes[2] = 0xB4; payload.bytes[3] = 0x42;
    payload.bytes[14] = 0xC8; payload.bytes[15] = 0x42;
    payload.bytes[18] = 0x48; payload.bytes[19] = 0xC2;
    Pose raw{};
    if (!decodePose(payload, raw, 1000, 360) || raw.x != 100 || raw.y != -50 || raw.yaw != 90) return 1;
    if (decodePose(payload, raw, 99, 360)) return 2;
    // x=+Inf不能被接受，即使其他字段正常。
    payload.bytes[14] = 0x80; payload.bytes[15] = 0x7F;
    if (decodePose(payload, raw, 1000, 360)) return 3;
    // NaN同样不能被接受。
    payload.bytes[14] = 0xC0;
    if (decodePose(payload, raw, 1000, 360)) return 4;
    return 0;
}
