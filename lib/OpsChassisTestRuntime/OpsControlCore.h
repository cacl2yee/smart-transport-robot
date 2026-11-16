#ifndef OPS_CHASSIS_TEST_CONTROL_CORE_H
#define OPS_CHASSIS_TEST_CONTROL_CORE_H

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>

// 仅供独立OPS测试环境使用；不依赖正式任务、OPS9全局对象或Arduino。
namespace OpsTest
{
constexpr float PI_RAD = 3.14159265358979323846f;
constexpr float RADIANS_PER_DEGREE = PI_RAD / 180.0f;
constexpr float absValue(float x) { return x < 0.0f ? -x : x; }
constexpr float length(float x, float y) { return std::sqrt(x * x + y * y); }
constexpr float wrapAngle(float angle)
{
    while (angle > PI_RAD) angle -= 2.0f * PI_RAD;
    while (angle < -PI_RAD) angle += 2.0f * PI_RAD;
    return angle;
}

struct Pose { float x = 0; float y = 0; float yaw = 0; };
struct Velocity { float x = 0; float y = 0; float yaw = 0; };
struct Payload { uint8_t bytes[24] = {}; };

template <size_t N>
constexpr bool distinctPins(const uint8_t (&pins)[N])
{
    for (size_t i = 0; i < N; ++i)
        for (size_t j = i + 1; j < N; ++j)
            if (pins[i] == pins[j]) return false;
    return true;
}

// 保存一次启动请求，非阻塞地完成驱动器复位/使能等待；不以OPS数据作为启动条件。
class StartupGate
{
public:
    constexpr void request(uint32_t now) { phase_ = Phase::Reset; phaseStartMs_ = now; }
    constexpr void cancel() { phase_ = Phase::Idle; }
    constexpr void update(uint32_t now, uint32_t resetMs, uint32_t settleMs)
    {
        if (phase_ == Phase::Reset && uint32_t(now - phaseStartMs_) >= resetMs)
        {
            phase_ = Phase::Settling;
            phaseStartMs_ = now; // 从真正重新使能时起计时，不能把迟到的轮询算成等待。
        }
        else if (phase_ == Phase::Settling && uint32_t(now - phaseStartMs_) >= settleMs)
            phase_ = Phase::Ready;
    }
    constexpr bool resetting() const { return phase_ == Phase::Reset; }
    constexpr bool ready() const { return phase_ == Phase::Ready; }
private:
    enum class Phase : uint8_t { Idle, Reset, Settling, Ready };
    Phase phase_ = Phase::Idle;
    uint32_t phaseStartMs_ = 0;
};

// 滑动窗口按固定帧长对齐，断帧/噪声后重新寻找帧头帧尾。
// 协议沿用现有OPS9：0D 0A + 6个小端float32 + 0A 0D，没有校验和。
class PacketParser
{
public:
    constexpr void reset() { count_ = cursor_ = 0; }
    constexpr bool push(uint8_t byte)
    {
        bytes_[cursor_] = byte;
        cursor_ = (cursor_ + 1) % 28;
        if (count_ < 28) ++count_;
        if (count_ != 28 || at(0) != 0x0D || at(1) != 0x0A ||
            at(26) != 0x0A || at(27) != 0x0D) return false;
        for (size_t i = 0; i < 24; ++i) payload_.bytes[i] = at(i + 2);
        return true;
    }
    constexpr const Payload &payload() const { return payload_; }
private:
    constexpr uint8_t at(size_t index) const { return bytes_[(cursor_ + index) % 28]; }
    uint8_t bytes_[28] = {};
    size_t count_ = 0;
    size_t cursor_ = 0;
    Payload payload_{};
};

inline bool decodePose(const Payload &payload, Pose &raw,
                       float maxAbsPosition, float maxAbsYaw)
{
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                  "OPS requires IEEE754 float32");
    float fields[6];
    for (size_t i = 0; i < 6; ++i)
    {
        const uint8_t *p = payload.bytes + i * 4;
        const uint32_t bits = uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
                              (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
        std::memcpy(&fields[i], &bits, sizeof(float));
        if (!std::isfinite(fields[i])) return false;
    }
    if (absValue(fields[3]) > maxAbsPosition || absValue(fields[4]) > maxAbsPosition ||
        absValue(fields[0]) > maxAbsYaw) return false;
    raw = {fields[3], fields[4], fields[0]};
    return true;
}

struct Transform
{
    float positionToMm;
    bool swapXY;
    float xSign;
    float ySign;
    float yawToRad;
    float yawSign;
    float headingOffsetRad;
    float sensorForwardMm;
    float sensorLeftMm;
};

constexpr Pose toCenterWorld(const Pose &raw, const Transform &t)
{
    const float yaw = wrapAngle(raw.yaw * t.yawToRad * t.yawSign + t.headingOffsetRad);
    const float x = (t.swapXY ? raw.y : raw.x) * t.positionToMm * t.xSign;
    const float y = (t.swapXY ? raw.x : raw.y) * t.positionToMm * t.ySign;
    const float c = std::cos(yaw), s = std::sin(yaw);
    return {x - c * t.sensorForwardMm + s * t.sensorLeftMm,
            y - s * t.sensorForwardMm - c * t.sensorLeftMm, yaw};
}

// 测试坐标：本轮按键位置为(0,0)，按键时车头为+X，左侧为+Y。
constexpr Pose relativePose(const Pose &world, const Pose &origin)
{
    const float dx = world.x - origin.x, dy = world.y - origin.y;
    const float c = std::cos(origin.yaw), s = std::sin(origin.yaw);
    return {c * dx + s * dy, -s * dx + c * dy, wrapAngle(world.yaw - origin.yaw)};
}

// 将任意OPS原点/零航向对齐到指定的地图位姿；不修改设备内部坐标。
constexpr Pose anchoredPose(const Pose &world, const Pose &opsAnchor, const Pose &mapAnchor)
{
    const Pose relative = relativePose(world, opsAnchor);
    const float c = std::cos(mapAnchor.yaw), s = std::sin(mapAnchor.yaw);
    return {mapAnchor.x + c * relative.x - s * relative.y,
            mapAnchor.y + s * relative.x + c * relative.y,
            wrapAngle(mapAnchor.yaw + relative.yaw)};
}

struct WheelSteps { int32_t steps[4] = {}; };

// 用AccelStepper已经发出的脉冲增量反解位姿，而不是用期望速度乘时间。
// 无OPS时只能估算运动，不能检测打滑、丢步或驱动器断电。
constexpr Pose integrateWheelSteps(const Pose &pose, const WheelSteps &delta, float pulsesPerMm,
                                   float rotationRadiusMm, const int8_t (&signs)[4])
{
    float wheel[4] = {};
    for (size_t i = 0; i < 4; ++i) wheel[i] = delta.steps[i] * signs[i] / pulsesPerMm;
    const float forward = (wheel[0] + wheel[1] + wheel[2] + wheel[3]) * 0.25f;
    const float left = (-wheel[0] + wheel[1] + wheel[2] - wheel[3]) * 0.25f;
    const float turn = (-wheel[0] + wheel[1] - wheel[2] + wheel[3]) / (4.0f * rotationRadiusMm);
    const float midpointYaw = pose.yaw + turn * 0.5f;
    const float c = std::cos(midpointYaw), s = std::sin(midpointYaw);
    return {pose.x + c * forward - s * left, pose.y + s * forward + c * left,
            wrapAngle(pose.yaw + turn)};
}

class HybridPose
{
public:
    constexpr void reset(const Pose &start) { pose_ = start; anchored_ = false; }
    constexpr const Pose &pose() const { return pose_; }
    constexpr void predict(const WheelSteps &delta, float pulsesPerMm, float rotationRadiusMm,
                           const int8_t (&signs)[4])
    {
        pose_ = integrateWheelSteps(pose_, delta, pulsesPerMm, rotationRadiusMm, signs);
    }
    constexpr void anchor(const Pose &world) { opsAnchor_ = world; mapAnchor_ = pose_; anchored_ = true; }
    constexpr bool correct(const Pose &world)
    {
        // 中途首次收到OPS时对齐到当前估算位姿，不能突然把车映射回起点。
        if (!anchored_) { anchor(world); return false; }
        pose_ = anchoredPose(world, opsAnchor_, mapAnchor_);
        return true;
    }
private:
    Pose pose_{}, opsAnchor_{}, mapAnchor_{};
    bool anchored_ = false;
};

constexpr const char *feedbackDisplayCommand(bool correcting)
{
    // 沿用正式任务的二维码显示控件，三字节FF为TJC指令结束符。
    return correcting ? "run.t3.txt=\"123\"\xFF\xFF\xFF" : "run.t3.txt=\"456\"\xFF\xFF\xFF";
}

struct RouteTarget
{
    const char *name;
    Pose pose;
    bool holdTravelHeading; // 本段保持出发时航向，允许扫码段横移。
    bool reverseOnDeparture; // 从该点驶向下一点时固定选择倒车航向。
    bool alignOnArrival; // 到坐标后单独校准作业/停车航向。
};

enum class LegPhase : uint8_t { Departure, Travel, Arrival, Dwell };

constexpr float travelHeading(const Pose &from, const Pose &to, bool forceReverse)
{
    if (length(to.x - from.x, to.y - from.y) < 0.001f) return from.yaw;
    const float forward = std::atan2(to.y - from.y, to.x - from.x);
    const float backward = wrapAngle(forward + PI_RAD);
    return forceReverse || absValue(wrapAngle(backward - from.yaw)) <
                           absValue(wrapAngle(forward - from.yaw)) ? backward : forward;
}

// 一段分为原地对准、保持航向平移、到点校准、停留，避免沿途边走边转。
class RouteLeg
{
public:
    constexpr void start(const Pose &from, const RouteTarget &target, bool forceReverse)
    {
        target_ = target.pose;
        align_ = target.alignOnArrival;
        const float yaw = target.holdTravelHeading ? from.yaw : travelHeading(from, target_, forceReverse);
        phase_ = target.holdTravelHeading ? LegPhase::Travel : LegPhase::Departure;
        goal_ = phase_ == LegPhase::Travel ? Pose{target_.x, target_.y, yaw} : Pose{from.x, from.y, yaw};
    }
    constexpr void reached()
    {
        switch (phase_)
        {
        case LegPhase::Departure:
            goal_ = {target_.x, target_.y, goal_.yaw};
            phase_ = LegPhase::Travel;
            break;
        case LegPhase::Travel:
            if (align_) { goal_ = target_; phase_ = LegPhase::Arrival; }
            else phase_ = LegPhase::Dwell;
            break;
        case LegPhase::Arrival: phase_ = LegPhase::Dwell; break;
        case LegPhase::Dwell: break;
        }
    }
    constexpr const Pose &goal() const { return goal_; }
    constexpr LegPhase phase() const { return phase_; }
private:
    Pose target_{}, goal_{};
    bool align_ = false;
    LegPhase phase_ = LegPhase::Dwell;
};

struct Limits
{
    float positionKp;
    float headingKp;
    float maxSpeedMmS;
    float maxYawRadS;
    float accelerationMmS2;
    float angularAccelerationRadS2;
    float positionToleranceMm;
    float headingToleranceRad;
};

constexpr bool withinTolerance(const Pose &pose, const Pose &goal, const Limits &limits)
{
    return length(goal.x - pose.x, goal.y - pose.y) <= limits.positionToleranceMm &&
           absValue(wrapAngle(goal.yaw - pose.yaw)) <= limits.headingToleranceRad;
}

class PositionController
{
public:
    constexpr void reset() { command_ = {}; }
    constexpr Velocity update(const Pose &pose, const Pose &goal, float dt, const Limits &limits)
    {
        if (dt <= 0) return command_;
        Velocity desired{};
        const float dx = goal.x - pose.x, dy = goal.y - pose.y;
        const float distance = length(dx, dy);
        if (distance > limits.positionToleranceMm)
        {
            const float speed = std::min(limits.positionKp * distance, limits.maxSpeedMmS);
            desired.x = speed * dx / distance;
            desired.y = speed * dy / distance;
        }
        const float headingError = wrapAngle(goal.yaw - pose.yaw);
        if (absValue(headingError) > limits.headingToleranceRad)
            desired.yaw = std::clamp(headingError * limits.headingKp,
                                     -limits.maxYawRadS, limits.maxYawRadS);
        const float deltaX = desired.x - command_.x, deltaY = desired.y - command_.y;
        const float delta = length(deltaX, deltaY);
        const float allowed = limits.accelerationMmS2 * dt;
        const float ratio = delta > allowed && delta > 0 ? allowed / delta : 1.0f;
        command_.x += deltaX * ratio;
        command_.y += deltaY * ratio;
        command_.yaw += std::clamp(desired.yaw - command_.yaw,
                                  -limits.angularAccelerationRadS2 * dt,
                                   limits.angularAccelerationRadS2 * dt);
        return command_;
    }
private:
    Velocity command_{};
};

struct WheelRates { float pps[4] = {}; };
constexpr WheelRates wheelRates(const Velocity &field, float yaw, float pulsesPerMm,
                                float rotationRadiusMm, float maxWheelPps,
                                const int8_t (&signs)[4])
{
    const float c = std::cos(yaw), s = std::sin(yaw);
    const float forward = c * field.x + s * field.y;
    const float left = -s * field.x + c * field.y;
    const float rotation = field.yaw * rotationRadiusMm;
    WheelRates result{{(forward - left - rotation) * pulsesPerMm * signs[0],
                       (forward + left + rotation) * pulsesPerMm * signs[1],
                       (forward + left - rotation) * pulsesPerMm * signs[2],
                       (forward - left + rotation) * pulsesPerMm * signs[3]}};
    float peak = 0;
    for (float value : result.pps) peak = std::max(peak, absValue(value));
    const float scale = peak > maxWheelPps ? maxWheelPps / peak : 1.0f;
    for (float &value : result.pps) value *= scale;
    return result;
}

class ArrivalGate
{
public:
    constexpr void reset() { active_ = false; count_ = 0; }
    constexpr bool update(bool inside, uint32_t sequence, uint32_t now,
                          uint32_t requiredFrames, uint32_t stableMs)
    {
        if (!inside) { reset(); return false; }
        if (!active_)
        {
            active_ = true;
            startMs_ = now;
            lastSequence_ = sequence;
            count_ = 1;
        }
        else if (sequence != lastSequence_)
        {
            lastSequence_ = sequence;
            if (count_ < requiredFrames) ++count_;
        }
        else return false; // 重复读取同一帧不会增加到位稳定计数。
        return count_ >= requiredFrames && uint32_t(now - startMs_) >= stableMs;
    }
private:
    bool active_ = false;
    uint32_t count_ = 0, startMs_ = 0, lastSequence_ = 0;
};

constexpr bool feedbackFresh(bool received, uint32_t now, uint32_t lastMs, uint32_t timeoutMs)
{
    return received && uint32_t(now - lastMs) <= timeoutMs;
}

constexpr bool plausibleChange(const Pose &before, const Pose &after, float dt,
                               float maxLinearSpeed, float maxYawSpeed,
                               float positionMargin, float headingMargin)
{
    return length(after.x - before.x, after.y - before.y) <= maxLinearSpeed * dt + positionMargin &&
           absValue(wrapAngle(after.yaw - before.yaw)) <= maxYawSpeed * dt + headingMargin;
}

class ProgressGuard
{
public:
    constexpr void reset(float error, uint32_t now) { best_ = error; lastProgressMs_ = now; }
    constexpr bool stalled(float error, uint32_t now, float minimumImprovement, uint32_t timeoutMs)
    {
        if (error <= best_ - minimumImprovement)
        {
            best_ = error;
            lastProgressMs_ = now;
        }
        return uint32_t(now - lastProgressMs_) >= timeoutMs;
    }
private:
    float best_ = 0;
    uint32_t lastProgressMs_ = 0;
};
} // namespace OpsTest
#endif
