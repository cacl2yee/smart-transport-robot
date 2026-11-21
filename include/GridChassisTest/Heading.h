#pragma once

#include <cstdint>

namespace GridChassisTest
{
constexpr double PI_RAD = 3.14159265358979323846;
constexpr float RADIANS_PER_DEGREE = static_cast<float>(PI_RAD / 180.0);

constexpr double shortestAngle(double angle)
{
    while (angle > PI_RAD) angle -= 2 * PI_RAD;
    while (angle < -PI_RAD) angle += 2 * PI_RAD;
    return angle;
}

class HeadingReference
{
public:
    constexpr void sample(int16_t rawYaw, uint32_t now)
    {
        const double raw = rawYaw * (PI_RAD / 32768.0);
        if (received_) continuous_ += shortestAngle(raw - previous_);
        previous_ = raw;
        received_ = true;
        sampledAt_ = now;
        ++sequence_;
    }

    constexpr bool fresh(uint32_t now, uint32_t timeoutMs) const
    { return received_ && now - sampledAt_ <= timeoutMs; }
    constexpr uint32_t sequence() const { return sequence_; }
    constexpr void align(float mapYaw)
    {
        origin_ = continuous_;
        mapOrigin_ = mapYaw;
    }
    constexpr float mapYaw(float angleScale) const
    { return static_cast<float>(shortestAngle(mapOrigin_ + (continuous_ - origin_) * angleScale)); }

private:
    bool received_ = false;
    uint32_t sequence_ = 0, sampledAt_ = 0;
    double continuous_ = 0, previous_ = 0, origin_ = 0;
    float mapOrigin_ = 0;
};

enum class HeadingResult { Waiting, Correct, Reached };

class HeadingArrival
{
public:
    // 在轮组停止后记录当前帧号，后续只能使用新角度帧。
    constexpr void reset(uint32_t currentSequence)
    {
        lastSequence_ = currentSequence;
        stableSamples_ = 0;
    }

    constexpr HeadingResult observe(float error, uint32_t sequence, uint32_t now,
                                    float tolerance, uint8_t requiredSamples, uint32_t stableMs)
    {
        if (sequence == lastSequence_) return HeadingResult::Waiting;
        lastSequence_ = sequence;
        if (error < -tolerance || error > tolerance)
        {
            stableSamples_ = 0;
            return HeadingResult::Correct;
        }
        if (stableSamples_ == 0) stableSince_ = now;
        if (stableSamples_ < requiredSamples) ++stableSamples_;
        return stableSamples_ >= requiredSamples && now - stableSince_ >= stableMs
            ? HeadingResult::Reached : HeadingResult::Waiting;
    }

private:
    uint32_t lastSequence_ = 0, stableSince_ = 0;
    uint8_t stableSamples_ = 0;
};
}
