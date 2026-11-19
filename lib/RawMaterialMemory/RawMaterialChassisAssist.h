#ifndef REWIND_RAW_MATERIAL_CHASSIS_ASSIST_H
#define REWIND_RAW_MATERIAL_CHASSIS_ASSIST_H

#include <algorithm>
#include "RawMaterialMemory.h"
#include "RawMaterialChassisAssistConfig.h"

namespace RawMaterialChassisAssist
{
namespace Config = RawMaterialChassisAssistConfig;
using RawMaterialMemory::Site;
struct Vector { float x, y; };
constexpr Vector fieldToLocal(Vector field, float cosHeading, float sinHeading)
{
    return {field.x * cosHeading + field.y * sinHeading,
            field.y * cosHeading - field.x * sinHeading};
}
constexpr bool needsApproach(Site site, bool m6AtMaximum, uint8_t color, uint8_t expected,
                             int dy, int8_t m6Sign, bool enabled = Config::ENABLED)
{
    return enabled && (site == Site::Previous || site == Site::Next) && m6AtMaximum &&
        expected > 0 && expected <= RawMaterialMemoryConfig::MAX_COLOR && color == expected &&
        static_cast<float>(dy) * m6Sign > Config::OUTWARD_ERROR_PX;
}

enum class Decision : uint8_t { None, Confirming, Move, Exhausted };
class Assist
{
public:
    constexpr float distance() const { return distance_; }
    constexpr float deltaTo(float targetDistance) const
    { return std::clamp(targetDistance, 0.0f, Config::MAX_APPROACH_MM) - distance_; }
    constexpr bool shouldGripAtLimit(Site site, bool m6AtMaximum, uint8_t color, uint8_t expected) const
    {
        return Config::ENABLED && Config::GRIP_AT_ASSIST_LIMIT &&
            (site == Site::Previous || site == Site::Next) && m6AtMaximum &&
            expected > 0 && expected <= RawMaterialMemoryConfig::MAX_COLOR && color == expected &&
            Config::MAX_APPROACH_MM > 0 && distance_ >= Config::MAX_APPROACH_MM;
    }
    constexpr float nextDistance(float outwardPx, float scaleMmPerPx) const
    {
        if (outwardPx <= Config::OUTWARD_ERROR_PX || scaleMmPerPx <= 0) return distance_;
        const float requested = (outwardPx - Config::OUTWARD_ERROR_PX) * scaleMmPerPx * Config::VISION_DISTANCE_GAIN;
        const float step = std::clamp(requested, Config::MIN_STEP_MM, Config::MAX_STEP_MM);
        return std::min(distance_ + step, Config::MAX_APPROACH_MM);
    }
    constexpr void reached(float distance)
    { distance_ = std::clamp(distance, 0.0f, Config::MAX_APPROACH_MM); resetGate(); }
    constexpr void resetGate() { active_ = false; frames_ = 0; }
    constexpr Decision observe(Site site, bool m6AtMaximum, uint8_t color, uint8_t expected,
                               int dy, int8_t m6Sign, uint32_t now)
    {
        if (!needsApproach(site, m6AtMaximum, color, expected, dy, m6Sign))
        { resetGate(); return Decision::None; }
        if (!active_ || now - lastFrameAt_ > Config::FRAME_GAP_MS)
        { active_ = true; frames_ = 0; since_ = now; }
        else if (now == lastFrameAt_) return Decision::Confirming;
        lastFrameAt_ = now;
        if (frames_ < Config::CONFIRM_FRAMES) ++frames_;
        if (frames_ < Config::CONFIRM_FRAMES || now - since_ < Config::CONFIRM_MS)
            return Decision::Confirming;
        return distance_ < Config::MAX_APPROACH_MM ? Decision::Move : Decision::Exhausted;
    }
private:
    float distance_ = 0;
    uint32_t since_ = 0, lastFrameAt_ = 0;
    uint16_t frames_ = 0;
    bool active_ = false;
};

class NoColorSearch
{
public:
    constexpr void reset(uint32_t now) { since_ = now; active_ = true; }
    constexpr bool observe(Site site, bool repeating, uint8_t color, uint32_t now, float distance,
                           bool enabled = Config::ENABLED && Config::NO_COLOR_SEARCH_ENABLED)
    {
        if (!enabled || repeating || (site != Site::Previous && site != Site::Next)) { reset(now); return false; }
        if (color > 0 && color <= RawMaterialMemoryConfig::MAX_COLOR) { reset(now); return false; }
        if (!active_) { reset(now); return false; }
        return distance < Config::MAX_APPROACH_MM && now - since_ >= Config::NO_COLOR_WAIT_MS;
    }
    constexpr float nextDistance(float distance) const
    { return std::min(distance + Config::NO_COLOR_APPROACH_MM, Config::MAX_APPROACH_MM); }
private:
    uint32_t since_ = 0;
    bool active_ = false;
};

class InwardCorrection
{
public:
    constexpr Decision observe(uint8_t color, uint8_t expected, int signedOutwardPx,
                               float chassisDistance, float m6Position, float m6Minimum, uint32_t now)
    {
        if (!Config::M6_INWARD_ENABLED || chassisDistance <= 0 || expected == 0 ||
            expected > RawMaterialMemoryConfig::MAX_COLOR || color != expected ||
            signedOutwardPx >= -Config::M6_INWARD_ERROR_PX)
        { resetGate(); return Decision::None; }
        if (!active_ || now - lastFrameAt_ > Config::M6_INWARD_FRAME_GAP_MS)
        { active_ = true; frames_ = 0; since_ = now; }
        else if (now == lastFrameAt_) return Decision::Confirming;
        lastFrameAt_ = now;
        if (frames_ < Config::M6_INWARD_CONFIRM_FRAMES) ++frames_;
        if (frames_ < Config::M6_INWARD_CONFIRM_FRAMES || now - since_ < Config::M6_INWARD_CONFIRM_MS)
            return Decision::Confirming;
        return retractedMm_ < Config::M6_INWARD_MAX_TOTAL_MM && m6Position > m6Minimum
            ? Decision::Move : Decision::Exhausted;
    }
    constexpr float target(float m6Position, float m6Minimum, int signedOutwardPx, float scaleMmPerPx) const
    {
        if (signedOutwardPx >= -Config::M6_INWARD_ERROR_PX || scaleMmPerPx <= 0) return m6Position;
        const float desired = (-signedOutwardPx - Config::M6_INWARD_ERROR_PX) * scaleMmPerPx * Config::M6_INWARD_GAIN;
        const float step = std::min(std::clamp(desired, Config::M6_INWARD_MIN_STEP_MM, Config::M6_INWARD_MAX_STEP_MM),
                                    Config::M6_INWARD_MAX_TOTAL_MM - retractedMm_);
        return std::max(m6Minimum, m6Position - std::max(step, 0.0f) * 10.0f);
    }
    constexpr void applied(float before, float after)
    {
        retractedMm_ = std::min(Config::M6_INWARD_MAX_TOTAL_MM, retractedMm_ + std::max(before - after, 0.0f) / 10.0f);
        resetGate();
    }
    constexpr void resetGate() { active_ = false; frames_ = 0; }
private:
    float retractedMm_ = 0;
    uint32_t since_ = 0, lastFrameAt_ = 0;
    uint16_t frames_ = 0;
    bool active_ = false;
};
}
#endif
