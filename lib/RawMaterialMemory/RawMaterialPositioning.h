#ifndef REWIND_RAW_MATERIAL_POSITIONING_H
#define REWIND_RAW_MATERIAL_POSITIONING_H

#include <algorithm>
#include "RawMaterialMemory.h"
#include "RawMaterialPositionConfig.h"

namespace RawMaterialPositioning
{
using RawMaterialMemory::Site;
namespace Config = RawMaterialPositionConfig;
struct Pose { float m5 = 0, m6 = 0; }; // 0.1 degree / 0.1mm
struct Limits { float m5Min, m5Max, m6Min, m6Max; };
struct SavedPose { Pose pose{}; bool locked = false, m6AtMaximum = false; };
constexpr bool validSite(Site site) { return static_cast<uint8_t>(site) < 3; }
constexpr const Config::Profile *profile(Site site)
{
    return site == Site::Previous ? &Config::Previous::SETTINGS :
        (site == Site::Next ? &Config::Next::SETTINGS : nullptr);
}
constexpr Pose clampPose(Pose pose, Limits limits)
{
    return {std::clamp(pose.m5, limits.m5Min, limits.m5Max),
            std::clamp(pose.m6, limits.m6Min, limits.m6Max)};
}

class Positions
{
public:
    constexpr void reset() { for (auto &entry : saved_) entry = SavedPose{}; }
    constexpr bool lock(Site site, Pose pose, Limits limits, bool forceM6Max = false)
    {
        if (!validSite(site)) return false;
        SavedPose &entry = saved_[static_cast<uint8_t>(site)];
        if (entry.locked) return false; // 已确认位置绝不因识别或记忆轮换而改写
        if (forceM6Max) pose.m6 = limits.m6Max;
        entry = {clampPose(pose, limits), true, forceM6Max || pose.m6 >= limits.m6Max};
        return true;
    }
    constexpr SavedPose get(Site site) const
    { return validSite(site) ? saved_[static_cast<uint8_t>(site)] : SavedPose{}; }
    constexpr SavedPose target(Site site, const Config::Profile &settings, Limits limits) const
    {
        const SavedPose existing = get(site);
        if (existing.locked) return existing;
        const SavedPose anchor = get(Site::Anchor);
        if (!anchor.locked || !validSite(site)) return {};
        const Pose rough{anchor.pose.m5 + settings.m5OffsetTenthDeg, anchor.pose.m6 + settings.m6OffsetTenthMm};
        return {clampPose(rough, limits), false, rough.m6 >= limits.m6Max};
    }
private:
    SavedPose saved_[3] = {};
};

constexpr bool centered(int dx, int dy, float radius, bool ignoreY)
{
    return static_cast<float>(dx) * dx + (ignoreY ? 0.0f : static_cast<float>(dy) * dy) <= radius * radius;
}
class LockGate
{
public:
    constexpr void reset() { active_ = false; frames_ = 0; }
    constexpr bool observe(uint8_t color, uint8_t expected, int dx, int dy, uint32_t now,
                           const Config::Vision &vision, bool m6AtMaximum)
    {
        const bool ignoreY = m6AtMaximum && vision.ignoreYAtM6Max;
        if (color != expected || !centered(dx, dy, vision.lockRadiusPx, ignoreY)) { reset(); return false; }
        const int deltaX = dx - anchorX_, deltaY = dy - anchorY_;
        if (!active_ || now - lastFrameAt_ > vision.frameGapMs ||
            !centered(deltaX, deltaY, vision.lockDriftPx, ignoreY))
        {
            active_ = true; frames_ = 0; since_ = now; anchorX_ = dx; anchorY_ = dy;
        }
        else if (now == lastFrameAt_) return false;
        lastFrameAt_ = now;
        if (frames_ < vision.lockFrames) ++frames_;
        return frames_ >= vision.lockFrames && now - since_ >= vision.lockStableMs;
    }
private:
    int anchorX_ = 0, anchorY_ = 0;
    uint32_t since_ = 0, lastFrameAt_ = 0;
    uint16_t frames_ = 0;
    bool active_ = false;
};
}
#endif
