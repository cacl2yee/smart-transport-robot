#ifndef REWIND_RAW_MATERIAL_POSITIONING_H
#define REWIND_RAW_MATERIAL_POSITIONING_H

#include <algorithm>
#include "RawMaterialMemory.h"
#include "RawMaterialPositionConfig.h"
#include "RawMaterialChassisAssistConfig.h"

namespace RawMaterialPositioning
{
using RawMaterialMemory::Site;
namespace Config = RawMaterialPositionConfig;
struct Pose { float m5 = 0, m6 = 0; }; // 0.1 degree / 0.1mm
struct Limits { float m5Min, m5Max, m6Min, m6Max; };
struct SavedPose { Pose pose{}; bool locked = false, m6AtMaximum = false; float chassisApproachMm = 0; };
constexpr bool validSite(Site site) { return static_cast<uint8_t>(site) < 3; }
constexpr bool neighborSite(Site site) { return site == Site::Previous || site == Site::Next; }

constexpr float horizontalMaximum(bool referenceFixed, float generalMaximum)
{
    return referenceFixed ? generalMaximum : std::min(generalMaximum, Config::FirstReference::M6_MAX_POSITION_TENTH_MM);
}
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
    constexpr bool lock(Site site, Pose pose, Limits limits, bool forceM6Max = false, float chassisApproachMm = 0)
    {
        if (!validSite(site)) return false;
        SavedPose &entry = saved_[static_cast<uint8_t>(site)];
        if (entry.locked) return false; // 已确认位置绝不因识别或记忆轮换而改写
        if (site == Site::Anchor) limits.m6Max = horizontalMaximum(false, limits.m6Max);
        if (forceM6Max) pose.m6 = limits.m6Max;
        entry = {clampPose(pose, limits), true, forceM6Max || pose.m6 >= limits.m6Max,
                 std::clamp(chassisApproachMm, 0.0f, RawMaterialChassisAssistConfig::MAX_APPROACH_MM)};
        return true;
    }
    constexpr SavedPose get(Site site) const
    { return validSite(site) ? saved_[static_cast<uint8_t>(site)] : SavedPose{}; }
    constexpr SavedPose target(Site site, const Config::Profile &settings, Limits limits) const
    { return targetAtChassis(site, settings, limits, get(Site::Anchor).chassisApproachMm); }
    constexpr SavedPose transitionTarget(Site from, Site site, const Config::Profile &settings,
                                         Limits limits, float currentChassisDistance) const
    {
        float distance = neighborSite(from) ? currentChassisDistance : get(Site::Anchor).chassisApproachMm;
        if (from == Site::Anchor && neighborSite(site) && RawMaterialChassisAssistConfig::ENABLED)
            distance = currentChassisDistance + RawMaterialChassisAssistConfig::ANCHOR_TO_NEIGHBOR_APPROACH_MM;
        // 先复用已锁定坐标；新邻位按独立配置预伸到上限，或按靠近距离补偿M6加值。
        return targetAtChassis(site, settings, limits, distance);
    }
    constexpr SavedPose targetAtChassis(Site site, const Config::Profile &settings, Limits limits,
                                        float chassisApproachMm) const
    {
        const SavedPose existing = get(site);
        if (existing.locked) return existing;
        const SavedPose anchor = get(Site::Anchor);
        if (!anchor.locked || !validSite(site)) return {};
        const float distance = std::clamp(chassisApproachMm, 0.0f, RawMaterialChassisAssistConfig::MAX_APPROACH_MM);
        const float m6Translation = (distance - anchor.chassisApproachMm) * 10.0f *
            RawMaterialChassisAssistConfig::NEIGHBOR_M6_TRANSLATION_GAIN;
        const Pose rough{anchor.pose.m5 + settings.m5OffsetTenthDeg,
                         settings.m6PreextendToMax && neighborSite(site) ? limits.m6Max :
                             anchor.pose.m6 + settings.m6OffsetTenthMm - m6Translation};
        return {clampPose(rough, limits), false, rough.m6 >= limits.m6Max, distance};
    }
private:
    SavedPose saved_[3] = {};
};

// 保存上次闭爪的实际姿态，包含当次临时底盘搜索或M6反向微调的结果。
class PickupHistory
{
public:
    constexpr void reset() { lastSite_ = Site::Unknown; lastPose_ = {}; }
    constexpr bool sameSite(Site site) const { return validSite(site) && site == lastSite_ && lastPose_.locked; }
    constexpr bool betweenNeighbors(Site site) const { return neighborSite(lastSite_) && neighborSite(site); }
    constexpr SavedPose reuse(Site site, SavedPose fallback) const { return sameSite(site) ? lastPose_ : fallback; }
    constexpr void record(Site site, Pose pose, Limits limits, float chassisApproachMm)
    {
        if (!validSite(site)) return;
        lastSite_ = site;
        lastPose_ = {clampPose(pose, limits), true, pose.m6 >= limits.m6Max,
                     std::clamp(chassisApproachMm, 0.0f, RawMaterialChassisAssistConfig::MAX_APPROACH_MM)};
    }
private:
    Site lastSite_ = Site::Unknown;
    SavedPose lastPose_{};
};

constexpr bool centered(int dx, int dy, float radius, bool ignoreY)
{
    return static_cast<float>(dx) * dx + (ignoreY ? 0.0f : static_cast<float>(dy) * dy) <= radius * radius;
}
class CorrectionInterval
{
public:
    constexpr bool ready(uint32_t now, uint32_t intervalMs) const
    { return !corrected_ || now - lastCorrectionAt_ >= intervalMs; }
    constexpr void completed(uint32_t now) { corrected_ = true; lastCorrectionAt_ = now; }
private:
    uint32_t lastCorrectionAt_ = 0;
    bool corrected_ = false;
};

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
