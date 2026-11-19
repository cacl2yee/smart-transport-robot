#ifndef REWIND_RAW_MATERIAL_TRACKING_H
#define REWIND_RAW_MATERIAL_TRACKING_H

#include "RawMaterialPositioning.h"

namespace RawMaterialTracking
{
using RawMaterialMemory::Site;
namespace Config = RawMaterialPositionConfig::NeighborRetarget;
enum class Action : uint8_t { Inactive, Confirming, WaitHere, Move, Target };
struct Decision { Action action = Action::Inactive; Site destination = Site::Unknown; };

// 颜色移动方向与正式记忆一致：现在 -> 上一个 -> 下一个 -> 现在。
constexpr Site followingSite(Site site)
{
    return site == Site::Anchor ? Site::Previous :
        (site == Site::Previous ? Site::Next : (site == Site::Next ? Site::Anchor : Site::Unknown));
}
constexpr Site incomingSite(Site site)
{
    return site == Site::Anchor ? Site::Next :
        (site == Site::Previous ? Site::Anchor : (site == Site::Next ? Site::Previous : Site::Unknown));
}

// 只保存本次取料的实时相位和计划，不修改正式记忆、夹取标志或永久坐标。
class Tracker
{
public:
    constexpr void reset() { *this = Tracker{}; }
    constexpr bool active() const { return active_; }
    constexpr Site destination() const { return destination_; }
    constexpr bool waitingAt(Site site) const { return active_ && waiting_ && destination_ == site; }
    constexpr uint8_t colorAt(Site site) const
    { return RawMaterialPositioning::validSite(site) ? colors_[static_cast<uint8_t>(site)] : 0; }
    constexpr Site siteForColor(uint8_t color) const
    {
        if (!validColor(color)) return Site::Unknown;
        for (uint8_t i = 0; i < 3; ++i) if (colors_[i] == color) return static_cast<Site>(i);
        return Site::Unknown;
    }
    constexpr bool seed(const RawMaterialMemory::Snapshot &source, uint8_t expected)
    {
        if (active_) return expected == expected_;
        if (!source.referenceValid || !validColor(expected) || !validColor(source.previous.color) ||
            !validColor(source.current.color) || !validColor(source.next.color) ||
            source.previous.color == source.current.color || source.previous.color == source.next.color ||
            source.current.color == source.next.color) return false;
        if (source.previous.color != expected && source.current.color != expected && source.next.color != expected)
            return false;
        colors_[0] = source.current.color; colors_[1] = source.previous.color; colors_[2] = source.next.color;
        expected_ = expected; active_ = true; destination_ = siteForColor(expected);
        return true;
    }
    constexpr void begin(Site site)
    { visit_ = site; ready_ = false; resetCandidate(); }
    constexpr void preextensionComplete()
    { ready_ = active_ && RawMaterialPositioning::validSite(visit_); }
    constexpr Decision observe(uint8_t color, uint32_t now, bool enabled = Config::ENABLED)
    {
        if (!enabled || !active_ || !ready_ || siteForColor(color) == Site::Unknown)
        { resetCandidate(); return {}; }
        if (color == expected_)
        {
            align(visit_, color); resetCandidate(); waiting_ = false; destination_ = visit_;
            return {Action::Target, visit_};
        }
        // 在首个工位补齐记忆时，先去原计划位置；不能用尚未前往的邻位画面猜测相位。
        if (destination_ != visit_)
        { ready_ = false; return {Action::Move, destination_}; }
        if (!candidateActive_ || candidateColor_ != color || now - lastFrameAt_ > Config::FRAME_GAP_MS)
        { candidateActive_ = true; candidateColor_ = color; frames_ = 0; since_ = now; }
        else if (now == lastFrameAt_) return {Action::Confirming, visit_};
        lastFrameAt_ = now;
        if (frames_ < Config::COLOR_CONFIRM_FRAMES) ++frames_;
        if (frames_ < Config::COLOR_CONFIRM_FRAMES || now - since_ < Config::COLOR_CONFIRM_MS)
            return {Action::Confirming, visit_};
        align(visit_, color); // 由“哪一工位看到哪一颜色”求出实际相位，可对齐0/1/2格。
        if (colorAt(incomingSite(visit_)) == expected_)
        {
            waiting_ = true; destination_ = visit_;
            return {Action::WaitHere, visit_};
        }
        destination_ = siteForColor(expected_); // 不是下一步到本工位，就去目标当前位，不取决于是否锁定。
        waiting_ = destination_ == visit_;
        if (waiting_) return {Action::WaitHere, visit_};
        ready_ = false; resetCandidate();
        return {Action::Move, destination_};
    }
private:
    static constexpr bool validColor(uint8_t color)
    { return color > 0 && color <= RawMaterialMemoryConfig::MAX_COLOR; }
    constexpr void resetCandidate() { candidateActive_ = false; frames_ = 0; }
    constexpr void align(Site site, uint8_t color)
    {
        for (uint8_t i = 0; i < 3 && colorAt(site) != color; ++i)
        {
            const uint8_t previous = colors_[1];
            colors_[1] = colors_[0]; colors_[0] = colors_[2]; colors_[2] = previous;
        }
    }
    uint8_t colors_[3] = {};
    uint8_t expected_ = 0, candidateColor_ = 0;
    Site destination_ = Site::Unknown, visit_ = Site::Unknown;
    uint32_t since_ = 0, lastFrameAt_ = 0;
    uint16_t frames_ = 0;
    bool active_ = false, ready_ = false, waiting_ = false, candidateActive_ = false;
};
}
#endif
