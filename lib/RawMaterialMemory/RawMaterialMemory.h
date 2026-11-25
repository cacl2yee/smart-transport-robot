#ifndef REWIND_RAW_MATERIAL_MEMORY_H
#define REWIND_RAW_MATERIAL_MEMORY_H

#include "RawMaterialMemoryConfig.h"

namespace RawMaterialMemory
{
namespace Config = RawMaterialMemoryConfig;

// 固定物理位置编号；记忆文字可轮换，但坐标始终按该编号保存。
enum class Site : uint8_t { Anchor = 0, Previous = 1, Next = 2, Unknown = 255 };

struct Position
{
    uint8_t color = 0; // 0=尚未知，1红/2黄/3蓝/4绿/5黑/6青
    bool picked = false;
    uint8_t storageSlot = 0;
    bool inferred = false;
    Site site = Site::Unknown;
};
struct Snapshot
{
    Position previous{0, false, 0, false, Site::Previous};
    Position current{0, false, 0, false, Site::Anchor};
    Position next{0, false, 0, false, Site::Next};
    bool referenceValid = false;
    float referenceM5TenthDeg = 0, referenceM6TenthMm = 0;
    uint32_t revision = 0;
};
using Listener = void (*)(const Snapshot &);

// 顺时针：现在可夹取 -> 上一个 -> 下一个 -> 现在可夹取。
// 确认新颜色或完成夹取时轮换；夹取已提前轮换后，下一次实测只校准当前位。
class Memory
{
public:
    constexpr void reset(const uint8_t *batchColors = nullptr)
    {
        state_ = Snapshot{};
        observedSite_ = Site::Anchor;
        advancedAfterPick_ = false; lastPickedColor_ = 0;
        for (auto &slot : pickedSlots_) slot = 0;
        setBatchColors(batchColors);
        resetCandidate();
    }
    constexpr void setBatchColors(const uint8_t *batchColors)
    {
        paletteValid_ = batchColors != nullptr;
        for (uint8_t i = 0; i < Config::POSITION_COUNT; ++i)
        {
            palette_[i] = batchColors ? batchColors[i] : 0;
            if (!validColor(palette_[i])) paletteValid_ = false;
            for (uint8_t j = 0; j < i; ++j) if (palette_[i] == palette_[j]) paletteValid_ = false;
        }
        inferThird();
    }
    constexpr const Snapshot &snapshot() const { return state_; }
    constexpr void discardUnconfirmedObservation() { resetCandidate(); }
    constexpr Site siteForColor(uint8_t color) const
    {
        if (!validColor(color)) return Site::Unknown;
        if (state_.current.color == color) return state_.current.site;
        if (state_.next.color == color) return state_.next.site;
        if (state_.previous.color == color) return state_.previous.site;
        return Site::Unknown;
    }
    constexpr bool focusSite(Site site)
    {
        if ((site != Site::Anchor && site != Site::Previous && site != Site::Next) || observedSite_ == site) return false;
        // 相机换位只改变观测工位，不轮换三处固定空间位置及屏幕数字。
        observedSite_ = site;
        resetCandidate(); ++state_.revision;
        return true;
    }
    constexpr bool fixReference(uint8_t color, float m5TenthDeg, float m6TenthMm)
    {
        if (!Config::ENABLED) return false;
        observedSite_ = Site::Anchor;
        // 首次锁定时以当前实测颜色对齐已经学到的顺序，保留其他工位的颜色。
        if (!state_.referenceValid && siteForColor(color) != Site::Unknown)
            while (state_.current.color != color) rotateClockwise();
        state_.referenceValid = true;
        state_.referenceM5TenthDeg = m5TenthDeg;
        state_.referenceM6TenthMm = m6TenthMm;
        if (!commitColor(color)) ++state_.revision;
        return true;
    }
    constexpr bool observe(uint8_t color, int dx, int dy, uint32_t now)
    {
        if (!Config::ENABLED || !validColor(color) ||
            static_cast<float>(dx) * dx + static_cast<float>(dy) * dy >
                Config::OBSERVE_CENTER_RADIUS_PX * Config::OBSERVE_CENTER_RADIUS_PX)
        { resetCandidate(); return false; }
        if (advancedAfterPick_ && color == lastPickedColor_) { resetCandidate(); return false; }
        if (observedPosition().color == color) return commitColor(color);
        if (!candidateActive_ || candidateColor_ != color || now - lastFrameAt_ > Config::MAX_FRAME_GAP_MS)
        {
            candidateColor_ = color; candidateFrames_ = 0;
            candidateSince_ = now; candidateActive_ = true;
        }
        else if (now == lastFrameAt_) return false;
        lastFrameAt_ = now;
        if (candidateFrames_ < Config::COLOR_CONFIRM_FRAMES) ++candidateFrames_;
        if (candidateFrames_ < Config::COLOR_CONFIRM_FRAMES || now - candidateSince_ < Config::COLOR_CONFIRM_MS)
            return false;
        return commitColor(color);
    }
    // 原流程完成闭爪后立即记账并轮换一次，不等下一次识别；同一夹取事件不重复轮换。
    constexpr bool markPicked(uint8_t color, uint8_t storageSlot)
    {
        if (!Config::ENABLED || !state_.referenceValid || !validColor(color) ||
            storageSlot < 1 || storageSlot > Config::POSITION_COUNT) return false;
        if (pickedSlots_[color] == storageSlot) return false;
        setObservedColor(color); // 夹取事实校准实际抓取工位，不额外轮换。
        pickedSlots_[color] = storageSlot;
        observedPosition() = position(color, observedSite_);
        rotateClockwise();
        inferThird();
        advancedAfterPick_ = true; lastPickedColor_ = color;
        resetCandidate(); ++state_.revision;
        return true;
    }
    constexpr bool confirmColor(uint8_t color)
    {
        return Config::ENABLED && state_.referenceValid ? commitColor(color) : false;
    }
    // 真正接受夹取时，以实际工位和目标色对齐完整三色相位，不盲目只转一格。
    constexpr bool alignForPickup(Site site, uint8_t color)
    {
        if (!Config::ENABLED || !state_.referenceValid ||
            (site != Site::Anchor && site != Site::Previous && site != Site::Next) ||
            !validColor(color) || siteForColor(color) == Site::Unknown ||
            state_.previous.color == 0 || state_.current.color == 0 || state_.next.color == 0) return false;
        for (uint8_t i = 0; i < Config::POSITION_COUNT && siteForColor(color) != site; ++i) rotateClockwise();
        observedSite_ = site;
        setObservedColor(color);
        advancedAfterPick_ = false;
        resetCandidate(); ++state_.revision;
        return true;
    }
private:
    static constexpr bool validColor(uint8_t color) { return color > 0 && color <= Config::MAX_COLOR; }
    constexpr Position position(uint8_t color, Site site) const
    { return {color, pickedSlots_[color] != 0, pickedSlots_[color], false, site}; }
    constexpr void resetCandidate()
    { candidateActive_ = false; candidateColor_ = 0; candidateFrames_ = 0; }
    constexpr Position &observedPosition()
    {
        return observedSite_ == Site::Previous ? state_.previous :
            (observedSite_ == Site::Next ? state_.next : state_.current);
    }
    constexpr void rotateClockwise()
    {
        const Site previousSite = state_.previous.site, currentSite = state_.current.site, nextSite = state_.next.site;
        const Position oldPrevious = state_.previous;
        state_.previous = state_.current;
        state_.current = state_.next;
        state_.next = oldPrevious;
        // 物料颜色前进一格，机械臂三处固定姿态的编号不随物料移动。
        state_.previous.site = previousSite; state_.current.site = currentSite; state_.next.site = nextSite;
    }
    constexpr bool setObservedColor(uint8_t color)
    {
        const bool changed = observedPosition().color != color || observedPosition().inferred;
        observedPosition() = position(color, observedSite_);
        // 实际观测优先，出现矛盾时清掉重复记录，避免在两个工位显示同一物料。
        Position *positions[3] = {&state_.previous, &state_.current, &state_.next};
        for (Position *p : positions)
            if (p->site != observedSite_ && p->color == color) *p = position(0, p->site);
        inferThird();
        return changed;
    }
    constexpr bool commitColor(uint8_t color)
    {
        resetCandidate();
        if (!validColor(color)) return false;
        if (advancedAfterPick_)
        {
            if (color == lastPickedColor_) return false; // 忽略刚抓走物料的旧图像。
            advancedAfterPick_ = false;
            if (!setObservedColor(color)) return false;
            ++state_.revision; return true;
        }
        if (observedPosition().color == color)
        {
            if (!observedPosition().inferred) return false;
            observedPosition().inferred = false; ++state_.revision; return true;
        }
        rotateClockwise(); // 实际转盘换色：颜色移动，空间位置编号保持不动。
        setObservedColor(color);
        ++state_.revision;
        return true;
    }
    constexpr void inferThird()
    {
        if (!paletteValid_) return;
        Position *positions[3] = {&state_.previous, &state_.current, &state_.next};
        Position *unknown = nullptr;
        uint8_t knownCount = 0, unknownCount = 0;
        bool present[Config::POSITION_COUNT] = {};
        for (Position *p : positions)
        {
            if (p->color == 0) { ++unknownCount; unknown = p; continue; }
            bool found = false;
            for (uint8_t i = 0; i < Config::POSITION_COUNT; ++i)
            {
                if (palette_[i] != p->color) continue;
                if (present[i]) return;
                present[i] = true; found = true;
            }
            if (!found) return;
            ++knownCount;
        }
        if (knownCount != 2 || unknownCount != 1) return;
        for (uint8_t i = 0; i < Config::POSITION_COUNT; ++i) if (!present[i])
        { *unknown = position(palette_[i], unknown->site); unknown->inferred = true; return; }
    }
    Snapshot state_{};
    Site observedSite_ = Site::Anchor;
    uint8_t pickedSlots_[Config::MAX_COLOR + 1] = {};
    uint8_t palette_[Config::POSITION_COUNT] = {};
    uint8_t candidateColor_ = 0;
    uint16_t candidateFrames_ = 0;
    uint32_t candidateSince_ = 0, lastFrameAt_ = 0;
    bool candidateActive_ = false, paletteValid_ = false;
    bool advancedAfterPick_ = false;
    uint8_t lastPickedColor_ = 0;
};

// 识别和位置选择可在内部继续计算；一次取料的屏幕状态只在闭爪后提交。
class PickupMemory
{
public:
    constexpr void reset(const uint8_t *colors = nullptr)
    { working_.reset(colors); pending_ = false; }
    constexpr const Snapshot &snapshot() const
    { return pending_ ? beforePickup_.snapshot() : working_.snapshot(); }
    constexpr const Snapshot &predictionSource() const { return working_.snapshot(); }
    constexpr bool pickupPending() const { return pending_; }
    constexpr void discardUnconfirmedObservation() { working_.discardUnconfirmedObservation(); }
    constexpr void setBatchColors(const uint8_t *colors) { working_.setBatchColors(colors); }
    constexpr bool beginPickup()
    {
        if (!Config::ENABLED || pending_ || !working_.snapshot().referenceValid) return false;
        beforePickup_ = working_;
        pending_ = true;
        return true;
    }
    constexpr void cancelPickup()
    {
        if (!pending_) return;
        working_ = beforePickup_;
        pending_ = false;
    }
    constexpr Site siteForColor(uint8_t color) const { return working_.siteForColor(color); }
    constexpr bool focusSite(Site site)
    {
        const bool changed = working_.focusSite(site);
        return changed && !pending_;
    }
    constexpr bool fixReference(uint8_t color, float m5, float m6)
    {
        const bool changed = working_.fixReference(color, m5, m6);
        return changed && !pending_;
    }
    constexpr bool observe(uint8_t color, int dx, int dy, uint32_t now)
    {
        // 三位已知后，本次取料按已提交映射执行，途中路过的颜色不能重新选位。
        // 尚未学完整时仍允许观察补齐；真正夹取前的目标确认会单独校准实际工位。
        const auto &before = beforePickup_.snapshot();
        if (pending_ && before.previous.color != 0 && before.current.color != 0 && before.next.color != 0)
            return false;
        const bool changed = working_.observe(color, dx, dy, now);
        return changed && !pending_;
    }
    constexpr bool confirmColor(uint8_t color)
    {
        const bool changed = working_.confirmColor(color);
        return changed && !pending_;
    }
    constexpr bool confirmTrackedColor(Site site, uint8_t color)
    {
        // 预测只读，接受实际夹取时才暂存校准；屏幕仍等闭爪完成后统一提交。
        return pending_ && working_.alignForPickup(site, color);
    }
    constexpr bool markPicked(uint8_t color, uint8_t storageSlot)
    {
        if (!working_.markPicked(color, storageSlot)) return false;
        pending_ = false;
        return true;
    }
private:
    Memory working_, beforePickup_;
    bool pending_ = false;
};
}
#endif
