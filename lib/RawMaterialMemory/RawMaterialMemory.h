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
        advancedAfterPick_ = false; lastPickedColor_ = 0;
        for (auto &slot : pickedSlots_) slot = 0;
        paletteValid_ = batchColors != nullptr;
        for (uint8_t i = 0; i < Config::POSITION_COUNT; ++i)
        {
            palette_[i] = batchColors ? batchColors[i] : 0;
            if (!validColor(palette_[i])) paletteValid_ = false;
            for (uint8_t j = 0; j < i; ++j) if (palette_[i] == palette_[j]) paletteValid_ = false;
        }
        resetCandidate();
    }
    constexpr const Snapshot &snapshot() const { return state_; }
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
        if (site == Site::Unknown || state_.current.site == site) return false;
        if (state_.previous.site != site && state_.next.site != site) return false;
        for (uint8_t i = 0; i < 2 && state_.current.site != site; ++i) rotateClockwise();
        advancedAfterPick_ = false;
        resetCandidate(); ++state_.revision;
        return true;
    }
    constexpr bool fixReference(uint8_t color, float m5TenthDeg, float m6TenthMm)
    {
        if (!Config::ENABLED) return false;
        state_.referenceValid = true;
        state_.referenceM5TenthDeg = m5TenthDeg;
        state_.referenceM6TenthMm = m6TenthMm;
        if (!commitColor(color)) ++state_.revision;
        return true;
    }
    constexpr bool observe(uint8_t color, int dx, int dy, uint32_t now)
    {
        if (!Config::ENABLED || !state_.referenceValid || !validColor(color) ||
            static_cast<float>(dx) * dx + static_cast<float>(dy) * dy >
                Config::OBSERVE_CENTER_RADIUS_PX * Config::OBSERVE_CENTER_RADIUS_PX)
        { resetCandidate(); return false; }
        if (advancedAfterPick_ && color == lastPickedColor_) { resetCandidate(); return false; }
        if (state_.current.color == color) return commitColor(color);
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
        setCurrentColor(color); // 夹取事实校准当前位，不在这里额外轮换。
        pickedSlots_[color] = storageSlot;
        state_.current = position(color, state_.current.site);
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
private:
    static constexpr bool validColor(uint8_t color) { return color > 0 && color <= Config::MAX_COLOR; }
    constexpr Position position(uint8_t color, Site site) const
    { return {color, pickedSlots_[color] != 0, pickedSlots_[color], false, site}; }
    constexpr void resetCandidate()
    { candidateActive_ = false; candidateColor_ = 0; candidateFrames_ = 0; }
    constexpr void rotateClockwise(bool keepPhysicalSites = false)
    {
        const Site previousSite = state_.previous.site, currentSite = state_.current.site, nextSite = state_.next.site;
        const Position oldPrevious = state_.previous;
        state_.previous = state_.current;
        state_.current = state_.next;
        state_.next = oldPrevious;
        if (keepPhysicalSites)
        { state_.previous.site = previousSite; state_.current.site = currentSite; state_.next.site = nextSite; }
    }
    constexpr bool setCurrentColor(uint8_t color)
    {
        const bool changed = state_.current.color != color || state_.current.inferred;
        state_.current = position(color, state_.current.site);
        // 实际观测优先，出现矛盾时清掉重复记录，避免在两个工位显示同一物料。
        if (state_.previous.color == color) state_.previous = position(0, state_.previous.site);
        if (state_.next.color == color) state_.next = position(0, state_.next.site);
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
            if (!setCurrentColor(color)) return false;
            ++state_.revision; return true;
        }
        if (state_.current.color == color)
        {
            if (!state_.current.inferred) return false;
            state_.current.inferred = false; ++state_.revision; return true;
        }
        rotateClockwise(true); // 实际转盘换色：颜色移动，空间位置编号保持不动。
        setCurrentColor(color);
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
    uint8_t pickedSlots_[Config::MAX_COLOR + 1] = {};
    uint8_t palette_[Config::POSITION_COUNT] = {};
    uint8_t candidateColor_ = 0;
    uint16_t candidateFrames_ = 0;
    uint32_t candidateSince_ = 0, lastFrameAt_ = 0;
    bool candidateActive_ = false, paletteValid_ = false;
    bool advancedAfterPick_ = false;
    uint8_t lastPickedColor_ = 0;
};
}
#endif
