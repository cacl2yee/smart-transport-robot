#ifndef REWIND_RAW_MATERIAL_POSITION_CONFIG_H
#define REWIND_RAW_MATERIAL_POSITION_CONFIG_H

#include <cstdint>

namespace RawMaterialPositionConfig
{
// 邻位抓取总开关；两侧M5/M6偏移独立标定。
// false时继续使用原来的单固定点抓取，颜色记忆及二维码显示照常工作。
constexpr bool ENABLED = false;
constexpr float M6_MAX_POSITION_TENTH_MM = 1570.0f; // 当前标定上限140mm，单位0.1mm

// 首个参考坐标尚未固定时的独立伸长限制，固定后邻位继续使用上面的总行程上限。
namespace FirstReference
{
constexpr float M6_MAX_POSITION_TENTH_MM = 700.0f; // 70mm
}

namespace NeighborRetarget
{
// 独立颜色推算：到位清帧后区分“即将转来”和“已经转走”，不提前改写抓取记录。
constexpr bool ENABLED = true;
// 仅未锁定的邻位定位：原M6动作等待后额外等待再清帧识别；单位ms，不乘时间系数。
// 现在位、已锁定邻位及连续同位的姿态复用均不增加这段等待。
constexpr uint32_t POST_PREEXTENSION_WAIT_MS = 700;
// 未锁定邻位原地等到目标色后，校正姿态前的等待，单位 ms。0 表示立即校正。
constexpr uint32_t TARGET_ARRIVAL_SETTLE_MS = 500;
constexpr uint16_t COLOR_CONFIRM_FRAMES = 3;
constexpr uint32_t COLOR_CONFIRM_MS = 90;
constexpr uint32_t FRAME_GAP_MS = 150;
}

static_assert(FirstReference::M6_MAX_POSITION_TENTH_MM >= 0, "Invalid first reference M6 limit");
static_assert(NeighborRetarget::COLOR_CONFIRM_FRAMES > 0 && NeighborRetarget::FRAME_GAP_MS > 0,
              "Invalid raw color prediction settings");

struct M6Vision
{
    float gain;
    uint32_t correctionIntervalMs;
};

// 现在位的M6视觉修正，首个坐标建立时使用本组。
namespace Anchor
{
constexpr float M6_VISION_GAIN = 1.5f;
constexpr uint32_t M6_CORRECTION_INTERVAL_MS = 0; // 动作结束后的最短间隔，ms。0表示可用下一帧修正。
constexpr uint32_t M6_DISTANT_CORRECTION_INTERVAL_MS = 700; // 远距离跟随同时满足此间隔。
constexpr M6Vision M6_VISION = {M6_VISION_GAIN, M6_CORRECTION_INTERVAL_MS};
}

struct Vision
{
    float xGain;
    M6Vision m6;
    int8_t m5Sign, m6Sign;
    int16_t centerXOffsetPx, centerYOffsetPx;
    float lockRadiusPx, lockDriftPx, pickRadiusPx;
    uint16_t lockFrames;
    uint32_t lockStableMs, frameGapMs, settleMs, searchTimeoutMs;
    bool ignoreYAtM6Max;
};
struct Profile
{
    float m5OffsetTenthDeg, m6OffsetTenthMm;
    Vision vision;
    bool m6PreextendToMax = false;
};

// 上一个物理位置：所有加值相对于首个固定点，M5单位0.1°，M6单位0.1mm。
namespace Previous
{
constexpr bool M6_PREEXTEND_TO_MAX = true; // 未锁定时直接预伸至总行程上限，忽略M6加值及底盘平移扣减
constexpr float M5_ADD_TENTH_DEG = 200.0f; // 待标定，例如+200表示+20°
constexpr float M6_ADD_TENTH_MM = 1100.0f; // 待标定，例如+800表示+80mm
constexpr float VISION_X_GAIN = 1.0f;
constexpr float M6_VISION_GAIN = 2.0f;
constexpr uint32_t M6_CORRECTION_INTERVAL_MS = 700;
constexpr int8_t M5_VISION_SIGN = 1;
constexpr int8_t M6_VISION_SIGN = -1;
constexpr int16_t CENTER_X_OFFSET_PX = 0;
constexpr int16_t CENTER_Y_OFFSET_PX = 0;
constexpr float LOCK_CENTER_RADIUS_PX = 12.0f;
constexpr float LOCK_DRIFT_PX = 4.0f;
constexpr float PICK_CENTER_RADIUS_PX = 28.0f;
constexpr uint16_t LOCK_CONFIRM_FRAMES = 2; // 本工位坐标锁定的独立稳定帧数
constexpr uint32_t LOCK_STABLE_MS = 70; // 本工位坐标锁定的独立稳定时间，ms
constexpr uint32_t FRAME_GAP_MS = 150;
constexpr uint32_t VISION_SETTLE_MS = 80;
constexpr uint32_t SEARCH_TIMEOUT_MS = 0; // 0=持续识别，不因等待超时结束任务
constexpr bool IGNORE_Y_AT_M6_MAX = true; // M6到最大即固定，靠M5的X对准后识别夹取
constexpr Profile SETTINGS = {M5_ADD_TENTH_DEG, M6_ADD_TENTH_MM,
    {VISION_X_GAIN, {M6_VISION_GAIN, M6_CORRECTION_INTERVAL_MS}, M5_VISION_SIGN, M6_VISION_SIGN, CENTER_X_OFFSET_PX, CENTER_Y_OFFSET_PX,
     LOCK_CENTER_RADIUS_PX, LOCK_DRIFT_PX, PICK_CENTER_RADIUS_PX, LOCK_CONFIRM_FRAMES,
     LOCK_STABLE_MS, FRAME_GAP_MS, VISION_SETTLE_MS, SEARCH_TIMEOUT_MS,
     IGNORE_Y_AT_M6_MAX}, M6_PREEXTEND_TO_MAX};
}

// 下一个物理位置：独立于Previous，不从另一组复制参数。
namespace Next
{
constexpr bool M6_PREEXTEND_TO_MAX = true; // 与Previous独立；已锁定姿态仍原样复用
constexpr float M5_ADD_TENTH_DEG = -200.0f; // 待标定
constexpr float M6_ADD_TENTH_MM = 1100.0f; // 待标定
constexpr float VISION_X_GAIN = 1.0f;
constexpr float M6_VISION_GAIN = 2.0f;
constexpr uint32_t M6_CORRECTION_INTERVAL_MS = 700;
constexpr int8_t M5_VISION_SIGN = 1;
constexpr int8_t M6_VISION_SIGN = -1;
constexpr int16_t CENTER_X_OFFSET_PX = 0;
constexpr int16_t CENTER_Y_OFFSET_PX = 0;
constexpr float LOCK_CENTER_RADIUS_PX = 12.0f;
constexpr float LOCK_DRIFT_PX = 4.0f;
constexpr float PICK_CENTER_RADIUS_PX = 28.0f;
constexpr uint16_t LOCK_CONFIRM_FRAMES = 2; // 本工位坐标锁定的独立稳定帧数
constexpr uint32_t LOCK_STABLE_MS = 70; // 本工位坐标锁定的独立稳定时间，ms
constexpr uint32_t FRAME_GAP_MS = 150;
constexpr uint32_t VISION_SETTLE_MS = 80;
constexpr uint32_t SEARCH_TIMEOUT_MS = 0; // 0=持续识别，不因等待超时结束任务
constexpr bool IGNORE_Y_AT_M6_MAX = true;
constexpr Profile SETTINGS = {M5_ADD_TENTH_DEG, M6_ADD_TENTH_MM,
    {VISION_X_GAIN, {M6_VISION_GAIN, M6_CORRECTION_INTERVAL_MS}, M5_VISION_SIGN, M6_VISION_SIGN, CENTER_X_OFFSET_PX, CENTER_Y_OFFSET_PX,
     LOCK_CENTER_RADIUS_PX, LOCK_DRIFT_PX, PICK_CENTER_RADIUS_PX, LOCK_CONFIRM_FRAMES,
     LOCK_STABLE_MS, FRAME_GAP_MS, VISION_SETTLE_MS, SEARCH_TIMEOUT_MS,
     IGNORE_Y_AT_M6_MAX}, M6_PREEXTEND_TO_MAX};
}

static_assert(Previous::LOCK_CONFIRM_FRAMES > 0 && Next::LOCK_CONFIRM_FRAMES > 0 &&
              Previous::FRAME_GAP_MS > 0 && Next::FRAME_GAP_MS > 0, "Invalid raw site vision settings");
static_assert(Anchor::M6_VISION_GAIN > 0 && Previous::M6_VISION_GAIN > 0 && Next::M6_VISION_GAIN > 0,
              "Invalid raw site M6 vision gain");
}
#endif
