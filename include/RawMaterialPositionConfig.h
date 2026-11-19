#ifndef REWIND_RAW_MATERIAL_POSITION_CONFIG_H
#define REWIND_RAW_MATERIAL_POSITION_CONFIG_H

#include <cstdint>

namespace RawMaterialPositionConfig
{
// 邻位抓取总开关；两侧M5/M6偏移独立标定。
// false时继续使用原来的单固定点抓取，颜色记忆及二维码显示照常工作。
constexpr bool ENABLED = true;
constexpr float M6_MAX_POSITION_TENTH_MM = 1400.0f; // 当前标定上限140mm，单位0.1mm

// 首个参考坐标尚未固定时的独立伸长限制，固定后邻位继续使用上面的总行程上限。
namespace FirstReference
{
constexpr float M6_MAX_POSITION_TENTH_MM = 700.0f; // 70mm
}

static_assert(FirstReference::M6_MAX_POSITION_TENTH_MM >= 0, "Invalid first reference M6 limit");

struct Vision
{
    float xGain, yGain;
    int8_t m5Sign, m6Sign;
    int16_t centerXOffsetPx, centerYOffsetPx;
    float lockRadiusPx, lockDriftPx, pickRadiusPx;
    uint16_t lockFrames;
    uint32_t lockStableMs, frameGapMs, correctionIntervalMs, settleMs, searchTimeoutMs;
    bool ignoreYAtM6Max;
};
struct Profile
{
    float m5OffsetTenthDeg, m6OffsetTenthMm;
    Vision vision;
};

// 上一个物理位置：所有加值相对于首个固定点，M5单位0.1°，M6单位0.1mm。
namespace Previous
{
constexpr float M5_ADD_TENTH_DEG = 200.0f; // 待标定，例如+200表示+20°
constexpr float M6_ADD_TENTH_MM = 850.0f; // 待标定，例如+800表示+80mm
constexpr float VISION_X_GAIN = 1.0f;
constexpr float VISION_Y_GAIN = 2.0f;
constexpr int8_t M5_VISION_SIGN = 1;
constexpr int8_t M6_VISION_SIGN = -1;
constexpr int16_t CENTER_X_OFFSET_PX = 0;
constexpr int16_t CENTER_Y_OFFSET_PX = 0;
constexpr float LOCK_CENTER_RADIUS_PX = 15.0f;
constexpr float LOCK_DRIFT_PX = 4.0f;
constexpr float PICK_CENTER_RADIUS_PX = 28.0f;
constexpr uint16_t LOCK_CONFIRM_FRAMES = 3;
constexpr uint32_t LOCK_STABLE_MS = 90;
constexpr uint32_t FRAME_GAP_MS = 150;
constexpr uint32_t CORRECTION_INTERVAL_MS = 700;
constexpr uint32_t VISION_SETTLE_MS = 80;
constexpr uint32_t SEARCH_TIMEOUT_MS = 0; // 0=持续识别，不因等待超时结束任务
constexpr bool IGNORE_Y_AT_M6_MAX = true; // M6到最大即固定，靠M5的X对准后识别夹取
constexpr Profile SETTINGS = {M5_ADD_TENTH_DEG, M6_ADD_TENTH_MM,
    {VISION_X_GAIN, VISION_Y_GAIN, M5_VISION_SIGN, M6_VISION_SIGN, CENTER_X_OFFSET_PX, CENTER_Y_OFFSET_PX,
     LOCK_CENTER_RADIUS_PX, LOCK_DRIFT_PX, PICK_CENTER_RADIUS_PX, LOCK_CONFIRM_FRAMES,
     LOCK_STABLE_MS, FRAME_GAP_MS, CORRECTION_INTERVAL_MS, VISION_SETTLE_MS, SEARCH_TIMEOUT_MS,
     IGNORE_Y_AT_M6_MAX}};
}

// 下一个物理位置：独立于Previous，不从另一组复制参数。
namespace Next
{
constexpr float M5_ADD_TENTH_DEG = -200.0f; // 待标定
constexpr float M6_ADD_TENTH_MM = 850.0f; // 待标定
constexpr float VISION_X_GAIN = 1.0f;
constexpr float VISION_Y_GAIN = 2.0f;
constexpr int8_t M5_VISION_SIGN = 1;
constexpr int8_t M6_VISION_SIGN = -1;
constexpr int16_t CENTER_X_OFFSET_PX = 0;
constexpr int16_t CENTER_Y_OFFSET_PX = 0;
constexpr float LOCK_CENTER_RADIUS_PX = 15.0f;
constexpr float LOCK_DRIFT_PX = 4.0f;
constexpr float PICK_CENTER_RADIUS_PX = 28.0f;
constexpr uint16_t LOCK_CONFIRM_FRAMES = 3;
constexpr uint32_t LOCK_STABLE_MS = 90;
constexpr uint32_t FRAME_GAP_MS = 150;
constexpr uint32_t CORRECTION_INTERVAL_MS = 700;
constexpr uint32_t VISION_SETTLE_MS = 80;
constexpr uint32_t SEARCH_TIMEOUT_MS = 0; // 0=持续识别，不因等待超时结束任务
constexpr bool IGNORE_Y_AT_M6_MAX = true;
constexpr Profile SETTINGS = {M5_ADD_TENTH_DEG, M6_ADD_TENTH_MM,
    {VISION_X_GAIN, VISION_Y_GAIN, M5_VISION_SIGN, M6_VISION_SIGN, CENTER_X_OFFSET_PX, CENTER_Y_OFFSET_PX,
     LOCK_CENTER_RADIUS_PX, LOCK_DRIFT_PX, PICK_CENTER_RADIUS_PX, LOCK_CONFIRM_FRAMES,
     LOCK_STABLE_MS, FRAME_GAP_MS, CORRECTION_INTERVAL_MS, VISION_SETTLE_MS, SEARCH_TIMEOUT_MS,
     IGNORE_Y_AT_M6_MAX}};
}

static_assert(Previous::LOCK_CONFIRM_FRAMES > 0 && Next::LOCK_CONFIRM_FRAMES > 0 &&
              Previous::FRAME_GAP_MS > 0 && Next::FRAME_GAP_MS > 0, "Invalid raw site vision settings");
}
#endif
