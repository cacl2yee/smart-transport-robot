#ifndef REWIND_RAW_MATERIAL_MEMORY_CONFIG_H
#define REWIND_RAW_MATERIAL_MEMORY_CONFIG_H

#include <cstdint>

// 原料区颜色记忆的确认参数。
namespace RawMaterialMemoryConfig
{
constexpr bool ENABLED = true;
constexpr uint8_t POSITION_COUNT = 3;
constexpr uint8_t MAX_COLOR = 6;
constexpr float CLOCKWISE_STEP_DEG = 120.0f;
constexpr float OBSERVE_CENTER_RADIUS_PX = 28.0f;
constexpr uint16_t COLOR_CONFIRM_FRAMES = 3;
constexpr uint32_t COLOR_CONFIRM_MS = 30;
constexpr uint32_t MAX_FRAME_GAP_MS = 150;

static_assert(POSITION_COUNT == 3 && COLOR_CONFIRM_FRAMES > 0 && MAX_FRAME_GAP_MS > 0,
              "Invalid triangular material memory configuration");
}
#endif
