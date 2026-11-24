#ifndef REWIND_RAW_MATERIAL_MEMORY_CONFIG_H
#define REWIND_RAW_MATERIAL_MEMORY_CONFIG_H

#include <cstddef>
#include <cstdint>

// 仅影响原料区记忆与显示，不影响原有识别、抓取、M5/M6/M7和底盘参数。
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

constexpr char DISPLAY_COMPONENT[] = "run.t3"; // 现有二维码文本框，无需新建屏幕控件
constexpr std::size_t DISPLAY_COMMAND_CAPACITY = 96;
// TJC中文文本按GBK/GB2312编码发送；避免将源文件UTF-8直接发给默认中文字库。
// 沿用原二维码区的两行宽度，上排“上 现 下”，下排按列显示编号。
// 三列分别对应：上一个 / 现在可夹取 / 即将可夹取的下一个。
constexpr char DISPLAY_HEADER[] = "\xC9\xCF \xCF\xD6 \xCF\xC2";
constexpr char UNKNOWN_DIGIT = '0'; // 尚未知时显示0；已知时只显示对应颜色编号

static_assert(POSITION_COUNT == 3 && COLOR_CONFIRM_FRAMES > 0 && MAX_FRAME_GAP_MS > 0,
              "Invalid triangular material memory configuration");
}
#endif
