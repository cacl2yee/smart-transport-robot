#ifndef REWIND_ARM_CONFIG_H
#define REWIND_ARM_CONFIG_H

#include <Arduino.h>
#include "ArmActionConfig.h"

namespace ArmConfig
{
// 单位：ms。作用：驱动板上电后等待电源和通信稳定。
// 这是上电等待，不是电机实际运动时间。
constexpr uint32_t POWER_STABILIZE_MS = 1000;

// 单位：0.1 degree。明确指M5机械臂底座步进电机，不是ID5储料盘舵机。
constexpr float M5_WORK_ANGLE = 0.0f;
constexpr float M5_STOW_ANGLE = 1400.0f; // 选择启停区后的 M5 目标，1350 表示 135°。
constexpr float M6_START_EXTENSION_TENTH_MM = 700.0f; // 选区后与 M5 并行伸出，700 表示 70 mm。

// M6水平轴全流程软件负向限位；单位：0.1 mm。
// -50表示最多向负方向移动5 mm。风险：继续减小可能撞击机械零位。
constexpr float M6_MIN_POSITION_TENTH_MM = -60.0f;

// [实机必调] 单位：0.1 degree(M5)和0.1 mm(M6)。
// 作用：两批物料进入三个工作区时的机械臂工作零位。
// 风险：M5角度或M6伸长过大会碰撞场地装置。
constexpr float WORK_M5_ANGLES[2][3] = {
    {0.0f, -200.0f, -80.0f},
    {0.0f, -360.0f, -180.0f}};
constexpr float WORK_M6_LENGTHS[2][3] = {
    {80.0f, 120.0f, 50.0f},
    {80.0f, 180.0f, 160.0f}};

// 槽位数量属于硬件布局。取盘、原料入盘、地面回存的坐标和动作参数
// 分别在ArmActionConfig.h中配置，不再共用StorageReturn参数组。
constexpr uint8_t STORAGE_SLOT_COUNT = 3;

// 保留整车接口名称，调参请修改ArmActionConfig.h中的唯一配置源。
constexpr float TEMPORARY_SECOND_SCAN_POSITION_TENTH_MM =
    ArmActionConfig::TemporaryScan::M7_POSITION_TENTH_MM;
constexpr float TEMPORARY_SECOND_PLACE_POSITION_TENTH_MM =
    ArmActionConfig::TemporaryStack::M7_POSITION_TENTH_MM;
} // namespace ArmConfig

#endif
