#ifndef REWIND_RAW_MATERIAL_CHASSIS_ASSIST_CONFIG_H
#define REWIND_RAW_MATERIAL_CHASSIS_ASSIST_CONFIG_H

#include <cstdint>
#ifdef ROBOT_GRID_CHASSIS
#include "GridRobot/Config.h"
#endif

namespace RawMaterialChassisAssistConfig
{
// 原料区底盘参数：邻位M6到上限后的视觉补偿，以及预伸长后无颜色搜索。
constexpr bool ENABLED = true;
#ifdef ROBOT_GRID_CHASSIS
constexpr float MAX_APPROACH_MM = GridRobot::RAW_APPROACH_LIMIT_MM;
#else
constexpr float MAX_APPROACH_MM = 100.0f; // 相对原停车点累计靠近上限，最大允许100mm
#endif
constexpr bool GRIP_AT_ASSIST_LIMIT = true; // 底盘/M6均到上限且识别到目标色时直接下降闭爪
constexpr float OUTWARD_ERROR_PX = 15.0f; // dy*M6视觉方向符号大于此值才需要底盘靠近
constexpr float VISION_DISTANCE_GAIN = 2.0f; // (剩余像素偏差*mm/像素)*本增益=本次期望靠近量
constexpr float MIN_STEP_MM = 2.0f;
constexpr float MAX_STEP_MM = 50.0f; // 每次根据相机误差变化，非固定步长
constexpr uint16_t CONFIRM_FRAMES = 3;
constexpr uint32_t CONFIRM_MS = 90;
constexpr uint32_t FRAME_GAP_MS = 150;
#ifdef ROBOT_GRID_CHASSIS
constexpr float FIELD_DIRECTION_X = GridRobot::RAW_APPROACH_DIRECTION_X;
constexpr float FIELD_DIRECTION_Y = GridRobot::RAW_APPROACH_DIRECTION_Y;
#else
constexpr float FIELD_DIRECTION_X = 0.0f;
constexpr float FIELD_DIRECTION_Y = 1.0f; // 原料区靠地图上边框，朝场地+Y
#endif
constexpr float SPEED_RPM = 20.0f;
constexpr float ACCELERATION_TIME_S = 0.8f;
constexpr uint32_t SETTLE_MS = 100;
// 现在位转未锁定邻位：M6直接前往目标伸长，底盘同时预靠近；已锁定邻位使用保存的底盘坐标。
constexpr float ANCHOR_TO_NEIGHBOR_APPROACH_MM = 30.0f;
// 邻位转另一个尚未固定的邻位时保留底盘，以其相对参考的靠近量预补偿M6伸长。
constexpr float NEIGHBOR_M6_TRANSLATION_GAIN = 1.0f;
// 预伸长后的无颜色搜索，独立于M6到上限后的视觉伸长补偿。
constexpr bool NO_COLOR_SEARCH_ENABLED = true;
constexpr float NO_COLOR_APPROACH_MM = 20.0f;
constexpr uint32_t NO_COLOR_WAIT_MS = 500; // 连续无任何有效颜色超过此时间，再靠近一步后重新计时
// 底盘靠近后视觉判断伸过头时，仅回收M6一点，不退底盘，不覆盖已存姿态。
constexpr bool M6_INWARD_ENABLED = true;
constexpr float M6_INWARD_ERROR_PX = 15.0f;
constexpr float M6_INWARD_GAIN = 2.0f;
constexpr float M6_INWARD_MIN_STEP_MM = 1.0f;
constexpr float M6_INWARD_MAX_STEP_MM = 600.0f;
constexpr float M6_INWARD_MAX_TOTAL_MM = 1300.0f;
constexpr uint16_t M6_INWARD_CONFIRM_FRAMES = 3;
constexpr uint32_t M6_INWARD_CONFIRM_MS = 90;
constexpr uint32_t M6_INWARD_FRAME_GAP_MS = 150;
constexpr float ARMTEST_HEADING_RAD = 3.14159265358979323846f; // 测试时车头朝场地-X

static_assert(MAX_APPROACH_MM >= 0 && MAX_APPROACH_MM <= 100 && MIN_STEP_MM > 0 &&
              MAX_STEP_MM >= MIN_STEP_MM && OUTWARD_ERROR_PX >= 0 && VISION_DISTANCE_GAIN > 0 &&
              CONFIRM_FRAMES > 0 && FRAME_GAP_MS > 0 && SPEED_RPM > 0 && ACCELERATION_TIME_S > 0,
              "Invalid raw chassis assistance settings");
static_assert(NO_COLOR_APPROACH_MM > 0 && NO_COLOR_WAIT_MS > 0, "Invalid no-color search settings");
static_assert(NEIGHBOR_M6_TRANSLATION_GAIN >= 0, "Invalid chassis-to-M6 translation gain");
static_assert(ANCHOR_TO_NEIGHBOR_APPROACH_MM >= 0, "Invalid anchor-to-neighbor pre-approach distance");
static_assert(M6_INWARD_ERROR_PX >= 0 && M6_INWARD_GAIN > 0 && M6_INWARD_MIN_STEP_MM > 0 &&
              M6_INWARD_MAX_STEP_MM >= M6_INWARD_MIN_STEP_MM && M6_INWARD_MAX_TOTAL_MM > 0 &&
              M6_INWARD_CONFIRM_FRAMES > 0 && M6_INWARD_FRAME_GAP_MS > 0, "Invalid M6 inward correction settings");
static_assert(FIELD_DIRECTION_X * FIELD_DIRECTION_X + FIELD_DIRECTION_Y * FIELD_DIRECTION_Y > 0.999f &&
              FIELD_DIRECTION_X * FIELD_DIRECTION_X + FIELD_DIRECTION_Y * FIELD_DIRECTION_Y < 1.001f,
              "Raw chassis assistance direction must be a unit vector");
}
#endif
