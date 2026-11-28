#ifndef REWIND_BLACK_PICKUP_TEST_CONFIG_H
#define REWIND_BLACK_PICKUP_TEST_CONFIG_H

#include "ArmActionConfig.h"

namespace BlackPickupTestConfig
{
// 此处黑色原料夹取和2号槽入盘标定由整车与 blackpicktest 共用。
// 相对 M7 最高位的下探量。单位 0.1 mm，630 表示 63 mm。
constexpr float M7_PICK_POSITION_TENTH_MM = 530.0f;

// ID4 夹爪的绝对角度、命令运行时间及功率。
constexpr int GRIPPER_OPEN_ANGLE_DEG = -80;
constexpr uint16_t GRIPPER_OPEN_TIME_MS = 300;
constexpr uint16_t GRIPPER_OPEN_POWER_MW = 0;
constexpr int GRIPPER_CLOSE_ANGLE_DEG = -14;
constexpr uint16_t GRIPPER_CLOSE_TIME_MS = 170;
constexpr uint16_t GRIPPER_CLOSE_POWER_MW = 500;

// 单位 ms。这些等待不乘整车的原料取料时间系数。
constexpr uint32_t GRIPPER_OPEN_SETTLE_MS = 200;
constexpr uint32_t BEFORE_GRIPPER_CLOSE_MS = 40;
constexpr uint32_t AFTER_GRIPPER_CLOSE_MS = 200;

namespace PickupMotion
{
constexpr float TIME_COEFFICIENT = 1.0f;
constexpr float M5_MAX_SPEED_PPS = 10000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 400;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr ArmActionConfig::Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS, M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr uint16_t M7_PICK_VELOCITY = 65535;
constexpr uint16_t M7_PICK_ACCELERATION = 255;
}

namespace Place
{
constexpr uint8_t STORAGE_SLOT = 2;
constexpr float ID5_ANGLE_DEG = -5.0f;
constexpr uint16_t ID5_SPEED = 200;
constexpr float M5_ANGLE_TENTH_DEG = -1100.0f;
constexpr float M6_POSITION_TENTH_MM = -20.0f;
constexpr float M7_POSITION_TENTH_MM = 450.0f;

// 仅用于黑色工件入盘。动作等待和松爪命令时间按系数缩放。
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 300;
constexpr uint16_t M6_RETRACT_VELOCITY = 7200;
constexpr uint16_t M6_RETRACT_ACCELERATION = 110;
constexpr uint32_t M6_RETRACT_SETTLE_MS = 270;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 255;
constexpr ArmActionConfig::Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};

constexpr int GRIPPER_RELEASE_ANGLE_DEG = -50;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 200;
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 400;
constexpr uint32_t BEFORE_RELEASE_MS = 60; // 固定等待，不乘时间系数。
constexpr uint32_t AFTER_RELEASE_MS = 500;
constexpr uint32_t POST_PICK_HIGH_HOLD_MS = 100;
}
}

#endif
