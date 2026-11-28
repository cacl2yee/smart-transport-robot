#ifndef REWIND_BLACK_MATERIAL_CONFIG_H
#define REWIND_BLACK_MATERIAL_CONFIG_H

#include "BlackPickupTestConfig.h"
#ifdef ROBOT_GRID_CHASSIS
#include "BlackDigit2TestConfig.h"
#endif

namespace BlackMaterialConfig
{
// 原料夹取的 M7 深度和 ID4 参数与 blackpicktest 共用同一套黑色标定。
namespace RawPick = BlackPickupTestConfig::PickupMotion;

// 原料区入盘和地面取回入盘共用黑色 2 号槽的落点。
namespace Tray = BlackPickupTestConfig::Place;
constexpr ArmActionConfig::TrayDropProfile TRAY_DROP = {
    &Tray::MOTION, Tray::M7_POSITION_TENTH_MM, Tray::M7_DOWN_VELOCITY,
    Tray::M7_DOWN_ACCELERATION, Tray::ID5_SPEED,
    {Tray::GRIPPER_RELEASE_ANGLE_DEG, Tray::GRIPPER_RELEASE_TIME_MS, Tray::GRIPPER_RELEASE_POWER_MW},
    Tray::BEFORE_RELEASE_MS, Tray::AFTER_RELEASE_MS};

// 从2号槽夹起黑色后前往数字区。M7深度单位为0.1mm。
namespace TrayPick
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 300;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr ArmActionConfig::Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS, M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_DEPTH_TENTH_MM = 390.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 250;
constexpr uint16_t ID5_SPEED = 400;
constexpr float M5_OFFSET_TENTH_DEG = 0.0f;
constexpr float M6_OFFSET_TENTH_MM = 0.0f;
constexpr ArmActionConfig::GripperCommand OPEN{-42, 300, 400}; // 绝对角度、时间(ms)、功率(mW)
constexpr ArmActionConfig::GripperCommand CLOSE{-14, 150, 500};
constexpr uint32_t OPEN_SETTLE_MS = 200;
constexpr uint32_t BEFORE_CLOSE_MS = 40;
constexpr uint32_t AFTER_CLOSE_MS = 90;
constexpr ArmActionConfig::PickupGrip GRIP = {OPEN, CLOSE, OPEN_SETTLE_MS, BEFORE_CLOSE_MS, AFTER_CLOSE_MS};
constexpr ArmActionConfig::TrayPickupProfile PROFILE = {
    &MOTION, Tray::ID5_ANGLE_DEG, Tray::M5_ANGLE_TENTH_DEG + M5_OFFSET_TENTH_DEG,
    Tray::M6_POSITION_TENTH_MM + M6_OFFSET_TENTH_MM, M7_DEPTH_TENTH_MM,
    ID5_SPEED, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION, GRIP};
}

// 放到数字区，地面和第二层分别标定。角度偏移为0.1°，位移/深度为0.1mm。
namespace DigitPlace
{
constexpr float EXTRA_M6_EXTENSION_MM = 0.0f;
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 2000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr ArmActionConfig::Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS, M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float GROUND_M7_DEPTH_TENTH_MM = 1260.0f;
constexpr float STACK_M7_DEPTH_TENTH_MM = 620.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 5000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t M7_TRAVEL_WAIT_MS = 500;
constexpr uint32_t BEFORE_RELEASE_MS = 200;
constexpr ArmActionConfig::GripperCommand RELEASE{-80, 300, 0};
constexpr uint32_t AFTER_RELEASE_MS = 200;
constexpr float M5_TARGET_OFFSETS_TENTH_DEG[3] = {0.0f, 0.0f, 0.0f};
constexpr float M6_TARGET_OFFSETS_TENTH_MM[3] = {0.0f, 0.0f, 0.0f};
constexpr ArmActionConfig::GroundPlaceProfile GROUND = {
    &MOTION, GROUND_M7_DEPTH_TENTH_MM, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION,
    M7_TRAVEL_WAIT_MS, BEFORE_RELEASE_MS, RELEASE.angle, RELEASE.timeMs, RELEASE.powerMw,
    AFTER_RELEASE_MS, M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
constexpr ArmActionConfig::GroundPlaceProfile STACK = {
    &MOTION, STACK_M7_DEPTH_TENTH_MM, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION,
    M7_TRAVEL_WAIT_MS, BEFORE_RELEASE_MS, RELEASE.angle, RELEASE.timeMs, RELEASE.powerMw,
    AFTER_RELEASE_MS, M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
}

#ifdef ROBOT_GRID_CHASSIS
namespace GridDigit
{
constexpr ArmActionConfig::Motion TRAY_RETRACT_MOTION = [] {
    auto motion = Tray::MOTION;
    motion.m6Velocity = Tray::M6_RETRACT_VELOCITY;
    motion.m6Acceleration = Tray::M6_RETRACT_ACCELERATION;
    motion.m6SettleMs = Tray::M6_RETRACT_SETTLE_MS;
    return motion;
}();
// 叠放沿用黑色放料的动作标定，深度和叠放偏移独立于地面放料。
constexpr ArmActionConfig::GroundPlaceProfile STACK_PLACE = [] {
    auto profile = BlackDigit2TestConfig::Place::PROFILE;
    profile.position = DigitPlace::STACK_M7_DEPTH_TENTH_MM;
    profile.m5Offsets = DigitPlace::M5_TARGET_OFFSETS_TENTH_DEG;
    profile.m6Offsets = DigitPlace::M6_TARGET_OFFSETS_TENTH_MM;
    return profile;
}();
}
#endif

// 从数字区地面取回黑色，参数与原料夹取及放置分别标定。
namespace DigitPick
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 30000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr ArmActionConfig::Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS, M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_APPROACH_DEPTH_TENTH_MM = 1300.0f;
constexpr float M7_PICK_DEPTH_TENTH_MM = 1290.0f;
constexpr uint16_t M7_APPROACH_VELOCITY = 3000;
constexpr uint16_t M7_APPROACH_ACCELERATION = 255;
constexpr uint16_t M7_DOWN_VELOCITY = 3000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t M7_TRAVEL_WAIT_MS = 50;
constexpr ArmActionConfig::GripperCommand OPEN{-42, 300, 400}; // 绝对角度、时间(ms)、功率(mW)
constexpr ArmActionConfig::GripperCommand CLOSE{-14, 150, 500};
constexpr uint32_t OPEN_SETTLE_MS = 200;
constexpr uint32_t BEFORE_CLOSE_MS = 100;
constexpr uint32_t AFTER_CLOSE_MS = 50;
constexpr ArmActionConfig::PickupGrip GRIP = {OPEN, CLOSE, OPEN_SETTLE_MS, BEFORE_CLOSE_MS, AFTER_CLOSE_MS};
constexpr float M5_TARGET_OFFSETS_TENTH_DEG[3] = {0.0f, 0.0f, 0.0f};
constexpr float M6_TARGET_OFFSETS_TENTH_MM[3] = {0.0f, 0.0f, 0.0f};
constexpr ArmActionConfig::GroundPickProfile PROFILE = {
    &MOTION, M7_APPROACH_DEPTH_TENTH_MM, M7_PICK_DEPTH_TENTH_MM,
    M7_APPROACH_VELOCITY, M7_APPROACH_ACCELERATION, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION,
    M7_TRAVEL_WAIT_MS, GRIP, M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
}
}

#endif
