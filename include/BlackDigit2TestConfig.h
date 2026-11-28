#ifndef REWIND_BLACK_DIGIT2_TEST_CONFIG_H
#define REWIND_BLACK_DIGIT2_TEST_CONFIG_H

#include "ArmActionConfig.h"

namespace BlackDigit2TestConfig
{
constexpr uint8_t STORAGE_SLOT = 2;
constexpr uint8_t TARGET_DIGIT = 2;

// M5位置为0.1°，M6/M7位置为0.1mm，M7高位为0。舵机角度为绝对角度。
namespace Scan
{
constexpr ArmActionConfig::Motion MOTION = {
    0.7f,                // 时间系数
    120000.0f, 50000.0f, // M5速度、加速度
    2000, 100, 500,      // M6速度、加速度、停稳时间(ms)
    65535, 255, 500};    // M7抬升速度、加速度、停稳时间(ms)
constexpr float M6_INITIAL_POSITION_TENTH_MM = 300.0f;
constexpr uint32_t M6_PRE_EXTEND_WAIT_MS = 100;
constexpr float M7_POSITION_TENTH_MM = 1300.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 65535;
constexpr uint16_t M7_DOWN_ACCELERATION = 225;
constexpr float VISION_X_GAIN = 3.0f;
constexpr float VISION_Y_GAIN = 4.0f;
constexpr float RESULT_CAMERA_Y_OFFSET_MM = 0.0f;
constexpr int8_t BASE_DIRECTION_SIGN = 1;
constexpr int8_t HORIZONTAL_DIRECTION_SIGN = -1;
constexpr float CENTER_TOLERANCE_PX = 2.0f;
constexpr uint8_t STABLE_FRAME_COUNT = 2;
constexpr uint32_t ALIGN_TIMEOUT_MS = 30000;
constexpr uint32_t VISION_SETTLE_MS = 120;
constexpr uint32_t M6_SEARCH_INTERVAL_MS = 1000;
constexpr float M6_SEARCH_STEP_TENTH_MM = 400.0f;
constexpr ArmActionConfig::GripperCommand OPEN{-105, 300, 400}; // 角度、时间(ms)、功率(mW)
constexpr uint32_t OPEN_SETTLE_MS = 200;
constexpr uint32_t FILL_LIGHT_SETTLE_MS = 200;
}

namespace TrayPick
{
constexpr ArmActionConfig::Motion MOTION = {
    0.7f,                // 时间系数
    120000.0f, 50000.0f, // M5速度、加速度
    6000, 100, 300,      // M6速度、加速度、停稳时间(ms)
    65535, 255, 300};    // M7抬升速度、加速度、停稳时间(ms)
constexpr float ID5_ANGLE_DEG = -5.0f;
constexpr uint16_t ID5_SPEED = 400;
constexpr float M5_ANGLE_TENTH_DEG = -1100.0f;
constexpr float M6_POSITION_TENTH_MM = -20.0f;
constexpr float M7_DEPTH_TENTH_MM = 300.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 250;
constexpr ArmActionConfig::GripperCommand OPEN{-42, 300, 400};
constexpr ArmActionConfig::GripperCommand CLOSE{-14, 150, 500};
constexpr uint32_t OPEN_SETTLE_MS = 200;
constexpr uint32_t BEFORE_CLOSE_MS = 40;
constexpr uint32_t AFTER_CLOSE_MS = 90;
constexpr ArmActionConfig::TrayPickupProfile PROFILE = {
    &MOTION, ID5_ANGLE_DEG, M5_ANGLE_TENTH_DEG, M6_POSITION_TENTH_MM, M7_DEPTH_TENTH_MM,
    ID5_SPEED, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION,
    {OPEN, CLOSE, OPEN_SETTLE_MS, BEFORE_CLOSE_MS, AFTER_CLOSE_MS}};
}

namespace Place
{
constexpr ArmActionConfig::Motion MOTION = {
    0.7f,                // 时间系数
    120000.0f, 50000.0f, // M5速度、加速度
    2000, 100, 500,      // M6速度、加速度、停稳时间(ms)
    65535, 255, 500};    // M7抬升速度、加速度、停稳时间(ms)
constexpr float M7_DEPTH_TENTH_MM = 1260.0f;
constexpr float M5_OFFSET_TENTH_DEG = 0.0f;
constexpr float M6_EXTRA_EXTENSION_MM = 0.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 5000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t M7_TRAVEL_WAIT_MS = 500;
constexpr uint32_t BEFORE_RELEASE_MS = 200;
constexpr ArmActionConfig::GripperCommand RELEASE{-80, 300, 0};
constexpr uint32_t AFTER_RELEASE_MS = 200;
constexpr float M5_OFFSETS[3] = {0.0f, M5_OFFSET_TENTH_DEG, 0.0f};
constexpr float M6_OFFSETS[3] = {};
constexpr ArmActionConfig::GroundPlaceProfile PROFILE = {
    &MOTION, M7_DEPTH_TENTH_MM, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION,
    M7_TRAVEL_WAIT_MS, BEFORE_RELEASE_MS, RELEASE.angle, RELEASE.timeMs, RELEASE.powerMw,
    AFTER_RELEASE_MS, M5_OFFSETS, M6_OFFSETS};
}
}

#endif
