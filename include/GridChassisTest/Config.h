#pragma once

#include <Arduino.h>
#include "Heading.h"
#include "Map.h"

namespace GridChassisTest::Config
{
// 独立硬件标定，只用于 gridchassistest。
constexpr uint8_t STEP_PINS[] = {PD4, PE11, PD15, PA1};
constexpr uint8_t DIR_PINS[] = {PD6, PE9, PD14, PC3_C};
constexpr int8_t MOTOR_SIGNS[] = {-1, 1, -1, 1};
constexpr uint8_t ENABLE_PIN = PE13;
constexpr uint8_t START_BUTTON_PIN = PB9;
constexpr uint16_t MIN_PULSE_WIDTH_US = 3;
constexpr uint32_t CONSOLE_BAUD = 115200;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint32_t DRIVER_RESET_MS = 5;
constexpr uint32_t DRIVER_SETTLE_MS = 100;

// 与正式环境 MotionConfig 和 MoveByPosition 的当前标定一致，供 grid 单独调整。
constexpr float MOVE_RPM = 110.0f;
constexpr float ROTATE_RPM = 80.0f;
constexpr float ACCELERATION_TIME_S = 0.8f;
constexpr float POSITION_SCALE = 1.05f; // 仅平移距离乘此倍率。
constexpr float PULSES_PER_REV = 6400.0f; // 电机每转 200 整步，驱动器 32 细分。
constexpr float PULSES_PER_MM = 10.0f;
constexpr float ROTATION_RADIUS_MM = 190.0f;

// 沿用正式环境当前航向标定与校正参数，单独保存在 grid 配置。
constexpr float IMU_ANGLE_SCALE = 1.0f;
constexpr float HEADING_PID_KP = 0.3f;
constexpr float HEADING_PID_KI = 0.0f;
constexpr float HEADING_PID_KD = 0.18f;
constexpr float HEADING_PID_MAX_I = 0.1f;
constexpr float HEADING_PID_MAX_OUT = 15.0f * RADIANS_PER_DEGREE;
constexpr float FINAL_HEADING_TOLERANCE_RAD = 0.3f * RADIANS_PER_DEGREE;
constexpr uint8_t HEADING_STABLE_SAMPLES = 3;
constexpr uint32_t HEADING_STABLE_MS = 0;
constexpr uint8_t MAX_ROTATION_FINE_ADJUSTMENTS = 6;
constexpr float MAX_ROTATION_TRAVEL_RAD = 360.0f * RADIANS_PER_DEGREE;
constexpr float ROTATION_SLOW_ERROR_RAD = 0.1f;
constexpr float ROTATION_MIN_RPM = 8.0f;
constexpr uint32_t ROTATION_SETTLE_MS = 0;
constexpr uint32_t TURN_TIMEOUT_MS = 12000;
constexpr uint32_t IMU_START_TIMEOUT_MS = 2000;
constexpr uint32_t IMU_FRAME_TIMEOUT_MS = 300;
constexpr uint8_t IMU_RX_BYTES_PER_LOOP = 32;

constexpr uint32_t WORK_DWELL_MS = 3000;
constexpr Cell START_CELL = START_1; // 可选 START_2，仍使用同一张地图。

static_assert(START_CELL == START_1 || START_CELL == START_2, "Select one of the two parking cells");
static_assert(PULSES_PER_REV > 0 && PULSES_PER_MM > 0 && ROTATION_RADIUS_MM > 0 &&
              MOVE_RPM > 0 && ROTATE_RPM > 0 && ACCELERATION_TIME_S > 0 && POSITION_SCALE > 0,
              "Invalid grid test motor calibration");
static_assert(IMU_ANGLE_SCALE > 0 && FINAL_HEADING_TOLERANCE_RAD > 0 && HEADING_STABLE_SAMPLES > 0 &&
              IMU_RX_BYTES_PER_LOOP > 0 && IMU_FRAME_TIMEOUT_MS > 0 && ROTATION_SLOW_ERROR_RAD > 0 &&
              ROTATION_MIN_RPM > 0 && ROTATE_RPM >= ROTATION_MIN_RPM, "Invalid grid heading calibration");
static_assert(SERIAL_UART_INSTANCE == 4 && PIN_SERIAL_RX == PC11 && PIN_SERIAL_TX == PC10,
              "Grid test console must use UART4 PC11/PC10 to avoid the PA1 wheel output");
}
