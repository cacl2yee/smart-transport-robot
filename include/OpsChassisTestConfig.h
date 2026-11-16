#ifndef OPS_CHASSIS_TEST_CONFIG_H
#define OPS_CHASSIS_TEST_CONFIG_H

#include <Arduino.h>
#include "OpsControlCore.h"
#include "OpsChassisTestRoute.h"

// 仅opschassistest使用；与正式任务的MotionConfig/RobotConfig/OPS9完全独立。
namespace OpsChassisTestConfig
{
constexpr uint32_t CONSOLE_BAUD = 115200;
constexpr uint8_t CONSOLE_RX_PIN = PC11;
constexpr uint8_t CONSOLE_TX_PIN = PC10;
constexpr uint8_t DISPLAY_RX_PIN = PB15;
constexpr uint8_t DISPLAY_TX_PIN = PB14;
constexpr uint32_t DISPLAY_BAUD = 115200;
constexpr uint32_t DISPLAY_BOOT_MS = 500;
constexpr uint32_t DISPLAY_REFRESH_MS = 500;
constexpr uint8_t START_BUTTON_PIN = PB9;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint8_t OPS_RX_PIN = PB12; // 主控RX连接OPS TX
constexpr uint8_t OPS_TX_PIN = PB13; // 主控TX连接OPS RX，本测试不发送清零命令
constexpr uint32_t OPS_BAUD = 115200;

constexpr uint8_t ENABLE_PIN = PE13;
constexpr uint8_t ENABLE_ACTIVE_LEVEL = LOW;
constexpr uint8_t STEP_PINS[4] = {PD4, PE11, PD15, PA1};
constexpr uint8_t DIR_PINS[4] = {PD6, PE9, PD14, PC3_C};
constexpr int8_t MOTOR_SIGNS[4] = {-1, 1, -1, 1};
constexpr uint16_t MIN_PULSE_WIDTH_US = 3;
constexpr uint32_t DRIVER_RESET_MS = 5; // 每次请求启动先拉高PE13，恢复驱动器使能状态。
constexpr uint32_t DRIVER_SETTLE_MS = 100; // 重新使能后等待，不阻塞OPS接收和按键。
constexpr float PULSES_PER_MM = 10.0f; // 复制现有实测标定值，独立调节；不额外乘1.05
constexpr float ROTATION_RADIUS_MM = 190.0f; // (左右轮距195+前后轮距185)/2
constexpr float MAX_WHEEL_PPS = 2500.0f;

// 按设备协议预先配置单位和坐标方向；运行不需要串口输入。
constexpr float OPS_POSITION_UNIT_TO_MM = 1.0f; // 默认原始位置为mm；若为m则填1000
constexpr bool OPS_SWAP_XY = false;
constexpr float OPS_X_SIGN = 1.0f;
constexpr float OPS_Y_SIGN = 1.0f;
constexpr float OPS_YAW_UNIT_TO_RAD = OpsTest::RADIANS_PER_DEGREE; // 默认原始角度为degree
constexpr float OPS_YAW_SIGN = 1.0f; // 车体逆时针转动，换算后的yaw应增大
constexpr float OPS_HEADING_OFFSET_DEG = 0.0f; // OPS坐标系中车头朝向的安装偏置
// OPS位置测量参考点相对车体中心：前方、左方为正，单位mm。
constexpr float OPS_SENSOR_FORWARD_MM = 0.0f;
constexpr float OPS_SENSOR_LEFT_MM = 0.0f;
constexpr OpsTest::Transform TRANSFORM = {OPS_POSITION_UNIT_TO_MM, OPS_SWAP_XY,
    OPS_X_SIGN, OPS_Y_SIGN, OPS_YAW_UNIT_TO_RAD, OPS_YAW_SIGN,
    OPS_HEADING_OFFSET_DEG * OpsTest::RADIANS_PER_DEGREE,
    OPS_SENSOR_FORWARD_MM, OPS_SENSOR_LEFT_MM};

constexpr float POSITION_KP = 0.8f; // 位置误差mm -> 平移速度mm/s
constexpr float HEADING_KP = 2.0f; // 航向误差rad -> 角速度rad/s
constexpr float MAX_SPEED_MM_S = 80.0f;
constexpr float MAX_YAW_DEG_S = 20.0f;
constexpr float ACCELERATION_MM_S2 = 150.0f;
constexpr float ANGULAR_ACCELERATION_DEG_S2 = 40.0f;
constexpr float POSITION_TOLERANCE_MM = 8.0f;
constexpr float HEADING_TOLERANCE_DEG = 1.5f;
constexpr OpsTest::Limits LIMITS = {POSITION_KP, HEADING_KP, MAX_SPEED_MM_S,
    MAX_YAW_DEG_S * OpsTest::RADIANS_PER_DEGREE, ACCELERATION_MM_S2,
    ANGULAR_ACCELERATION_DEG_S2 * OpsTest::RADIANS_PER_DEGREE,
    POSITION_TOLERANCE_MM, HEADING_TOLERANCE_DEG * OpsTest::RADIANS_PER_DEGREE};

// 每次启动须将车放在启停区1并朝+Y；PB9启动，不等待OPS，反馈可用时自动接入。
// 路线坐标独立保存在OpsChassisTestRoute.h，不读取正式任务RouteConfig或地图。
constexpr OpsTest::Pose START_POSE = OpsChassisTestRoute::START;
constexpr const auto &TARGETS = OpsChassisTestRoute::TARGETS;
constexpr size_t TARGET_COUNT = sizeof(TARGETS) / sizeof(TARGETS[0]);
constexpr uint32_t CONTROL_PERIOD_MS = 20;
constexpr uint32_t MAX_CONTROL_GAP_MS = 100;
constexpr uint32_t ARRIVAL_STABLE_MS = 200;
constexpr uint32_t ARRIVAL_FRESH_FRAMES = 5;
constexpr uint32_t WAYPOINT_DWELL_MS = 500;
constexpr uint32_t WAYPOINT_TIMEOUT_MS = 60000; // 包含本节点的出发转向、平移和到点转向
constexpr uint32_t TOTAL_TIMEOUT_MS = 600000; // 全地图低速跑两轮，原60秒不够用
constexpr float MAX_TEST_RADIUS_MM = 3000.0f; // 相对地图起点，不是到地图(0,0)的距离
constexpr float MIN_PROGRESS_MM = 3.0f;
constexpr uint32_t NO_PROGRESS_TIMEOUT_MS = 2000;
constexpr uint32_t OPS_TIMEOUT_MS = 300;
constexpr uint32_t PACKET_GAP_TIMEOUT_MS = 100;
constexpr uint16_t MAX_RX_BYTES_PER_LOOP = 96;
constexpr uint16_t MAX_RX_BACKLOG_BYTES = 192;
constexpr float MAX_RAW_POSITION = 1000000.0f;
constexpr float MAX_RAW_YAW = 36000.0f;
constexpr float MAX_FEEDBACK_SPEED_MM_S = 1500.0f;
constexpr float MAX_FEEDBACK_YAW_DEG_S = 360.0f;
constexpr float FEEDBACK_JUMP_MARGIN_MM = 30.0f;
constexpr float FEEDBACK_YAW_MARGIN_DEG = 10.0f;
constexpr uint32_t TELEMETRY_PERIOD_MS = 250;

static_assert(TARGET_COUNT > 0 && CONTROL_PERIOD_MS > 0, "Test requires targets and control period");
static_assert(SERIAL_UART_INSTANCE == 4 && PIN_SERIAL_RX == CONSOLE_RX_PIN &&
              PIN_SERIAL_TX == CONSOLE_TX_PIN, "OPS test console must use UART4 PC11/PC10, separate from screen and M4 STEP");
constexpr uint8_t CLAIMED_PINS[] = {CONSOLE_RX_PIN, CONSOLE_TX_PIN, START_BUTTON_PIN,
    OPS_RX_PIN, OPS_TX_PIN, DISPLAY_RX_PIN, DISPLAY_TX_PIN, ENABLE_PIN,
    STEP_PINS[0], STEP_PINS[1], STEP_PINS[2], STEP_PINS[3],
    DIR_PINS[0], DIR_PINS[1], DIR_PINS[2], DIR_PINS[3]};
static_assert(OpsTest::distinctPins(CLAIMED_PINS), "OPS test GPIO assignments overlap");
static_assert(DRIVER_RESET_MS > 0 && DRIVER_SETTLE_MS > 0, "Driver startup delays must be positive");
static_assert(WAYPOINT_TIMEOUT_MS > ARRIVAL_STABLE_MS && TOTAL_TIMEOUT_MS > WAYPOINT_TIMEOUT_MS &&
              MAX_TEST_RADIUS_MM > 0, "Invalid full-route timeout or radius");
static_assert(PULSES_PER_MM > 0 && MAX_WHEEL_PPS > 0 && ROTATION_RADIUS_MM > 0, "Invalid wheel calibration");
static_assert(MAX_SPEED_MM_S > 0 && ACCELERATION_MM_S2 > 0 && MAX_YAW_DEG_S > 0 &&
              ANGULAR_ACCELERATION_DEG_S2 > 0 && POSITION_KP > 0 && HEADING_KP > 0,
              "Controller gains and limits must be positive");
static_assert(OPS_POSITION_UNIT_TO_MM > 0 && OPS_YAW_UNIT_TO_RAD > 0 &&
              (OPS_X_SIGN == 1 || OPS_X_SIGN == -1) &&
              (OPS_Y_SIGN == 1 || OPS_Y_SIGN == -1) &&
              (OPS_YAW_SIGN == 1 || OPS_YAW_SIGN == -1), "Invalid OPS transform");
static_assert(ARRIVAL_FRESH_FRAMES > 0 && DISPLAY_REFRESH_MS > 0 &&
              POSITION_TOLERANCE_MM > 0 && HEADING_TOLERANCE_DEG > 0 &&
              MAX_CONTROL_GAP_MS >= CONTROL_PERIOD_MS && MAX_RX_BYTES_PER_LOOP > 0 &&
              OPS_TIMEOUT_MS > 0 && MAX_RX_BACKLOG_BYTES >= 28, "Invalid timing or tolerance");
} // namespace OpsChassisTestConfig
#endif
