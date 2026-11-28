#include <Arduino.h>

#include <algorithm>
#include <cmath>

#include <AccelStepper.h>
#include <FashionStar_SmartGripper.h>
#include <FashionStar_UartServo.h>
#include "ArmConfig.h"
#include "BlackMaterialConfig.h"
#include "MaterialColor.h"
#include "RawPickupTestConfig.h"
#include "TaskPlanner.h"
#include "TTL_STEPPER.h"
#include "RawMaterialMemory.h"
#include "RawMaterialPositioning.h"
#include "RawMaterialTracking.h"
#include "RawMaterialChassisAssist.h"
#include "MoveByPosition.h"
#include "MotionConfig.h"
#ifdef ROBOT_GRID_CHASSIS
#include "GridChassisTest/PositionConfig.h"
#endif

namespace Config
{
#ifdef RAW_PICKUP_BLACK_TEST
namespace PickupGripper = BlackPickupTestConfig;
constexpr bool BLACK_PICK_TEST = true;
#else
namespace PickupGripper = ArmActionConfig::RawPick;
constexpr bool BLACK_PICK_TEST = false;
#endif
namespace StoragePlace = ArmActionConfig::RawToStorage;
namespace BlackTray = BlackMaterialConfig::Tray;
static_assert(BlackTray::STORAGE_SLOT == TaskPlanner::BLACK_STORAGE_SLOT,
              "Black material must use its calibrated storage slot");

// -------------------- 常用抓取调试参数 --------------------
constexpr float HORIZONTAL_INITIAL_POSITION = ArmActionConfig::RawPick::M6_INITIAL_POSITION_TENTH_MM; // [实机必调] ID6初始伸出量，80表示8 mm
constexpr float HIGH_POSITION_Y_OFFSET_MM = ArmActionConfig::RawPick::HIGH_POSITION_Y_OFFSET_MM;   // [实机必调] 高位相机Y方向机械补偿，单位mm
constexpr float VISION_X_GAIN = ArmActionConfig::RawPick::VISION_X_GAIN;                // [实机必调] M5底座视觉补偿增益
constexpr int8_t BASE_DIRECTION_SIGN = ArmActionConfig::RawPick::BASE_DIRECTION_SIGN;            // [实机必调] X误差越调越大时改为-1
constexpr int8_t HORIZONTAL_DIRECTION_SIGN = ArmActionConfig::RawPick::HORIZONTAL_DIRECTION_SIGN;     // [实机必调] Y误差越调越大时改为1

constexpr int GRIPPER_OPEN_ANGLE = -30;
constexpr int GRIPPER_CLOSE_ANGLE = PickupGripper::GRIPPER_CLOSE_ANGLE_DEG;
constexpr int GRIPPER_OPEN_MAX_ANGLE = -80;
constexpr uint16_t GRIPPER_MAX_POWER_MW = PickupGripper::GRIPPER_CLOSE_POWER_MW;
constexpr uint8_t STORAGE_SLOT_COUNT = ArmConfig::STORAGE_SLOT_COUNT;
static_assert(TaskPlanner::BLACK_STORAGE_SLOT >= 1 && TaskPlanner::BLACK_STORAGE_SLOT <= STORAGE_SLOT_COUNT,
              "Black pickup storage slot must exist");
constexpr float STORAGE_INITIAL_ANGLE = -91.0f; // [实机必调] 上电、测试清理及离开功能区时的储料盘复位角度
constexpr uint16_t STORAGE_SERVO_SPEED = BLACK_PICK_TEST ? BlackTray::ID5_SPEED : StoragePlace::ID5_SPEED;
constexpr uint32_t STORAGE_SETTLE_MS = 200;

constexpr float HORIZONTAL_RESET_POSITION = 0.0f; // 整个任务结束后的M6/ID6复位位置

constexpr ArmActionConfig::TrayDropProfile TRAY_DROP = {
    &StoragePlace::MOTION, StoragePlace::M7_POSITION_TENTH_MM, StoragePlace::M7_DOWN_VELOCITY,
    StoragePlace::M7_DOWN_ACCELERATION, StoragePlace::ID5_SPEED,
    {StoragePlace::GRIPPER_RELEASE_ANGLE_DEG, StoragePlace::GRIPPER_RELEASE_TIME_MS,
     StoragePlace::GRIPPER_RELEASE_POWER_MW},
    StoragePlace::BEFORE_RELEASE_MS, StoragePlace::AFTER_RELEASE_MS};

constexpr ArmActionConfig::PickupGrip RAW_GRIP = {
    {ArmActionConfig::RawPick::GRIPPER_OPEN_ANGLE_DEG, ArmActionConfig::RawPick::GRIPPER_OPEN_TIME_MS,
     ArmActionConfig::RawPick::GRIPPER_OPEN_POWER_MW},
    {ArmActionConfig::RawPick::GRIPPER_CLOSE_ANGLE_DEG, ArmActionConfig::RawPick::GRIPPER_CLOSE_TIME_MS,
     ArmActionConfig::RawPick::GRIPPER_CLOSE_POWER_MW},
    ArmActionConfig::RawPick::GRIPPER_OPEN_SETTLE_MS, ArmActionConfig::RawPick::BEFORE_GRIPPER_CLOSE_MS,
    ArmActionConfig::RawPick::AFTER_GRIPPER_CLOSE_MS};
constexpr ArmActionConfig::PickupGrip BLACK_RAW_GRIP = {
    {BlackPickupTestConfig::GRIPPER_OPEN_ANGLE_DEG, BlackPickupTestConfig::GRIPPER_OPEN_TIME_MS,
     BlackPickupTestConfig::GRIPPER_OPEN_POWER_MW},
    {BlackPickupTestConfig::GRIPPER_CLOSE_ANGLE_DEG, BlackPickupTestConfig::GRIPPER_CLOSE_TIME_MS,
     BlackPickupTestConfig::GRIPPER_CLOSE_POWER_MW},
    BlackPickupTestConfig::GRIPPER_OPEN_SETTLE_MS, BlackPickupTestConfig::BEFORE_GRIPPER_CLOSE_MS,
    BlackPickupTestConfig::AFTER_GRIPPER_CLOSE_MS};

// -------------------- 两阶段总时长控制 --------------------
// 1.0=当前时长，0.8约缩短到80%，1.2约延长到120%。建议实机范围0.5~2.0。
constexpr float PICKUP_TIME_COEFFICIENT = ArmActionConfig::RawPick::TIME_COEFFICIENT; // [实机必调] 识别、对准、下降和夹紧阶段
constexpr float PLACE_RETURN_TIME_COEFFICIENT = StoragePlace::TIME_COEFFICIENT; // [实机必调] 抬升、放料和返回阶段
constexpr float MIN_TIME_COEFFICIENT = 0.25f;
constexpr float MAX_TIME_COEFFICIENT = 10.0f;

// 以下参数参考已成功运行的visual_pick_to_tray_debug运动配置。
// -------------------- M7各动作独立速度/加速度 --------------------
// 速度越大运行越快；加速度越大启停越急。TTL加速度为uint8_t，最大值255。
constexpr uint16_t M7_PICK_VELOCITY = ArmActionConfig::RawPick::M7_PICK_VELOCITY; // [实机必调] 从识别高度下降到原料抓取高度
constexpr uint16_t M7_PICK_ACCELERATION = ArmActionConfig::RawPick::M7_PICK_ACCELERATION;
constexpr uint16_t M7_LIFT_VELOCITY = ArmActionConfig::RawPick::M7_LIFT_VELOCITY; // [实机必调] 抓取/放料后抬升及M7复位
constexpr uint16_t M7_LIFT_ACCELERATION = ArmActionConfig::RawPick::M7_LIFT_ACCELERATION;
constexpr uint8_t VERTICAL_POSITIVE_DIRECTION = 0;
constexpr uint32_t VERTICAL_SETTLE_MS = ArmActionConfig::RawPick::M7_SETTLE_MS; // ID7动作等待，兼顾到位可靠性与10秒抓取目标
constexpr uint32_t VERTICAL_ARRIVAL_TIMEOUT_MS = ArmActionConfig::RawPick::M7_ARRIVAL_TIMEOUT_MS; // ID7到位状态查询时间；无应答时采用固定等待结果
constexpr uint32_t PICK_HEIGHT_STABLE_MS = ArmActionConfig::RawPick::PICK_HEIGHT_STABLE_MS; // 确认到达抓取高度后的机械稳定时间
constexpr uint32_t PICKUP_FRAME_WAIT_MS = ArmActionConfig::RawPick::PICKUP_FRAME_WAIT_MS; // 抓取高度等待最终视觉帧的最长时间
constexpr uint16_t HORIZONTAL_VELOCITY = ArmActionConfig::RawPick::M6_VELOCITY; // [实机必调] ID6运行速度；由80提高50%
constexpr uint16_t HORIZONTAL_ACCELERATION = ArmActionConfig::RawPick::M6_ACCELERATION;
constexpr uint8_t HORIZONTAL_POSITIVE_DIRECTION = 0;
constexpr uint32_t HORIZONTAL_SETTLE_MS = ArmActionConfig::RawPick::M6_SETTLE_MS; // ID6动作等待，单次视觉校准后使用

constexpr float VERTICAL_HIGH_POSITION = 0.0f;
static_assert(ArmActionConfig::RawPick::M7_SCAN_POSITION_TENTH_MM == VERTICAL_HIGH_POSITION,
              "Raw material recognition must use the M7 high position");
constexpr float HORIZONTAL_MIN_POSITION =
    ArmConfig::M6_MIN_POSITION_TENTH_MM;
constexpr float HORIZONTAL_MAX_POSITION = RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM;
constexpr uint32_t VISION_SETTLE_MS = ArmActionConfig::RawPick::VISION_SETTLE_MS; // [实机必调] 高位视觉修正后的等待时间
constexpr uint32_t MATERIAL_SEARCH_TIMEOUT_MS = ArmActionConfig::RawPick::MATERIAL_SEARCH_TIMEOUT_MS; // 0=不限时等待原料识别与抓取
constexpr float REFERENCE_CENTER_RADIUS_PX = ArmActionConfig::RawPick::REFERENCE_CENTER_RADIUS_PX; // [实机必调] 首件圆心距相机中心不超过此值才开始稳定计时
constexpr float REFERENCE_STABILITY_DELTA_PX = ArmActionConfig::RawPick::REFERENCE_STABILITY_DELTA_PX; // [实机必调] 首件圆心在稳定计时期间允许的最大漂移
constexpr float REFERENCE_DISTANT_RADIUS_PX = ArmActionConfig::RawPick::REFERENCE_DISTANT_RADIUS_PX; // [实机必调] 首件超过此距离时改为间隔跟随，避免连续追踪干涉物料
constexpr float PICK_COLOR_CENTER_RADIUS_PX = ArmActionConfig::RawPick::PICK_COLOR_CENTER_RADIUS_PX; // [实机必调] 目标颜色圆心距相机中心不超过20 px才允许夹取
constexpr uint32_t REFERENCE_STABLE_TIME_MS = ArmActionConfig::RawPick::REFERENCE_STABLE_TIME_MS; // [实机必调] 首件圆心连续稳定后固定坐标
constexpr uint32_t REFERENCE_FRAME_GAP_MS = ArmActionConfig::RawPick::REFERENCE_FRAME_GAP_MS; // 超过此时间未收到有效视觉帧则重新稳定计时
constexpr uint32_t GRIPPER_SETTLE_MS = 700;

constexpr float CAMERA_INITIAL_SCALE_MM = 262.0f;
constexpr float CAMERA_ZERO_SCALE_MM = 20.0f;
constexpr float CAMERA_INSTALL_HEIGHT_MM = 282.0f;
constexpr float MATERIAL_TOP_HEIGHT_MM = 147.0f;
constexpr float CAMERA_IMAGE_HEIGHT_PX = 240.0f;
constexpr float ARM_ZERO_LENGTH = 1206.96826f; // M5转轴到手爪中心的距离，单位0.1 mm

constexpr float BASE_MIN_ANGLE = -1800.0f;
constexpr float BASE_MAX_ANGLE = 3450.0f;
constexpr float BASE_MAX_SPEED = ArmActionConfig::RawPick::M5_MAX_SPEED_PPS;   // [实机必调] M5最大脉冲速度；由1500提高50%
constexpr float BASE_ACCELERATION = ArmActionConfig::RawPick::M5_ACCELERATION_PPS2; // [实机必调] M5脉冲加速度；由750提高50%
constexpr float BASE_MOTOR_STEPS = 200.0f;
constexpr float BASE_MICROSTEPS = 16.0f;
constexpr float BASE_GEAR_RATIO = 5.0f;
constexpr float BASE_PULSES_PER_TENTH_DEGREE =
    BASE_MOTOR_STEPS * BASE_MICROSTEPS * BASE_GEAR_RATIO / 3600.0f;

constexpr uint8_t START_BUTTON_PIN = PB9;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint32_t START_DELAY_MS = 200; // [实机必调] 按下PB9后开始抓取前的等待时间
constexpr uint32_t POWER_STABILIZE_MS = 1000;

constexpr uint32_t SERIAL_BAUDRATE = 115200;
constexpr uint8_t TTL_RX_PIN = PA3;
constexpr uint8_t TTL_TX_PIN = PA2;
constexpr uint8_t SERVO_RX_PIN = PC7;
constexpr uint8_t SERVO_TX_PIN = PC6;
constexpr uint8_t CAMERA_RX_PIN = PE7;
constexpr uint8_t CAMERA_TX_PIN = PE8;
constexpr uint32_t CAMERA_STARTUP_MS = 100;
constexpr uint8_t VERTICAL_ID = 7;
constexpr uint8_t HORIZONTAL_ID = 6;
constexpr uint8_t GRIPPER_ID = 4;
constexpr uint8_t STORAGE_SERVO_ID = 5;

// 底盘电机保持零位目标并持续使能，使小车在机械臂测试期间锁止。
constexpr uint8_t CHASSIS_ENABLE_PIN = PE13;
constexpr uint8_t CHASSIS_DIR_PINS[4] = {PD6, PE9, PD14, PC3_C};
constexpr uint8_t CHASSIS_STEP_PINS[4] = {PD4, PE11, PD15, PA1};

// M5采用STEP/DIR控制，仅用于补偿视觉X方向误差。
constexpr uint8_t BASE_ENABLE_PIN = PE10;
constexpr uint8_t BASE_DIR_PIN = PE15;
constexpr uint8_t BASE_STEP_PIN = PB11;
} // 命名空间Config结束

namespace
{
constexpr float LEAD_SCREW_TENTH_MM_PER_REV = 120.0f;
constexpr float RACK_TENTH_MM_PER_REV =
    36.0f * static_cast<float>(M_PI) * 10.0f;
constexpr uint16_t MICROSTEPS = 16;
constexpr uint16_t MOTOR_STEPS_PER_REV = 200;

const ArmActionConfig::Motion *activeActionMotion = &ArmActionConfig::RawReset::MOTION;
float activeTimeCoefficient = 1.0f;
uint32_t placeReturnStartedAt = 0;

void setTimeCoefficient(float coefficient)
{
    activeTimeCoefficient = std::clamp(
        coefficient,
        Config::MIN_TIME_COEFFICIENT,
        Config::MAX_TIME_COEFFICIENT);
}

uint32_t phaseDelayMs(uint32_t baseMs)
{
    return std::max<uint32_t>(1, lroundf(baseMs * activeTimeCoefficient));
}

uint16_t phaseServoTimeMs(uint16_t baseMs)
{
    return static_cast<uint16_t>(std::min<uint32_t>(phaseDelayMs(baseMs), 60000));
}

uint16_t phaseVelocity(uint16_t baseVelocity)
{
    // 取消60000软件上限；仅保留16位协议字段边界，防止时间缩放后回绕。
    return static_cast<uint16_t>(std::clamp(
        lroundf(baseVelocity / activeTimeCoefficient), 1L,
        static_cast<long>(UINT16_MAX)));
}

uint8_t phaseAcceleration(uint16_t baseAcceleration)
{
    // 加速度是8位协议档位，超过255不能直接编码，必须避免截断回绕。
    const float scaled = baseAcceleration /
                         (activeTimeCoefficient * activeTimeCoefficient);
    return static_cast<uint8_t>(std::clamp(lroundf(scaled), 1L, 255L));
}

HardwareSerial ttlSerial(Config::TTL_RX_PIN, Config::TTL_TX_PIN);
HardwareSerial servoSerial(Config::SERVO_RX_PIN, Config::SERVO_TX_PIN);
HardwareSerial cameraSerial(Config::CAMERA_RX_PIN, Config::CAMERA_TX_PIN);

TTL_Protocol ttlProtocol(&ttlSerial, Config::SERIAL_BAUDRATE);
TTL_Stepper verticalStepper(Config::VERTICAL_ID, &ttlProtocol);
TTL_Stepper horizontalStepper(Config::HORIZONTAL_ID, &ttlProtocol);

FSUS_Protocol servoProtocol(&servoSerial, Config::SERIAL_BAUDRATE);
FSUS_Servo storageServo(Config::STORAGE_SERVO_ID, &servoProtocol);
FSUS_Servo gripperServo(Config::GRIPPER_ID, &servoProtocol);
FSGP_Gripper gripper(&gripperServo,
                     Config::GRIPPER_OPEN_ANGLE,
                     Config::GRIPPER_CLOSE_ANGLE,
                     Config::GRIPPER_OPEN_MAX_ANGLE);

class BaseAxis
{
public:
    BaseAxis()
        : stepper(AccelStepper::DRIVER,
                  Config::BASE_STEP_PIN,
                  Config::BASE_DIR_PIN)
    {
    }

    void initialize()
    {
        stepper.setEnablePin(Config::BASE_ENABLE_PIN);
        stepper.setPinsInverted(false, false, true);
        stepper.setMinPulseWidth(3);
        stepper.setMaxSpeed(activeActionMotion->m5MaxSpeed);
        stepper.setAcceleration(activeActionMotion->m5Acceleration);
        stepper.setCurrentPosition(0);
        stepper.enableOutputs();
        currentAngle = 0.0f;
    }

    void moveTo(float targetAngle)
    {
        startMoveTo(targetAngle);
        while (service())
        {
        }
    }

    void startMoveTo(float targetAngle)
    {
        stepper.setMaxSpeed(
            activeActionMotion->m5MaxSpeed / activeTimeCoefficient);
        stepper.setAcceleration(
            activeActionMotion->m5Acceleration /
                (activeTimeCoefficient * activeTimeCoefficient));
        targetAngle = std::clamp(targetAngle,
                                 Config::BASE_MIN_ANGLE,
                                 Config::BASE_MAX_ANGLE);
        const long targetPulses = lroundf(
            targetAngle * Config::BASE_PULSES_PER_TENTH_DEGREE);
        Serial.print("MOVE M5 target(0.1deg)=");
        Serial.println(targetAngle);
        stepper.moveTo(targetPulses);
    }

    bool service()
    {
        if (stepper.distanceToGo() == 0)
        {
            currentAngle = stepper.currentPosition() /
                           Config::BASE_PULSES_PER_TENTH_DEGREE;
            return false;
        }
        stepper.run();
        return true;
    }

    bool isRunning()
    {
        return stepper.distanceToGo() != 0;
    }

    float position() const
    {
        return currentAngle;
    }

private:
    AccelStepper stepper;
    float currentAngle = 0.0f;
};

BaseAxis baseAxis;

float horizontalCommandPosition = 0.0f;
float verticalCommandPosition = 0.0f;
bool pickupReferenceValid = false;
float pickupReferenceBaseAngle = 0.0f;
float pickupReferenceHorizontalPosition = 0.0f;
// 最终整车批处理时只在进入/离开功能区完整复位；独立ArmTest默认仍逐件复位。
bool preserveArmPoseBetweenMaterials = false;

struct VisionFrame
{
    int dx = 0;
    int dy = 0;
    uint8_t color = 0;
};

RawMaterialMemory::PickupMemory rawMaterialMemory;
RawMaterialPositioning::Positions rawMaterialPositions;
RawMaterialPositioning::PickupHistory rawPickupHistory;
RawMaterialTracking::Tracker rawMaterialTracker;
RawMaterialMemory::Site rawActivePickupSite = RawMaterialMemory::Site::Anchor;
void captureRawChassisReference();
void rememberRawPickupPose();

RawMaterialPositioning::Limits rawMaterialPositionLimits()
{
    return {Config::BASE_MIN_ANGLE, Config::BASE_MAX_ANGLE,
            Config::HORIZONTAL_MIN_POSITION, Config::HORIZONTAL_MAX_POSITION};
}

void publishRawMaterialMemory()
{
    if (!RawMaterialMemoryConfig::ENABLED || rawMaterialMemory.pickupPending()) return;
    const auto &memory = rawMaterialMemory.snapshot();
    Serial.print("RAW MEMORY previous/current/next=");
    Serial.print(memory.previous.color); Serial.print('/');
    Serial.print(memory.current.color); Serial.print('/'); Serial.println(memory.next.color);
}

void beginRawMaterialMemory(const uint8_t colors[3], bool preserveObservedColors = false)
{
    if (preserveObservedColors)
    {
        rawMaterialMemory.setBatchColors(colors);
        rawMaterialMemory.discardUnconfirmedObservation();
    }
    else rawMaterialMemory.reset(colors);
    rawMaterialPositions.reset();
    rawPickupHistory.reset();
    rawMaterialTracker.reset();
    captureRawChassisReference();
    publishRawMaterialMemory();
}

void observeRawMaterialMemory(const VisionFrame &frame)
{
    if (rawMaterialTracker.active()) return; // 完整三色的实时变换只写独立推算区。
    if (rawMaterialMemory.observe(frame.color, frame.dx, frame.dy, millis()))
        publishRawMaterialMemory();
}

RawMaterialMemory::Site selectedRawPickupSite(uint8_t expectedColor)
{
    return rawMaterialTracker.active() ? rawMaterialTracker.destination() : rawMaterialMemory.siteForColor(expectedColor);
}

void prepareRawTrackingVisit(RawMaterialMemory::Site site, uint8_t expectedColor)
{
    if (!RawMaterialPositionConfig::ENABLED || !RawMaterialPositionConfig::NeighborRetarget::ENABLED ||
        !RawMaterialMemoryConfig::ENABLED) return;
    if (rawMaterialTracker.seed(rawMaterialMemory.predictionSource(), expectedColor)) rawMaterialMemory.beginPickup();
    rawMaterialTracker.begin(site); // 移动和预伸长期间禁止更新相位。
}

RawMaterialTracking::Decision observeRawTracking(const VisionFrame &frame, uint8_t expectedColor)
{
    if (!RawMaterialPositionConfig::ENABLED || !RawMaterialPositionConfig::NeighborRetarget::ENABLED ||
        !RawMaterialMemoryConfig::ENABLED) return {};
    if (!rawMaterialTracker.active())
    {
        // 首件在现在位学习完整三色后才开始，首次固定参考本身不触发本流程。
        if (!rawMaterialTracker.seed(rawMaterialMemory.predictionSource(), expectedColor)) return {};
        rawMaterialMemory.beginPickup();
        rawMaterialTracker.begin(rawActivePickupSite);
        rawMaterialTracker.preextensionComplete();
    }
    return rawMaterialTracker.observe(frame.color, millis());
}

void confirmRawMaterialMemoryForGrip(uint8_t color)
{
    rawMaterialMemory.beginPickup();
    if (rawMaterialTracker.active() && rawMaterialMemory.confirmTrackedColor(rawActivePickupSite, color)) return;
    if (rawMaterialMemory.confirmColor(color)) publishRawMaterialMemory();
}

void markRawMaterialMemoryPicked(uint8_t color, uint8_t storageSlot)
{
    if (Config::BLACK_PICK_TEST) return;
    rememberRawPickupPose(); // 必须在颜色轮换及入盘改变机械臂姿态之前记录。
    if (rawMaterialMemory.markPicked(color, storageSlot)) publishRawMaterialMemory();
    rawMaterialTracker.reset();
}

class CameraReceiver
{
public:
    void start()
    {
        cameraSerial.begin(Config::SERIAL_BAUDRATE);
        const uint8_t resetCommand[4] = {0xAA, 0xFF, 0x00, 0xBB};
        cameraSerial.write(resetCommand, sizeof(resetCommand));
    }

    void initialize()
    {
        start();
        cameraSerial.flush();
        discard();
        delay(Config::CAMERA_STARTUP_MS);
    }

    void stop()
    {
        const uint8_t resetCommand[4] = {0xAA, 0xFF, 0x00, 0xBB};
        cameraSerial.write(resetCommand, sizeof(resetCommand));
        cameraSerial.flush();
        discard();
    }

    void discard()
    {
        while (cameraSerial.available())
        {
            cameraSerial.read();
        }
        count = 0;
    }

    bool poll(VisionFrame &frame)
    {
        while (cameraSerial.available())
        {
            if (consume(static_cast<uint8_t>(cameraSerial.read()), frame))
            {
                return true;
            }
        }
        return false;
    }

private:
    bool consume(uint8_t value, VisionFrame &frame)
    {
        if (value == 0xAA)
        {
            count = 0;
        }
        if (count < sizeof(packet))
        {
            packet[count++] = value;
        }
        if (count != sizeof(packet))
        {
            return false;
        }

        count = 0;
        if (packet[0] != 0xAA || packet[4] != 0xBB)
        {
            return false;
        }
        frame.dx = static_cast<int8_t>(packet[1]);
        frame.dy = static_cast<int8_t>(packet[2]);
        frame.color = packet[3];
        return true;
    }

    uint8_t packet[5] = {0};
    uint8_t count = 0;
};

CameraReceiver camera;

enum class TestState : uint8_t
{
    Waiting,
    Running,
    Passed,
    Failed
};

TestState testState = TestState::Waiting;
bool rawButton = HIGH;
bool stableButton = HIGH;
uint32_t buttonChangedAt = 0;

void initLockedMotor(AccelStepper &motor)
{
    motor.setMinPulseWidth(3);
    motor.setCurrentPosition(0);
    motor.moveTo(0);
    motor.enableOutputs();
}

void lockVehicleAndBase()
{
    pinMode(Config::CHASSIS_ENABLE_PIN, OUTPUT);
    digitalWrite(Config::CHASSIS_ENABLE_PIN, LOW);
    // 与整车共用同一组底盘对象和轮向/脉冲标定。
    initLockedMotor(stepper1);
    initLockedMotor(stepper2);
    initLockedMotor(stepper3);
    initLockedMotor(stepper4);

    pinMode(Config::BASE_STEP_PIN, OUTPUT);
    pinMode(Config::BASE_DIR_PIN, OUTPUT);
    pinMode(Config::BASE_ENABLE_PIN, OUTPUT);
    digitalWrite(Config::BASE_STEP_PIN, LOW);
    digitalWrite(Config::BASE_DIR_PIN, LOW);
    digitalWrite(Config::BASE_ENABLE_PIN, LOW);
}

void serviceLockedChassis()
{
    RunMotors();
}

bool startPressed()
{
    const bool sample = digitalRead(Config::START_BUTTON_PIN);
    if (sample != rawButton)
    {
        rawButton = sample;
        buttonChangedAt = millis();
    }
    if (millis() - buttonChangedAt < Config::BUTTON_DEBOUNCE_MS ||
        stableButton == rawButton)
    {
        return false;
    }
    stableButton = rawButton;
    return stableButton == LOW;
}

void clearTtlReceiveBuffer()
{
    while (ttlSerial.available())
    {
        ttlSerial.read();
    }
}

float horizontalMotionMaximum()
{
    return RawMaterialPositioning::horizontalMaximum(pickupReferenceValid, Config::HORIZONTAL_MAX_POSITION);
}

void moveHorizontal(float target, uint16_t velocity, uint16_t acceleration, uint32_t settleMs)
{
    target = std::clamp(target,
                        Config::HORIZONTAL_MIN_POSITION,
                        horizontalMotionMaximum());
    const bool negativeTarget = target < 0.0f;
    const uint8_t direction = negativeTarget
                                  ? static_cast<uint8_t>(Config::HORIZONTAL_POSITIVE_DIRECTION ^ 1U)
                                  : Config::HORIZONTAL_POSITIVE_DIRECTION;
    const uint32_t pulses = lroundf(
        fabsf(target) * MICROSTEPS * MOTOR_STEPS_PER_REV /
        RACK_TENTH_MM_PER_REV);

    Serial.print("MOVE ID6 target(0.1mm)/direction=");
    Serial.print(target);
    Serial.print('/');
    Serial.println(direction);
    clearTtlReceiveBuffer();
    ttlProtocol.Emm_V5_Pos_Control(Config::HORIZONTAL_ID,
                                   direction,
                                   phaseVelocity(velocity),
                                   phaseAcceleration(acceleration),
                                   pulses, true, false);
    ttlSerial.flush();
    delay(phaseDelayMs(settleMs));
    clearTtlReceiveBuffer();
    horizontalCommandPosition = target;
}

void moveHorizontal(float target)
{
    moveHorizontal(target, activeActionMotion->m6Velocity, activeActionMotion->m6Acceleration,
                   activeActionMotion->m6SettleMs);
}

void startHorizontalMove(float target)
{
    target = std::clamp(target,
                        Config::HORIZONTAL_MIN_POSITION,
                        horizontalMotionMaximum());
    const bool negativeTarget = target < 0.0f;
    const uint8_t direction = negativeTarget
                                  ? static_cast<uint8_t>(Config::HORIZONTAL_POSITIVE_DIRECTION ^ 1U)
                                  : Config::HORIZONTAL_POSITIVE_DIRECTION;
    const uint32_t pulses = lroundf(
        fabsf(target) * MICROSTEPS * MOTOR_STEPS_PER_REV /
        RACK_TENTH_MM_PER_REV);
    clearTtlReceiveBuffer();
    ttlProtocol.Emm_V5_Pos_Control(Config::HORIZONTAL_ID,
                                   direction,
                                   phaseVelocity(activeActionMotion->m6Velocity),
                                   phaseAcceleration(activeActionMotion->m6Acceleration),
                                   pulses, true, false);
    ttlSerial.flush();
    horizontalCommandPosition = target;
}

void startVerticalMove(float target, uint16_t velocity, uint16_t acceleration)
{
    target = std::max(target, 0.0f);
    const uint32_t pulses = lroundf(
        target * MICROSTEPS * MOTOR_STEPS_PER_REV /
        LEAD_SCREW_TENTH_MM_PER_REV);
    clearTtlReceiveBuffer();
    ttlProtocol.Emm_V5_Pos_Control(Config::VERTICAL_ID,
                                   Config::VERTICAL_POSITIVE_DIRECTION,
                                   phaseVelocity(velocity),
                                   phaseAcceleration(acceleration),
                                   pulses, true, false);
    ttlSerial.flush();
    verticalCommandPosition = target;
}

void moveVertical(float target, uint16_t velocity, uint16_t acceleration)
{
    target = std::max(target, 0.0f);
    const uint32_t pulses = lroundf(
        target * MICROSTEPS * MOTOR_STEPS_PER_REV /
        LEAD_SCREW_TENTH_MM_PER_REV);

    Serial.print("MOVE ID7 target(0.1mm)=");
    Serial.print(target);
    Serial.print(" velocity/acceleration=");
    Serial.print(velocity);
    Serial.print('/');
    Serial.println(acceleration);
    clearTtlReceiveBuffer();
    ttlProtocol.Emm_V5_Pos_Control(Config::VERTICAL_ID,
                                   Config::VERTICAL_POSITIVE_DIRECTION,
                                   phaseVelocity(velocity),
                                   phaseAcceleration(acceleration),
                                   pulses, true, false);
    ttlSerial.flush();
    delay(phaseDelayMs(activeActionMotion->m7SettleMs));
    clearTtlReceiveBuffer();
    verticalCommandPosition = target;
}

bool waitVerticalArrival()
{
    clearTtlReceiveBuffer();
    verticalStepper.onPos_state = false;
    verticalStepper.recDate_Clear();
    const uint32_t startedAt = millis();

    while (millis() - startedAt < Config::VERTICAL_ARRIVAL_TIMEOUT_MS)
    {
        verticalStepper.state_update();
        if (verticalStepper.onPos_state)
        {
            Serial.println("ID7: target height arrival confirmed");
            delay(phaseDelayMs(Config::PICK_HEIGHT_STABLE_MS));
            return true;
        }
        delay(2);
    }

    Serial.println("ID7 WARNING: no arrival reply, continue after fixed move wait");
    verticalStepper.recDate_Clear();
    delay(phaseDelayMs(Config::PICK_HEIGHT_STABLE_MS));
    return true;
}

void moveHorizontalBy(float deltaTenthMm)
{
    moveHorizontal(horizontalCommandPosition + deltaTenthMm);
}

float updateVisionScale(float currentHeightMm)
{
    const float cameraHeight =
        Config::CAMERA_INSTALL_HEIGHT_MM - currentHeightMm;
    const float deltaHeight = cameraHeight - Config::MATERIAL_TOP_HEIGHT_MM;
    return (((Config::CAMERA_INITIAL_SCALE_MM - Config::CAMERA_ZERO_SCALE_MM) /
                 Config::CAMERA_INSTALL_HEIGHT_MM * deltaHeight) +
            Config::CAMERA_ZERO_SCALE_MM) /
           Config::CAMERA_IMAGE_HEIGHT_PX;
}

void applyVisionCorrection(float moveXmm, float moveYmm)
{
    // 不限制单次视觉修正量；只在最终绝对目标处保留机械行程保护。
    const float tangentialCorrection =
        moveXmm * 10.0f * Config::VISION_X_GAIN *
        Config::BASE_DIRECTION_SIGN;
    const float radialCorrection =
        moveYmm * 10.0f * RawMaterialPositionConfig::Anchor::M6_VISION.gain *
        Config::HORIZONTAL_DIRECTION_SIGN;
    const float horizontalTarget = std::clamp(
        horizontalCommandPosition + radialCorrection,
        Config::HORIZONTAL_MIN_POSITION,
        horizontalMotionMaximum());
    const float armRadius = std::max(
        Config::ARM_ZERO_LENGTH + horizontalTarget, 1.0f);
    float angleCorrection =
        std::atan2(tangentialCorrection, armRadius) *
        (1800.0f / static_cast<float>(M_PI));

    baseAxis.moveTo(baseAxis.position() + angleCorrection);
    moveHorizontal(horizontalTarget);
    delay(phaseDelayMs(Config::VISION_SETTLE_MS));
}

void closeGripperAndWait(const ArmActionConfig::PickupGrip &settings, bool black)
{
    delay(settings.beforeCloseMs);
    Serial.println("PICKUP: command ID4 gripper close");
    const uint16_t closeTimeMs = black ? settings.close.timeMs : phaseServoTimeMs(settings.close.timeMs);
    gripper.setAngle(settings.close.angle, closeTimeMs, settings.close.powerMw);
    delay(black ? settings.afterCloseMs : phaseDelayMs(settings.afterCloseMs));
    Serial.println("PICKUP: ID4 close delay complete, lift immediately");
}

void openGripperForStorageRelease(const ArmActionConfig::TrayDropProfile &profile)
{
    delay(profile.beforeReleaseMs);
    Serial.print("STORAGE RELEASE: open gripper to angle=");
    Serial.println(profile.release.angle);
    gripper.setAngle(profile.release.angle, phaseServoTimeMs(profile.release.timeMs), profile.release.powerMw);
    delay(phaseDelayMs(profile.afterReleaseMs));
}

bool initializePickupHardware()
{
    Serial.println("INIT: wait for actuator power");
    delay(Config::POWER_STABILIZE_MS);

    // 将上电时的机械朝向定义为M5软件零点，启动时不执行固定角度旋转。
    baseAxis.initialize();

    ttlProtocol.init(&ttlSerial, Config::SERIAL_BAUDRATE);
    verticalStepper.init();
    horizontalStepper.init();
    verticalStepper.set(activeActionMotion->m7LiftVelocity,
                        phaseAcceleration(activeActionMotion->m7LiftAcceleration),
                        Config::VERTICAL_POSITIVE_DIRECTION,
                        LEAD_SCREW_TENTH_MM_PER_REV, MICROSTEPS);
    horizontalStepper.set(activeActionMotion->m6Velocity,
                          activeActionMotion->m6Acceleration,
                          Config::HORIZONTAL_POSITIVE_DIRECTION,
                          RACK_TENTH_MM_PER_REV, MICROSTEPS);

    ttlProtocol.Emm_V5_En_Control(Config::HORIZONTAL_ID, true, false);
    delay(100);
    ttlProtocol.Emm_V5_En_Control(Config::VERTICAL_ID, true, false);
    delay(100);
    ttlProtocol.Emm_V5_Reset_CurPos_To_Zero(Config::HORIZONTAL_ID);
    delay(50);
    ttlProtocol.Emm_V5_Reset_CurPos_To_Zero(Config::VERTICAL_ID);
    delay(100);
    horizontalCommandPosition = 0.0f;
    verticalCommandPosition = 0.0f;

    servoProtocol.init(&servoSerial, Config::SERIAL_BAUDRATE);
    storageServo.init();
    // 只检测夹爪舵机是否在线，不调用gripper.init()，避免进入功能区时自动张爪。
    gripperServo.init();
    if (!gripperServo.isOnline)
    {
        Serial.println("INIT ERROR: ID4 gripper servo is offline");
        return false;
    }
    storageServo.setSpeed(Config::STORAGE_SERVO_SPEED);
    gripper.setMaxPower(Config::GRIPPER_MAX_POWER_MW);
    Serial.print("INIT: storage servo ID5 angle(deg)=");
    Serial.println(Config::STORAGE_INITIAL_ANGLE);
    storageServo.setRawAngle(Config::STORAGE_INITIAL_ANGLE);
    delay(Config::STORAGE_SETTLE_MS);
    camera.initialize();
    Serial.println("INIT: complete; M5 visual compensation enabled");
    return true;
}

// 整车正式流程已经在启停区完成公共机械臂初始化，进入原料区时只绑定
// RawPickupRuntime自己的通信和软件状态。这里禁止重复使能、重新定义M6/M7
// 硬件零点或转动ID5储料盘，否则会破坏行驶期间一直保持的坐标基准。
bool preparePickupHardwareForFinalTask(bool initializeCamera = true)
{
    Serial.println("RAW PREPARE: bind controllers without hardware re-zero");

    // RawPickupRuntime与数字区当前仍各自持有一个M5驱动对象。每次进入原料区
    // 都将Raw对象的软件坐标同步为当前工作零位。initialize()只配置STEP/DIR
    // 并设置软件当前位置，不调用moveTo()，因此不会产生M5旋转脉冲。
    // RobotApp在调用本函数前已经确认离区复位完成。
    baseAxis.initialize();

    ttlProtocol.init(&ttlSerial, Config::SERIAL_BAUDRATE);
    verticalStepper.init();
    horizontalStepper.init();
    verticalStepper.set(activeActionMotion->m7LiftVelocity,
                        phaseAcceleration(activeActionMotion->m7LiftAcceleration),
                        Config::VERTICAL_POSITIVE_DIRECTION,
                        LEAD_SCREW_TENTH_MM_PER_REV, MICROSTEPS);
    horizontalStepper.set(activeActionMotion->m6Velocity,
                          activeActionMotion->m6Acceleration,
                          Config::HORIZONTAL_POSITIVE_DIRECTION,
                          RACK_TENTH_MM_PER_REV, MICROSTEPS);

    // 到达原料区前RobotApp必须等待异步复位完成，因此仅同步软件坐标，
    // 不再向ID6/ID7发送使能或当前位置清零命令。
    horizontalCommandPosition = Config::HORIZONTAL_RESET_POSITION;
    verticalCommandPosition = Config::VERTICAL_HIGH_POSITION;

    // 数字区与原料区共用物理串口，但使用不同协议对象；切换任务时需重新绑定。
    // init()只读取舵机状态，不发送角度运动命令。
    servoProtocol.init(&servoSerial, Config::SERIAL_BAUDRATE);
    storageServo.init();
    gripperServo.init();
    if (!gripperServo.isOnline)
    {
        Serial.println("RAW PREPARE ERROR: ID4 gripper servo is offline");
        return false;
    }
    storageServo.setSpeed(Config::STORAGE_SERVO_SPEED);
    gripper.setMaxPower(Config::GRIPPER_MAX_POWER_MW);

    if (initializeCamera)
    {
        camera.initialize();
    }
    Serial.println("RAW PREPARE: complete; keep current ID5 angle and hardware zeros");
    return true;
}

struct StoragePlacementPose
{
    float trayAngle;
    float m5Angle;
    float m6Position;
};

StoragePlacementPose storagePlacementPose(uint8_t slotNumber, bool black)
{
    namespace Place = Config::StoragePlace;
    namespace BlackTray = BlackMaterialConfig::Tray;
    if (black) return {BlackTray::ID5_ANGLE_DEG, BlackTray::M5_ANGLE_TENTH_DEG, BlackTray::M6_POSITION_TENTH_MM};
    const uint8_t index = slotNumber - 1;
    return {Place::ID5_SLOT_ANGLES_DEG[index], Place::M5_SLOT_ANGLES_TENTH_DEG[index],
            Place::M6_SLOT_POSITIONS_TENTH_MM[index]};
}

// 储料盘或M5转动前的统一防干涉时序：
// 1. M7先升到高位；2. M6完全收回；3. 调用方才允许转动ID5储料盘和M5底座。
void prepareArmForStorageRotation(bool black)
{
    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        moveVertical(Config::VERTICAL_HIGH_POSITION,
                     activeActionMotion->m7LiftVelocity,
                     activeActionMotion->m7LiftAcceleration);
    }
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION,
            black ? BlackMaterialConfig::Tray::M6_RETRACT_VELOCITY : Config::StoragePlace::M6_RETRACT_VELOCITY,
            black ? BlackMaterialConfig::Tray::M6_RETRACT_ACCELERATION : Config::StoragePlace::M6_RETRACT_ACCELERATION,
            black ? BlackMaterialConfig::Tray::M6_RETRACT_SETTLE_MS : Config::StoragePlace::M6_RETRACT_SETTLE_MS);
    }
    Serial.println("STORAGE ROTATION SAFE: ID7 high, M6 retracted");
}

void moveStorageTrayForPlacement(float trayAngle, uint16_t traySpeed)
{
    storageServo.setSpeed(traySpeed);
    storageServo.setRawAngle(trayAngle);
    storageServo.wait();
}

void placeMaterialOnStorageSlot(uint8_t slotNumber, bool black, bool storageSlotPrepared)
{
    const auto &profile = black ? BlackMaterialConfig::TRAY_DROP : Config::TRAY_DROP;
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        *profile.motion);
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    const auto pose = storagePlacementPose(slotNumber, black);
    Serial.print("PLACE: StorageTest flow, slot ");
    Serial.println(slotNumber);
    Serial.print("PLACE COORDINATE M5(0.1deg)/M6(0.1mm)=");
    Serial.print(pose.m5Angle);
    Serial.print('/');
    Serial.println(pose.m6Position);

    // M7在高位、M6收回后，先让M5到达入盘角。首件在这里转盘对槽。
    prepareArmForStorageRotation(black);
    baseAxis.moveTo(pose.m5Angle);

    if (!storageSlotPrepared || !storageServo.isStop())
    {
        moveStorageTrayForPlacement(pose.trayAngle, profile.traySpeed);
    }
    // StorageTest放料到达深度后直接松爪，不增加取料停稳等待。
    if (fabsf(pose.m6Position - horizontalCommandPosition) > 0.5f)
    {
        moveHorizontal(pose.m6Position);
    }
    moveVertical(profile.depth, profile.velocity, profile.acceleration);
    Serial.println("PLACE: release material");
    openGripperForStorageRelease(profile);

    // 连续批处理先抬升M7，后续由下一件准备或离场流程接续复位。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    if (!preserveArmPoseBetweenMaterials &&
        fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    if (!preserveArmPoseBetweenMaterials && fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.moveTo(0.0f);
    }
    Serial.println(preserveArmPoseBetweenMaterials
                       ? "PLACE: ID7 high; ready for arm reset"
                       : "PLACE: arm reset complete, ID7 high, M6=0, M5=0");
}

const char *colorName(uint8_t color)
{
    switch (color)
    {
    case Red:
        return "Red";
    case Yellow:
        return "Yellow";
    case Blue:
        return "Blue";
    case Green:
        return "Green";
    case Black:
        return "Black";
    case LightBlue:
        return "LightBlue";
    default:
        return "Unknown";
    }
}

void openRawPickGripper(const ArmActionConfig::GripperCommand &command)
{
    gripper.status = FSGP_STATUS_OPEN;
    gripper.setAngle(command.angle, command.timeMs, command.powerMw);
}

#include "RawMaterialPositionRuntimeImpl.h"

constexpr float rawVerticalPickPosition(RawMaterialMemory::Site site, bool black)
{
    if (black) return BlackPickupTestConfig::M7_PICK_POSITION_TENTH_MM;
    using RawMaterialMemory::Site;
    if (site == Site::Previous) return ArmActionConfig::RawPick::M7_PICK_PREVIOUS_POSITION_TENTH_MM;
    if (site == Site::Next) return ArmActionConfig::RawPick::M7_PICK_NEXT_POSITION_TENTH_MM;
    return ArmActionConfig::RawPick::M7_PICK_POSITION_TENTH_MM;
}

bool pickRecognizedMaterialAtPose(uint8_t expectedColor,
                            uint8_t storageSlotNumber,
                            bool keepPreparedGripperAngle,
                            bool storageSlotPrepared)
{
    const bool black = expectedColor == Black;
    const auto &grip = black ? Config::BLACK_RAW_GRIP : Config::RAW_GRIP;
    const uint16_t pickVelocity = black ? BlackMaterialConfig::RawPick::M7_PICK_VELOCITY : Config::M7_PICK_VELOCITY;
    const uint16_t pickAcceleration = black ? BlackMaterialConfig::RawPick::M7_PICK_ACCELERATION : Config::M7_PICK_ACCELERATION;
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        black ? BlackMaterialConfig::RawPick::MOTION : ArmActionConfig::RawPick::MOTION);
    setTimeCoefficient(activeActionMotion->timeCoefficient);
    rawMaterialTracker.reset();
    bool usePickupReference = pickupReferenceValid;
    // 从前往取料位置开始冻结可见数字，期间的观测和换位只更新内部工作状态。
    if (usePickupReference) rawMaterialMemory.beginPickup();
    const uint32_t pickupPhaseStartedAt = millis();
    uint8_t state = 0x00;
    uint32_t detectedAt = 0;
    bool referenceStabilityStarted = false;
    int referenceAnchorDx = 0;
    int referenceAnchorDy = 0;
    uint32_t referenceStabilityStartedAt = 0;
    uint32_t referenceLastFrameAt = 0;
    const auto &anchorM6Vision = RawMaterialPositionConfig::Anchor::M6_VISION;
    RawMaterialPositioning::CorrectionInterval m6Correction, distantCorrection;
    uint32_t searchStartedAt = millis();
    RawMaterialChassisAssist::InwardCorrection inwardCorrection;
    bool repeatingAnchor = false;

    const auto pickRememberedNeighbor = [&]() -> RawNeighborResult
    {
        const auto result = recognizeRawNeighbor(expectedColor);
        if (result == RawNeighborResult::Retarget)
        {
            usePickupReference = true; // 首件建好参考后也只复用，不能回到首次学习流程。
            state = 0x10;
            return result;
        }
        if (result != RawNeighborResult::Ready) return result;
        Serial.println("RAW SITE: target recognized, lower to site pickup depth");
        confirmRawMaterialMemoryForGrip(expectedColor);
        moveVertical(rawVerticalPickPosition(rawActivePickupSite, black), pickVelocity, pickAcceleration);
        if (!waitVerticalArrival()) return RawNeighborResult::Failed;
        closeGripperAndWait(grip, black);
        markRawMaterialMemoryPicked(expectedColor, storageSlotNumber);
        state = 0x33;
        searchStartedAt = millis(); // 邻位独立识别完成后，保证原入盘阶段可正常执行。
        return RawNeighborResult::Ready;
    };

    camera.discard();
    while (Config::MATERIAL_SEARCH_TIMEOUT_MS == 0 ||
           millis() - searchStartedAt < Config::MATERIAL_SEARCH_TIMEOUT_MS)
    {
        switch (state)
        {
        case 0x00:
        {
            Serial.println("STATE 0x00: prepare pickup pose");
            // 所有识别和M5/M6对准都在M7最高位进行；只有确认目标颜色后才下降。
            if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
            {
                moveVertical(Config::VERTICAL_HIGH_POSITION,
                             activeActionMotion->m7LiftVelocity,
                             activeActionMotion->m7LiftAcceleration);
                if (!waitVerticalArrival())
                {
                    return false;
                }
            }
            if (keepPreparedGripperAngle)
            {
                // 第二轮首件已在进入原料区时张到-90度，此处保持该角度。
                Serial.println("SECOND RAW FIRST PICK: keep ID4 at -90 deg");
            }
            else
            {
                openRawPickGripper(grip.open);
                const uint32_t settleMs = black ? grip.openSettleMs : phaseDelayMs(grip.openSettleMs);
                if (!Config::BLACK_PICK_TEST && !usePickupReference && RawMaterialMemoryConfig::ENABLED)
                {
                    const uint32_t openedAt = millis();
                    while (millis() - openedAt < settleMs)
                    {
                        VisionFrame frame;
                        if (camera.poll(frame)) observeRawMaterialMemory(frame);
                        delay(1);
                    }
                }
                else delay(settleMs);
            }
            if (!usePickupReference)
            {
                moveHorizontal(Config::HORIZONTAL_INITIAL_POSITION);
            }
            camera.discard();
            // 保持最高位识别并建立参考；不发送中间高度下降命令。
            state = usePickupReference ? 0x10 : 0x18;
            break;
        }

        case 0x10:
        {
            // 参考位已锁定。单点模式回原参考位等待目标色。
            usePickupReference = true;
            if (RawMaterialPositionConfig::ENABLED)
            {
                const auto neighbor = pickRememberedNeighbor();
                if (neighbor == RawNeighborResult::Ready || neighbor == RawNeighborResult::Retarget) break;
                if (neighbor == RawNeighborResult::Failed) return false;
            }
            rawActivePickupSite = RawMaterialMemory::Site::Anchor;
            repeatingAnchor = rawPickupHistory.sameSite(RawMaterialMemory::Site::Anchor);
            inwardCorrection = RawMaterialChassisAssist::InwardCorrection{};
            m6Correction = RawMaterialPositioning::CorrectionInterval{};
            const auto fixedAnchor = rawMaterialPositions.get(RawMaterialMemory::Site::Anchor);
            if (!fixedAnchor.locked) return false;
            const auto anchorTarget = RawMaterialPositionConfig::ENABLED
                ? rawPickupHistory.reuse(RawMaterialMemory::Site::Anchor, fixedAnchor)
                : fixedAnchor;
            if (RawMaterialPositionConfig::ENABLED)
            {
                prepareRawTrackingVisit(RawMaterialMemory::Site::Anchor, expectedColor);
                if (!moveRawChassisAssistTo(anchorTarget.chassisApproachMm)) return false;
            }
            Serial.println("RAW SITE: restore fixed anchor pose; analyze fresh colors after arrival");
            baseAxis.moveTo(anchorTarget.pose.m5);
            moveHorizontal(anchorTarget.pose.m6);
            camera.discard();
            if (RawMaterialPositionConfig::ENABLED)
            {
                focusRawMaterialSite(RawMaterialMemory::Site::Anchor);
                rawMaterialTracker.preextensionComplete();
            }
            state = RawMaterialPositionConfig::ENABLED ? 0x18 : 0x24;
            break;
        }

        case 0x18:
        {
            VisionFrame frame;
            if (!camera.poll(frame))
            {
                if (!usePickupReference && referenceStabilityStarted &&
                    millis() - referenceLastFrameAt > Config::REFERENCE_FRAME_GAP_MS)
                {
                    referenceStabilityStarted = false;
                    Serial.println("HIGH POSITION: frame gap, restart stability timer");
                }
                break;
            }
            if (Config::BLACK_PICK_TEST && frame.color != expectedColor)
            {
                referenceStabilityStarted = false;
                break;
            }
            const auto inward = !RawMaterialPositionConfig::ENABLED || repeatingAnchor
                ? RawMaterialChassisAssist::Decision::None :
                correctRawM6Inward(inwardCorrection, m6Correction, anchorM6Vision,
                                   frame.color, pickupReferenceValid ? expectedColor : frame.color,
                                   frame.dy, Config::HORIZONTAL_DIRECTION_SIGN);
            if (inward != RawMaterialChassisAssist::Decision::None)
            {
                referenceStabilityStarted = false;
                break;
            }
            // 记忆先读取所有颜色，不能被后面的“仅接受任务目标色”过滤掉。
            // 默认只更新记忆；启用邻位功能后才按记忆选择另一个识别位置。
            observeRawMaterialMemory(frame);
            const auto tracking = usePickupReference ? observeRawTracking(frame, expectedColor) : RawMaterialTracking::Decision{};
            if (tracking.action == RawMaterialTracking::Action::Move)
            {
                usePickupReference = true; state = 0x10; break;
            }
            if (tracking.action == RawMaterialTracking::Action::Confirming ||
                tracking.action == RawMaterialTracking::Action::WaitHere) break;
            if (RawMaterialPositionConfig::ENABLED && pickupReferenceValid &&
                RawMaterialPositioning::neighborSite(selectedRawPickupSite(expectedColor)) &&
                !(frame.color == expectedColor && RawMaterialPositioning::centered(
                    frame.dx, frame.dy, Config::PICK_COLOR_CENTER_RADIUS_PX, false)))
            {
                state = 0x10;
                break;
            }
            if (!isMaterialColor(frame.color) ||
                (usePickupReference && frame.color != expectedColor))
            {
                break;
            }
            if (detectedAt == 0)
            {
                detectedAt = millis();
            }
            referenceLastFrameAt = millis();

            const float scale = updateVisionScale(
                verticalCommandPosition / 10.0f);
            const float moveXmm = frame.dx * scale;
            const float moveYmm = frame.dy * scale;
            const float centerDistancePx = sqrtf(
                static_cast<float>(frame.dx * frame.dx + frame.dy * frame.dy));
            if (!usePickupReference &&
                centerDistancePx > Config::REFERENCE_DISTANT_RADIUS_PX)
            {
                referenceStabilityStarted = false;
                const uint32_t now = millis();
                if (m6Correction.ready(now, anchorM6Vision.correctionIntervalMs) &&
                    distantCorrection.ready(now, RawMaterialPositionConfig::Anchor::M6_DISTANT_CORRECTION_INTERVAL_MS))
                {
                    Serial.print("HIGH POSITION: timed distant correction, radius(px)=");
                    Serial.println(centerDistancePx);
                    applyVisionCorrection(moveXmm, moveYmm);
                    camera.discard();
                    const uint32_t completedAt = millis();
                    m6Correction.completed(completedAt);
                    distantCorrection.completed(completedAt);
                }
                break;
            }
            Serial.print("HIGH POSITION: color arrived: ");
            Serial.print(colorName(frame.color));
            Serial.print("; vision X/Y(mm)=");
            Serial.print(moveXmm);
            Serial.print('/');
            Serial.println(moveYmm);
            if (!usePickupReference)
            {
                if (centerDistancePx > Config::REFERENCE_CENTER_RADIUS_PX)
                {
                    referenceStabilityStarted = false;
                    if (!m6Correction.ready(millis(), anchorM6Vision.correctionIntervalMs)) break;
                    Serial.print("HIGH POSITION: center distance(px)=");
                    Serial.print(centerDistancePx);
                    Serial.println("; correct M5/ID6 and restart stability timer");
                    applyVisionCorrection(moveXmm, moveYmm);
                    m6Correction.completed(millis());
                    camera.discard();
                    break;
                }

                if (!referenceStabilityStarted)
                {
                    referenceStabilityStarted = true;
                    referenceAnchorDx = frame.dx;
                    referenceAnchorDy = frame.dy;
                    referenceStabilityStartedAt = millis();
                    Serial.println("HIGH POSITION: centered; start stability timer");
                    break;
                }

                const float stabilityDeltaPx = sqrtf(
                    static_cast<float>((frame.dx - referenceAnchorDx) *
                                           (frame.dx - referenceAnchorDx) +
                                       (frame.dy - referenceAnchorDy) *
                                           (frame.dy - referenceAnchorDy)));
                if (stabilityDeltaPx > Config::REFERENCE_STABILITY_DELTA_PX)
                {
                    referenceAnchorDx = frame.dx;
                    referenceAnchorDy = frame.dy;
                    referenceStabilityStartedAt = millis();
                    Serial.print("HIGH POSITION: center changed(px)=");
                    Serial.print(stabilityDeltaPx);
                    Serial.println("; restart stability timer");
                    break;
                }

                if (millis() - referenceStabilityStartedAt <
                    Config::REFERENCE_STABLE_TIME_MS)
                {
                    break;
                }

                pickupReferenceBaseAngle = baseAxis.position();
                pickupReferenceHorizontalPosition = horizontalCommandPosition;
                pickupReferenceValid = true;
                rawMaterialPositions.lock(RawMaterialMemory::Site::Anchor,
                    {pickupReferenceBaseAngle, pickupReferenceHorizontalPosition}, rawMaterialPositionLimits(),
                    false, rawChassisAssist.distance());
                if (rawMaterialMemory.fixReference(frame.color, pickupReferenceBaseAngle,
                                                   pickupReferenceHorizontalPosition))
                    publishRawMaterialMemory();
                Serial.print("PICKUP REFERENCE SAVED AT HIGH POSITION: M5(0.1deg)=");
                Serial.print(pickupReferenceBaseAngle);
                Serial.print(", ID6(0.1mm)=");
                Serial.println(pickupReferenceHorizontalPosition);
                Serial.print("REFERENCE FIXED AT HIGH POSITION: wait required color ");
                Serial.println(colorName(expectedColor));
                camera.discard();
                state = 0x24;
                break;
            }
            else
            {
                if (centerDistancePx > Config::PICK_COLOR_CENTER_RADIUS_PX)
                {
                    break;
                }
                Serial.println("HIGH POSITION: color arrived; keep first material coordinate");
            }

            if (!pickupReferenceValid)
            {
                Serial.println("PICK ERROR: reference coordinate is not fixed; block final descent");
                return false;
            }
            Serial.println("HIGH POSITION: lower to final pickup depth");
            confirmRawMaterialMemoryForGrip(expectedColor);
            moveVertical(rawVerticalPickPosition(rawActivePickupSite, black), pickVelocity, pickAcceleration);
            if (!waitVerticalArrival())
            {
                return false;
            }
            Serial.println("TARGET READY: close ID4 gripper without a second low-position wait");
            closeGripperAndWait(grip, black);
            markRawMaterialMemoryPicked(expectedColor, storageSlotNumber);
            Serial.print("DETECTION TO GRIP(ms)=");
            Serial.println(millis() - detectedAt);
            state = 0x33;
            break;
        }

        case 0x24:
        {
            VisionFrame frame;
            if (!camera.poll(frame) || (Config::BLACK_PICK_TEST && frame.color != expectedColor))
            {
                break;
            }
            const auto inward = !RawMaterialPositionConfig::ENABLED || repeatingAnchor
                ? RawMaterialChassisAssist::Decision::None :
                correctRawM6Inward(inwardCorrection, m6Correction, anchorM6Vision,
                                   frame.color, expectedColor, frame.dy, Config::HORIZONTAL_DIRECTION_SIGN);
            if (inward != RawMaterialChassisAssist::Decision::None)
            {
                break;
            }
            observeRawMaterialMemory(frame);
            const auto tracking = observeRawTracking(frame, expectedColor);
            if (tracking.action == RawMaterialTracking::Action::Move)
            {
                usePickupReference = true; state = 0x10; break;
            }
            if (tracking.action == RawMaterialTracking::Action::Confirming ||
                tracking.action == RawMaterialTracking::Action::WaitHere) break;
            if (RawMaterialPositionConfig::ENABLED &&
                RawMaterialPositioning::neighborSite(selectedRawPickupSite(expectedColor)) &&
                !(frame.color == expectedColor && RawMaterialPositioning::centered(
                    frame.dx, frame.dy, Config::PICK_COLOR_CENTER_RADIUS_PX, false)))
            {
                state = 0x10;
                break;
            }
            if (frame.color != expectedColor)
            {
                break;
            }
            const float centerDistancePx = sqrtf(
                static_cast<float>(frame.dx * frame.dx + frame.dy * frame.dy));
            if (centerDistancePx > Config::PICK_COLOR_CENTER_RADIUS_PX)
            {
                break;
            }
            if (detectedAt == 0) detectedAt = millis();
            Serial.print("PICKUP: required color arrived: ");
            Serial.println(colorName(expectedColor));
            confirmRawMaterialMemoryForGrip(expectedColor);
            const float pickupDepth = rawVerticalPickPosition(rawActivePickupSite, black);
            if (fabsf(verticalCommandPosition - pickupDepth) > 0.5f)
            {
                Serial.println("TARGET READY: lower to final pickup depth and grip");
                moveVertical(pickupDepth, pickVelocity, pickAcceleration);
                if (!waitVerticalArrival())
                {
                    return false;
                }
            }
            closeGripperAndWait(grip, black);
            markRawMaterialMemoryPicked(expectedColor, storageSlotNumber);
            Serial.print("DETECTION TO GRIP(ms)=");
            Serial.println(millis() - detectedAt);
            state = 0x33;
            break;
        }

        case 0x33:
            Serial.println("STATE 0x33: lift material using pickup time coefficient");
            camera.discard();
            moveVertical(Config::VERTICAL_HIGH_POSITION,
                         activeActionMotion->m7LiftVelocity,
                         activeActionMotion->m7LiftAcceleration);
            Serial.print("PICKUP PHASE(ms, including lift)=");
            Serial.println(millis() - pickupPhaseStartedAt);

            if (!waitVerticalArrival()) return false;

            setTimeCoefficient(black ? BlackMaterialConfig::Tray::TIME_COEFFICIENT
                                     : Config::PLACE_RETURN_TIME_COEFFICIENT);
            placeReturnStartedAt = millis();
            Serial.print("STATE 0x33: place material on storage slot ");
            Serial.println(storageSlotNumber);
            Serial.println("STATE 0x33: short hold at high position");
            delay(phaseDelayMs(black ? BlackMaterialConfig::Tray::POST_PICK_HIGH_HOLD_MS
                                    : Config::StoragePlace::POST_PICK_HIGH_HOLD_MS));
            placeMaterialOnStorageSlot(storageSlotNumber, black, storageSlotPrepared);
            return true;

        default:
            return false;
        }
        serviceLockedChassis();
        delay(1);
    }

    Serial.print("PICK ERROR: timeout waiting for expected color ");
    Serial.print(colorName(expectedColor));
    Serial.print('(');
    Serial.print(expectedColor);
    Serial.println("); lift to high position");
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    return false;
}

void prepareNextMaterialPickup(uint8_t previousColor, uint8_t nextColor, uint8_t nextSlot)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::RawReset::MOTION);
    prepareArmForStorageRotation(previousColor == Black);
    waitVerticalArrival();
    baseAxis.moveTo(ArmConfig::M5_WORK_ANGLE);

    const bool nextIsBlack = nextColor == Black;
    const auto &profile = nextIsBlack ? BlackMaterialConfig::TRAY_DROP : Config::TRAY_DROP;
    const auto nextPose = storagePlacementPose(nextSlot, nextIsBlack);
    Serial.print("NEXT MATERIAL: arm at zero, rotate ID5 to slot ");
    Serial.println(nextSlot);
    moveStorageTrayForPlacement(nextPose.trayAngle, profile.traySpeed);

    camera.discard();
    if (placeReturnStartedAt != 0)
    {
        Serial.print("PLACE+RETURN PHASE(ms)=");
        Serial.println(millis() - placeReturnStartedAt);
        placeReturnStartedAt = 0;
    }
}

void resetForNextPickup()
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::RawReset::MOTION);
    setTimeCoefficient(Config::PLACE_RETURN_TIME_COEFFICIENT);
    Serial.println("RESET: return arm to next-pick pose");
    camera.stop();
    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        moveVertical(Config::VERTICAL_HIGH_POSITION,
                     activeActionMotion->m7LiftVelocity,
                     activeActionMotion->m7LiftAcceleration);
    }
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.moveTo(0.0f);
    }

    storageServo.setRawAngle(Config::STORAGE_INITIAL_ANGLE);
    delay(phaseDelayMs(Config::STORAGE_SETTLE_MS));
    gripper.openMax();
    delay(phaseDelayMs(Config::GRIPPER_SETTLE_MS));

    digitalWrite(Config::CHASSIS_ENABLE_PIN, LOW);
    digitalWrite(Config::BASE_ENABLE_PIN, LOW);
    if (placeReturnStartedAt != 0)
    {
        Serial.print("PLACE+RETURN PHASE(ms)=");
        Serial.println(millis() - placeReturnStartedAt);
        placeReturnStartedAt = 0;
    }
    Serial.println("RESET: complete, release and press PB9 for next pickup");
}

// 成功入盘后保留底盘位置，由下一目标决定去哪个已存坐标；失败时退回基准。
bool pickRecognizedMaterial(uint8_t expectedColor, uint8_t storageSlotNumber,
                            bool keepPreparedGripperAngle = false,
                            bool storageSlotPrepared = false)
{
    const bool picked = pickRecognizedMaterialAtPose(expectedColor, storageSlotNumber,
                                                    keepPreparedGripperAngle, storageSlotPrepared);
    // 已闭爪时markPicked已经提交；中途失败则恢复抓取前的完整记忆。
    rawMaterialMemory.cancelPickup();
    if (!picked) { rawPickupHistory.reset(); moveRawChassisAssistTo(0.0f); }
    return picked;
}

void runOnce()
{
    constexpr auto &colors = RawPickupTestConfig::PICK_COLOR_SEQUENCE;
    static_assert(sizeof(colors) / sizeof(colors[0]) == Config::STORAGE_SLOT_COUNT,
                  "Set one ArmTest color for each storage slot");
    testState = TestState::Running;
    Serial.println(Config::BLACK_PICK_TEST ? "START: single black pickup, target ASCII X"
                                         : "START: configured raw pickup batch");
    delay(Config::START_DELAY_MS);

    if (!initializePickupHardware())
    {
        testState = TestState::Failed;
        Serial.println("RESULT: FAIL - hardware initialization");
        return;
    }

    if (!moveRawChassisAssistTo(0.0f))
    {
        testState = TestState::Failed;
        return;
    }
    pickupReferenceValid = false;
    pickupReferenceBaseAngle = 0.0f;
    pickupReferenceHorizontalPosition = 0.0f;
    if constexpr (Config::BLACK_PICK_TEST)
    {
        beginRawMaterialMemory(nullptr);
        const bool placed = pickRecognizedMaterial(Black, TaskPlanner::BLACK_STORAGE_SLOT);
        camera.stop();
        testState = placed ? TestState::Passed : TestState::Failed;
        Serial.print(placed ? "RESULT: PASS - black material placed in storage slot "
                            : "RESULT: FAIL - black pickup for storage slot ");
        Serial.println(TaskPlanner::BLACK_STORAGE_SLOT);
        return;
    }

    beginRawMaterialMemory(colors);
    preserveArmPoseBetweenMaterials = true;

    bool pickupPassed = true;
    uint8_t slots[Config::STORAGE_SLOT_COUNT];
    TaskPlanner::assignStorageSlots(colors, slots);
    for (uint8_t item = 0; item < Config::STORAGE_SLOT_COUNT; ++item)
    {
        const uint8_t expectedColor = colors[item];
        const uint8_t slot = slots[item];
        const bool storageSlotPrepared = item > 0;
        if (storageSlotPrepared)
        {
            prepareNextMaterialPickup(colors[item - 1], expectedColor, slot);
        }
        Serial.print("BATCH PICK: ");
        Serial.print(colorName(expectedColor));
        Serial.print('(');
        Serial.print(expectedColor);
        Serial.print(") -> storage slot ");
        Serial.println(slot);
        if (!pickRecognizedMaterial(expectedColor, slot, false, storageSlotPrepared))
        {
            pickupPassed = false;
            break;
        }
    }

    // 整批结束才返回原停车点，离区及下一批始终沿用原地图基准。
    const bool chassisRestored = moveRawChassisAssistTo(0.0f);
    preserveArmPoseBetweenMaterials = false;
    pickupPassed = pickupPassed && chassisRestored;
    if (pickupPassed)
    {
        testState = TestState::Passed;
        Serial.println("RESULT: PASS - 3 materials placed on storage slots 1/2/3");
    }
    else
    {
        testState = TestState::Failed;
        Serial.println("RESULT: FAIL - camera or pickup state machine");
    }

    resetForNextPickup();
    testState = TestState::Waiting;
}
} // 匿名命名空间结束

#ifndef ARMTEST_SETUP_NAME
#define ARMTEST_SETUP_NAME setup
#endif
#ifndef ARMTEST_LOOP_NAME
#define ARMTEST_LOOP_NAME loop
#endif

void ARMTEST_SETUP_NAME()
{
    Serial.begin(Config::SERIAL_BAUDRATE);
    pinMode(Config::START_BUTTON_PIN, INPUT_PULLUP);
    rawButton = stableButton = digitalRead(Config::START_BUTTON_PIN);
    buttonChangedAt = millis();
    lockVehicleAndBase();
    CurrentRad = RawMaterialChassisAssistConfig::ARMTEST_HEADING_RAD;

    delay(200);
    Serial.println();
    Serial.println(Config::BLACK_PICK_TEST ? "=== BLACKPICKTEST: RAW PICKUP ==="
                                         : "=== ARMTEST: VISUAL PICK DEBUG ===");
    Serial.println("Before PB9: M6 at zero, M7 high, M5 at raw pickup zero.");
    if constexpr (Config::BLACK_PICK_TEST)
    {
        Serial.print("Press PB9 once: pick ASCII X and place into storage slot ");
        Serial.println(TaskPlanner::BLACK_STORAGE_SLOT);
    }
    else
    {
        Serial.println("PB9 picks 3 recognized materials into storage slots 1/2/3.");
        Serial.println(RawMaterialPositionConfig::ENABLED
                           ? "Neighbor pickup: chassis may assist at M6 limit; use configured raw work heading."
                           : "Fixed pickup: reset to the first reference pose and wait for each target color.");
    }
}

void ARMTEST_LOOP_NAME()
{
    serviceLockedChassis();
    if (testState == TestState::Waiting && startPressed())
    {
        runOnce();
    }
    delay(1);
}
