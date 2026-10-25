#include <Arduino.h>

#include <algorithm>
#include <cmath>

#include <AccelStepper.h>
#include <FashionStar_SmartGripper.h>
#include <FashionStar_UartServo.h>
#include "ArmConfig.h"
#include "TTL_STEPPER.h"

namespace Config
{
// -------------------- 直接复制自ArmTest的放料参数 --------------------
constexpr int GRIPPER_OPEN_ANGLE = -30;
constexpr int GRIPPER_CLOSE_ANGLE = 48;
constexpr int GRIPPER_OPEN_MAX_ANGLE = -80;
constexpr int STORAGE_RELEASE_ANGLE =
    ArmActionConfig::StoragePlaceTest::GRIPPER_RELEASE_ANGLE_DEG;
constexpr uint16_t GRIPPER_MAX_POWER_MW = 400;
constexpr uint16_t GRIPPER_CLOSE_TIME_MS = 300;
constexpr uint32_t GRIPPER_TO_MOVE_DELAY_MS = 90;
constexpr uint32_t GRIPPER_SETTLE_MS = 200;

#ifdef PICK_STORAGE_TEST
constexpr uint32_t PICK_GRAB_SETTLE_MS =
    ArmActionConfig::StoragePick::BEFORE_GRIPPER_CLOSE_MS;
// [实机必调] PickStorageTest专用参数，不影响StorageTest。
constexpr int PICK_GRIPPER_OPEN_ANGLE = ArmActionConfig::StoragePick::GRIPPER_OPEN_ANGLE_DEG;         // 取料前及复位后的夹爪张开角度，单位度
static_assert(PICK_GRIPPER_OPEN_ANGLE >= -180 &&
                  PICK_GRIPPER_OPEN_ANGLE <= 180,
              "PICK_GRIPPER_OPEN_ANGLE must use degrees (-180..180)");
constexpr float PICK_VERTICAL_GRAB_POSITION =
    ArmActionConfig::StoragePick::M7_POSITION_TENTH_MM;
#endif

constexpr uint8_t STORAGE_SLOT_COUNT = ArmConfig::STORAGE_SLOT_COUNT;
static constexpr const float (&STORAGE_SERVO_ANGLES)[STORAGE_SLOT_COUNT] =
    ArmActionConfig::StoragePick::ID5_SLOT_ANGLES_DEG;
constexpr float STORAGE_INITIAL_ANGLE = -91.0f; // [实机必调] 上电及每次测试结束后的储料盘复位角度
constexpr uint16_t STORAGE_SERVO_SPEED = 400;
constexpr uint32_t STORAGE_SETTLE_MS = 200;
constexpr uint32_t STORAGE_RESET_SETTLE_MS = 500; // 功能区出口复位等待，禁止wait()长期阻塞

// 这些兼容名称只供储料盘夹取；放盘函数读取自己独立的动作配置。
static constexpr const float (&STORAGE_PLACE_M5_ANGLES)[STORAGE_SLOT_COUNT] =
    ArmActionConfig::StoragePick::M5_SLOT_ANGLES_TENTH_DEG;
static constexpr const float (&STORAGE_PLACE_M6_POSITIONS)[STORAGE_SLOT_COUNT] =
    ArmActionConfig::StoragePick::M6_SLOT_POSITIONS_TENTH_MM;

constexpr float VERTICAL_HIGH_POSITION = 0.0f;
// 独立StorageTest的放置高度；与储料盘夹取及整车两条入盘路径无关。
constexpr float VERTICAL_PLACE_POSITION =
    ArmActionConfig::StoragePlaceTest::M7_POSITION_TENTH_MM;
constexpr float HORIZONTAL_RESET_POSITION = 0.0f;
constexpr float HORIZONTAL_MIN_POSITION =
    ArmConfig::M6_MIN_POSITION_TENTH_MM;
constexpr float HORIZONTAL_MAX_POSITION = 1500.0f;
// 独立StorageTest到达放料位置后的等待。
constexpr uint32_t PLACE_ARRIVAL_SETTLE_MS =
    ArmActionConfig::StoragePlaceTest::BEFORE_RELEASE_MS;

constexpr float TEST_TIME_COEFFICIENT = ArmActionConfig::Reset::TIME_COEFFICIENT;
// -------------------- M7各动作独立速度/加速度 --------------------
// 速度越大运行越快；加速度越大启停越急。TTL加速度为uint8_t，最大值255。
constexpr uint16_t M7_STORAGE_PLACE_VELOCITY =
    ArmActionConfig::StoragePlaceTest::M7_DOWN_VELOCITY;
constexpr uint16_t M7_STORAGE_PLACE_ACCELERATION =
    ArmActionConfig::StoragePlaceTest::M7_DOWN_ACCELERATION;
constexpr uint16_t M7_STORAGE_PICK_VELOCITY = ArmActionConfig::StoragePick::M7_DOWN_VELOCITY; // [实机必调] 下降到储料盘夹取高度
constexpr uint16_t M7_STORAGE_PICK_ACCELERATION = ArmActionConfig::StoragePick::M7_DOWN_ACCELERATION;
constexpr uint16_t M7_LIFT_VELOCITY = ArmActionConfig::Reset::M7_LIFT_VELOCITY; // [实机必调] 抬升到高位及M7复位
constexpr uint16_t M7_LIFT_ACCELERATION = ArmActionConfig::Reset::M7_LIFT_ACCELERATION;
constexpr uint8_t VERTICAL_POSITIVE_DIRECTION = 0;
constexpr uint32_t VERTICAL_SETTLE_MS = ArmActionConfig::Reset::M7_SETTLE_MS;
constexpr uint16_t HORIZONTAL_VELOCITY = ArmActionConfig::Reset::M6_VELOCITY;
constexpr uint16_t HORIZONTAL_ACCELERATION = ArmActionConfig::Reset::M6_ACCELERATION;
constexpr uint8_t HORIZONTAL_POSITIVE_DIRECTION = 0;
constexpr uint32_t HORIZONTAL_SETTLE_MS = ArmActionConfig::Reset::M6_SETTLE_MS;

constexpr float BASE_MIN_ANGLE = -1800.0f;
constexpr float BASE_MAX_ANGLE = 3450.0f;
constexpr float BASE_MAX_SPEED = ArmActionConfig::Reset::M5_MAX_SPEED_PPS;
constexpr float BASE_ACCELERATION = ArmActionConfig::Reset::M5_ACCELERATION_PPS2;
constexpr float BASE_MOTOR_STEPS = 200.0f;
constexpr float BASE_MICROSTEPS = 16.0f;
constexpr float BASE_GEAR_RATIO = 5.0f;
constexpr float BASE_PULSES_PER_TENTH_DEGREE =
    BASE_MOTOR_STEPS * BASE_MICROSTEPS * BASE_GEAR_RATIO / 3600.0f;

constexpr uint8_t START_BUTTON_PIN = PB9;
constexpr uint32_t BUTTON_DEBOUNCE_MS = 30;
constexpr uint32_t POWER_STABILIZE_MS = 1000;
constexpr uint32_t SERIAL_BAUDRATE = 115200;

constexpr uint8_t TTL_RX_PIN = PA3;
constexpr uint8_t TTL_TX_PIN = PA2;
constexpr uint8_t SERVO_RX_PIN = PC7;
constexpr uint8_t SERVO_TX_PIN = PC6;
constexpr uint8_t VERTICAL_ID = 7;
constexpr uint8_t HORIZONTAL_ID = 6;
constexpr uint8_t GRIPPER_ID = 4;
constexpr uint8_t STORAGE_SERVO_ID = 5;

constexpr uint8_t CHASSIS_ENABLE_PIN = PE13;
constexpr uint8_t CHASSIS_DIR_PINS[4] = {PD6, PE9, PD14, PC3_C};
constexpr uint8_t CHASSIS_STEP_PINS[4] = {PD4, PE11, PD15, PA1};
constexpr uint8_t BASE_ENABLE_PIN = PE10;
constexpr uint8_t BASE_DIR_PIN = PE15;
constexpr uint8_t BASE_STEP_PIN = PB11;
} // namespace Config

namespace
{
constexpr float LEAD_SCREW_TENTH_MM_PER_REV = 120.0f;
constexpr float RACK_TENTH_MM_PER_REV =
    36.0f * static_cast<float>(M_PI) * 10.0f;
constexpr uint16_t MICROSTEPS = 16;
constexpr uint16_t MOTOR_STEPS_PER_REV = 200;

HardwareSerial ttlSerial(Config::TTL_RX_PIN, Config::TTL_TX_PIN);
HardwareSerial servoSerial(Config::SERVO_RX_PIN, Config::SERVO_TX_PIN);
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

AccelStepper chassis1(AccelStepper::DRIVER,
                      Config::CHASSIS_STEP_PINS[0], Config::CHASSIS_DIR_PINS[0]);
AccelStepper chassis2(AccelStepper::DRIVER,
                      Config::CHASSIS_STEP_PINS[1], Config::CHASSIS_DIR_PINS[1]);
AccelStepper chassis3(AccelStepper::DRIVER,
                      Config::CHASSIS_STEP_PINS[2], Config::CHASSIS_DIR_PINS[2]);
AccelStepper chassis4(AccelStepper::DRIVER,
                      Config::CHASSIS_STEP_PINS[3], Config::CHASSIS_DIR_PINS[3]);

float horizontalCommandPosition = 0.0f;
float verticalCommandPosition = 0.0f;
uint8_t nextStorageSlot = 1;
bool rawButton = HIGH;
bool stableButton = HIGH;
uint32_t buttonChangedAt = 0;

const ArmActionConfig::Motion *activeActionMotion = &ArmActionConfig::Reset::MOTION;
float activeTimeCoefficient = ArmActionConfig::Reset::TIME_COEFFICIENT;

uint32_t phaseDelayMs(uint32_t baseMs)
{
    return std::max<uint32_t>(
        1, lroundf(baseMs * activeTimeCoefficient));
}

uint16_t phaseVelocity(uint16_t baseVelocity)
{
    return static_cast<uint16_t>(std::clamp(
        lroundf(baseVelocity / activeTimeCoefficient), 1L, 60000L));
}

uint8_t phaseAcceleration(uint16_t baseAcceleration)
{
    const float scaled = baseAcceleration /
                         (activeTimeCoefficient *
                          activeTimeCoefficient);
    return static_cast<uint8_t>(std::clamp(lroundf(scaled), 1L, 255L));
}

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
        targetAngle = std::clamp(targetAngle,
                                 Config::BASE_MIN_ANGLE,
                                 Config::BASE_MAX_ANGLE);
        stepper.setMaxSpeed(std::min(
            activeActionMotion->m5MaxSpeed / activeTimeCoefficient,
            60000.0f));
        stepper.setAcceleration(std::min(
            activeActionMotion->m5Acceleration /
                (activeTimeCoefficient * activeTimeCoefficient),
            60000.0f));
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

void initLockedMotor(AccelStepper &motor)
{
    motor.setMinPulseWidth(3);
    motor.setCurrentPosition(0);
    motor.moveTo(0);
    motor.enableOutputs();
}

void lockChassis()
{
    pinMode(Config::CHASSIS_ENABLE_PIN, OUTPUT);
    digitalWrite(Config::CHASSIS_ENABLE_PIN, LOW);
    initLockedMotor(chassis1);
    initLockedMotor(chassis2);
    initLockedMotor(chassis3);
    initLockedMotor(chassis4);
}

void serviceLockedChassis()
{
    chassis1.run();
    chassis2.run();
    chassis3.run();
    chassis4.run();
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

void moveHorizontal(float target)
{
    target = std::clamp(target,
                        Config::HORIZONTAL_MIN_POSITION,
                        Config::HORIZONTAL_MAX_POSITION);
    const bool negativeTarget = target < 0.0f;
    const uint8_t direction = negativeTarget
                                  ? static_cast<uint8_t>(Config::HORIZONTAL_POSITIVE_DIRECTION ^ 1U)
                                  : Config::HORIZONTAL_POSITIVE_DIRECTION;
    const uint32_t pulses = lroundf(
        fabsf(target) * MICROSTEPS * MOTOR_STEPS_PER_REV /
        RACK_TENTH_MM_PER_REV);
    Serial.print("MOVE M6/ID6 target(0.1mm)/direction=");
    Serial.print(target);
    Serial.print('/');
    Serial.println(direction);
    clearTtlReceiveBuffer();
    ttlProtocol.Emm_V5_Pos_Control(Config::HORIZONTAL_ID,
                                   direction,
                                   phaseVelocity(activeActionMotion->m6Velocity),
                                   phaseAcceleration(activeActionMotion->m6Acceleration),
                                   pulses, true, false);
    ttlSerial.flush();
    delay(phaseDelayMs(activeActionMotion->m6SettleMs));
    clearTtlReceiveBuffer();
    horizontalCommandPosition = target;
}

void startHorizontalMove(float target)
{
    target = std::clamp(target,
                        Config::HORIZONTAL_MIN_POSITION,
                        Config::HORIZONTAL_MAX_POSITION);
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

float storageSlotAngle(uint8_t slotNumber)
{
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    return Config::STORAGE_SERVO_ANGLES[slotNumber - 1];
}

float storagePlaceM5Angle(uint8_t slotNumber)
{
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    return Config::STORAGE_PLACE_M5_ANGLES[slotNumber - 1];
}

float storagePlaceM6Position(uint8_t slotNumber)
{
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    return Config::STORAGE_PLACE_M6_POSITIONS[slotNumber - 1];
}

void closeGripper()
{
    Serial.println("GRIPPER: close after PB9 press");
    gripper.setAngle(ArmActionConfig::StoragePick::GRIPPER_CLOSE_ANGLE_DEG,
                     phaseDelayMs(ArmActionConfig::StoragePick::GRIPPER_CLOSE_TIME_MS),
                     ArmActionConfig::StoragePick::GRIPPER_CLOSE_POWER_MW);
    delay(phaseDelayMs(ArmActionConfig::StoragePick::AFTER_GRIPPER_CLOSE_MS));
}

#ifdef PICK_STORAGE_TEST
void openPickGripper()
{
    Serial.print("GRIPPER: open to angle=");
    Serial.println(Config::PICK_GRIPPER_OPEN_ANGLE);
    gripper.setAngle(Config::PICK_GRIPPER_OPEN_ANGLE,
                     phaseDelayMs(ArmActionConfig::StoragePick::GRIPPER_OPEN_TIME_MS),
                     ArmActionConfig::StoragePick::GRIPPER_OPEN_POWER_MW);
    delay(phaseDelayMs(ArmActionConfig::StoragePick::GRIPPER_OPEN_SETTLE_MS));
}
#endif

bool initializeHardware()
{
    delay(Config::POWER_STABILIZE_MS);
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
        Serial.println("INIT ERROR: gripper servo ID4 offline");
        return false;
    }
    storageServo.setSpeed(Config::STORAGE_SERVO_SPEED);
    gripper.setMaxPower(Config::GRIPPER_MAX_POWER_MW);
    storageServo.setRawAngle(Config::STORAGE_INITIAL_ANGLE);
    delay(Config::STORAGE_SETTLE_MS);
#ifdef PICK_STORAGE_TEST
#ifndef FINAL_TASK_EMBEDDED
    openPickGripper();
#endif
#else
    gripper.openMax();
    delay(phaseDelayMs(Config::GRIPPER_SETTLE_MS));
#endif
    return true;
}

// 整车流程在启停区已经完成一次完整初始化。离开原料区后切换到数字区
// 时，只需要重新绑定本运行时持有的控制对象，不能再次等待上电、使能轴
// 或清零 M6/M7，否则会在到达粗加工区/暂存区时重复浪费时间并破坏坐标基准。
bool prepareDigitAreaHardwareForFinalTask()
{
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

    // RobotApp 只有在异步复位完成后才会调用本函数；同步软件坐标即可，
    // 不再向 ID6/ID7 发送使能或当前位置清零命令。
    horizontalCommandPosition = Config::HORIZONTAL_RESET_POSITION;
    verticalCommandPosition = Config::VERTICAL_HIGH_POSITION;

    // 原料区和数字区共用物理串口。重新绑定协议对象，但不发送运动命令。
    servoProtocol.init(&servoSerial, Config::SERIAL_BAUDRATE);
    storageServo.init();
    gripperServo.init();
    if (!gripperServo.isOnline)
    {
        Serial.println("DIGIT PREPARE ERROR: gripper servo ID4 offline");
        return false;
    }
    storageServo.setSpeed(Config::STORAGE_SERVO_SPEED);
    gripper.setMaxPower(Config::GRIPPER_MAX_POWER_MW);
    return true;
}

void placeMaterialOnSlot(uint8_t slotNumber)
{
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::StoragePlaceTest::MOTION);
    Serial.print("=== STORAGE TEST SLOT ");
    Serial.print(slotNumber);
    Serial.println(" START ===");
    Serial.print("M5(0.1deg)/M6(0.1mm)=");
    Serial.print(ArmActionConfig::StoragePlaceTest::M5_SLOT_ANGLES_TENTH_DEG[slotNumber - 1]);
    Serial.print('/');
    Serial.println(ArmActionConfig::StoragePlaceTest::M6_SLOT_POSITIONS_TENTH_MM[slotNumber - 1]);

    gripper.setAngle(ArmActionConfig::StoragePlaceTest::GRIPPER_CLOSE_ANGLE_DEG,
                     phaseDelayMs(ArmActionConfig::StoragePlaceTest::GRIPPER_CLOSE_TIME_MS),
                     ArmActionConfig::StoragePlaceTest::GRIPPER_CLOSE_POWER_MW);
    delay(phaseDelayMs(ArmActionConfig::StoragePlaceTest::AFTER_GRIPPER_CLOSE_MS));

    // 转动ID5储料盘和M5前，固定先执行：M7高位 -> M6完全收回。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);

    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    storageServo.setSpeed(ArmActionConfig::StoragePlaceTest::ID5_SPEED);
    storageServo.setRawAngle(ArmActionConfig::StoragePlaceTest::ID5_SLOT_ANGLES_DEG[slotNumber - 1]);
    storageServo.wait();
    baseAxis.moveTo(ArmActionConfig::StoragePlaceTest::M5_SLOT_ANGLES_TENTH_DEG[slotNumber - 1]);
    if (fabsf(ArmActionConfig::StoragePlaceTest::M6_SLOT_POSITIONS_TENTH_MM[slotNumber - 1] -
              Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(ArmActionConfig::StoragePlaceTest::M6_SLOT_POSITIONS_TENTH_MM[slotNumber - 1]);
    }
    moveVertical(Config::VERTICAL_PLACE_POSITION,
                 Config::M7_STORAGE_PLACE_VELOCITY,
                 Config::M7_STORAGE_PLACE_ACCELERATION);
    delay(Config::PLACE_ARRIVAL_SETTLE_MS);
    Serial.print("STORAGE RELEASE: open gripper to angle=");
    Serial.println(Config::STORAGE_RELEASE_ANGLE);
    gripper.setAngle(Config::STORAGE_RELEASE_ANGLE,
                     phaseDelayMs(ArmActionConfig::StoragePlaceTest::GRIPPER_RELEASE_TIME_MS),
                     ArmActionConfig::StoragePlaceTest::GRIPPER_RELEASE_POWER_MW);
    delay(phaseDelayMs(ArmActionConfig::StoragePlaceTest::AFTER_RELEASE_MS));

    // 每次放料后都复位机械臂；只有完成3号盘后才复位储料盘。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    if (fabsf(horizontalCommandPosition -
              Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.moveTo(0.0f);
    }
    Serial.println("ARM RESET COMPLETE: ID7 high, M6=0, M5=0");

    if (slotNumber == Config::STORAGE_SLOT_COUNT)
    {
        Serial.println("ALL 3 SLOTS COMPLETE: reset storage tray to -91 deg");
        storageServo.setRawAngle(Config::STORAGE_INITIAL_ANGLE);
        storageServo.wait();
        Serial.println("FULL RESET COMPLETE: next PB9 starts from slot 1");
    }
    else
    {
        Serial.print("=== SLOT ");
        Serial.print(slotNumber);
        Serial.println(" COMPLETE; keep tray position, reload material and press PB9 ===");
    }
}

#ifdef PICK_STORAGE_TEST
void pickMaterialFromSlot(uint8_t slotNumber)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::StoragePick::MOTION);
    Serial.print("=== PICK STORAGE TEST SLOT ");
    Serial.print(slotNumber);
    Serial.println(" START ===");
    Serial.print("M5(0.1deg)/M6(0.1mm)=");
    Serial.print(storagePlaceM5Angle(slotNumber));
    Serial.print('/');
    Serial.println(storagePlaceM6Position(slotNumber));

    // 取料同样先确保M7高位、M6收回，再转动ID5储料盘和M5。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    storageServo.setSpeed(ArmActionConfig::StoragePick::ID5_SPEED);
    storageServo.setRawAngle(storageSlotAngle(slotNumber));
    storageServo.wait();
    baseAxis.moveTo(storagePlaceM5Angle(slotNumber));
    moveVertical(Config::PICK_VERTICAL_GRAB_POSITION,
                 Config::M7_STORAGE_PICK_VELOCITY,
                 Config::M7_STORAGE_PICK_ACCELERATION);
    moveHorizontal(storagePlaceM6Position(slotNumber));
    delay(Config::PICK_GRAB_SETTLE_MS);
    closeGripper();

    // 夹住物料后先抬高，再复位M6和M5，最后在复位位置松爪。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    if (fabsf(horizontalCommandPosition -
              Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.moveTo(0.0f);
    }
    Serial.println("ARM RESET COMPLETE: open gripper");
    openPickGripper();

    Serial.print("=== SLOT ");
    Serial.print(slotNumber);
    Serial.println(" PICK COMPLETE; arm reset, tray position retained ===");
}
#endif
} // namespace

void setup()
{
    Serial.begin(Config::SERIAL_BAUDRATE);
    pinMode(Config::START_BUTTON_PIN, INPUT_PULLUP);
    rawButton = stableButton = digitalRead(Config::START_BUTTON_PIN);
    buttonChangedAt = millis();
    lockChassis();

    Serial.println();
#ifdef PICK_STORAGE_TEST
    Serial.println("=== PICK STORAGE COORDINATE TEST ===");
#else
    Serial.println("=== STORAGE COORDINATE TEST ===");
#endif
    if (!initializeHardware())
    {
        Serial.println("RESULT: hardware initialization failed");
        while (true)
        {
            serviceLockedChassis();
            delay(1);
        }
    }
#ifdef PICK_STORAGE_TEST
    Serial.println("READY: put materials in slots 1/2/3, then press PB9");
    Serial.println("Each press picks one slot in order: 1 -> 2 -> 3 -> 1");
#else
    Serial.println("READY: load one material into the open gripper, then press PB9");
    Serial.println("Each press tests one slot in order: 1 -> 2 -> 3 -> 1");
#endif
}

void loop()
{
    serviceLockedChassis();
    if (startPressed())
    {
#ifdef PICK_STORAGE_TEST
        pickMaterialFromSlot(nextStorageSlot);
#else
        placeMaterialOnSlot(nextStorageSlot);
#endif
        nextStorageSlot = nextStorageSlot % Config::STORAGE_SLOT_COUNT + 1;
    }
    delay(1);
}
