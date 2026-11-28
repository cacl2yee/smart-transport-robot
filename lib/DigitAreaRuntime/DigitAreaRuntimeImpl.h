// PutTest reuses the verified PickStorageTest hardware configuration and motion helpers.
#include "VisionConfig.h"
#include "Digit1PredictionConfig.h"
#if defined(BLACK_DIGIT2_TEST) || defined(ROBOT_GRID_CHASSIS)
#include "BlackDigit2TestConfig.h"
#endif
#define PICK_STORAGE_TEST
#define setup storageTestSetup
#define loop storageTestLoop
#include "../StorageRuntime/StorageRuntimeImpl.h"
#undef setup
#undef loop

namespace Config
{
#ifdef BLACK_DIGIT2_TEST
namespace DigitScan = BlackDigit2TestConfig::Scan;
constexpr float DIGIT_RESULT_CAMERA_Y_OFFSET_MM = DigitScan::RESULT_CAMERA_Y_OFFSET_MM;
#else
namespace DigitScan = ArmActionConfig::DigitScan;
constexpr float DIGIT_RESULT_CAMERA_Y_OFFSET_MM = VisionConfig::DIGIT_RESULT_CAMERA_Y_OFFSET_MM;
#endif
// -------------------- PutTest实机调试参数 --------------------

// 以数字2中心坐标为基准搜索数字3；数字1由数字2、3的中心坐标预测。
constexpr float PUT_DIGIT3_M5_OFFSET = ArmActionConfig::DigitScan::DIGIT3_M5_OFFSET_TENTH_DEG; // [实机必调] -450=-45度
// [旧流程保留] 数字1改为由数字2、3坐标预测，当前不再使用此视觉预定位参数。
constexpr float PUT_DIGIT1_M5_OFFSET = 400.0f;
// [实机必调] 数字2识别完成后，搜索数字3时M6向外增加的长度；单位：0.1 mm。
// PutTest、粗加工区、暂存区分别调节，互不影响；360表示向外伸长36 mm。
constexpr float PUT_SIDE_M6_EXTENSION = ArmActionConfig::DigitScan::PUTTEST_SIDE_M6_EXTENSION_TENTH_MM; // PutTest专用
constexpr float COARSE_SIDE_M6_EXTENSION = ArmActionConfig::DigitScan::COARSE_SIDE_M6_EXTENSION_TENTH_MM; // 粗加工区专用
constexpr float TEMPORARY_SIDE_M6_EXTENSION = ArmActionConfig::DigitScan::TEMPORARY_SIDE_M6_EXTENSION_TENTH_MM; // 暂存区专用

constexpr uint8_t PUT_CAMERA_RX_PIN = PE7;
constexpr uint8_t PUT_CAMERA_TX_PIN = PE8;
constexpr float PUT_LOWEST_POSITION = DigitScan::M7_POSITION_TENTH_MM;
constexpr float PUT_HORIZONTAL_INITIAL_POSITION = DigitScan::M6_INITIAL_POSITION_TENTH_MM;
constexpr float PUT_CENTER_TOLERANCE_PX = DigitScan::CENTER_TOLERANCE_PX;
constexpr uint8_t PUT_STABLE_FRAME_COUNT = DigitScan::STABLE_FRAME_COUNT;
constexpr uint32_t PUT_DIGIT_TIMEOUT_MS = DigitScan::ALIGN_TIMEOUT_MS;

// -------------------- 粗加工区/暂存区从地面夹取：夹爪独立等待参数 --------------------
// [实机必调] 单位：ms。默认值复制当前时序，修改后不影响地面放料或储料盘取放。
constexpr uint32_t GROUND_PICK_M7_TRAVEL_WAIT_MS = ArmActionConfig::GroundPick::EXTRA_M7_TRAVEL_WAIT_MS; // M7下降后的实际运动等待
constexpr uint32_t GROUND_PICK_BEFORE_GRIPPER_CLOSE_MS = ArmActionConfig::GroundPick::BEFORE_GRIPPER_CLOSE_MS; // 到达夹取高度后、闭爪前稳定
constexpr uint32_t GROUND_PICK_AFTER_GRIPPER_CLOSE_MS = ArmActionConfig::GroundPick::AFTER_GRIPPER_CLOSE_MS; // 闭爪后、M7抬升前等待

// -------------------- PutTest / 最终数字区的M7速度与加速度 --------------------
constexpr uint16_t M7_DIGIT_SCAN_VELOCITY = DigitScan::M7_DOWN_VELOCITY;
constexpr uint16_t M7_DIGIT_SCAN_ACCELERATION = DigitScan::M7_DOWN_ACCELERATION;
constexpr uint16_t M7_GROUND_PICK_VELOCITY = ArmActionConfig::GroundPick::M7_DOWN_VELOCITY; // [实机必调] 下降到地面夹取高度
constexpr uint16_t M7_GROUND_PICK_ACCELERATION = ArmActionConfig::GroundPick::M7_DOWN_ACCELERATION;
constexpr uint16_t M7_SELF_TEST_VELOCITY = 10000; // [实机必调] PutTest自检下降
constexpr uint16_t M7_SELF_TEST_ACCELERATION = 100;

// -------------------- PB9启动后的M5/M6/M7自检幅度 --------------------
constexpr float PUT_SELF_TEST_M5_ANGLE = 50.0f; // [实机必调] M5转动量，50=5度
constexpr float PUT_SELF_TEST_M6_POSITION = 40.0f; // [实机必调] ID6伸出量，30=3 mm
constexpr float PUT_SELF_TEST_M7_POSITION = 100.0f; // [实机必调] ID7下降量，100=10 mm

constexpr int8_t PUT_HORIZONTAL_DIRECTION_SIGN = DigitScan::HORIZONTAL_DIRECTION_SIGN; // Y越调越偏时改为1

constexpr float PUT_CAMERA_INITIAL_SCALE_MM = 262.0f;
constexpr float PUT_CAMERA_ZERO_SCALE_MM = 20.0f;
constexpr float PUT_CAMERA_INSTALL_HEIGHT_MM = 282.0f;
constexpr float PUT_TARGET_TOP_HEIGHT_MM = 147.0f; // [实机必调] 恢复原补偿，ID7=1500时约0.03 mm/px
constexpr float PUT_CAMERA_IMAGE_HEIGHT_PX = 240.0f;
constexpr float PUT_ARM_ZERO_LENGTH = 1206.96826f; // M5轴到相机/夹爪中心，单位0.1 mm
} // namespace Config

namespace
{
struct DigitScanProfile
{
    const ArmActionConfig::Motion &motion;
    float initialM6Position;
    uint32_t preExtendWaitMs;
    float m7Position;
    uint16_t m7Velocity;
    uint16_t m7Acceleration;
    float visionXGain;
    float visionYGain;
    int8_t baseDirectionSign;
    int8_t horizontalDirectionSign;
    float centerTolerancePx;
    uint8_t stableFrameCount;
    uint32_t alignTimeoutMs;
    uint32_t visionSettleMs;
    uint32_t m6SearchIntervalMs;
    float m6SearchStep;
};

#if defined(BLACK_DIGIT2_TEST) || defined(ROBOT_GRID_CHASSIS)
namespace BlackDigitScan = BlackDigit2TestConfig::Scan;
constexpr DigitScanProfile BLACK_DIGIT_SCAN = {
    BlackDigitScan::MOTION, BlackDigitScan::M6_INITIAL_POSITION_TENTH_MM,
    BlackDigitScan::M6_PRE_EXTEND_WAIT_MS, BlackDigitScan::M7_POSITION_TENTH_MM,
    BlackDigitScan::M7_DOWN_VELOCITY, BlackDigitScan::M7_DOWN_ACCELERATION,
    BlackDigitScan::VISION_X_GAIN, BlackDigitScan::VISION_Y_GAIN,
    BlackDigitScan::BASE_DIRECTION_SIGN, BlackDigitScan::HORIZONTAL_DIRECTION_SIGN,
    BlackDigitScan::CENTER_TOLERANCE_PX, BlackDigitScan::STABLE_FRAME_COUNT,
    BlackDigitScan::ALIGN_TIMEOUT_MS, BlackDigitScan::VISION_SETTLE_MS,
    BlackDigitScan::M6_SEARCH_INTERVAL_MS, BlackDigitScan::M6_SEARCH_STEP_TENTH_MM};
#endif

#ifdef BLACK_DIGIT2_TEST
constexpr const DigitScanProfile &DEFAULT_DIGIT_SCAN = BLACK_DIGIT_SCAN;
#else
namespace RegularDigitScan = ArmActionConfig::DigitScan;
constexpr DigitScanProfile DEFAULT_DIGIT_SCAN = {
    RegularDigitScan::MOTION, RegularDigitScan::M6_INITIAL_POSITION_TENTH_MM,
    RegularDigitScan::M6_PRE_EXTEND_WAIT_MS, RegularDigitScan::M7_POSITION_TENTH_MM,
    RegularDigitScan::M7_DOWN_VELOCITY, RegularDigitScan::M7_DOWN_ACCELERATION,
    RegularDigitScan::VISION_X_GAIN, RegularDigitScan::VISION_Y_GAIN,
    RegularDigitScan::BASE_DIRECTION_SIGN, RegularDigitScan::HORIZONTAL_DIRECTION_SIGN,
    RegularDigitScan::CENTER_TOLERANCE_PX, RegularDigitScan::STABLE_FRAME_COUNT,
    RegularDigitScan::ALIGN_TIMEOUT_MS, RegularDigitScan::VISION_SETTLE_MS,
    VisionConfig::DIGIT_SEARCH_M6_INTERVAL_MS, VisionConfig::DIGIT_SEARCH_M6_STEP_TENTH_MM};
#endif

HardwareSerial putCameraSerial(Config::PUT_CAMERA_RX_PIN,
                               Config::PUT_CAMERA_TX_PIN);

struct DigitFrame
{
    int8_t dx = 0;
    int8_t dy = 0;
    uint8_t digit = 0;
};

class DigitReceiver
{
public:
    void initialize()
    {
        putCameraSerial.begin(Config::SERIAL_BAUDRATE);
        discard();
    }

    void discard()
    {
        while (putCameraSerial.available())
        {
            putCameraSerial.read();
        }
        count = 0;
    }

    bool poll(DigitFrame &frame)
    {
        while (putCameraSerial.available())
        {
            const uint8_t value = static_cast<uint8_t>(putCameraSerial.read());
            if (count == 0)
            {
                if (value != 0xAC)
                {
                    continue;
                }
                packet[count++] = value;
                continue;
            }

            packet[count++] = value;
            if (count < sizeof(packet))
            {
                continue;
            }

            count = 0;
            if (packet[0] != 0xAC || packet[4] != 0xBC)
            {
                continue;
            }
            frame.dx = static_cast<int8_t>(packet[1]);
            frame.dy = static_cast<int8_t>(packet[2]);
            frame.digit = packet[3];
            return true;
        }
        return false;
    }

private:
    uint8_t packet[5] = {0};
    uint8_t count = 0;
};

DigitReceiver digitReceiver;
bool m7DigitHeightCommandSent = false;

struct RecordedPutPose
{
    float baseAngle = 0.0f;
    float horizontalPosition = 0.0f;
    float verticalPosition = Config::PUT_LOWEST_POSITION;
    uint8_t digit = 0;
};

constexpr float DIGIT_PLACE_M6_EXTRA_EXTENSION_TENTH_MM =
    VisionConfig::DIGIT_PLACE_M6_EXTRA_EXTENSION_MM * 10.0f;

constexpr float cameraResultYOffsetTenthMm(int8_t horizontalDirectionSign)
{
    // 相机Y的补偿是实际毫米量，直接按轴方向换算。
    return Config::DIGIT_RESULT_CAMERA_Y_OFFSET_MM * 10.0f * horizontalDirectionSign;
}

constexpr float DEFAULT_DIGIT_Y_OFFSET_TENTH_MM =
    cameraResultYOffsetTenthMm(Config::PUT_HORIZONTAL_DIRECTION_SIGN);

void compensateDigitResultY(RecordedPutPose &pose,
                            float yOffsetTenthMm = DEFAULT_DIGIT_Y_OFFSET_TENTH_MM)
{
    pose.horizontalPosition = std::clamp(
        pose.horizontalPosition + yOffsetTenthMm,
        Config::HORIZONTAL_MIN_POSITION, Config::HORIZONTAL_MAX_POSITION);
}

RecordedPutPose digitPlacementPose(const RecordedPutPose &visionPose,
                                  const ArmActionConfig::GroundPlaceProfile &profile,
                                  float extraM6ExtensionTenthMm)
{
    const uint8_t targetIndex = constrain(visionPose.digit, 1, 3) - 1;
    auto target = visionPose;
    target.baseAngle = std::clamp(visionPose.baseAngle + profile.m5Offsets[targetIndex],
                                  Config::BASE_MIN_ANGLE, Config::BASE_MAX_ANGLE);
    target.horizontalPosition = std::clamp(
        visionPose.horizontalPosition + profile.m6Offsets[targetIndex] + extraM6ExtensionTenthMm,
        Config::HORIZONTAL_MIN_POSITION, Config::HORIZONTAL_MAX_POSITION);
    return target;
}

float putVisionScaleMmPerPixel()
{
    const float currentHeightMm = verticalCommandPosition / 10.0f;
    const float cameraHeight =
        Config::PUT_CAMERA_INSTALL_HEIGHT_MM - currentHeightMm;
    const float deltaHeight = cameraHeight - Config::PUT_TARGET_TOP_HEIGHT_MM;
    return (((Config::PUT_CAMERA_INITIAL_SCALE_MM -
              Config::PUT_CAMERA_ZERO_SCALE_MM) /
                 Config::PUT_CAMERA_INSTALL_HEIGHT_MM * deltaHeight) +
            Config::PUT_CAMERA_ZERO_SCALE_MM) /
           Config::PUT_CAMERA_IMAGE_HEIGHT_PX;
}

void applyDigitCorrection(const DigitFrame &frame, const DigitScanProfile &scan = DEFAULT_DIGIT_SCAN)
{
    const float scale = putVisionScaleMmPerPixel();
    const float tangentialCorrection =
        frame.dx * scale * 10.0f * scan.visionXGain * scan.baseDirectionSign;
    const float radialCorrection =
        frame.dy * scale * 10.0f * scan.visionYGain * scan.horizontalDirectionSign;
    const float horizontalTarget = std::clamp(
        horizontalCommandPosition + radialCorrection,
        Config::HORIZONTAL_MIN_POSITION,
        Config::HORIZONTAL_MAX_POSITION);
    const float armRadius = std::max(
        Config::PUT_ARM_ZERO_LENGTH + horizontalTarget, 1.0f);
    const float angleCorrection =
        std::atan2(tangentialCorrection, armRadius) *
        (1800.0f / static_cast<float>(M_PI));

    Serial.print("VISION CORRECTION: scale(mm/px)=");
    Serial.print(scale, 4);
    Serial.print(" M5 delta(0.1deg)=");
    Serial.print(angleCorrection, 3);
    Serial.print(" M6 target(0.1mm)=");
    Serial.println(horizontalTarget, 3);

    baseAxis.moveTo(baseAxis.position() + angleCorrection);
    moveHorizontal(horizontalTarget);
    delay(phaseDelayMs(scan.visionSettleMs));
}

// 数字搜索期间若连续1秒未识别到目标数字，M6每次相对移动5 mm：
// 第一次向外伸出，下一次向内收回，之后持续交替。每次运动后重新计时，
// 并清除运动期间积压的相机帧，避免使用运动前的旧坐标。
bool serviceDigitSearchM6(uint32_t &lastTargetDigitAt, bool &extendNext,
                          const DigitScanProfile &scan = DEFAULT_DIGIT_SCAN)
{
    const uint32_t now = millis();
    if (now - lastTargetDigitAt < scan.m6SearchIntervalMs)
    {
        return false;
    }

    const float direction = extendNext ? 1.0f : -1.0f;
    const float requestedTarget = horizontalCommandPosition +
                                  direction * scan.m6SearchStep;
    const float limitedTarget = std::clamp(
        requestedTarget,
        Config::HORIZONTAL_MIN_POSITION,
        Config::HORIZONTAL_MAX_POSITION);

    Serial.print("DIGIT SEARCH M6: ");
    Serial.print(extendNext ? "extend" : "retract");
    Serial.print(" requested/used(0.1mm)=");
    Serial.print(requestedTarget);
    Serial.print('/');
    Serial.println(limitedTarget);

    if (fabsf(limitedTarget - horizontalCommandPosition) > 0.5f)
    {
        moveHorizontal(limitedTarget);
    }
    else
    {
        Serial.println("DIGIT SEARCH M6: software limit reached, direction reversed");
    }

    extendNext = !extendNext;
    lastTargetDigitAt = millis();
    digitReceiver.discard();
    return true;
}

bool alignAndRecordDigit(RecordedPutPose &pose)
{
    moveVertical(Config::PUT_LOWEST_POSITION,
                 Config::M7_DIGIT_SCAN_VELOCITY,
                 Config::M7_DIGIT_SCAN_ACCELERATION);
    Serial.print("PUT SCAN: move ID6 to initial position(0.1mm)=");
    Serial.println(Config::PUT_HORIZONTAL_INITIAL_POSITION);
    moveHorizontal(Config::PUT_HORIZONTAL_INITIAL_POSITION);
    digitReceiver.discard();
    uint8_t stableFrames = 0;
    uint8_t stableDigit = 0;
    uint8_t lastValidDigit = 0;
    const uint32_t startedAt = millis();
    uint32_t lastTargetDigitAt = startedAt;
    bool extendM6Next = true;

    while (millis() - startedAt < Config::PUT_DIGIT_TIMEOUT_MS)
    {
        serviceLockedChassis();
        serviceDigitSearchM6(lastTargetDigitAt, extendM6Next);
        DigitFrame frame;
        if (!digitReceiver.poll(frame))
        {
            delay(1);
            continue;
        }
        if (frame.digit < 1 || frame.digit > Config::STORAGE_SLOT_COUNT)
        {
            Serial.print("DIGIT PACKET: no target, value=");
            Serial.println(frame.digit);
            stableFrames = 0;
            continue;
        }
        lastTargetDigitAt = millis();
        lastValidDigit = frame.digit;

        Serial.print("DIGIT=");
        Serial.print(frame.digit);
        Serial.print(" dx/dy=");
        Serial.print(frame.dx);
        Serial.print('/');
        Serial.println(frame.dy);

        const float distance = std::sqrt(
            static_cast<float>(frame.dx * frame.dx + frame.dy * frame.dy));
        if (distance <= Config::PUT_CENTER_TOLERANCE_PX)
        {
            stableFrames = (stableDigit == frame.digit) ? stableFrames + 1 : 1;
            stableDigit = frame.digit;
            if (stableFrames >= Config::PUT_STABLE_FRAME_COUNT)
            {
                pose.baseAngle = baseAxis.position();
                pose.horizontalPosition = horizontalCommandPosition;
                pose.verticalPosition = Config::PUT_LOWEST_POSITION;
                pose.digit = frame.digit;
                Serial.print("PUT POSE RECORDED: digit/M5/M6/ID7=");
                Serial.print(pose.digit);
                Serial.print('/');
                Serial.print(pose.baseAngle);
                Serial.print('/');
                Serial.print(pose.horizontalPosition);
                Serial.print('/');
                Serial.println(pose.verticalPosition);
                return true;
            }
            continue;
        }

        stableFrames = 0;
        stableDigit = 0;
        applyDigitCorrection(frame);
        digitReceiver.discard();
    }

    if (lastValidDigit >= 1 && lastValidDigit <= Config::STORAGE_SLOT_COUNT)
    {
        pose.baseAngle = baseAxis.position();
        pose.horizontalPosition = horizontalCommandPosition;
        pose.verticalPosition = Config::PUT_LOWEST_POSITION;
        pose.digit = lastValidDigit;
        Serial.print("PUT ALIGN TIMEOUT: use current pose, digit/M5/M6/ID7=");
        Serial.print(pose.digit);
        Serial.print('/');
        Serial.print(pose.baseAngle);
        Serial.print('/');
        Serial.print(pose.horizontalPosition);
        Serial.print('/');
        Serial.println(pose.verticalPosition);
        return true;
    }

    Serial.println("PUT ERROR: timeout without any valid digit 1/2/3");
    return false;
}

void recordCurrentPutPose(uint8_t digit, RecordedPutPose &pose,
                          const char *reason)
{
    pose.baseAngle = baseAxis.position();
    pose.horizontalPosition = horizontalCommandPosition;
    pose.verticalPosition = verticalCommandPosition;
    pose.digit = digit;
    Serial.print(reason);
    Serial.print(": digit/M5/M6/ID7=");
    Serial.print(pose.digit);
    Serial.print('/');
    Serial.print(pose.baseAngle);
    Serial.print('/');
    Serial.print(pose.horizontalPosition);
    Serial.print('/');
    Serial.println(pose.verticalPosition);
}

bool predictDigit1Pose(const RecordedPutPose &digit2,
                       const RecordedPutPose &digit3,
                       RecordedPutPose &digit1,
                       const Digit1PredictionConfig::Compensation &compensation)
{
    // M5/M6是以M5旋转轴为原点的极坐标。先转换到地面平面坐标，
    // 使用“数字2是数字1和数字3的中点”计算P1=2*P2-P3，再转回M5/M6。
    constexpr float TENTH_DEG_TO_RAD =
        static_cast<float>(M_PI) / 1800.0f;
    constexpr float RAD_TO_TENTH_DEG =
        1800.0f / static_cast<float>(M_PI);

    const float digit2Radius =
        Config::PUT_ARM_ZERO_LENGTH + digit2.horizontalPosition;
    const float digit3Radius =
        Config::PUT_ARM_ZERO_LENGTH + digit3.horizontalPosition;
    if (digit2Radius <= 0.0f || digit3Radius <= 0.0f)
    {
        Serial.println("DIGIT 1 PREDICTION ERROR: invalid digit 2/3 radius");
        return false;
    }

    const float digit2Angle = digit2.baseAngle * TENTH_DEG_TO_RAD;
    const float digit3Angle = digit3.baseAngle * TENTH_DEG_TO_RAD;
    const float digit1X =
        2.0f * digit2Radius * std::cos(digit2Angle) -
        digit3Radius * std::cos(digit3Angle);
    const float digit1Y =
        2.0f * digit2Radius * std::sin(digit2Angle) -
        digit3Radius * std::sin(digit3Angle);
    const float digit1Radius = std::hypot(digit1X, digit1Y);
    const float geometricHorizontal =
        digit1Radius - Config::PUT_ARM_ZERO_LENGTH;

    // atan2给出等价角度后，选择最接近镜像预测角2*M5(2)-M5(3)的安全圈次。
    const float canonicalBase =
        std::atan2(digit1Y, digit1X) * RAD_TO_TENTH_DEG;
    const float expectedBase =
        2.0f * digit2.baseAngle - digit3.baseAngle;
    float geometricBase = canonicalBase;
    float bestDistance = 100000.0f;
    bool baseInRange = false;
    for (int8_t turn = -1; turn <= 1; ++turn)
    {
        const float candidate = canonicalBase + 3600.0f * turn;
        if (candidate < Config::BASE_MIN_ANGLE ||
            candidate > Config::BASE_MAX_ANGLE)
        {
            continue;
        }
        const float distance = std::fabs(candidate - expectedBase);
        if (distance < bestDistance)
        {
            geometricBase = candidate;
            bestDistance = distance;
            baseInRange = true;
        }
    }

    // 几何预测完成后分别叠加M5角度和M6长度补偿，再检查最终目标限位。
    const float compensatedBase =
        geometricBase + compensation.m5TenthDeg;
    const float calculatedHorizontal =
        geometricHorizontal + compensation.m6TenthMm;
    // 预测伸长量超过M6正向限位时，取计算值与上限中的较小值继续放置。
    // 负向仍严格遵守-5 mm软件限位，禁止用截断掩盖异常预测。
    const float limitedHorizontal =
        std::min(calculatedHorizontal, Config::HORIZONTAL_MAX_POSITION);

    if (!baseInRange ||
        compensatedBase < Config::BASE_MIN_ANGLE ||
        compensatedBase > Config::BASE_MAX_ANGLE ||
        limitedHorizontal < Config::HORIZONTAL_MIN_POSITION)
    {
        Serial.print("DIGIT 1 PREDICTION ERROR: M5/M6 out of range=");
        Serial.print(compensatedBase);
        Serial.print('/');
        Serial.println(calculatedHorizontal);
        return false;
    }

    if (limitedHorizontal != calculatedHorizontal)
    {
        Serial.print("DIGIT 1 M6 LIMIT: calculated/used(0.1mm)=");
        Serial.print(calculatedHorizontal);
        Serial.print('/');
        Serial.println(limitedHorizontal);
    }

    digit1.baseAngle = compensatedBase;
    digit1.horizontalPosition = limitedHorizontal;
    digit1.verticalPosition = digit2.verticalPosition;
    digit1.digit = 1;

    Serial.print("DIGIT 1 GEOMETRIC M5/M6=");
    Serial.print(geometricBase);
    Serial.print('/');
    Serial.println(geometricHorizontal);
    Serial.print("DIGIT 1 COMPENSATION M5/M6=");
    Serial.print(compensation.m5TenthDeg);
    Serial.print('/');
    Serial.println(compensation.m6TenthMm);
    Serial.print("DIGIT 1 PREDICTED: digit/M5/M6/ID7=");
    Serial.print(digit1.digit);
    Serial.print('/');
    Serial.print(digit1.baseAngle);
    Serial.print('/');
    Serial.print(digit1.horizontalPosition);
    Serial.print('/');
    Serial.println(digit1.verticalPosition);
    return true;
}

bool alignExpectedDigit(uint8_t expectedDigit, RecordedPutPose &pose,
                        const DigitScanProfile &scan, bool allowTimeoutPose = true)
{
    digitReceiver.discard();
    uint8_t stableFrames = 0;
    bool expectedDigitSeen = false;
    const uint32_t startedAt = millis();
    uint32_t lastTargetDigitAt = startedAt;
    bool extendM6Next = true;

    Serial.print("SEARCH DIGIT ");
    Serial.println(expectedDigit);
    while (millis() - startedAt < scan.alignTimeoutMs)
    {
        serviceLockedChassis();
        if (serviceDigitSearchM6(lastTargetDigitAt, extendM6Next, scan) && !allowTimeoutPose)
            stableFrames = 0;
        DigitFrame frame;
        if (!digitReceiver.poll(frame))
        {
            delay(1);
            continue;
        }

        if (frame.digit != expectedDigit)
        {
            stableFrames = 0;
            if (frame.digit >= 1 && frame.digit <= Config::STORAGE_SLOT_COUNT)
            {
                Serial.print("IGNORE DIGIT ");
                Serial.print(frame.digit);
                Serial.print(", EXPECT ");
                Serial.println(expectedDigit);
            }
            continue;
        }

        lastTargetDigitAt = millis();
        expectedDigitSeen = true;
        Serial.print("DIGIT=");
        Serial.print(frame.digit);
        Serial.print(" dx/dy=");
        Serial.print(frame.dx);
        Serial.print('/');
        Serial.println(frame.dy);

        const float distance = std::sqrt(
            static_cast<float>(frame.dx * frame.dx + frame.dy * frame.dy));
        if (distance <= scan.centerTolerancePx)
        {
            ++stableFrames;
            if (stableFrames >= scan.stableFrameCount)
            {
                recordCurrentPutPose(expectedDigit, pose, "PUT POSE RECORDED");
                return true;
            }
            continue;
        }

        stableFrames = 0;
        applyDigitCorrection(frame, scan);
        digitReceiver.discard();
    }

    if (expectedDigitSeen && allowTimeoutPose)
    {
        recordCurrentPutPose(expectedDigit, pose,
                             "PUT ALIGN TIMEOUT: use current pose");
        return true;
    }

    Serial.print("PUT ERROR: timeout without confirmed digit ");
    Serial.println(expectedDigit);
    return false;
}

bool locateDigit2Pose(RecordedPutPose &digit2Pose, const DigitScanProfile &scan = DEFAULT_DIGIT_SCAN,
                      bool allowTimeoutPose = true)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        scan.motion);
    // 整车可能已在行驶中降好M7；独立测试仍在这里下降到数字扫描高度。
    Serial.print("DIGIT 2 SEARCH: extend ID6 first, target(0.1mm)=");
    Serial.println(scan.initialM6Position);
    moveHorizontal(scan.initialM6Position);
    delay(phaseDelayMs(scan.preExtendWaitMs));
    Serial.println("DIGIT 2 SEARCH: ID6 pre-extension complete");
    if (fabsf(verticalCommandPosition - scan.m7Position) > 0.5f)
    {
        moveVertical(scan.m7Position, scan.m7Velocity, scan.m7Acceleration);
    }

    if (!alignExpectedDigit(2, digit2Pose, scan, allowTimeoutPose))
    {
        return false;
    }

    // 数字2记录完成后恢复安全高位旋转前的M6/M5位置，M7保持识别高度。
    moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    baseAxis.moveTo(0.0f);
    return true;
}

bool locateDigitCenters(RecordedPutPose poses[4], float sideM6Extension,
                        const DigitScanProfile &scan)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        scan.motion);
    if (!locateDigit2Pose(poses[2], scan))
    {
        return false;
    }

    const float digit2Base = poses[2].baseAngle;
    const float digit2Horizontal = poses[2].horizontalPosition;
    const float sideHorizontalTarget = std::clamp(
        digit2Horizontal + sideM6Extension,
        Config::HORIZONTAL_MIN_POSITION,
        Config::HORIZONTAL_MAX_POSITION);

    Serial.print("DIGIT 3 PREPOSITION: M6 extension(0.1mm)=");
    Serial.println(sideM6Extension);
    // 数字2识别后，先沿当前M5方向伸出M6，再转动M5到数字3附近。
    // 先伸M6可让夹爪/相机保持在较稳定的径向位置，避免先转底座造成
    // 悬臂姿态突变；随后仍由数字3视觉闭环完成最终校准。
    moveHorizontal(sideHorizontalTarget);
    baseAxis.moveTo(digit2Base + Config::PUT_DIGIT3_M5_OFFSET);
    if (!alignExpectedDigit(3, poses[3], scan))
    {
        return false;
    }
    moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    baseAxis.moveTo(0.0f);
    return true;
}

bool completeDigitPoses(RecordedPutPose poses[4],
                        const Digit1PredictionConfig::Compensation &compensation,
                        float yOffsetTenthMm = DEFAULT_DIGIT_Y_OFFSET_TENTH_MM)
{
    // 2、3的相机结果在识别结束后修正，数字1用修正后的两点进行预测。
    compensateDigitResultY(poses[2], yOffsetTenthMm);
    compensateDigitResultY(poses[3], yOffsetTenthMm);
    if (!predictDigit1Pose(poses[2], poses[3], poses[1], compensation))
    {
        return false;
    }

    Serial.println("ALL DIGIT POSES READY: digit 2/3 vision, digit 1 predicted");
    return true;
}

// M5或ID5储料盘转动前的安全前置动作。
// 顺序固定为：M7升至高位 -> M6收回零位；完成后调用方才能执行旋转。
void prepareArmForSafeRotation()
{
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
    Serial.println("ROTATION SAFE: ID7 high, M6 retracted");
}

void resetArmToHighZero()
{
    prepareArmForSafeRotation();
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.moveTo(0.0f);
    }
}

void takeConfiguredStorageMaterial(const ArmActionConfig::TrayPickupProfile &profile)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient, *profile.motion);
    prepareArmForSafeRotation();
    const auto &grip = profile.gripper;
    gripper.setAngle(grip.open.angle, phaseDelayMs(grip.open.timeMs), grip.open.powerMw);
    delay(phaseDelayMs(grip.openSettleMs));

    storageServo.setSpeed(profile.traySpeed);
    storageServo.setRawAngle(profile.trayAngle);
    storageServo.wait();
    baseAxis.moveTo(profile.m5Angle);
    moveVertical(profile.m7Depth, profile.downVelocity, profile.downAcceleration);
    moveHorizontal(profile.m6Position);
    delay(grip.beforeCloseMs);
    gripper.setAngle(grip.close.angle, phaseDelayMs(grip.close.timeMs), grip.close.powerMw);
    delay(phaseDelayMs(grip.afterCloseMs));
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity, activeActionMotion->m7LiftAcceleration);
}

void runArmSelfTest()
{
    Serial.println("=== PUT SELF TEST: M5 -> M6 -> M7 ===");
    resetArmToHighZero();

    Serial.print("SELF TEST M5 target(0.1deg)=");
    Serial.println(Config::PUT_SELF_TEST_M5_ANGLE);
    baseAxis.moveTo(Config::PUT_SELF_TEST_M5_ANGLE);
    baseAxis.moveTo(0.0f);

    Serial.print("SELF TEST M6 target(0.1mm)=");
    Serial.println(Config::PUT_SELF_TEST_M6_POSITION);
    moveHorizontal(Config::PUT_SELF_TEST_M6_POSITION);
    moveHorizontal(Config::HORIZONTAL_RESET_POSITION);

    Serial.print("SELF TEST M7 target(0.1mm)=");
    Serial.println(Config::PUT_SELF_TEST_M7_POSITION);
    moveVertical(Config::PUT_SELF_TEST_M7_POSITION,
                 Config::M7_SELF_TEST_VELOCITY,
                 Config::M7_SELF_TEST_ACCELERATION);
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);

    Serial.println("=== PUT SELF TEST COMPLETE: M5/M6/M7 reset ===");
}

void takeMaterialFromStorage(uint8_t slotNumber)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::StoragePick::MOTION);
    Serial.print("TAKE MATERIAL FROM STORAGE SLOT ");
    Serial.println(slotNumber);

    // 严格沿用PickStorageTest的取料张爪参数。PutTest放完上一件物料后会
    // 使用openMax()，因此每次取下一件前必须重新张开到PICK_GRIPPER_OPEN_ANGLE。
    // 粗加工区/暂存区取盘中物料：先高位收M6，再转ID5储料盘和M5。
    prepareArmForSafeRotation();
    openPickGripper();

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

    // 与PickStorage相同地抬高并复位M6/M5，但保持夹爪闭合以便搬运。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.moveTo(0.0f);
    }
}

void placeMaterialAtRecordedPose(
    const RecordedPutPose &pose,
    const ArmActionConfig::GroundPlaceProfile &profile = ArmActionConfig::GroundPlace::PROFILE,
    float extraM6ExtensionTenthMm = DIGIT_PLACE_M6_EXTRA_EXTENSION_TENTH_MM)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        *profile.motion);
    Serial.print("PLACE MATERIAL AT RECORDED DIGIT ");
    Serial.println(pose.digit);
    // 从储料盘转向粗加工区/暂存区数字位前，先高位收回M6，再转M5。
    prepareArmForSafeRotation();
    const auto target = digitPlacementPose(pose, profile, extraM6ExtensionTenthMm);
    baseAxis.moveTo(target.baseAngle);
    if (fabsf(target.horizontalPosition - horizontalCommandPosition) > 0.5f)
    {
        moveHorizontal(target.horizontalPosition);
    }
    // 放料必须回到最低高度，并在机械振动停止后才松开夹爪。
    moveVertical(profile.position, profile.velocity, profile.acceleration);
    Serial.print("PLACE: extra ID7 travel wait(ms)=");
    Serial.println(profile.extraWaitMs);
    delay(profile.extraWaitMs);
    Serial.print("PLACE: lowest position reached, settle(ms)=");
    Serial.println(profile.settleMs);
    delay(profile.settleMs);
    Serial.println("PLACE: open gripper after settling");
    gripper.status = FSGP_STATUS_OPEN;
    gripper.setAngle(profile.releaseAngle, profile.releaseTimeMs, profile.releasePowerMw);
    delay(phaseDelayMs(profile.releaseSettleMs));
    resetArmToHighZero();
}

void runPutTestOnce()
{
    runArmSelfTest();
    RecordedPutPose poses[4];
    if (!locateDigitCenters(poses, Config::PUT_SIDE_M6_EXTENSION, DEFAULT_DIGIT_SCAN) ||
        !completeDigitPoses(poses, Digit1PredictionConfig::PutTest::VALUE))
    {
        resetArmToHighZero();
        return;
    }

    resetArmToHighZero();
    for (uint8_t digit = 1; digit <= Config::STORAGE_SLOT_COUNT; ++digit)
    {
        Serial.print("PUT MATERIAL: storage slot -> digit ");
        Serial.println(digit);
        takeMaterialFromStorage(digit);
        placeMaterialAtRecordedPose(poses[digit]);
    }
    Serial.println("PUT TEST COMPLETE: materials placed at digits 1/2/3");
}

#ifdef BLACK_DIGIT2_TEST
bool blackDigit2HardwareReady = false;

void setBlackDigit2FillLight(bool enabled)
{
    const uint8_t command[] = {VisionConfig::FILL_LIGHT_HEADER,
        enabled ? VisionConfig::FILL_LIGHT_ON : VisionConfig::FILL_LIGHT_OFF,
        VisionConfig::FILL_LIGHT_TAIL};
    putCameraSerial.write(command, sizeof(command));
    putCameraSerial.flush();
}

void runBlackDigit2TestOnce()
{
    namespace Test = BlackDigit2TestConfig;
    static_assert(Test::STORAGE_SLOT == 2 && Test::TARGET_DIGIT == 2);
    resetArmToHighZero();
    const auto &open = Test::Scan::OPEN;
    gripper.setAngle(open.angle, open.timeMs, open.powerMw);
    delay(Test::Scan::OPEN_SETTLE_MS);
    setBlackDigit2FillLight(true);
    delay(Test::Scan::FILL_LIGHT_SETTLE_MS);
    RecordedPutPose digit2;
    const bool located = locateDigit2Pose(digit2, BLACK_DIGIT_SCAN, false);
    setBlackDigit2FillLight(false);
    if (!located)
    {
        resetArmToHighZero();
        Serial.println("BLACK DIGIT 2 TEST: digit 2 alignment failed");
        return;
    }

    compensateDigitResultY(digit2);
    Serial.println("BLACK DIGIT 2 TEST: take black material from slot 2");
    takeConfiguredStorageMaterial(Test::TrayPick::PROFILE);
    placeMaterialAtRecordedPose(digit2, Test::Place::PROFILE, Test::Place::M6_EXTRA_EXTENSION_MM * 10.0f);
    Serial.println("BLACK DIGIT 2 TEST COMPLETE: slot 2 -> digit 2");
}
#endif
} // namespace

#ifndef PUTTEST_SETUP_NAME
#define PUTTEST_SETUP_NAME setup
#endif
#ifndef PUTTEST_LOOP_NAME
#define PUTTEST_LOOP_NAME loop
#endif

extern "C" void PUTTEST_SETUP_NAME()
{
#ifdef BLACK_DIGIT2_TEST
    Serial.begin(Config::SERIAL_BAUDRATE);
    pinMode(Config::START_BUTTON_PIN, INPUT_PULLUP);
    rawButton = stableButton = digitalRead(Config::START_BUTTON_PIN);
    buttonChangedAt = millis();
    lockChassis();
    blackDigit2HardwareReady = initializeHardware() && storageServo.isOnline;
    digitReceiver.initialize();
    setBlackDigit2FillLight(false);
    Serial.println(blackDigit2HardwareReady
                       ? "BLACK DIGIT 2 TEST READY: load slot 2 and press PB9"
                       : "BLACK DIGIT 2 TEST: hardware initialization failed");
#else
    storageTestSetup();
    digitReceiver.initialize();
    Serial.println("=== PUT TEST READY ===");
    Serial.println("PB9: record digits 2/3, predict digit 1, then place materials");
#endif
}

extern "C" void PUTTEST_LOOP_NAME()
{
    serviceLockedChassis();
    if (startPressed())
    {
#ifdef BLACK_DIGIT2_TEST
        if (blackDigit2HardwareReady) runBlackDigit2TestOnce();
#else
        runPutTestOnce();
#endif
    }
    delay(1);
}

extern "C" void M7DigitHeightTest_Setup()
{
    Serial.begin(Config::SERIAL_BAUDRATE);
    delay(Config::POWER_STABILIZE_MS);

    pinMode(Config::START_BUTTON_PIN, INPUT_PULLUP);
    rawButton = stableButton = digitalRead(Config::START_BUTTON_PIN);
    buttonChangedAt = millis();
    lockChassis();

    // 测试入口只初始化M7。上电前必须先确认M7位于机械高位，当前点将被设为0。
    ttlProtocol.init(&ttlSerial, Config::SERIAL_BAUDRATE);
    verticalStepper.init();
    verticalStepper.set(Config::M7_DIGIT_SCAN_VELOCITY,
                        phaseAcceleration(Config::M7_DIGIT_SCAN_ACCELERATION),
                        Config::VERTICAL_POSITIVE_DIRECTION,
                        LEAD_SCREW_TENTH_MM_PER_REV,
                        MICROSTEPS);
    ttlProtocol.Emm_V5_En_Control(Config::VERTICAL_ID, true, false);
    delay(100);
    ttlProtocol.Emm_V5_Reset_CurPos_To_Zero(Config::VERTICAL_ID);
    delay(100);
    verticalCommandPosition = Config::VERTICAL_HIGH_POSITION;
    m7DigitHeightCommandSent = false;

    Serial.println();
    Serial.println("=== M7 DIGIT HEIGHT TEST READY ===");
    Serial.print("TARGET M7(0.1mm)=");
    Serial.println(Config::PUT_LOWEST_POSITION);
    Serial.println("Confirm M7 is at the high zero position, then press PB9 once.");
}

extern "C" void M7DigitHeightTest_Loop()
{
    serviceLockedChassis();
    if (!m7DigitHeightCommandSent && startPressed())
    {
        Serial.println("M7 DIGIT HEIGHT TEST: move to digit recognition height");
        moveVertical(Config::PUT_LOWEST_POSITION,
                     Config::M7_DIGIT_SCAN_VELOCITY,
                     Config::M7_DIGIT_SCAN_ACCELERATION);
        m7DigitHeightCommandSent = true;
        Serial.println("M7 DIGIT HEIGHT TEST: target command sent; hold position");
    }
    delay(1);
}
