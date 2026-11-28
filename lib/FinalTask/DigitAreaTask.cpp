#include "FinalTask.h"
#include "BlackMaterialConfig.h"
#include "MaterialColor.h"

// 复用PutTest及其内部PickStorageTest/StorageTest的全部实机参数。
#define PUTTEST_SETUP_NAME putTestEmbeddedSetup
#define PUTTEST_LOOP_NAME putTestEmbeddedLoop
#define FINAL_TASK_EMBEDDED
#include "../DigitAreaRuntime/DigitAreaRuntimeImpl.h"
#undef FINAL_TASK_EMBEDDED

void FinalTask_BeginRawAreaArmReset();
void FinalTask_ServiceRawAreaArmReset();
bool FinalTask_RawAreaArmResetComplete();
void FinalTask_BeginRawPickupTravel();

namespace
{
enum class AreaResetBackend : uint8_t
{
    None,
    Raw,
    RawTray,
    Digit
};

AreaResetBackend areaResetBackend = AreaResetBackend::None;
uint32_t rawTrayResetStartedAt = 0;
bool digitAreaResetActive = false;
uint32_t digitAreaResetReadyAt = 0;
bool baseOnlyResetActive = false;
bool rawAreaTravelPending = false;
}
#undef PUTTEST_SETUP_NAME
#undef PUTTEST_LOOP_NAME

namespace
{
static_assert(ArmConfig::M5_STOW_ANGLE >= Config::BASE_MIN_ANGLE &&
              ArmConfig::M5_STOW_ANGLE <= Config::BASE_MAX_ANGLE,
              "Startup M5 angle must be within the base travel limits");
static_assert(ArmConfig::M6_START_EXTENSION_TENTH_MM >= Config::HORIZONTAL_RESET_POSITION &&
              ArmConfig::M6_START_EXTENSION_TENTH_MM <= Config::HORIZONTAL_MAX_POSITION,
              "Startup M6 extension must be within the horizontal travel limits");
constexpr uint8_t FILL_LIGHT_COMMAND_HEADER = 0xA5;
constexpr uint8_t FILL_LIGHT_COMMAND_ON = 0x01;
constexpr uint8_t FILL_LIGHT_COMMAND_OFF = 0x00;
constexpr uint8_t FILL_LIGHT_COMMAND_TAIL = 0x5A;
constexpr uint32_t FILL_LIGHT_ON_SETTLE_MS = 200; // [实机必调] 开灯后等待曝光稳定
constexpr int DIGIT_SCAN_GRIPPER_OPEN_ANGLE = ArmActionConfig::DigitScan::GRIPPER_OPEN_ANGLE_DEG;
constexpr float VISION_STORAGE_TRAY_ANGLE = 88.0f; // [实机必调] 数字/颜色识别时ID5储料盘避让角
constexpr uint32_t VISION_STORAGE_TRAY_SETTLE_MS = 0; // 储料盘转到视觉避让角后的停稳时间
constexpr float TEMP_COLOR_CENTER_TOLERANCE_PX = ArmActionConfig::TemporaryScan::CENTER_TOLERANCE_PX;
constexpr uint8_t TEMP_COLOR_STABLE_FRAME_COUNT = ArmActionConfig::TemporaryScan::STABLE_FRAME_COUNT;
constexpr uint32_t TEMP_COLOR_ALIGN_TIMEOUT_MS = ArmActionConfig::TemporaryScan::ALIGN_TIMEOUT_MS;
constexpr uint8_t STACKING_COUPLING_DIGIT = 2; // 第二轮最终放料区只识别中间环物料圆心
#ifdef ROBOT_GRID_CHASSIS
namespace BlackDigit = BlackMaterialConfig::GridDigit;
constexpr const auto &BLACK_TRAY_PICK = BlackDigit2TestConfig::TrayPick::PROFILE;
constexpr const auto &BLACK_GROUND_PLACE = BlackDigit2TestConfig::Place::PROFILE;
constexpr const auto &BLACK_STACK_PLACE = BlackDigit::STACK_PLACE;
constexpr float BLACK_M6_EXTRA_EXTENSION_TENTH_MM = BlackDigit2TestConfig::Place::M6_EXTRA_EXTENSION_MM * 10.0f;
constexpr float BLACK_DIGIT_Y_OFFSET_TENTH_MM =
    BlackDigitScan::RESULT_CAMERA_Y_OFFSET_MM * 10.0f * BlackDigitScan::HORIZONTAL_DIRECTION_SIGN;
RecordedPutPose firstPickBackDigitCenters[4];
Digit1PredictionConfig::Compensation firstPickBackDigit1Compensation{};
#else
constexpr const auto &BLACK_TRAY_PICK = BlackMaterialConfig::TrayPick::PROFILE;
constexpr const auto &BLACK_GROUND_PLACE = BlackMaterialConfig::DigitPlace::GROUND;
constexpr const auto &BLACK_STACK_PLACE = BlackMaterialConfig::DigitPlace::STACK;
constexpr float BLACK_M6_EXTRA_EXTENSION_TENTH_MM = BlackMaterialConfig::DigitPlace::EXTRA_M6_EXTENSION_MM * 10.0f;
#endif
constexpr float STACKING_Y_OFFSET_TENTH_MM =
    cameraResultYOffsetTenthMm(ArmActionConfig::TemporaryScan::HORIZONTAL_DIRECTION_SIGN);
bool finalArmInitialized = false;
RecordedPutPose firstPickBackPoses[4];
bool firstPickBackPosesValid = false;
RecordedPutPose firstStackingPoses[4];
bool firstStackingPosesValid = false;
float firstLayerAnchorM6ExtensionTenthMm = DIGIT_PLACE_M6_EXTRA_EXTENSION_TENTH_MM;
float firstLayerAnchorYOffsetTenthMm = STACKING_Y_OFFSET_TENTH_MM;
bool digitAreaPreparedOnArrival = false;
bool storageTrayAtVisionAngle = false;
uint32_t storageTrayVisionReadyAt = 0;

enum class DigitAreaTravelState : uint8_t
{
    None,
    WaitingForReset,
    WaitingForBase,
    Lowering,
    Ready,
    Failed
};

DigitAreaTravelState digitAreaTravelState = DigitAreaTravelState::None;
const DigitScanProfile *travelDigitScan = &DEFAULT_DIGIT_SCAN;
float travelScanPosition = Config::PUT_LOWEST_POSITION;
bool travelReuseStackingCoordinates = false;
uint32_t travelScanReadyAt = 0;

struct TemporaryColorFrame
{
    int8_t dx = 0;
    int8_t dy = 0;
    uint8_t color = 0;
};

struct ArmPlanePoint
{
    float x = 0.0f;
    float y = 0.0f;
};

bool poseToArmPlanePoint(const RecordedPutPose &pose, ArmPlanePoint &point)
{
    const float radius =
        Config::PUT_ARM_ZERO_LENGTH + pose.horizontalPosition;
    if (radius <= 0.0f)
    {
        return false;
    }
    const float angle =
        pose.baseAngle * static_cast<float>(M_PI) / 1800.0f;
    point.x = radius * std::cos(angle);
    point.y = radius * std::sin(angle);
    return true;
}

bool armPlanePointToPose(const ArmPlanePoint &point,
                         uint8_t digit,
                         float verticalPosition,
                         float referenceBase,
                         RecordedPutPose &pose)
{
    const float radius = std::hypot(point.x, point.y);
    const float calculatedHorizontal =
        radius - Config::PUT_ARM_ZERO_LENGTH;
    // 第二轮耦合坐标超过M6正向限位时，取计算值与上限中的较小值继续作业。
    const float limitedHorizontal =
        std::min(calculatedHorizontal, Config::HORIZONTAL_MAX_POSITION);
    const float canonicalBase =
        std::atan2(point.y, point.x) * 1800.0f /
        static_cast<float>(M_PI);

    float selectedBase = canonicalBase;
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
        const float distance = std::fabs(candidate - referenceBase);
        if (distance < bestDistance)
        {
            selectedBase = candidate;
            bestDistance = distance;
            baseInRange = true;
        }
    }

    if (!baseInRange ||
        limitedHorizontal < Config::HORIZONTAL_MIN_POSITION)
    {
        Serial.print("DIGIT COUPLING ERROR: digit/M5/M6 out of range=");
        Serial.print(digit);
        Serial.print('/');
        Serial.print(selectedBase);
        Serial.print('/');
        Serial.println(calculatedHorizontal);
        return false;
    }

    if (limitedHorizontal != calculatedHorizontal)
    {
        Serial.print("DIGIT COUPLING M6 LIMIT: digit/calculated/used(0.1mm)=");
        Serial.print(digit);
        Serial.print('/');
        Serial.print(calculatedHorizontal);
        Serial.print('/');
        Serial.println(limitedHorizontal);
    }

    pose.baseAngle = selectedBase;
    pose.horizontalPosition = limitedHorizontal;
    pose.verticalPosition = verticalPosition;
    pose.digit = digit;
    return true;
}

bool coupleSecondRoundPoses(const RecordedPutPose firstRound[4],
                            const RecordedPutPose &secondDigit2,
                            RecordedPutPose secondRound[4], uint8_t onlyDigit = 0)
{
    ArmPlanePoint firstDigit2Point;
    ArmPlanePoint secondDigit2Point;
    if (!poseToArmPlanePoint(firstRound[2], firstDigit2Point) ||
        !poseToArmPlanePoint(secondDigit2, secondDigit2Point))
    {
        Serial.println("DIGIT COUPLING ERROR: invalid digit 2 pose");
        return false;
    }

    const float offsetX = secondDigit2Point.x - firstDigit2Point.x;
    const float offsetY = secondDigit2Point.y - firstDigit2Point.y;
    const float baseOffset =
        secondDigit2.baseAngle - firstRound[2].baseAngle;
    secondRound[2] = secondDigit2;

    const uint8_t firstDigit = onlyDigit == 0 ? 1 : onlyDigit;
    const uint8_t lastDigit = onlyDigit == 0 ? 3 : onlyDigit;
    for (uint8_t digit = firstDigit; digit <= lastDigit; ++digit)
    {
        if (digit == 2)
        {
            continue;
        }
        ArmPlanePoint firstPoint;
        if (!poseToArmPlanePoint(firstRound[digit], firstPoint))
        {
            Serial.print("DIGIT COUPLING ERROR: invalid first-round digit ");
            Serial.println(digit);
            return false;
        }
        const ArmPlanePoint coupledPoint = {
            firstPoint.x + offsetX,
            firstPoint.y + offsetY};
        if (!armPlanePointToPose(coupledPoint,
                                 digit,
                                 secondDigit2.verticalPosition,
                                 firstRound[digit].baseAngle + baseOffset,
                                 secondRound[digit]))
        {
            return false;
        }
    }

    Serial.print("SECOND ROUND COUPLING: offset X/Y(0.1mm)=");
    Serial.print(offsetX);
    Serial.print('/');
    Serial.println(offsetY);
    for (uint8_t digit = firstDigit; digit <= lastDigit; ++digit)
    {
        Serial.print("COUPLED DIGIT pose digit/M5/M6=");
        Serial.print(digit);
        Serial.print('/');
        Serial.print(secondRound[digit].baseAngle);
        Serial.print('/');
        Serial.println(secondRound[digit].horizontalPosition);
    }
    return true;
}

#ifdef ROBOT_GRID_CHASSIS
bool resolveBlackDigitPose(const RecordedPutPose centers[4], uint8_t digit,
                           const Digit1PredictionConfig::Compensation &digit1Compensation,
                           RecordedPutPose &pose)
{
    if (digit == 1)
    {
        auto digit2 = centers[2];
        auto digit3 = centers[3];
        compensateDigitResultY(digit2, BLACK_DIGIT_Y_OFFSET_TENTH_MM);
        compensateDigitResultY(digit3, BLACK_DIGIT_Y_OFFSET_TENTH_MM);
        return predictDigit1Pose(digit2, digit3, pose, digit1Compensation);
    }
    pose = centers[digit];
    compensateDigitResultY(pose, BLACK_DIGIT_Y_OFFSET_TENTH_MM);
    return true;
}

bool coupleBlackPickBackPose(const RecordedPutPose &secondCenter, uint8_t digit,
                             RecordedPutPose &pose)
{
    auto secondDigit2 = secondCenter;
    compensateDigitResultY(secondDigit2, BLACK_DIGIT_Y_OFFSET_TENTH_MM);
    if (digit == 2)
    {
        pose = secondDigit2;
        return true;
    }

    RecordedPutPose firstRound[4];
    firstRound[2] = firstPickBackDigitCenters[2];
    compensateDigitResultY(firstRound[2], BLACK_DIGIT_Y_OFFSET_TENTH_MM);
    if (!resolveBlackDigitPose(firstPickBackDigitCenters, digit,
                              firstPickBackDigit1Compensation, firstRound[digit]))
    {
        return false;
    }
    RecordedPutPose secondRound[4];
    if (!coupleSecondRoundPoses(firstRound, secondDigit2, secondRound, digit))
    {
        return false;
    }
    pose = secondRound[digit];
    return true;
}
#endif

class TemporaryColorReceiver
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

    bool poll(TemporaryColorFrame &frame)
    {
        while (putCameraSerial.available())
        {
            const uint8_t value = static_cast<uint8_t>(putCameraSerial.read());
            if (count == 0)
            {
                if (value != 0xAA)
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
            if (packet[0] != 0xAA || packet[4] != 0xBB)
            {
                continue;
            }
            frame.dx = static_cast<int8_t>(packet[1]);
            frame.dy = static_cast<int8_t>(packet[2]);
            frame.color = packet[3];
            return true;
        }
        return false;
    }

private:
    uint8_t packet[5] = {0};
    uint8_t count = 0;
};

TemporaryColorReceiver temporaryColorReceiver;

void setCameraFillLight(bool enabled, uint32_t settleMs = FILL_LIGHT_ON_SETTLE_MS)
{
    const uint8_t command[3] = {
        FILL_LIGHT_COMMAND_HEADER,
        enabled ? FILL_LIGHT_COMMAND_ON : FILL_LIGHT_COMMAND_OFF,
        FILL_LIGHT_COMMAND_TAIL};
    // 相机没有命令应答，重复发送可避免切换UART对象后的首帧丢失。
    for (uint8_t retry = 0; retry < 3; ++retry)
    {
        putCameraSerial.write(command, sizeof(command));
        putCameraSerial.flush();
        delay(20);
    }
    Serial.println(enabled ? "CAMERA FILL LIGHT: ON" : "CAMERA FILL LIGHT: OFF");
    if (enabled)
    {
        delay(settleMs);
        digitReceiver.discard();
    }
}

void commandStorageTrayToVisionAngle(bool keepTravelScanPose = false)
{
    // 到站承接途中姿态时，M6已收回，保持M7识别高度直接转出ID5。
    // 区域内其他储料盘旋转仍按原流程先高位收回M6。
    if (!keepTravelScanPose)
    {
        prepareArmForSafeRotation();
    }
    Serial.print("VISION STORAGE TRAY: angle(deg)=");
    Serial.println(VISION_STORAGE_TRAY_ANGLE);
    storageServo.setRawAngle(VISION_STORAGE_TRAY_ANGLE);
    storageTrayAtVisionAngle = false;
    storageTrayVisionReadyAt = millis() + (keepTravelScanPose
        ? std::max(VISION_STORAGE_TRAY_SETTLE_MS, Config::STORAGE_SETTLE_MS)
        : VISION_STORAGE_TRAY_SETTLE_MS);
}

void waitStorageTrayAtVisionAngle()
{
    while (static_cast<int32_t>(millis() - storageTrayVisionReadyAt) < 0)
    {
        serviceLockedChassis();
        delay(1);
    }
    storageTrayAtVisionAngle = true;
}

void moveStorageTrayToVisionAngle()
{
    commandStorageTrayToVisionAngle();
    waitStorageTrayAtVisionAngle();
}

void openGripperForDigitScan()
{
    Serial.print("DIGIT SCAN GRIPPER ANGLE=");
    Serial.println(DIGIT_SCAN_GRIPPER_OPEN_ANGLE);
    gripper.setAngle(DIGIT_SCAN_GRIPPER_OPEN_ANGLE,
                     phaseDelayMs(ArmActionConfig::DigitScan::GRIPPER_OPEN_TIME_MS),
                     ArmActionConfig::DigitScan::GRIPPER_OPEN_POWER_MW);
    delay(phaseDelayMs(ArmActionConfig::DigitScan::GRIPPER_OPEN_SETTLE_MS));
}

void applyTemporaryColorCorrection(const TemporaryColorFrame &frame,
                                   float materialHeightTenthMm)
{
    const float currentHeightMm = verticalCommandPosition / 10.0f;
    const float cameraHeight = Config::PUT_CAMERA_INSTALL_HEIGHT_MM - currentHeightMm;
    const float targetTopHeight = Config::PUT_TARGET_TOP_HEIGHT_MM +
                                  materialHeightTenthMm / 10.0f;
    const float deltaHeight = cameraHeight - targetTopHeight;
    const float scale =
        (((Config::PUT_CAMERA_INITIAL_SCALE_MM - Config::PUT_CAMERA_ZERO_SCALE_MM) /
              Config::PUT_CAMERA_INSTALL_HEIGHT_MM * deltaHeight) +
         Config::PUT_CAMERA_ZERO_SCALE_MM) /
        Config::PUT_CAMERA_IMAGE_HEIGHT_PX;
    const float tangentialCorrection =
        frame.dx * scale * 10.0f * ArmActionConfig::TemporaryScan::VISION_X_GAIN *
        ArmActionConfig::TemporaryScan::BASE_DIRECTION_SIGN;
    const float radialCorrection =
        frame.dy * scale * 10.0f * ArmActionConfig::TemporaryScan::VISION_Y_GAIN *
        ArmActionConfig::TemporaryScan::HORIZONTAL_DIRECTION_SIGN;
    const float horizontalTarget = std::clamp(
        horizontalCommandPosition + radialCorrection,
        Config::HORIZONTAL_MIN_POSITION,
        Config::HORIZONTAL_MAX_POSITION);
    const float armRadius = std::max(
        Config::PUT_ARM_ZERO_LENGTH + horizontalTarget, 1.0f);
    const float angleCorrection =
        atan2f(tangentialCorrection, armRadius) *
        (1800.0f / static_cast<float>(M_PI));

    Serial.print("TEMP COLOR CORRECTION: scale/M5delta/M6target=");
    Serial.print(scale, 4);
    Serial.print('/');
    Serial.print(angleCorrection, 3);
    Serial.print('/');
    Serial.println(horizontalTarget, 3);
    baseAxis.moveTo(baseAxis.position() + angleCorrection);
    moveHorizontal(horizontalTarget);
    delay(phaseDelayMs(ArmActionConfig::TemporaryScan::VISION_SETTLE_MS));
}

bool alignTemporaryMaterialCenter(RecordedPutPose &pose,
                                  float scanPosition,
                                  bool keepPreparedScanPose = false)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::TemporaryScan::MOTION);
    Serial.print("TEMP CENTER PREPOSITION: M5/M6/ID7=");
    Serial.print(pose.baseAngle);
    Serial.print('/');
    Serial.print(pose.horizontalPosition);
    Serial.print('/');
    Serial.println(scanPosition);

    // 2号环的M5方向已在途中高位转好才下降，承接途中姿态时不重复抬升。
    if (!keepPreparedScanPose)
    {
        prepareArmForSafeRotation();
        baseAxis.moveTo(pose.baseAngle);
    }
    if (fabsf(pose.horizontalPosition - horizontalCommandPosition) > 0.5f)
    {
        moveHorizontal(pose.horizontalPosition);
    }
    if (fabsf(verticalCommandPosition - scanPosition) > 0.5f)
    {
        moveVertical(scanPosition,
                     ArmActionConfig::TemporaryScan::M7_DOWN_VELOCITY,
                     ArmActionConfig::TemporaryScan::M7_DOWN_ACCELERATION);
    }

    // 本批只对准2号环物料一次，先清除途中积累的旧帧。
    temporaryColorReceiver.discard();
    uint8_t stableFrames = 0;
    const uint32_t startedAt = millis();
    while (millis() - startedAt < TEMP_COLOR_ALIGN_TIMEOUT_MS)
    {
        serviceLockedChassis();
        TemporaryColorFrame frame;
        if (!temporaryColorReceiver.poll(frame))
        {
            delay(1);
            continue;
        }
        // 第二轮最终放料区只使用圆心坐标纠偏；二维码颜色已经决定了物料
        // 的储料盘槽位和放置顺序，此处不再过滤相机返回的颜色字段。
        const float distance = sqrtf(
            static_cast<float>(frame.dx * frame.dx + frame.dy * frame.dy));
        Serial.print("TEMP CENTER: cameraColor/dx/dy/r=");
        Serial.print(frame.color);
        Serial.print('/');
        Serial.print(frame.dx);
        Serial.print('/');
        Serial.print(frame.dy);
        Serial.print('/');
        Serial.println(distance);

        if (distance <= TEMP_COLOR_CENTER_TOLERANCE_PX)
        {
            ++stableFrames;
            if (stableFrames >= TEMP_COLOR_STABLE_FRAME_COUNT)
            {
                pose.baseAngle = baseAxis.position();
                pose.horizontalPosition = horizontalCommandPosition;
                pose.verticalPosition = scanPosition;
                Serial.print("TEMP COLOR POSE UPDATED: M5/M6=");
                Serial.print(pose.baseAngle);
                Serial.print('/');
                Serial.println(pose.horizontalPosition);
                return true;
            }
            continue;
        }

        stableFrames = 0;
        const float materialHeightTenthMm =
            std::max(ArmActionConfig::TemporaryScan::GROUND_REFERENCE_POSITION_TENTH_MM - scanPosition, 0.0f);
        applyTemporaryColorCorrection(frame, materialHeightTenthMm);
        temporaryColorReceiver.discard();
    }

    Serial.println("TEMP CENTER ERROR: ring 2 alignment timeout");
    return false;
}

void takeMaterialFromRecordedDigit(const RecordedPutPose &pose, bool black)
{
    const auto &profile = black ? BlackMaterialConfig::DigitPick::PROFILE : ArmActionConfig::GroundPick::PROFILE;
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        *profile.motion);
    Serial.print("PICK BACK FROM DIGIT ");
    Serial.println(pose.digit);

    // 不再绕行M5零位；只执行旋转前必需的安全动作：M7升至高位、M6收回。
    // 随后从当前位置直接转向已记录的地面物料坐标。
    prepareArmForSafeRotation();

    // 地面夹取使用自己的夹爪参数，不再复用储料盘夹取参数。
    const auto &grip = profile.gripper;
    gripper.setAngle(grip.open.angle, phaseDelayMs(grip.open.timeMs), grip.open.powerMw);
    delay(phaseDelayMs(grip.openSettleMs));
    const uint8_t targetIndex = constrain(pose.digit, 1, 3) - 1;
    baseAxis.moveTo(pose.baseAngle + profile.m5Offsets[targetIndex]);
    // 保持M7高位伸长M6，等待M6停稳后再分段下降到夹取高度。
    moveHorizontal(pose.horizontalPosition + profile.m6Offsets[targetIndex]);
    moveVertical(profile.approachDepth, profile.approachVelocity, profile.approachAcceleration);
    moveVertical(profile.pickupDepth, profile.downVelocity, profile.downAcceleration);
    delay(profile.extraTravelWaitMs);
    delay(grip.beforeCloseMs);
    Serial.println("GROUND PICK: close gripper");
    gripper.setAngle(grip.close.angle, phaseDelayMs(grip.close.timeMs), grip.close.powerMw);
    delay(phaseDelayMs(grip.afterCloseMs));
    // 原本由紧接着的回存函数抬高；现在在此执行同一次抬高，速度归地面夹取管理。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
}

void takeMaterialFromStorageContinuous(uint8_t slotNumber, bool black)
{
    Serial.print("CONTINUOUS TAKE FROM STORAGE SLOT ");
    Serial.println(slotNumber);
    if (black)
    {
        takeConfiguredStorageMaterial(BLACK_TRAY_PICK);
        return;
    }
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::StoragePick::MOTION);
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    // 粗加工区和暂存区取料统一时序：M7高位 -> M6收回 -> ID5转盘 -> M5转向。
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
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
}

void placeMaterialBackIntoStorage(uint8_t slotNumber, bool black)
{
    namespace Place = ArmActionConfig::GroundToStorage;
    namespace BlackTray = BlackMaterialConfig::Tray;
    static constexpr ArmActionConfig::TrayDropProfile regularDrop = {
        &Place::MOTION, Place::M7_POSITION_TENTH_MM, Place::M7_DOWN_VELOCITY,
        Place::M7_DOWN_ACCELERATION, Place::ID5_SPEED,
        {Place::GRIPPER_RELEASE_ANGLE_DEG, Place::GRIPPER_RELEASE_TIME_MS, Place::GRIPPER_RELEASE_POWER_MW},
        Place::BEFORE_RELEASE_MS, Place::AFTER_RELEASE_MS};
    const auto &profile = black ? BlackMaterialConfig::TRAY_DROP : regularDrop;
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        *profile.motion);
    slotNumber = constrain(slotNumber, 1, Config::STORAGE_SLOT_COUNT);
    Serial.print("RETURN MATERIAL TO STORAGE SLOT ");
    Serial.println(slotNumber);

    // 从粗加工区/暂存区回存前，先高位收M6，再转动储料盘和M5。
#ifdef ROBOT_GRID_CHASSIS
    {
        ArmActionConfig::MotionScope retractMotion(activeActionMotion, activeTimeCoefficient,
            black ? BlackDigit::TRAY_RETRACT_MOTION : *profile.motion);
        prepareArmForSafeRotation();
    }
#else
    prepareArmForSafeRotation();
#endif
    storageServo.setSpeed(profile.traySpeed);
    storageServo.setRawAngle(black ? BlackTray::ID5_ANGLE_DEG : Place::ID5_SLOT_ANGLES_DEG[slotNumber - 1]);
    storageServo.wait();
    baseAxis.moveTo(black ? BlackTray::M5_ANGLE_TENTH_DEG : Place::M5_SLOT_ANGLES_TENTH_DEG[slotNumber - 1]);
    const float horizontalTarget = black ? BlackTray::M6_POSITION_TENTH_MM
                                         : Place::M6_SLOT_POSITIONS_TENTH_MM[slotNumber - 1];
    if (fabsf(horizontalTarget -
              horizontalCommandPosition) > 0.5f)
    {
        moveHorizontal(horizontalTarget);
    }
    moveVertical(profile.depth, profile.velocity, profile.acceleration);
    delay(profile.beforeReleaseMs);
    gripper.setAngle(profile.release.angle, phaseDelayMs(profile.release.timeMs), profile.release.powerMw);
    delay(phaseDelayMs(profile.afterReleaseMs));
    // 中间动作只抬升M7；三件全部完成后统一复位。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
}

void placeMaterialAtDepth(const RecordedPutPose &pose, float placeDepth,
                          const ArmActionConfig::GroundPlaceProfile &profile)
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        *profile.motion);
    Serial.print("PLACE MATERIAL AT RECORDED DIGIT/DEPTH=");
    Serial.print(pose.digit);
    Serial.print('/');
    Serial.println(placeDepth);
    // 从储料盘转向粗加工区/暂存区数字位前，先高位收回M6，再转M5。
    prepareArmForSafeRotation();
    baseAxis.moveTo(pose.baseAngle);
    if (fabsf(pose.horizontalPosition - horizontalCommandPosition) > 0.5f)
    {
        moveHorizontal(pose.horizontalPosition);
    }
    moveVertical(placeDepth,
                 profile.velocity,
                 profile.acceleration);
    delay(profile.extraWaitMs);
    delay(profile.settleMs);
    gripper.status = FSGP_STATUS_OPEN;
    gripper.setAngle(profile.releaseAngle, profile.releaseTimeMs, profile.releasePowerMw);
    delay(phaseDelayMs(profile.releaseSettleMs));
    // 中间动作只抬升M7，下一件从当前M5/M6坐标直接转移。
    moveVertical(Config::VERTICAL_HIGH_POSITION,
                 activeActionMotion->m7LiftVelocity,
                 activeActionMotion->m7LiftAcceleration);
}
// 只由主循环的机械臂service调用；运动等待均分帧处理，不阻塞底盘出脉冲。
void serviceDigitAreaTravel()
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        travelReuseStackingCoordinates ? ArmActionConfig::TemporaryScan::MOTION
                                       : travelDigitScan->motion);
    switch (digitAreaTravelState)
    {
    case DigitAreaTravelState::WaitingForReset:
        if (travelReuseStackingCoordinates && !firstStackingPosesValid)
        {
            Serial.println("TRAVEL SCAN ERROR: first-layer pose unavailable");
            digitAreaTravelState = DigitAreaTravelState::Failed;
            return;
        }
        // 此时M5/M6/M7离区复位已完成，才能把共享硬件切到数字区控制对象。
        if (!prepareDigitAreaHardwareForFinalTask())
        {
            Serial.println("TRAVEL SCAN ERROR: digit hardware preparation failed");
            digitAreaTravelState = DigitAreaTravelState::Failed;
            return;
        }
        // 途中保持ID5在离区复位角，不发送识别角命令；到站后再转出。
        if (travelReuseStackingCoordinates)
        {
            // 第二批最终放料先在M7高位、M6收回时转到2号环底层物料方向。
            // M6仍保持收回，抵达后再伸出，避免带着伸出的机械臂行驶。
            baseAxis.startMoveTo(firstStackingPoses[STACKING_COUPLING_DIGIT].baseAngle);
        }
        digitAreaTravelState = DigitAreaTravelState::WaitingForBase;
        return;

    case DigitAreaTravelState::WaitingForBase:
        // service()在下一拍更新到位角度，不能只检查isRunning()而留下旧坐标。
        if (baseAxis.service())
        {
            return;
        }
        Serial.print("TRAVEL SCAN: lower M7 while chassis travels, target(0.1mm)=");
        Serial.println(travelScanPosition);
        startVerticalMove(travelScanPosition,
                          travelReuseStackingCoordinates ? ArmActionConfig::TemporaryScan::M7_DOWN_VELOCITY
                                                         : travelDigitScan->m7Velocity,
                          travelReuseStackingCoordinates ? ArmActionConfig::TemporaryScan::M7_DOWN_ACCELERATION
                                                         : travelDigitScan->m7Acceleration);
        travelScanReadyAt = millis() + phaseDelayMs(activeActionMotion->m7SettleMs);
        digitAreaTravelState = DigitAreaTravelState::Lowering;
        return;

    case DigitAreaTravelState::Lowering:
        // 沿用现有TTL轴固定运动等待；到站过早时由ARM_RESET_WAIT等待剩余时间。
        if (static_cast<int32_t>(millis() - travelScanReadyAt) >= 0)
        {
            digitAreaTravelState = DigitAreaTravelState::Ready;
            Serial.println("TRAVEL SCAN: M7 ready; ID5 vision angle deferred until arrival");
        }
        return;

    default:
        return;
    }
}
} // namespace

bool FinalTask_InitArm()
{
    if (finalArmInitialized)
    {
        return true;
    }

    if (!initializeHardware())
    {
        return false;
    }
    digitReceiver.initialize();
    finalArmInitialized = true;
    return true;
}

static bool startStorageTrayReset()
{
    // 原料区与数字区复用同一硬件串口；每次出口复位前重新绑定通信对象。
    servoProtocol.init(&servoSerial, Config::SERIAL_BAUDRATE);
    storageServo.init();
    if (!storageServo.isOnline)
    {
        Serial.println("STORAGE RESET ERROR: tray servo is offline; continue route");
        return false;
    }
    storageServo.setSpeed(Config::STORAGE_SERVO_SPEED);

    Serial.print("STORAGE RESET: angle(deg)=");
    Serial.println(Config::STORAGE_INITIAL_ANGLE);
    storageServo.setRawAngle(Config::STORAGE_INITIAL_ANGLE);
    digitAreaPreparedOnArrival = false;
    storageTrayAtVisionAngle = false;
    return true;
}

bool FinalTask_ResetStorageTray()
{
    if (!startStorageTrayReset()) return false;

    // 固定等待期间持续服务异步机械臂复位，使M5/M6/M7与ID5储料盘并行运动。
    // 不使用库的wait()，避免最长约60秒的不可控阻塞。
    const uint32_t resetStartedAt = millis();
    while (millis() - resetStartedAt < Config::STORAGE_RESET_SETTLE_MS)
    {
        FinalTask_ServiceArmReset();
        delay(1);
    }
    return true;
}

void FinalTask_BeginDigitAreaTravel(bool reuseStackingCoordinates,
                                   float scanPosition, [[maybe_unused]] bool useBlackScan)
{
    if (!finalArmInitialized)
    {
        return;
    }
    travelReuseStackingCoordinates = reuseStackingCoordinates;
#ifdef ROBOT_GRID_CHASSIS
    travelDigitScan = useBlackScan ? &BLACK_DIGIT_SCAN : &DEFAULT_DIGIT_SCAN;
#endif
    travelScanPosition = scanPosition >= 0.0f
        ? scanPosition
        : (reuseStackingCoordinates ? ArmActionConfig::TemporaryScan::M7_POSITION_TENTH_MM
                                    : travelDigitScan->m7Position);
    digitAreaPreparedOnArrival = false;
    digitAreaTravelState = DigitAreaTravelState::WaitingForReset;
    Serial.println("TRAVEL SCAN: queued after area reset");
}

void FinalTask_BeginRawAreaTravel()
{
    if (!finalArmInitialized)
    {
        return;
    }
    // 等待当前数字区离场复位或首轮M5回零完成，再切换原料区的共享对象。
    rawAreaTravelPending = true;
    Serial.println("RAW TRAVEL: queued after arm reset");
}

bool FinalTask_PrepareDigitAreaOnArrival()
{
    if (!finalArmInitialized)
    {
        return false;
    }
    if (digitAreaTravelState == DigitAreaTravelState::Ready)
    {
        // 到达粗加工区/暂存区后才转出储料盘；保留途中M7高度和M5方向。
        // 防止重复调用到站准备时再次下发同一舵机命令。
        if (!digitAreaPreparedOnArrival)
        {
            commandStorageTrayToVisionAngle(true);
            digitAreaPreparedOnArrival = true;
        }
        return true;
    }
    if (digitAreaTravelState == DigitAreaTravelState::Failed)
    {
        digitAreaTravelState = DigitAreaTravelState::None;
        return false;
    }
    // 原料区与数字区共享通信资源；这里只做轻量重新绑定，不重复执行
    // 上电等待、轴使能、M6/M7清零和ID5复位。完整初始化已在启停区完成。
    if (!prepareDigitAreaHardwareForFinalTask())
    {
        Serial.println("DIGIT ARRIVAL ERROR: hardware preparation failed");
        return false;
    }
    commandStorageTrayToVisionAngle();
    digitAreaPreparedOnArrival = true;
    return true;
}

void FinalTask_CloseGripperForStart()
{
    if (!finalArmInitialized)
    {
        return;
    }
    Serial.println("START PREPARE: close gripper before M5 rotation");
    gripper.setAngle(Config::GRIPPER_CLOSE_ANGLE,
                     phaseDelayMs(Config::GRIPPER_CLOSE_TIME_MS),
                     Config::GRIPPER_MAX_POWER_MW);
    delay(phaseDelayMs(Config::GRIPPER_TO_MOVE_DELAY_MS));
}

void FinalTask_OpenGripperForStart()
{
    if (!finalArmInitialized)
    {
        return;
    }
    Serial.println("START: PB9 pressed, open gripper before departure");
    gripper.openMax();
    delay(phaseDelayMs(Config::GRIPPER_SETTLE_MS));
}

void FinalTask_SetArmStowed(bool stowed)
{
    if (!finalArmInitialized)
    {
        return;
    }

    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        moveVertical(Config::VERTICAL_HIGH_POSITION,
                     Config::M7_LIFT_VELOCITY,
                     Config::M7_LIFT_ACCELERATION);
    }
    if (stowed)
    {
        const float extension = ArmConfig::M6_START_EXTENSION_TENTH_MM;
        const bool moveM6 = fabsf(horizontalCommandPosition - extension) > 0.5f;
        if (moveM6)
        {
            Serial.print("START PREPARE: M6 extension(0.1mm)=");
            Serial.println(extension);
            startHorizontalMove(extension);
        }
        const uint32_t m6StartedAt = millis();
        baseAxis.moveTo(ArmConfig::M5_STOW_ANGLE);
        if (moveM6)
        {
            const uint32_t waitMs = phaseDelayMs(activeActionMotion->m6SettleMs);
            const uint32_t elapsed = millis() - m6StartedAt;
            if (elapsed < waitMs) delay(waitMs - elapsed);
            clearTtlReceiveBuffer();
        }
        return;
    }
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    }
    baseAxis.moveTo(ArmConfig::M5_WORK_ANGLE);
}

void FinalTask_BeginAreaArmReset(bool rawArea)
{
    if (!finalArmInitialized)
    {
        return;
    }

    digitAreaTravelState = DigitAreaTravelState::None;
    digitAreaPreparedOnArrival = false;
    rawAreaTravelPending = false;

    if (rawArea)
    {
        areaResetBackend = AreaResetBackend::Raw;
        FinalTask_BeginRawAreaArmReset();
        return;
    }

    areaResetBackend = AreaResetBackend::Digit;
    Serial.println("DIGIT EXIT: start M5/M6/M7 reset while chassis departs");
    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        startVerticalMove(Config::VERTICAL_HIGH_POSITION,
                          Config::M7_LIFT_VELOCITY,
                          Config::M7_LIFT_ACCELERATION);
    }
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        startHorizontalMove(Config::HORIZONTAL_RESET_POSITION);
    }
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.startMoveTo(0.0f);
    }
    digitAreaResetReadyAt = millis() + std::max(
        phaseDelayMs(Config::VERTICAL_SETTLE_MS),
        phaseDelayMs(Config::HORIZONTAL_SETTLE_MS));
    digitAreaResetActive = true;
}

bool FinalTask_BeginBaseResetOnly()
{
    if (!finalArmInitialized)
    {
        return false;
    }

    // M5已经在工作零位时不发送任何命令；否则只启动异步M5运动。
    if (fabsf(baseAxis.position()) <= 0.5f)
    {
        baseOnlyResetActive = false;
        return true;
    }

    Serial.println("M5-ONLY RESET: start asynchronous move to work zero");
    baseAxis.startMoveTo(0.0f);
    baseOnlyResetActive = true;
    return true;
}

void FinalTask_ServiceArmReset()
{
    if (areaResetBackend == AreaResetBackend::Raw)
    {
        FinalTask_ServiceRawAreaArmReset();
        if (!FinalTask_RawAreaArmResetComplete()) return;

        if (startStorageTrayReset())
        {
            areaResetBackend = AreaResetBackend::RawTray;
            rawTrayResetStartedAt = millis();
            return;
        }
        areaResetBackend = AreaResetBackend::None;
    }

    if (areaResetBackend == AreaResetBackend::RawTray)
    {
        if (millis() - rawTrayResetStartedAt < Config::STORAGE_RESET_SETTLE_MS) return;
        areaResetBackend = AreaResetBackend::None;
    }

    if (baseOnlyResetActive)
    {
        baseAxis.service();
        if (!baseAxis.isRunning())
        {
            baseOnlyResetActive = false;
            Serial.println("M5-ONLY RESET: complete");
        }
        else
        {
            return;
        }
    }

    if (areaResetBackend == AreaResetBackend::Digit && digitAreaResetActive)
    {
        baseAxis.service();
        if (baseAxis.isRunning() ||
            static_cast<int32_t>(millis() - digitAreaResetReadyAt) < 0)
        {
            return;
        }
        digitAreaResetActive = false;
        areaResetBackend = AreaResetBackend::None;
        Serial.println("DIGIT EXIT: asynchronous arm reset complete");
    }
    if (rawAreaTravelPending)
    {
        rawAreaTravelPending = false;
        FinalTask_BeginRawPickupTravel();
        return;
    }
    serviceDigitAreaTravel();
}

bool FinalTask_ArmResetComplete()
{
    const bool travelComplete =
        digitAreaTravelState == DigitAreaTravelState::None ||
        digitAreaTravelState == DigitAreaTravelState::Ready ||
        digitAreaTravelState == DigitAreaTravelState::Failed;
    return areaResetBackend == AreaResetBackend::None &&
           !digitAreaResetActive && !baseOnlyResetActive && travelComplete &&
           !rawAreaTravelPending;
}

void FinalTask_MoveBaseTo(float angleTenthDegree)
{
    baseAxis.moveTo(angleTenthDegree);
}

void FinalTask_MoveHorizontalTo(float positionTenthMm)
{
    moveHorizontal(positionTenthMm);
}

void FinalTask_MoveVerticalTo(float positionTenthMm)
{
    moveVertical(positionTenthMm,
                 Config::M7_LIFT_VELOCITY,
                 Config::M7_LIFT_ACCELERATION);
}

void FinalTask_OpenGripperForGroundPick()
{
    openPickGripper();
}

void FinalTask_CloseGripperForHolding()
{
    closeGripper();
}

void FinalTask_OpenGripperFully()
{
    gripper.openMax();
    delay(phaseDelayMs(Config::GRIPPER_SETTLE_MS));
}

void FinalTask_MoveStorageToSlot(uint8_t slotNumber)
{
    prepareArmForSafeRotation();
    storageServo.setRawAngle(storageSlotAngle(slotNumber));
    storageServo.wait();
    storageTrayAtVisionAngle = false;
}

void FinalTask_ClearPickBackCoordinates()
{
    firstPickBackPosesValid = false;
}

bool FinalTask_ProcessDigitArea(const uint8_t sourceSlots[3],
                                const uint8_t targetDigits[3],
                                bool pickBack,
                                const Digit1PredictionConfig::Compensation &digit1Compensation,
                                float sideM6Extension,
                                bool reuseStackingCoordinates,
                                float placePosition,
                                float scanPosition,
                                const uint8_t colors[3])
{
    if (!finalArmInitialized || sourceSlots == nullptr || targetDigits == nullptr)
    {
        return false;
    }

    // 按地面放后取回、第一层放置、第二层叠放分别使用原有动作标定。
    const ArmActionConfig::GroundPlaceProfile &regularPlaceProfile = reuseStackingCoordinates
        ? ArmActionConfig::TemporaryStack::PROFILE
        : (pickBack ? ArmActionConfig::GroundPlace::PROFILE : ArmActionConfig::TemporaryPlace::PROFILE);
    const float stackingColorScanPosition = scanPosition >= 0.0f
                                 ? scanPosition : ArmActionConfig::TemporaryScan::M7_POSITION_TENTH_MM;
    const bool keepPreparedTemporaryPose =
        digitAreaTravelState == DigitAreaTravelState::Ready &&
        travelReuseStackingCoordinates && reuseStackingCoordinates &&
        firstStackingPosesValid &&
        fabsf(baseAxis.position() -
              firstStackingPoses[STACKING_COUPLING_DIGIT].baseAngle) <= 0.5f &&
        fabsf(verticalCommandPosition - stackingColorScanPosition) <= 0.5f;
    // 途中姿态只供本次区域的2号环圆心识别使用，重试恢复原安全动作。
    digitAreaTravelState = DigitAreaTravelState::None;
    if (digitAreaPreparedOnArrival)
    {
        // ID5命令已在到达功能区时发送；这里只等待尚未完成的停稳时间。
        waitStorageTrayAtVisionAngle();
        digitAreaPreparedOnArrival = false;
    }
    else
    {
        // PutTest等独立入口没有整车到达事件，保留完整初始化和避让动作。
        if (!initializeHardware())
        {
            Serial.println("DIGIT AREA ERROR: PutTest hardware reinitialization failed");
            return false;
        }
        moveStorageTrayToVisionAngle();
    }
    RecordedPutPose poses[4];
    const bool secondPickBackRound = pickBack && firstPickBackPosesValid;
#ifdef ROBOT_GRID_CHASSIS
    uint8_t blackDigit = 0;
    RecordedPutPose blackDigitPose;
    if (!reuseStackingCoordinates && colors != nullptr)
    {
        for (uint8_t i = 0; i < Config::STORAGE_SLOT_COUNT; ++i)
        {
            if (colors[i] == Black)
            {
                blackDigit = constrain(targetDigits[i], 1, 3);
                break;
            }
        }
    }
#endif
    if (reuseStackingCoordinates)
    {
        if (!firstStackingPosesValid)
        {
            Serial.println("TEMP ERROR: first-layer coordinates are not available");
            return false;
        }
        // 只在第一轮2号环坐标附近识别物料圆心，不再逐件识别1/2/3号环。
        // 将新旧2号环的平面X/Y偏移应用到第一轮全部坐标；单点只补偿平移。
        RecordedPutPose secondDigit2 = firstStackingPoses[STACKING_COUPLING_DIGIT];
        temporaryColorReceiver.initialize();
        Serial.println("STACKING BATCH 2: align ring 2 center only, couple first-round poses");
        if (!alignTemporaryMaterialCenter(secondDigit2,
                                          stackingColorScanPosition,
                                          keepPreparedTemporaryPose))
        {
            resetArmToHighZero();
            return false;
        }
        // 用本轮新识别的2号环圆心校准整组坐标，第一层保存的是实际放置点。
        secondDigit2.horizontalPosition = std::clamp(
            secondDigit2.horizontalPosition +
                firstLayerAnchorYOffsetTenthMm +
                firstLayerAnchorM6ExtensionTenthMm,
            Config::HORIZONTAL_MIN_POSITION, Config::HORIZONTAL_MAX_POSITION);
        if (!coupleSecondRoundPoses(firstStackingPoses, secondDigit2, poses))
        {
            resetArmToHighZero();
            return false;
        }
    }
    else
    {
        const DigitScanProfile *scan = &DEFAULT_DIGIT_SCAN;
#ifdef ROBOT_GRID_CHASSIS
        // 数字中心是整批共用的几何坐标。带黑色的批次按黑色测试的姿态识别。
        if (blackDigit != 0) scan = &BLACK_DIGIT_SCAN;
#endif
        ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
            scan->motion);
        digitReceiver.initialize();
#ifdef ROBOT_GRID_CHASSIS
        if (blackDigit != 0)
        {
            const auto &open = BlackDigitScan::OPEN;
            gripper.setAngle(open.angle, open.timeMs, open.powerMw);
            delay(BlackDigitScan::OPEN_SETTLE_MS);
            setCameraFillLight(true, BlackDigitScan::FILL_LIGHT_SETTLE_MS);
        }
        else
#endif
        {
            openGripperForDigitScan();
            setCameraFillLight(true);
        }
        bool digitsLocated = false;
        if (secondPickBackRound)
        {
            // 第二轮只识别数字2作为锚点，将第一轮三个数字的平面坐标
            // 按数字2的X/Y偏移整体平移，再换算回M5角度和M6伸长量。
            // 单个锚点只补偿平移，作业航向仍由底盘到达时的IMU校准保证。
            Serial.println("PICK BACK BATCH 2: locate digit 2 only, couple first-round poses");
            RecordedPutPose secondDigit2;
            if (locateDigit2Pose(secondDigit2, *scan))
            {
#ifdef ROBOT_GRID_CHASSIS
                const auto secondDigit2Center = secondDigit2;
#endif
                compensateDigitResultY(secondDigit2);
                digitsLocated = coupleSecondRoundPoses(firstPickBackPoses, secondDigit2, poses);
#ifdef ROBOT_GRID_CHASSIS
                if (digitsLocated && blackDigit != 0)
                {
                    digitsLocated = coupleBlackPickBackPose(secondDigit2Center, blackDigit, blackDigitPose);
                }
#endif
            }
        }
        else
        {
            const float extension = sideM6Extension >= 0.0f
                ? sideM6Extension
                : (pickBack ? Config::COARSE_SIDE_M6_EXTENSION : Config::TEMPORARY_SIDE_M6_EXTENSION);
            Serial.print("DIGIT SEARCH: M6 side extension(0.1mm)=");
            Serial.println(extension);
            digitsLocated = locateDigitCenters(poses, extension, *scan);
#ifdef ROBOT_GRID_CHASSIS
            if (digitsLocated && pickBack)
            {
                std::copy_n(poses, 4, firstPickBackDigitCenters);
                firstPickBackDigit1Compensation = digit1Compensation;
            }
            if (digitsLocated && blackDigit != 0)
            {
                digitsLocated = resolveBlackDigitPose(poses, blackDigit, digit1Compensation, blackDigitPose);
            }
#endif
            digitsLocated = digitsLocated && completeDigitPoses(poses, digit1Compensation);
        }
        // 补光灯只服务于数字识别；无论成功或超时，识别结束后都必须关闭。
        setCameraFillLight(false);
        if (!digitsLocated)
        {
            resetArmToHighZero();
            return false;
        }
    }

    const bool recordFirstLayer = !pickBack && !reuseStackingCoordinates;
    if (recordFirstLayer)
    {
        firstLayerAnchorM6ExtensionTenthMm = DIGIT_PLACE_M6_EXTRA_EXTENSION_TENTH_MM;
        firstLayerAnchorYOffsetTenthMm = STACKING_Y_OFFSET_TENTH_MM;
        for (uint8_t digit = 1; digit <= 3; ++digit)
        {
            firstStackingPoses[digit] =
                digitPlacementPose(poses[digit], regularPlaceProfile, firstLayerAnchorM6ExtensionTenthMm);
        }
    }

    // 第二批最终放料识别后直接进入取盘；取盘函数会先升高M7并收回M6。
    if (!reuseStackingCoordinates)
    {
        resetArmToHighZero();
    }
    RecordedPutPose pickupPoses[Config::STORAGE_SLOT_COUNT]{};
    for (uint8_t i = 0; i < Config::STORAGE_SLOT_COUNT; ++i)
    {
        const uint8_t slot = constrain(sourceSlots[i], 1, 3);
        const uint8_t digit = constrain(targetDigits[i], 1, 3);
        const bool black = colors != nullptr && colors[i] == Black;
        const auto &placeProfile = black
            ? (reuseStackingCoordinates ? BLACK_STACK_PLACE : BLACK_GROUND_PLACE)
            : regularPlaceProfile;
        const float placeDepth = !black && placePosition >= 0.0f ? placePosition : placeProfile.position;
        const float extraM6 = black ? BLACK_M6_EXTRA_EXTENSION_TENTH_MM
                                    : DIGIT_PLACE_M6_EXTRA_EXTENSION_TENTH_MM;
        const auto &visionPose =
#ifdef ROBOT_GRID_CHASSIS
            black && !reuseStackingCoordinates ? blackDigitPose :
#endif
            poses[digit];
        const auto placement = digitPlacementPose(visionPose, placeProfile,
                                                  reuseStackingCoordinates ? 0.0f : extraM6);
        takeMaterialFromStorageContinuous(slot, black);
        storageTrayAtVisionAngle = false;
        placeMaterialAtDepth(placement, placeDepth, placeProfile);
        if (pickBack)
        {
            if (black)
            {
                // 黑色取回以本件实际落点为基准，再叠加专用夹取偏移。
                pickupPoses[i] = placement;
            }
            else
            {
                // 普通物料沿用原有夹取标定，跟随数字放置补偿的实际位移。
                const auto originalPlacement = digitPlacementPose(poses[digit], placeProfile, 0.0f);
                pickupPoses[i] = poses[digit];
                pickupPoses[i].horizontalPosition +=
                    placement.horizontalPosition - originalPlacement.horizontalPosition;
            }
        }
        if (recordFirstLayer)
        {
            firstStackingPoses[digit] = placement;
            if (digit == STACKING_COUPLING_DIGIT)
            {
                firstLayerAnchorM6ExtensionTenthMm = extraM6;
#ifdef ROBOT_GRID_CHASSIS
                if (black) firstLayerAnchorYOffsetTenthMm = BLACK_DIGIT_Y_OFFSET_TENTH_MM;
#endif
            }
        }
    }

    if (recordFirstLayer)
    {
        // 第二轮以第一层实际放置点耦合，包含本次放置的全部偏移和限位。
        firstStackingPosesValid = true;
        Serial.println("STACKING BATCH 1: placement coordinates saved");
    }

    if (pickBack)
    {
        // 按放置顺序取回：第1件先取、第2件次之、第3件最后取。
        // 每件从地面夹起后不回M5零位；placeMaterialBackIntoStorage()
        // 会先升高M7并收回M6，确认安全姿态后才转动ID5储料盘和M5。
        for (uint8_t i = 0; i < Config::STORAGE_SLOT_COUNT; ++i)
        {
            const uint8_t slot = constrain(sourceSlots[i], 1, 3);
            const uint8_t digit = constrain(targetDigits[i], 1, 3);
            Serial.print("PICK BACK ORDER: item/digit/slot=");
            Serial.print(i + 1);
            Serial.print('/');
            Serial.print(digit);
            Serial.print('/');
            Serial.println(slot);
            const bool black = colors != nullptr && colors[i] == Black;
            takeMaterialFromRecordedDigit(pickupPoses[i], black);
            placeMaterialBackIntoStorage(slot, black);
        }
    }

    if (pickBack && !secondPickBackRound)
    {
        for (uint8_t digit = 1; digit <= 3; ++digit)
        {
            firstPickBackPoses[digit] = poses[digit];
        }
        firstPickBackPosesValid = true;
        Serial.println("PICK BACK BATCH 1: digit coordinates saved for batch 2 coupling");
    }

    // 第3件完成后保持储料盘末位；RobotApp确认离开功能区时，
    // 再启动M5/M6/M7与ID5储料盘的并行复位。
    Serial.println("DIGIT AREA: storage tray reset deferred until area exit");
    Serial.println(pickBack ? "DIGIT AREA COMPLETE: materials returned"
                            : "DIGIT AREA COMPLETE: materials retained on field");
    return true;
}
