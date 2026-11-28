#include "FinalTask.h"
#include "GripperConfig.h"

// 直接复用已完成实机调试的ArmTest实现，测试入口改名以避免与最终main冲突。
#define ARMTEST_SETUP_NAME armTestEmbeddedSetup
#define ARMTEST_LOOP_NAME armTestEmbeddedLoop
#include "../RawPickupRuntime/RawPickupRuntimeImpl.h"
#undef ARMTEST_SETUP_NAME
#undef ARMTEST_LOOP_NAME

namespace
{
bool rawAreaResetActive = false;
uint32_t rawAreaResetReadyAt = 0;

enum class RawPickupTravelState : uint8_t
{
    None,
    Ready,
    Failed
};
RawPickupTravelState rawPickupTravelState = RawPickupTravelState::None;
bool rawArrivalCameraStarted = false;
uint32_t rawArrivalCameraStartedAt = 0;
}

void FinalTask_BeginRawPickupTravel()
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::RawPick::MOTION);
    setTimeCoefficient(Config::PICKUP_TIME_COEFFICIENT);
    // 控制对象可提前绑定，相机由到站停车事件启动。
    if (!preparePickupHardwareForFinalTask(false))
    {
        rawPickupTravelState = RawPickupTravelState::Failed;
        Serial.println("RAW TRAVEL ERROR: controller preparation failed");
        return;
    }
    // 由调用方等待离区复位完成，M7已经在最高位；途中只绑定控制对象。
    rawPickupTravelState = RawPickupTravelState::Ready;
    Serial.println("RAW TRAVEL: controllers ready, keep M7 at high recognition position");
}

bool FinalTask_RawPickupTravelReady()
{
    return rawPickupTravelState == RawPickupTravelState::Ready;
}

void FinalTask_BeginRawArrivalColorMemory(const uint8_t colors[3])
{
    if (!RawMaterialMemoryConfig::ENABLED) return;
    rawMaterialMemory.reset(colors);
    rawMaterialTracker.reset();
    camera.start();
    camera.discard();
    rawArrivalCameraStartedAt = millis();
    rawArrivalCameraStarted = true;
    publishRawMaterialMemory();
}

void FinalTask_ServiceRawArrivalColorMemory()
{
    if (!rawArrivalCameraStarted) return;
    if (millis() - rawArrivalCameraStartedAt < Config::CAMERA_STARTUP_MS)
    {
        camera.discard();
        return;
    }

    VisionFrame frame;
    if (camera.poll(frame)) observeRawMaterialMemory(frame);
}

void FinalTask_BeginRawAreaArmReset()
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::RawReset::MOTION);
    rawPickupTravelState = RawPickupTravelState::None;
    rawArrivalCameraStarted = false;
    setTimeCoefficient(ArmActionConfig::RawReset::TIME_COEFFICIENT);
    camera.stop();
    Serial.println("RAW EXIT: start M5/M6/M7 reset while chassis departs");

    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        startVerticalMove(Config::VERTICAL_HIGH_POSITION,
                          activeActionMotion->m7LiftVelocity,
                          activeActionMotion->m7LiftAcceleration);
    }
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
    {
        startHorizontalMove(Config::HORIZONTAL_RESET_POSITION);
    }
    if (fabsf(baseAxis.position()) > 0.5f)
    {
        baseAxis.startMoveTo(0.0f);
    }

    rawAreaResetReadyAt = millis() + std::max(
        phaseDelayMs(activeActionMotion->m7SettleMs),
        phaseDelayMs(activeActionMotion->m6SettleMs));
    rawAreaResetActive = true;
}

void FinalTask_ServiceRawAreaArmReset()
{
    if (!rawAreaResetActive)
    {
        return;
    }
    baseAxis.service();
    if (!baseAxis.isRunning() &&
        static_cast<int32_t>(millis() - rawAreaResetReadyAt) >= 0)
    {
        rawAreaResetActive = false;
        Serial.println("RAW EXIT: asynchronous arm reset complete");
    }
}

bool FinalTask_RawAreaArmResetComplete()
{
    return !rawAreaResetActive;
}

bool FinalTask_PickRawBatch(const uint8_t colors[3],
                            const uint8_t storageSlots[3],
                            bool secondRoundArrival)
{
    if (colors == nullptr || storageSlots == nullptr)
    {
        return false;
    }

    Serial.println("=== FINAL TASK: RAW PICKUP START ===");
    const bool hardwarePreparedDuringTravel = FinalTask_RawPickupTravelReady();
    const bool preserveArrivalColors = rawArrivalCameraStarted;
    rawArrivalCameraStarted = false;
    if (rawPickupTravelState == RawPickupTravelState::Failed)
    {
        rawPickupTravelState = RawPickupTravelState::None;
        return false;
    }
    if (!hardwarePreparedDuringTravel && !preparePickupHardwareForFinalTask(false))
    {
        Serial.println("FINAL RAW ERROR: controller preparation failed");
        return false;
    }
    if (preserveArrivalColors)
    {
        const uint32_t startupElapsed = millis() - rawArrivalCameraStartedAt;
        if (startupElapsed < Config::CAMERA_STARTUP_MS)
            delay(Config::CAMERA_STARTUP_MS - startupElapsed);
        camera.discard();
    }
    else camera.initialize();
    // 消耗本次途中准备标志；三件物料均由同一高位识别流程处理。
    rawPickupTravelState = RawPickupTravelState::None;

    const bool useSecondRoundEntryAngle = secondRoundArrival && colors[0] != Black;
    if (useSecondRoundEntryAngle)
    {
        ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
            ArmActionConfig::RawPick::MOTION);
        // 第二轮到达原料区后立即张到-90度。首件抓取准备会保留此角度，
        // 不再调用原有-80度的openMax()，且不增加额外到达等待。
        Serial.print("SECOND RAW ARRIVAL: ID4 gripper angle(deg)=");
        Serial.println(GripperConfig::SECOND_ROUND_RAW_ENTRY_OPEN_ANGLE_DEG);
        gripper.setAngle(GripperConfig::SECOND_ROUND_RAW_ENTRY_OPEN_ANGLE_DEG,
                         phaseServoTimeMs(ArmActionConfig::RawPick::SECOND_ROUND_ENTRY_OPEN_TIME_MS),
                         ArmActionConfig::RawPick::SECOND_ROUND_ENTRY_OPEN_POWER_MW);
    }

    // 每一批原料重新建立首件固定坐标，任一有效物料颜色都可作为基准。
    if (!moveRawChassisAssistTo(0.0f)) return false;
    pickupReferenceValid = false;
    pickupReferenceBaseAngle = 0.0f;
    pickupReferenceHorizontalPosition = 0.0f;
    beginRawMaterialMemory(colors, preserveArrivalColors);
    preserveArmPoseBetweenMaterials = true;

    bool passed = true;
    for (uint8_t i = 0; i < 3; ++i)
    {
        const uint8_t color = colors[i];
        const uint8_t slot = constrain(storageSlots[i], 1, 3);
        const bool storageSlotPrepared = i > 0;
        if (storageSlotPrepared)
        {
            prepareNextMaterialPickup(colors[i - 1], color, slot);
        }

        Serial.print("FINAL RAW: color/slot=");
        Serial.print(color);
        Serial.print('/');
        Serial.println(slot);
        const bool keepArrivalGripperAngle = useSecondRoundEntryAngle && i == 0;
        if (!pickRecognizedMaterial(color, slot, keepArrivalGripperAngle, storageSlotPrepared))
        {
            passed = false;
            break;
        }
    }

    // 连续取料由目标位置切换底盘；整批完成后再恢复原停车点供离区路线使用。
    const bool chassisRestored = moveRawChassisAssistTo(0.0f);
    passed = passed && chassisRestored;
    preserveArmPoseBetweenMaterials = false;
    // 完整复位由MoveTest在离开原料区时异步启动，与底盘行驶并行。
    Serial.println(passed ? "=== FINAL RAW PICKUP COMPLETE ==="
                          : "=== FINAL RAW PICKUP FAILED ===");
    return passed;
}
