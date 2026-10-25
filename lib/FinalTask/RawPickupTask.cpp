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
    Lowering,
    Ready,
    Failed
};
RawPickupTravelState rawPickupTravelState = RawPickupTravelState::None;
uint32_t rawPickupTravelReadyAt = 0;
}

void FinalTask_BeginRawPickupTravel()
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::RawPick::MOTION);
    setTimeCoefficient(Config::PICKUP_TIME_COEFFICIENT);
    // 相机留到原料区初始化，避免行驶中等待相机复位；不改变储料盘角度。
    if (!preparePickupHardwareForFinalTask(false))
    {
        rawPickupTravelState = RawPickupTravelState::Failed;
        Serial.println("RAW TRAVEL ERROR: controller preparation failed");
        return;
    }
    Serial.print("RAW TRAVEL: lower M7 while chassis travels, target(0.1mm)=");
    Serial.println(Config::PICK_REFERENCE_POSITION);
    startVerticalMove(Config::PICK_REFERENCE_POSITION,
                      Config::M7_REFERENCE_VELOCITY,
                      Config::M7_REFERENCE_ACCELERATION);
    // 把原有运动、到位查询超时和稳定余量放到行驶中计时，不阻塞底盘。
    rawPickupTravelReadyAt = millis() +
        phaseDelayMs(Config::VERTICAL_SETTLE_MS + Config::PICK_HEIGHT_STABLE_MS) +
        Config::VERTICAL_ARRIVAL_TIMEOUT_MS;
    rawPickupTravelState = RawPickupTravelState::Lowering;
}

void FinalTask_ServiceRawPickupTravel()
{
    if (rawPickupTravelState == RawPickupTravelState::Lowering &&
        static_cast<int32_t>(millis() - rawPickupTravelReadyAt) >= 0)
    {
        rawPickupTravelState = RawPickupTravelState::Ready;
        Serial.println("RAW TRAVEL: M7 recognition height ready");
    }
}

bool FinalTask_RawPickupTravelComplete()
{
    return rawPickupTravelState != RawPickupTravelState::Lowering;
}

bool FinalTask_RawPickupTravelReady()
{
    return rawPickupTravelState == RawPickupTravelState::Ready;
}

void FinalTask_BeginRawAreaArmReset()
{
    ArmActionConfig::MotionScope actionMotion(activeActionMotion, activeTimeCoefficient,
        ArmActionConfig::RawReset::MOTION);
    rawPickupTravelState = RawPickupTravelState::None;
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
    const bool keepTravelReferenceHeight = FinalTask_RawPickupTravelReady();
    if (rawPickupTravelState == RawPickupTravelState::Failed)
    {
        rawPickupTravelState = RawPickupTravelState::None;
        return false;
    }
    if (keepTravelReferenceHeight)
    {
        // 途中已绑定原料控制对象且M7已下降；不可再次把软件高度同步成高位。
        camera.initialize();
    }
    else if (!preparePickupHardwareForFinalTask())
    {
        Serial.println("FINAL RAW ERROR: controller preparation failed");
        return false;
    }
    // 仅本批首件承接途中高度；后续单件和故障重试沿用原抓取准备。
    rawPickupTravelState = RawPickupTravelState::None;

    if (secondRoundArrival)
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

    // 每一批原料重新建立首件固定坐标；黄色、蓝色、绿色均可作为固定坐标基准。
    pickupReferenceValid = false;
    pickupReferenceBaseAngle = 0.0f;
    pickupReferenceHorizontalPosition = 0.0f;
    preserveArmPoseBetweenMaterials = true;

    bool passed = true;
    for (uint8_t i = 0; i < 3; ++i)
    {
        if (i > 0)
        {
            prepareNextMaterialPickup();
        }

        const uint8_t color = colors[i];
        const uint8_t slot = constrain(storageSlots[i], 1, 3);
        Serial.print("FINAL RAW: color/slot=");
        Serial.print(color);
        Serial.print('/');
        Serial.println(slot);
        const bool keepArrivalGripperAngle = secondRoundArrival && i == 0;
        if (!pickRecognizedMaterial(color, slot, keepArrivalGripperAngle,
                                    keepTravelReferenceHeight && i == 0))
        {
            passed = false;
            break;
        }
    }

    preserveArmPoseBetweenMaterials = false;
    // 完整复位由MoveTest在离开原料区时异步启动，与底盘行驶并行。
    Serial.println(passed ? "=== FINAL RAW PICKUP COMPLETE ==="
                          : "=== FINAL RAW PICKUP FAILED ===");
    return passed;
}
