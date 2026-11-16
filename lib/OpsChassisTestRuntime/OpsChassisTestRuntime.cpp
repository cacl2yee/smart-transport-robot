#include "OpsChassisTestRuntime.h"
#include "OpsChassisTestConfig.h"

#include <AccelStepper.h>
#include <cstdio>

namespace
{
namespace Config = OpsChassisTestConfig;
enum class State : uint8_t { Ready, Armed, Moving, Dwell, Fault };
State state = State::Ready;
HardwareSerial opsSerial(Config::OPS_RX_PIN, Config::OPS_TX_PIN);
HardwareSerial displaySerial(Config::DISPLAY_RX_PIN, Config::DISPLAY_TX_PIN);
// 构造时不使能GPIO，所有底盘初始化都在setup执行。
AccelStepper m1(AccelStepper::DRIVER, Config::STEP_PINS[0], Config::DIR_PINS[0], 0, 0, false);
AccelStepper m2(AccelStepper::DRIVER, Config::STEP_PINS[1], Config::DIR_PINS[1], 0, 0, false);
AccelStepper m3(AccelStepper::DRIVER, Config::STEP_PINS[2], Config::DIR_PINS[2], 0, 0, false);
AccelStepper m4(AccelStepper::DRIVER, Config::STEP_PINS[3], Config::DIR_PINS[3], 0, 0, false);
AccelStepper *const motors[] = {&m1, &m2, &m3, &m4};
OpsTest::PacketParser parser;
OpsTest::PositionController controller;
OpsTest::ArrivalGate arrival;
OpsTest::ProgressGuard progress;
OpsTest::RouteLeg leg;
OpsTest::StartupGate startup;
OpsTest::HybridPose poseEstimate;
OpsTest::Pose rawPose{}, worldPose{}, fieldPose{};
bool received = false, configValid = true, mapValid = false, usingOps = false, observationOnly = false;
long lastMotorPositions[4] = {};
uint32_t lastFrameMs = 0, lastByteMs = 0, frameSequence = 0, controlSequence = 0;
uint32_t invalidFrames = 0, lastControlMs = 0, runStartMs = 0, targetStartMs = 0;
uint32_t dwellStartMs = 0, lastTelemetryMs = 0, completedRuns = 0;
size_t targetIndex = 0;
bool rawButton = HIGH, stableButton = HIGH;
uint32_t buttonChangedMs = 0;
char telemetry[288] = {};
size_t txLength = 0, txSent = 0;
char displayTx[48] = {};
size_t displayLength = 0, displaySent = 0;
uint32_t displayBootMs = 0, lastDisplayMs = 0;
bool displayPageSent = false, lastDisplayedOps = false;

bool active() { return state == State::Moving || state == State::Dwell; }
bool fresh(uint32_t now)
{
    return OpsTest::feedbackFresh(received, now, lastFrameMs, Config::OPS_TIMEOUT_MS);
}

void serviceMotors()
{
    for (auto *motor : motors) motor->runSpeed();
}

void stopMotors()
{
    for (auto *motor : motors) motor->setSpeed(0);
    controller.reset();
    arrival.reset();
}

void snapshotMotorPositions()
{
    for (size_t i = 0; i < 4; ++i) lastMotorPositions[i] = motors[i]->currentPosition();
}

void updateEstimatedPose()
{
    OpsTest::WheelSteps delta;
    for (size_t i = 0; i < 4; ++i)
    {
        const long position = motors[i]->currentPosition();
        delta.steps[i] = position - lastMotorPositions[i];
        lastMotorPositions[i] = position;
    }
    if (!mapValid) return;
    poseEstimate.predict(delta, Config::PULSES_PER_MM, Config::ROTATION_RADIUS_MM, Config::MOTOR_SIGNS);
    fieldPose = poseEstimate.pose();
}

float targetError(const OpsTest::Pose &goal)
{
    return OpsTest::length(goal.x - fieldPose.x, goal.y - fieldPose.y) +
        Config::ROTATION_RADIUS_MM * OpsTest::absValue(OpsTest::wrapAngle(goal.yaw - fieldPose.yaw));
}

void setFeedbackMode(bool correcting, uint32_t now)
{
    if (usingOps == correcting) return;
    usingOps = correcting;
    arrival.reset(); // OPS帧序号和开环控制周期序号不能混用稳定计数。
    if (active()) progress.reset(targetError(leg.goal()), now);
}

const char *stateName()
{
    switch (state)
    {
    case State::Ready: return "READY";
    case State::Armed: return "ARMED";
    case State::Moving: return "MOVING";
    case State::Dwell: return "DWELL";
    case State::Fault: return "FAULT";
    }
    return "UNKNOWN";
}

const char *phaseName()
{
    switch (leg.phase())
    {
    case OpsTest::LegPhase::Departure: return "DEPARTURE_TURN";
    case OpsTest::LegPhase::Travel: return "TRAVEL";
    case OpsTest::LegPhase::Arrival: return "ARRIVAL_TURN";
    case OpsTest::LegPhase::Dwell: return "DWELL";
    }
    return "UNKNOWN";
}

// 状态切换必先停脉冲，随后允许输出少量状态信息；运动期间不阻塞打印。
void changeState(State next, const char *reason)
{
    stopMotors();
    startup.cancel();
    // 即使在复位使能的5ms内取消或停止，也恢复零速保持力矩。
    digitalWrite(Config::ENABLE_PIN, Config::ENABLE_ACTIVE_LEVEL);
    if (txSent < txLength) Serial.write(reinterpret_cast<uint8_t *>(telemetry + txSent), txLength - txSent);
    txSent = txLength = 0;
    state = next;
    if (!active()) usingOps = false;
    Serial.print("STATE,"); Serial.print(stateName()); Serial.print(','); Serial.println(reason);
}

void fault(const char *reason)
{
    if (state != State::Fault) changeState(State::Fault, reason);
}

void synchronizeButton()
{
    rawButton = stableButton = digitalRead(Config::START_BUTTON_PIN);
    buttonChangedMs = millis();
}

bool buttonPressed(uint32_t now)
{
    const bool sample = digitalRead(Config::START_BUTTON_PIN);
    if (sample != rawButton) { rawButton = sample; buttonChangedMs = now; }
    if (uint32_t(now - buttonChangedMs) < Config::BUTTON_DEBOUNCE_MS || stableButton == rawButton)
        return false;
    stableButton = rawButton;
    return stableButton == LOW;
}

void discardRx()
{
    while (opsSerial.available()) { opsSerial.read(); serviceMotors(); }
    parser.reset();
    received = false;
    setFeedbackMode(false, millis());
}

void pollOps()
{
    if (opsSerial.available() > Config::MAX_RX_BACKLOG_BYTES)
    {
        discardRx(); // 丢弃历史帧，继续脉冲估算行驶；新数据恢复后自动校正。
        return;
    }
    if (uint32_t(millis() - lastByteMs) > Config::PACKET_GAP_TIMEOUT_MS) parser.reset();
    for (uint16_t i = 0; i < Config::MAX_RX_BYTES_PER_LOOP && opsSerial.available(); ++i)
    {
        const uint8_t value = static_cast<uint8_t>(opsSerial.read());
        const uint32_t now = millis();
        lastByteMs = now;
        const bool packet = parser.push(value);
        serviceMotors();
        if (!packet) continue;
        OpsTest::Pose candidateRaw;
        if (!OpsTest::decodePose(parser.payload(), candidateRaw, Config::MAX_RAW_POSITION, Config::MAX_RAW_YAW))
        {
            ++invalidFrames;
            setFeedbackMode(false, now);
            continue; // 非法帧不能更新时间戳。
        }
        const OpsTest::Pose candidateWorld = OpsTest::toCenterWorld(candidateRaw, Config::TRANSFORM);
        if (!std::isfinite(candidateWorld.x) || !std::isfinite(candidateWorld.y) || !std::isfinite(candidateWorld.yaw))
        {
            ++invalidFrames;
            setFeedbackMode(false, now);
            continue;
        }
        if (active() && received && !OpsTest::plausibleChange(worldPose, candidateWorld,
                uint32_t(now - lastFrameMs) * 0.001f, Config::MAX_FEEDBACK_SPEED_MM_S,
                Config::MAX_FEEDBACK_YAW_DEG_S * OpsTest::RADIANS_PER_DEGREE,
                Config::FEEDBACK_JUMP_MARGIN_MM, Config::FEEDBACK_YAW_MARGIN_DEG * OpsTest::RADIANS_PER_DEGREE))
        {
            ++invalidFrames;
            setFeedbackMode(false, now);
            continue;
        }
        rawPose = candidateRaw;
        worldPose = candidateWorld;
        received = true;
        lastFrameMs = now;
        ++frameSequence;
        if (active() || observationOnly)
        {
            updateEstimatedPose();
            const bool corrected = poseEstimate.correct(worldPose);
            fieldPose = poseEstimate.pose();
            setFeedbackMode(active() && corrected, now);
        }
    }
}

void startPhase(uint32_t now)
{
    lastControlMs = now;
    progress.reset(targetError(leg.goal()), now);
    changeState(State::Moving, phaseName());
}

void startTarget(uint32_t now)
{
    targetStartMs = now;
    const bool reverse = targetIndex > 0 && Config::TARGETS[targetIndex - 1].reverseOnDeparture;
    leg.start(fieldPose, Config::TARGETS[targetIndex], reverse);
    startPhase(now);
}

void startRun(uint32_t now)
{
    if (!configValid) { fault("INVALID_TEST_CONFIGURATION"); return; }
    // 不等待OPS；以起点和实际脉冲开始估算，有反馈时再接入校正。
    poseEstimate.reset(Config::START_POSE);
    if (fresh(now)) poseEstimate.anchor(worldPose);
    snapshotMotorPositions();
    mapValid = true;
    observationOnly = false;
    usingOps = false; // 建立参照不等于已执行校正，收到后续反馈才显示123。
    fieldPose = Config::START_POSE;
    targetIndex = 0;
    runStartMs = now;
    startTarget(now);
}

void requestRun()
{
    if (!configValid) { fault("INVALID_TEST_CONFIGURATION"); return; }
    changeState(State::Armed, "PB9_START_LATCHED_WAITING_FOR_DRIVERS_ONLY");
    digitalWrite(Config::ENABLE_PIN, !Config::ENABLE_ACTIVE_LEVEL);
    startup.request(millis());
    displayPageSent = false;
}

void prepareRun(uint32_t now)
{
    if (state != State::Armed) return;
    const bool wasResetting = startup.resetting();
    startup.update(now, Config::DRIVER_RESET_MS, Config::DRIVER_SETTLE_MS);
    if (wasResetting && !startup.resetting())
        digitalWrite(Config::ENABLE_PIN, Config::ENABLE_ACTIVE_LEVEL);
    if (startup.ready()) startRun(now);
}

void control(uint32_t now)
{
    if (!active()) return;
    if (uint32_t(now - runStartMs) > Config::TOTAL_TIMEOUT_MS) { fault("TOTAL_TIMEOUT"); return; }
    const uint32_t elapsed = now - lastControlMs;
    if (elapsed < Config::CONTROL_PERIOD_MS) return;
    if (elapsed > Config::MAX_CONTROL_GAP_MS) { fault("CONTROL_LOOP_OVERRUN"); return; }
    lastControlMs = now;
    ++controlSequence;
    updateEstimatedPose();
    if (OpsTest::length(fieldPose.x - Config::START_POSE.x,
                        fieldPose.y - Config::START_POSE.y) > Config::MAX_TEST_RADIUS_MM)
    {
        fault("TEST_RADIUS_EXCEEDED");
        return;
    }
    if (state == State::Dwell)
    {
        if (uint32_t(now - dwellStartMs) < Config::WAYPOINT_DWELL_MS) return;
        if (++targetIndex < Config::TARGET_COUNT) startTarget(now);
        else
        {
            ++completedRuns;
            changeState(State::Ready, "RUN_COMPLETE_PRESS_PB9_FOR_NEXT_RUN");
            targetIndex = Config::TARGET_COUNT - 1;
            synchronizeButton();
        }
        return;
    }
    if (uint32_t(now - targetStartMs) > Config::WAYPOINT_TIMEOUT_MS) { fault("WAYPOINT_TIMEOUT"); return; }
    const OpsTest::Pose &goal = leg.goal();
    const bool inside = OpsTest::withinTolerance(fieldPose, goal, Config::LIMITS);
    if (inside)
    {
        // 有OPS时用新反馈帧判稳；无OPS时用实际脉冲估算及控制周期判稳。
        for (auto *motor : motors) motor->setSpeed(0);
        controller.reset();
        const uint32_t sequence = usingOps ? frameSequence : controlSequence;
        const uint32_t requiredFrames = usingOps ? Config::ARRIVAL_FRESH_FRAMES : 1;
        if (arrival.update(true, sequence, now, requiredFrames, Config::ARRIVAL_STABLE_MS))
        {
            leg.reached();
            if (leg.phase() == OpsTest::LegPhase::Dwell)
            {
                dwellStartMs = now;
                changeState(State::Dwell, usingOps ? "MAP_NODE_REACHED_FROM_OPS" : "MAP_NODE_REACHED_FROM_PULSES");
            }
            else startPhase(now);
        }
        return;
    }
    arrival.reset();
    if (progress.stalled(targetError(goal), now, Config::MIN_PROGRESS_MM, Config::NO_PROGRESS_TIMEOUT_MS))
    {
        fault("NO_POSITION_OR_HEADING_PROGRESS");
        return;
    }
    const OpsTest::Velocity command = controller.update(fieldPose, goal, elapsed * 0.001f, Config::LIMITS);
    const OpsTest::WheelRates rates = OpsTest::wheelRates(command, fieldPose.yaw,
        Config::PULSES_PER_MM, Config::ROTATION_RADIUS_MM, Config::MAX_WHEEL_PPS, Config::MOTOR_SIGNS);
    for (size_t i = 0; i < 4; ++i) motors[i]->setSpeed(rates.pps[i]);
}

void consoleCommands()
{
    for (uint8_t i = 0; i < 8 && Serial.available(); ++i)
    {
        const int command = Serial.read();
        if (command == 's' || command == 'S' || command == '!') fault("USER_STOP");
        else if ((command == 'z' || command == 'Z') && state == State::Ready && fresh(millis()))
        {
            poseEstimate.reset(Config::START_POSE);
            poseEstimate.anchor(worldPose);
            snapshotMotorPositions();
            mapValid = true;
            observationOnly = true;
            fieldPose = Config::START_POSE;
            targetIndex = 0;
            changeState(State::Ready, "START1_MAP_ANCHOR_CAPTURED_MOTORS_STOPPED");
        }
        serviceMotors();
    }
}

void serviceDisplay(uint32_t now)
{
    if (uint32_t(now - displayBootMs) < Config::DISPLAY_BOOT_MS) return;
    const bool correcting = active() && usingOps && fresh(now);
    if (displaySent == displayLength && (!displayPageSent || correcting != lastDisplayedOps ||
        uint32_t(now - lastDisplayMs) >= Config::DISPLAY_REFRESH_MS))
    {
        const int size = std::snprintf(displayTx, sizeof(displayTx), "%s%s",
            displayPageSent ? "" : "page run\xFF\xFF\xFF", OpsTest::feedbackDisplayCommand(correcting));
        displaySent = 0;
        displayLength = size > 0 ? std::min(static_cast<size_t>(size), sizeof(displayTx) - 1) : 0;
        displayPageSent = true;
        lastDisplayedOps = correcting;
        lastDisplayMs = now;
    }
    const int available = displaySerial.availableForWrite();
    if (displaySent < displayLength && available > 0)
    {
        const size_t count = std::min(std::min(displayLength - displaySent, static_cast<size_t>(available)), size_t(16));
        displaySent += displaySerial.write(reinterpret_cast<uint8_t *>(displayTx + displaySent), count);
    }
    // 不调用屏幕命令解析，不让屏幕页面/参数交互控制底盘或机械臂。
    for (uint8_t i = 0; i < 16 && displaySerial.available(); ++i) displaySerial.read();
}

void serviceTelemetry(uint32_t now)
{
    if (txSent == txLength && uint32_t(now - lastTelemetryMs) >= Config::TELEMETRY_PERIOD_MS)
    {
        lastTelemetryMs = now;
        const OpsTest::Pose pose = mapValid ? poseEstimate.pose() : OpsTest::Pose{};
        // raw保留设备单位；map为地图坐标，只有map的角度转换为degree打印。
        const int size = std::snprintf(telemetry, sizeof(telemetry),
            "OPS,%s,%s,%lu,%lu,%lu,raw=%.2f/%.2f/%.2f,map=%.2f/%.2f/%.2f,node=%u/%u:%s,runs=%lu,bad=%lu\n",
            stateName(), phaseName(), static_cast<unsigned long>(now), static_cast<unsigned long>(frameSequence),
            static_cast<unsigned long>(received ? uint32_t(now - lastFrameMs) : UINT32_MAX),
            static_cast<double>(rawPose.x), static_cast<double>(rawPose.y), static_cast<double>(rawPose.yaw),
            static_cast<double>(pose.x), static_cast<double>(pose.y),
            static_cast<double>(pose.yaw / OpsTest::RADIANS_PER_DEGREE), static_cast<unsigned>(targetIndex + 1),
            static_cast<unsigned>(Config::TARGET_COUNT), Config::TARGETS[targetIndex].name,
            static_cast<unsigned long>(completedRuns), static_cast<unsigned long>(invalidFrames));
        txSent = 0;
        txLength = size > 0 ? std::min(static_cast<size_t>(size), sizeof(telemetry) - 1) : 0;
    }
    const int available = Serial.availableForWrite();
    if (txSent < txLength && available > 0)
    {
        const size_t count = std::min(std::min(txLength - txSent, static_cast<size_t>(available)), size_t(16));
        txSent += Serial.write(reinterpret_cast<uint8_t *>(telemetry + txSent), count);
    }
}
} // namespace

void OpsChassisTest_Setup()
{
    Serial.begin(Config::CONSOLE_BAUD);
    displaySerial.begin(Config::DISPLAY_BAUD);
    displayBootMs = millis();
    pinMode(Config::START_BUTTON_PIN, INPUT_PULLUP);
    synchronizeButton();
    pinMode(Config::ENABLE_PIN, OUTPUT);
    digitalWrite(Config::ENABLE_PIN, !Config::ENABLE_ACTIVE_LEVEL);
    for (auto *motor : motors)
    {
        motor->setMinPulseWidth(Config::MIN_PULSE_WIDTH_US);
        motor->setMaxSpeed(Config::MAX_WHEEL_PPS);
        motor->setCurrentPosition(0);
        motor->enableOutputs();
        motor->setSpeed(0);
    }
    digitalWrite(Config::ENABLE_PIN, Config::ENABLE_ACTIVE_LEVEL);
    snapshotMotorPositions();
    opsSerial.begin(Config::OPS_BAUD);
    configValid = std::isfinite(Config::START_POSE.x) && std::isfinite(Config::START_POSE.y) &&
                  std::isfinite(Config::START_POSE.yaw);
    for (const auto &target : Config::TARGETS)
    {
        const OpsTest::Pose &goal = target.pose;
        configValid = configValid && std::isfinite(goal.x) && std::isfinite(goal.y) && std::isfinite(goal.yaw) &&
                      OpsTest::length(goal.x - Config::START_POSE.x,
                                      goal.y - Config::START_POSE.y) <= Config::MAX_TEST_RADIUS_MM;
    }
    changeState(configValid ? State::Ready : State::Fault,
                configValid ? "ISOLATED_START1_MAP_TEST_VERIFY_UNITS_AND_AXES_FIRST" : "INVALID_TEST_TARGETS");
    Serial.println("PB9: start WITHOUT waiting for OPS; press again while ARMED to cancel; moving: stop.");
    Serial.println("Before EACH run: place at START1 (2220,2175), heading +Y; wait in place after PB9, runs BOTH rounds once.");
    Serial.println("No serial input required. Optional UART4 PC11 RX / PC10 TX: Z aligns while READY; S or ! stops.");
    Serial.println("Screen run.t3: 123 = fresh OPS correction in use; 456 = pulse estimate / no correction.");
    Serial.println("FAULT: PB9 acknowledges; press again to request start. No automatic fault restart.");
    Serial.println("Independent map copy; no arm, QR scanner, IMU or competition task is initialized.");
}

void OpsChassisTest_Loop()
{
    serviceMotors();
    // OPS丢失只切换到脉冲估算，不再因没有反馈而阻止启动或停车。
    if (!fresh(millis())) setFeedbackMode(false, millis());
    pollOps();
    consoleCommands();
    const uint32_t now = millis();
    const bool pressed = buttonPressed(now);
    if (pressed)
    {
        if (active()) fault("PB9_STOP");
        else if (state == State::Armed)
            changeState(State::Ready, "PB9_START_REQUEST_CANCELLED");
        else if (state == State::Fault)
        {
            if (configValid)
                changeState(State::Ready, "FAULT_ACKNOWLEDGED_PRESS_AGAIN_TO_START");
        }
        else requestRun();
    }
    prepareRun(millis());
    control(millis());
    serviceMotors();
    serviceDisplay(millis());
    serviceMotors();
    serviceTelemetry(millis());
    // runSpeed需要高频服务，此处不使用delay，也不等待串口帧或电机到位。
}
