#include <AccelStepper.h>
#include <JY901.h>
#include <PID.h>
#include <algorithm>
#include <cmath>

#include "GridChassisTest/Config.h"
#include "GridChassisTest/Planner.h"

namespace
{
using namespace GridChassisTest;
namespace Pins = GridChassisTest::Config;

AccelStepper wheel1(AccelStepper::DRIVER, Pins::STEP_PINS[0], Pins::DIR_PINS[0], 0, 0, false);
AccelStepper wheel2(AccelStepper::DRIVER, Pins::STEP_PINS[1], Pins::DIR_PINS[1], 0, 0, false);
AccelStepper wheel3(AccelStepper::DRIVER, Pins::STEP_PINS[2], Pins::DIR_PINS[2], 0, 0, false);
AccelStepper wheel4(AccelStepper::DRIVER, Pins::STEP_PINS[3], Pins::DIR_PINS[3], 0, 0, false);
AccelStepper *const wheels[] = {&wheel1, &wheel2, &wheel3, &wheel4};

enum class State { Ready, DriverReset, DriverSettle, DepartureShift, Travel, Turning, WorkHeading, Dwell, ParkingShift, Complete, Stopped };
State state = State::Ready;
Mission mission;
std::size_t legIndex = 0, pathIndex = 0;
uint32_t stateSince = 0;
bool buttonSample = HIGH, buttonStable = HIGH;
uint32_t buttonChangedAt = 0;
HeadingReference imuHeading;
HeadingArrival headingArrival;
float targetHeading = 0, commandedTurn = 0;
uint8_t turnCommands = 0;
bool turnMoving = false;
uint32_t turnStoppedAt = 0;

void pollImu()
{
    for (uint8_t read = 0; read < Pins::IMU_RX_BYTES_PER_LOOP && Serial_WTIMU.available(); ++read)
    {
        const uint32_t previousFrame = JY901.angleUpdateCount;
        JY901.CopeSerialData(Serial_WTIMU.read());
        if (JY901.angleUpdateCount != previousFrame) imuHeading.sample(JY901.stcAngle.Angle[2], millis());
    }
}

void enter(State next)
{
    state = next;
    stateSince = millis();
}

bool startButtonPressed(uint32_t now)
{
    const bool level = digitalRead(Pins::START_BUTTON_PIN);
    if (level != buttonSample)
    {
        buttonSample = level;
        buttonChangedAt = now;
    }
    if (level == buttonStable || now - buttonChangedAt < Pins::BUTTON_DEBOUNCE_MS) return false;
    buttonStable = level;
    return level == LOW;
}

void stop(const char *reason)
{
    for (auto *motor : wheels) motor->setCurrentPosition(motor->currentPosition());
    enter(State::Stopped);
    Serial.print("STOPPED "); Serial.println(reason);
}

void commandWheels(const long (&steps)[4], float rpm)
{
    const float maxSpeed = Pins::PULSES_PER_REV * rpm / 60.0f;
    const float acceleration = maxSpeed / Pins::ACCELERATION_TIME_S;
    for (std::size_t i = 0; i < 4; ++i)
    {
        wheels[i]->setMaxSpeed(maxSpeed);
        wheels[i]->setAcceleration(acceleration);
        wheels[i]->move(steps[i] * Pins::MOTOR_SIGNS[i]);
    }
}

void moveWheels(long forward, long turn, float rpm)
{
    // 中间路线只下发纵向行驶或原地旋转。
    const long steps[] = {forward - turn, forward + turn, forward - turn, forward + turn};
    commandWheels(steps, rpm);
}

void shiftAtParking(bool departing)
{
    // 停车位车头朝 +Y，出发向左（场地 -X）横移，最终入位向右横移。
    const long magnitude = std::lround(PARKING_SIDE_SHIFT_MM * Pins::POSITION_SCALE * Pins::PULSES_PER_MM);
    const long left = departing ? magnitude : -magnitude;
    const long steps[] = {-left, left, left, -left};
    Serial.println(departing ? "PARKING_SHIFT_OUT" : "PARKING_SHIFT_IN");
    commandWheels(steps, Pins::MOVE_RPM);
    enter(departing ? State::DepartureShift : State::ParkingShift);
}

bool serviceWheels()
{
    bool moving = false;
    for (auto *motor : wheels)
        if (motor->run()) moving = true;
    return moving;
}

void startHeadingCorrection(Facing facing, State turningState = State::Turning)
{
    targetHeading = yawDeg(facing) * RADIANS_PER_DEGREE;
    commandedTurn = 0;
    turnCommands = 0;
    turnMoving = false;
    Rot_PID.PID_Init(Pins::HEADING_PID_KP, Pins::HEADING_PID_KI, Pins::HEADING_PID_KD,
                     Pins::HEADING_PID_MAX_I, Pins::HEADING_PID_MAX_OUT);
    headingArrival.reset(imuHeading.sequence());
    enter(turningState);
    turnStoppedAt = stateSince;
}

bool serviceHeadingCorrection(uint32_t now)
{
    if (now - stateSince >= Pins::TURN_TIMEOUT_MS) { stop("HEADING_TIMEOUT"); return false; }
    if (turnMoving)
    {
        if (serviceWheels()) return false;
        turnMoving = false;
        turnStoppedAt = now;
        headingArrival.reset(imuHeading.sequence());
        return false;
    }
    if (now - turnStoppedAt < Pins::ROTATION_SETTLE_MS) return false;

    const float measured = imuHeading.mapYaw(Pins::IMU_ANGLE_SCALE);
    const float error = static_cast<float>(shortestAngle(targetHeading - measured));
    const auto result = headingArrival.observe(error, imuHeading.sequence(), now,
        Pins::FINAL_HEADING_TOLERANCE_RAD, Pins::HEADING_STABLE_SAMPLES, Pins::HEADING_STABLE_MS);
    if (result == HeadingResult::Waiting) return false;
    if (result == HeadingResult::Reached)
    {
        Serial.print("HEADING_OK yaw_deg="); Serial.println(measured / RADIANS_PER_DEGREE, 2);
        return true;
    }

    const float travelLeft = Pins::MAX_ROTATION_TRAVEL_RAD - commandedTurn;
    if (travelLeft <= 0.0001f)
    {
        stop("HEADING_CORRECTION_LIMIT");
        return false;
    }
    if (turnCommands >= 1 + Pins::MAX_ROTATION_FINE_ADJUSTMENTS)
    {
        // 和正式流程一样，微调未收敛时重新按实测误差转向。本次累计角度和超时照常计入。
        Rot_PID.PID_Init();
        turnCommands = 0;
    }
    // 首次走完整实测误差。轮组停稳后，再按新测量的残差做 PID 微调。
    float command = error;
    if (turnCommands > 0)
    {
        Rot_PID.PID_Calc(measured + error, measured);
        command = Rot_PID.output;
        if (command * error <= 0) command = Pins::HEADING_PID_KP * error;
    }
    command = std::clamp(command, -travelLeft, travelLeft);
    const float errorMagnitude = std::abs(error);
    const float rpm = errorMagnitude < Pins::ROTATION_SLOW_ERROR_RAD
        ? std::max(Pins::ROTATION_MIN_RPM, Pins::ROTATE_RPM * errorMagnitude / Pins::ROTATION_SLOW_ERROR_RAD)
        : Pins::ROTATE_RPM;
    const long pulses = std::lround(command * (Pins::ROTATION_RADIUS_MM * Pins::PULSES_PER_MM));
    if (pulses == 0) { stop("HEADING_CORRECTION_TOO_SMALL"); return false; }
    Serial.print("HEADING target_deg="); Serial.print(targetHeading / RADIANS_PER_DEGREE, 2);
    Serial.print(" measured_deg="); Serial.print(measured / RADIANS_PER_DEGREE, 2);
    Serial.print(" error_deg="); Serial.println(error / RADIANS_PER_DEGREE, 2);
    moveWheels(0, pulses, rpm);
    commandedTurn += std::abs(command);
    ++turnCommands;
    turnMoving = true;
    return false;
}

void dwell()
{
    const auto &goal = WORK_STOPS[legIndex];
    Serial.print("WORK_STOP "); Serial.print(goal.name);
    Serial.print(" cell="); Serial.print(goal.cell);
    Serial.print(" yaw_deg="); Serial.print(yawDeg(goal.facing));
    Serial.print(" dwell_ms="); Serial.println(Pins::WORK_DWELL_MS);
    enter(State::Dwell);
}

void advanceSegment()
{
    const Path &path = mission.legs[legIndex];
    if (pathIndex + 1 < path.count)
    {
        const RouteNode current = path.nodes[pathIndex];
        const RouteNode next = path.nodes[pathIndex + 1];
        if (cellOf(current) == cellOf(next))
        {
            ++pathIndex;
            startHeadingCorrection(facingOf(next));
            return;
        }
        const std::size_t end = endOfStraight(path, pathIndex);
        const int distanceMm = forwardDistance(current, path.nodes[end]);
        if (distanceMm == 0) { stop("INVALID_FORWARD_SEGMENT"); return; }
        pathIndex = end;
        moveWheels(std::lround(distanceMm * Pins::POSITION_SCALE * Pins::PULSES_PER_MM), 0, Pins::MOVE_RPM);
        enter(State::Travel);
        return;
    }
    if (legIndex == WORK_STOP_COUNT)
    {
        shiftAtParking(false);
        return;
    }
    // 末步若已原地转向，就已用新帧确认过工作航向；直线驶入后再测一次。
    if (pathIndex > 0 && cellOf(path.nodes[pathIndex - 1]) == cellOf(path.nodes[pathIndex])) dwell();
    else startHeadingCorrection(WORK_STOPS[legIndex].facing, State::WorkHeading);
}

void startLeg()
{
    const Path &path = mission.legs[legIndex];
    Serial.print("PATH "); Serial.print(legIndex + 1);
    Serial.print(' '); Serial.print(legIndex < WORK_STOP_COUNT ? WORK_STOPS[legIndex].name : "RETURN");
    for (std::size_t i = 0; i < path.count; ++i)
    {
        Serial.print(i == 0 ? ' ' : '-');
        Serial.print(cellOf(path.nodes[i]));
        Serial.print('@'); Serial.print(yawDeg(facingOf(path.nodes[i])));
    }
    Serial.println();
    pathIndex = 0;
    advanceSegment();
}

void startRun()
{
    // 先检查所有路段和工作点的转向空间，再启用驱动器。
    if (!planMission(DEMO_MAP, Pins::START_CELL, mission)) { stop("NO_SAFE_MISSION_PATH"); return; }
    legIndex = 0;
    digitalWrite(Pins::ENABLE_PIN, HIGH);
    enter(State::DriverReset);
    Serial.println("GRID_PLAN_READY");
}

void printGrid()
{
    Serial.println("OBSTACLE SLOTS (Oxx:center fine cell), top to bottom; * active");
    for (int row = OBSTACLE_GRID_SIDE - 1; row >= 0; --row)
    {
        for (int column = 0; column < OBSTACLE_GRID_SIDE; ++column)
        {
            const auto id = static_cast<ObstacleId>(row * OBSTACLE_GRID_SIDE + column + 1);
            Serial.print(id < 10 ? "O0" : "O"); Serial.print(id);
            Serial.print(':'); Serial.print(obstacleCenterCell(id));
            if (std::find(DEMO_OBSTACLE_IDS.begin(), DEMO_OBSTACLE_IDS.end(), id) != DEMO_OBSTACLE_IDS.end())
                Serial.print('*');
            Serial.print(' ');
        }
        Serial.println();
    }
    Serial.print("GRID "); Serial.print(SIDE); Serial.print('x'); Serial.print(SIDE);
    Serial.print(" at "); Serial.print(CELL_MM);
    Serial.println("mm. . clear # blocked S start W work");
    for (int row = SIDE - 1; row >= 0; --row)
    {
        for (int column = 0; column < SIDE; ++column)
        {
            const Cell cell = cellAt(column, row);
            char marker = DEMO_MAP.translationClear(cell, cell) ? '.' : '#';
            if (cell == START_1 || cell == START_2) marker = 'S';
            for (const auto &work : WORK_STOPS) if (work.cell == cell) marker = 'W';
            Serial.print(cell); Serial.print(marker); Serial.print(' ');
        }
        Serial.println();
    }
}

void serviceState()
{
    const uint32_t now = millis();
    const uint32_t elapsed = now - stateSince;
    const bool imuFresh = imuHeading.fresh(now, Pins::IMU_FRAME_TIMEOUT_MS);
    if ((state == State::DepartureShift || state == State::Travel || state == State::Turning || state == State::WorkHeading ||
         state == State::Dwell || state == State::ParkingShift) && !imuFresh)
    {
        stop("IMU_FRAME_TIMEOUT");
        return;
    }
    switch (state)
    {
        case State::DriverReset:
            if (elapsed >= Pins::DRIVER_RESET_MS)
            {
                digitalWrite(Pins::ENABLE_PIN, LOW);
                enter(State::DriverSettle);
            }
            break;
        case State::DriverSettle:
            if (elapsed >= Pins::DRIVER_SETTLE_MS && imuFresh)
            {
                imuHeading.align(yawDeg(START_FACING) * RADIANS_PER_DEGREE);
                shiftAtParking(true);
            }
            else if (elapsed >= Pins::IMU_START_TIMEOUT_MS) stop("IMU_START_TIMEOUT");
            break;
        case State::DepartureShift:
            if (!serviceWheels()) startLeg();
            break;
        case State::Travel:
            if (!serviceWheels()) advanceSegment();
            break;
        case State::Turning:
            if (serviceHeadingCorrection(now)) advanceSegment();
            break;
        case State::WorkHeading:
            if (serviceHeadingCorrection(now)) dwell();
            break;
        case State::Dwell:
            if (elapsed < Pins::WORK_DWELL_MS) break;
            ++legIndex;
            startLeg();
            break;
        case State::ParkingShift:
            if (!serviceWheels())
            {
                enter(State::Complete);
                Serial.println("COMPLETE returned to start cell");
            }
            break;
        case State::Ready:
        case State::Complete:
        case State::Stopped:
            break;
    }
}
}

void setup()
{
    pinMode(Pins::ENABLE_PIN, OUTPUT);
    digitalWrite(Pins::ENABLE_PIN, HIGH);
    pinMode(Pins::START_BUTTON_PIN, INPUT_PULLUP);
    buttonSample = buttonStable = digitalRead(Pins::START_BUTTON_PIN);
    for (auto *motor : wheels)
    {
        motor->setMinPulseWidth(Pins::MIN_PULSE_WIDTH_US);
        motor->enableOutputs();
    }
    Serial.begin(Pins::CONSOLE_BAUD);
    Serial_WTIMU.begin(WTIMU_BAUDRATE);
    Serial.print("GRID READY start_cell="); Serial.print(Pins::START_CELL);
    Serial.println(" yaw_deg=90 PB9=start/stop M=map S=stop");
}

void loop()
{
    pollImu();
    const bool pressed = startButtonPressed(millis());
    const int command = Serial.available() ? Serial.read() : -1;
    if (state == State::Ready || state == State::Complete)
    {
        if (pressed) startRun();
        else if (command == 'M' || command == 'm') printGrid();
    }
    else if (state != State::Stopped && (pressed || command == 'S' || command == 's' || command == '!'))
        stop("OPERATOR");
    serviceState();
}
