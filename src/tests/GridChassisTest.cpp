#include <JY901.h>
#include <cstdio>

#include "Chassis.h"
#include "GridChassisTest/Config.h"
#include "GridChassisTest/ScreenInput.h"
#include "GridRobotNavigator.h"
#include "RobotConfig.h"

namespace
{
using namespace GridChassisTest;
namespace Pins = GridChassisTest::Config;

Chassis chassis;
GridRobot::Navigator navigator(chassis);
HardwareSerial screenSerial(RobotConfig::DISPLAY_RX_PIN, RobotConfig::DISPLAY_TX_PIN);
ScreenInput screenInput;

enum class State { Ready, DriverSettle, Moving, Dwell, Complete, Stopped };
State state = State::Ready;
uint8_t startZone = 0;
const RouteGrid *activeGrid = nullptr;
bool missionReady = false;
std::size_t legIndex = 0;
float currentX = 0, currentY = 0;
uint32_t stateSince = 0;
bool buttonSample = HIGH, buttonStable = HIGH;
uint32_t buttonChangedAt = 0;
HeadingReference imuHeading;
uint32_t lastProcessedImuAngleFrame = 0;

void pollImu()
{
    while (Serial_WTIMU.available())
        JY901.CopeSerialData(Serial_WTIMU.read());
    if (JY901.angleUpdateCount != lastProcessedImuAngleFrame)
    {
        lastProcessedImuAngleFrame = JY901.angleUpdateCount;
        imuHeading.sample(JY901.stcAngle.Angle[2], millis());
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
    chassis.stopImmediately();
    enter(State::Stopped);
    Serial.print("STOPPED "); Serial.println(reason);
}

void dwell()
{
    const auto &goal = activeGrid->layout.workStops[legIndex];
    Serial.print("WORK_STOP "); Serial.print(goal.name);
    Serial.print(" cell="); Serial.print(goal.cell);
    Serial.print(" yaw_deg="); Serial.print(yawDeg(goal.facing));
    Serial.print(" dwell_ms="); Serial.println(Pins::WORK_DWELL_MS);
    enter(State::Dwell);
}

void startLeg()
{
    if (!navigator.startLeg(legIndex, currentX, currentY, imuHeading.sequence()))
    {
        stop("LEG_START_POSITION");
        return;
    }
    const auto &path = navigator.currentPath();
    Serial.print("PATH "); Serial.print(legIndex + 1);
    Serial.print(' '); Serial.print(legIndex < WORK_STOP_COUNT ? activeGrid->layout.workStops[legIndex].name : "RETURN");
    for (std::size_t i = 0; i < path.count; ++i)
    {
        Serial.print(i == 0 ? ' ' : '-');
        Serial.print(cellOf(path.nodes[i], *activeGrid));
        Serial.print('@'); Serial.print(yawDeg(facingOf(path.nodes[i])));
    }
    Serial.println();
    enter(State::Moving);
}

void startRun()
{
    if (!missionReady)
    {
        Serial.print("START_IGNORED ");
        Serial.println(!screenInput.obstaclesReceived() ? "WAIT_OBS" :
                       !activeGrid ? "WAIT_SEL" : "NO_SAFE_MISSION_PATH");
        return;
    }
    legIndex = 0;
    currentX = activeGrid->layout.parking.x;
    currentY = activeGrid->layout.parking.y;
    chassis.begin();
    enter(State::DriverSettle);
    Serial.println("PB9 start button pressed");
    screenSerial.print("t1.txt=\"RUN\"\xff\xff\xff");
}

void showZoneStatus(const char *status)
{
    char command[40];
    std::snprintf(command, sizeof(command), "t1.txt=\"ZONE%d %s\"\xff\xff\xff",
                  startZone, status);
    screenSerial.print(command);
}

void planScreenMission()
{
    missionReady = false;
    if (!screenInput.obstaclesReceived())
    {
        Serial.println("WAIT_OBS");
        showZoneStatus("WAIT OBS");
        return;
    }
    const auto obstacles = obstaclesFromMask(screenInput.mask());
    missionReady = activeGrid && navigator.prepare(obstacles.map(), startZone);
    if (!missionReady)
    {
        Serial.println("NO_SAFE_MISSION_PATH");
        showZoneStatus("NO PATH");
        return;
    }
    Serial.print("GRID_PLAN_READY start_cell="); Serial.println(cellContaining(activeGrid->layout.parking));
    showZoneStatus("READY");
}

void selectStartZone(uint8_t zone)
{
    activeGrid = routeGridForZone(zone);
    if (!activeGrid) return;
    startZone = zone;
    Serial.print("Selected start zone: "); Serial.println(zone);
    screenSerial.print("page run\xff\xff\xff");
    showZoneStatus("SELECTED");
    screenSerial.print("x0.val=0\xff\xff\xff");
    screenSerial.print("t3.txt=\"\"\xff\xff\xff");
    planScreenMission();
}

void pollScreen()
{
    const bool acceptingSetup = state == State::Ready || state == State::Complete;
    for (uint8_t read = 0; read < RobotConfig::DISPLAY_RX_BYTES_PER_LOOP && screenSerial.available(); ++read)
    {
        const auto byte = static_cast<uint8_t>(screenSerial.read());
        if (!acceptingSetup) continue;
        const auto event = screenInput.read(byte);
        switch (event)
        {
        case ScreenInput::Event::Obstacles:
            Serial.print("OBS mask="); Serial.println(screenInput.mask());
            if (activeGrid) planScreenMission();
            break;
        case ScreenInput::Event::InvalidObstacles:
            Serial.println("OBS_INVALID");
            break;
        case ScreenInput::Event::Zone1:
            selectStartZone(1);
            break;
        case ScreenInput::Event::Zone2:
            selectStartZone(2);
            break;
        case ScreenInput::Event::Showcase:
        case ScreenInput::Event::None:
            break;
        }
    }
}

void printGrid()
{
    const auto obstacles = obstaclesFromMask(screenInput.mask());
    const Map map = obstacles.map();
    const auto &layout = activeGrid ? activeGrid->layout : ZONE_1_LAYOUT;
    if (screenInput.obstaclesReceived())
    {
        Serial.print("OBS mask="); Serial.println(screenInput.mask());
    }
    else Serial.println("WAIT_OBS");
    Serial.println("OBSTACLE SLOTS (Oxx:center fine cell), top to bottom; * active");
    for (int row = OBSTACLE_GRID_SIDE - 1; row >= 0; --row)
    {
        for (int column = 0; column < OBSTACLE_GRID_SIDE; ++column)
        {
            const auto id = static_cast<ObstacleId>(row * OBSTACLE_GRID_SIDE + column + 1);
            Serial.print(id < 10 ? "O0" : "O"); Serial.print(id);
            Serial.print(':'); Serial.print(obstacleCenterCell(id));
            if (obstacleSelected(screenInput.mask(), id))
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
            char marker = map.translationClear(cell, cell, {BODY_MAX_HALF_MM, BODY_MAX_HALF_MM}, layout) ? '.' : '#';
            if (cell == cellContaining(layout.parking)) marker = 'S';
            for (const auto &work : layout.workStops) if (work.cell == cell) marker = 'W';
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
    if ((state == State::Moving || state == State::Dwell) && !imuFresh)
    {
        stop("IMU_FRAME_TIMEOUT");
        return;
    }
    switch (state)
    {
        case State::DriverSettle:
            if (elapsed >= Pins::DRIVER_SETTLE_MS && imuFresh)
            {
                imuHeading.align(yawDeg(START_FACING) * RADIANS_PER_DEGREE);
                startLeg();
            }
            else if (elapsed >= Pins::IMU_START_TIMEOUT_MS) stop("IMU_START_TIMEOUT");
            break;
        case State::Moving:
        {
            chassis.service();
            const auto progress = navigator.service(imuHeading.mapYaw(Pins::IMU_ANGLE_SCALE),
                                                    imuHeading.sequence(), currentX, currentY);
            if (progress == GridRobot::Progress::Fault)
            {
                stop("LEG_EXECUTION");
                break;
            }
            if (progress == GridRobot::Progress::Moving) break;
            if (legIndex < WORK_STOP_COUNT)
            {
                dwell();
                break;
            }
            enter(State::Complete);
            Serial.println("COMPLETE returned to start cell");
            screenSerial.print("t1.txt=\"COMPLETE\"\xff\xff\xff");
            screenInput = ScreenInput{};
            startZone = 0;
            activeGrid = nullptr;
            missionReady = false;
            break;
        }
        case State::Dwell:
            if (elapsed < Pins::WORK_DWELL_MS) break;
            ++legIndex;
            startLeg();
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
    Serial.begin(Pins::CONSOLE_BAUD);
    screenSerial.begin(RobotConfig::DISPLAY_BAUDRATE, SERIAL_8N1);
    IMU_Init();
    Serial.println("GRID WAIT_OBS then SEL:1 or SEL:2; yaw_deg=90 PB9=start/stop M=map S=stop");
}

void loop()
{
    pollImu();
    pollScreen();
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
