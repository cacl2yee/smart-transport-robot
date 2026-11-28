#include <Arduino.h>
#include "MoveByPosition.h"
#include "Scan.h"
#include "FinalTask.h"
#include <JY901.h>
#include "RobotConfig.h"
#include "MotionConfig.h"
#include "ArmConfig.h"
#include "Digit1PredictionConfig.h"
#include "VisionConfig.h"
#include "RouteConfig.h"
#include "Diagnostics.h"
#include "Chassis.h"
#include "ArmController.h"
#include "GripperController.h"
#include "TaskPlanner.h"
#include "ShowcaseRuntime.h"
#ifdef ROBOT_GRID_CHASSIS
#include "GridChassisTest/Config.h"
#include "GridChassisTest/PositionConfig.h"
#include "GridChassisTest/ScreenInput.h"
#include "GridRobotNavigator.h"
#endif

using namespace MotionConfig;
using namespace RouteConfig;
using VisionConfig::ENABLE_ARM_INITIALIZATION;
using VisionConfig::ENABLE_CAMERA;
using VisionConfig::ENABLE_VISION_PICKUP;
using VisionConfig::REQUIRE_QR_RESULT;

constexpr uint8_t START_BTN = RobotConfig::START_BUTTON_PIN;
#ifdef ROBOT_GRID_CHASSIS
namespace ChassisHeadingConfig = GridChassisTest::Config;
constexpr float ACCEL_TIME_S = GridChassisTest::Config::ACCELERATION_TIME_S;
#else
namespace ChassisHeadingConfig = MotionConfig;
constexpr float ACCEL_TIME_S = MotionConfig::ACCELERATION_TIME_S;
#endif
constexpr uint32_t ARM_POWER_STABILIZE_MS = ArmConfig::POWER_STABILIZE_MS;

HardwareSerial Serial_TJCHMI(RobotConfig::DISPLAY_RX_PIN,
                             RobotConfig::DISPLAY_TX_PIN);
Chassis chassis;
#ifdef ROBOT_GRID_CHASSIS
GridRobot::Navigator gridNavigator(chassis);
GridChassisTest::ScreenInput gridScreenInput;
static_assert(ROUTE_COUNT == GridChassisTest::LEG_COUNT, "The grid and task routes must have the same stops");
constexpr float activeQrSearchDistanceMm = GridRobot::QR_SEARCH_DISTANCE_MM;
constexpr float qrSearchPositionScale = GridChassisTest::PositionConfig::scaleFor(GridChassisTest::START_FACING);
uint32_t gridImuSampleAt = 0;
float qrSearchOriginForwardMm = 0.0f;
bool qrSearchBraking = false;
#else
constexpr float activeQrSearchDistanceMm = QR_CENTER_SEARCH_DISTANCE_MM;
constexpr float qrSearchPositionScale = POSITION_SCALE;
#endif
ArmController arm;
GripperController gripperController;
StorageController storageController;

// 整车任务：串口屏选择启停区1/2，再按实体启动键运行一次。

enum MoveState
{
    START_WAIT,
    SHOWCASE,
    ARM_INITIALIZE,
    START_DELAY,
    MOVE_COMMAND,
    MOVE_WAIT,
    QR_CENTER_SEARCH_COMMAND,
    QR_CENTER_SEARCH_WAIT,
#ifndef ROBOT_GRID_CHASSIS
    QR_CENTER_RETURN_WAIT,
#endif
    WAIT_QR_RESULT,
    ROTATE_COMMAND,
    ROTATE_WAIT,
    RAW_PICKUP,
    COARSE_PROCESS,
    TEMPORARY_PROCESS,
    ARM_RESET_WAIT,
    ARM_ERROR,
    POINT_WAIT,
    FINISHED,
#ifdef ROBOT_GRID_CHASSIS
    GRID_CHASSIS_ERROR,
#endif
};

const char *moveStateName(MoveState state)
{
    switch (state)
    {
    case START_WAIT: return "START_WAIT";
    case SHOWCASE: return "SHOWCASE";
    case ARM_INITIALIZE: return "ARM_INITIALIZE";
    case START_DELAY: return "START_DELAY";
    case MOVE_COMMAND: return "MOVE_COMMAND";
    case MOVE_WAIT: return "MOVE_WAIT";
    case QR_CENTER_SEARCH_COMMAND: return "QR_CENTER_SEARCH_COMMAND";
    case QR_CENTER_SEARCH_WAIT: return "QR_CENTER_SEARCH_WAIT";
#ifndef ROBOT_GRID_CHASSIS
    case QR_CENTER_RETURN_WAIT: return "QR_CENTER_RETURN_WAIT";
#endif
    case WAIT_QR_RESULT: return "WAIT_QR_RESULT";
    case ROTATE_COMMAND: return "ROTATE_COMMAND";
    case ROTATE_WAIT: return "ROTATE_WAIT";
    case RAW_PICKUP: return "RAW_PICKUP";
    case COARSE_PROCESS: return "COARSE_PROCESS";
    case TEMPORARY_PROCESS: return "TEMPORARY_PROCESS";
    case ARM_RESET_WAIT: return "ARM_RESET_WAIT";
    case ARM_ERROR: return "ARM_ERROR";
    case POINT_WAIT: return "POINT_WAIT";
    case FINISHED: return "FINISHED";
#ifdef ROBOT_GRID_CHASSIS
    case GRID_CHASSIS_ERROR: return "GRID_CHASSIS_ERROR";
#endif
    default: return "UNKNOWN";
    }
}

MoveState moveState = START_WAIT;
size_t routeIndex = 0;
uint32_t stateTime = 0;
bool taskCodeReady = false;
bool qrScanEnabled = false;
bool imuReady = false;
uint32_t lastImuDisplayTime = 0;
uint32_t lastProcessedImuAngleFrame = 0;
uint32_t imuSampleSequence = 0;
bool imuYawInitialized = false;
double lastRawImuYawRad = 0.0;
double continuousImuYawRad = 0.0;
uint8_t headingStableSamples = 0;
uint32_t headingStableSince = 0;
uint32_t lastHeadingStableSample = 0;
bool startFlag = false;
bool armHardwareReady = false;
bool armBaseStowed = false;
bool rawDepartureM7Pending = false;
uint8_t workAreaVisitCount[3] = {0, 0, 0}; // 原料区、粗加工区、暂存区已进入次数
bool finishPageShown = false;
bool startButtonRawState = HIGH;
bool startButtonStableState = HIGH;
uint32_t startButtonChangedTime = 0;
bool startZoneSelected = false;
uint8_t selectedStartZone = 0;
#ifndef ROBOT_GRID_CHASSIS
char screenRxBuffer[16] = {0};
uint8_t screenRxLength = 0;
#endif
bool routeSegmentActive = false;
bool finalMoveChunk = false;
float moveChunkX = 0.0f;
float moveChunkY = 0.0f;
float rotationTarget = PI / 2;
uint32_t rotationStoppedTime = 0;
uint8_t rotationCommandCount = 0;
float rotationCommandedTravelRad = 0.0f;
float straightTravelDirection = 1.0f;
bool straightTravelPrepared = false;
float qrCenterSearchOffsetMm = 0.0f;
float qrCenterSearchTargetOffsetMm = activeQrSearchDistanceMm;

#ifdef ROBOT_GRID_CHASSIS
bool gridImuFresh()
{
    return imuReady && millis() - gridImuSampleAt <= GridChassisTest::Config::IMU_FRAME_TIMEOUT_MS;
}

void showGridPlanBlock()
{
    Serial_TJCHMI.print(gridScreenInput.obstaclesReceived() ? "t1.txt=\"NO PATH\"\xff\xff\xff" :
                                                          "t1.txt=\"WAIT OBS\"\xff\xff\xff");
}

bool prepareGridPlan(uint8_t zone)
{
    if (!gridScreenInput.obstaclesReceived())
    {
        Serial.println("WAIT_OBS");
        showGridPlanBlock();
        return false;
    }
    const auto obstacles = GridChassisTest::obstaclesFromMask(gridScreenInput.mask());
    if (!gridNavigator.prepare(obstacles.map(), zone))
    {
        Serial.println("NO_SAFE_MISSION_PATH");
        showGridPlanBlock();
        return false;
    }
    Serial.print("GRID_PLAN_READY zone="); Serial.println(zone);
    return true;
}

void stopGridChassis(const char *reason)
{
    chassis.stopImmediately();
    Serial.print("GRID STOP "); Serial.println(reason);
    Serial_TJCHMI.print("t1.txt=\"GRID ERR\"\xff\xff\xff");
    moveState = GRID_CHASSIS_ERROR;
}
#endif

enum HeadingCorrectionPurpose
{
    WORK_AREA_ARRIVAL,
    STRAIGHT_TRAVEL_DEPARTURE
};

HeadingCorrectionPurpose headingCorrectionPurpose = WORK_AREA_ARRIVAL;

void beginHeadingCorrection(float target, HeadingCorrectionPurpose purpose)
{
    rotationTarget = target;
    headingCorrectionPurpose = purpose;
    rotationCommandCount = 0;
    rotationCommandedTravelRad = 0.0f;
    rotationStoppedTime = 0;
    moveState = ROTATE_COMMAND;
}

void onStartClick()
{
#ifdef ROBOT_GRID_CHASSIS
    if (moveState == START_WAIT && !gridNavigator.planReady())
    {
        Serial.print("PB9 ignored: ");
        Serial.println(!gridScreenInput.obstaclesReceived() ? "WAIT_OBS" :
                       selectedStartZone == 0 ? "WAIT_SEL" : "NO_SAFE_MISSION_PATH");
        return;
    }
#endif
    const bool readyToStart =
        moveState == START_WAIT && armHardwareReady;
    const bool readyToRetry = moveState == ARM_ERROR;
    if (startZoneSelected && (readyToStart || readyToRetry))
    {
        startFlag = true;
        Serial.println("PB9 start button pressed");
    }
    else
    {
        Serial.println("PB9 ignored: select start zone first");
    }
}

void updateStartButton()
{
    const bool rawState = digitalRead(START_BTN);
    if (rawState != startButtonRawState)
    {
        startButtonRawState = rawState;
        startButtonChangedTime = millis();
    }

    if (millis() - startButtonChangedTime >=
            RobotConfig::START_BUTTON_DEBOUNCE_MS &&
        startButtonStableState != startButtonRawState)
    {
        startButtonStableState = startButtonRawState;
        if (startButtonStableState == LOW) // PB9使用内部上拉，按下接地
        {
            onStartClick();
        }
    }
}

void selectStartZone(uint8_t zone)
{
    if (moveState != START_WAIT)
    {
        return;
    }
    if (zone == 3)
    {
        if (!ENABLE_VISION_PICKUP) return;
        moveState = SHOWCASE;
        chassis.stopImmediately();
        Serial_TJCHMI.print("page run\xff\xff\xff");
        Serial_TJCHMI.print("t1.txt=\"SHOWCASE\"\xff\xff\xff");
        Serial_TJCHMI.print("x0.val=0\xff\xff\xff");
        Serial_TJCHMI.print("t3.txt=\"\"\xff\xff\xff");
        Showcase_StartFromScreen();
        return;
    }
    if (zone != 1 && zone != 2)
    {
        return;
    }

    selectedStartZone = zone;
    startZoneSelected = true;
    startFlag = false;

    // 出发点和轮次共同决定地图：
    // 出发点1 -> MoveSquenceStart1Round1 / MoveSquenceStart1Round2
    // 出发点2 -> MoveSquenceStart2Round1 / MoveSquenceStart2Round2
    // 这里切换的是指针，不改动四套地图中的原始参数，便于分别调试和回退。
    if (zone == 1)
    {
        MoveSquence = MoveSquenceStart1Round1;
        MoveSquenceRound2 = MoveSquenceStart1Round2;
    }
    else
    {
        MoveSquence = MoveSquenceStart2Round1;
        MoveSquenceRound2 = MoveSquenceStart2Round2;
    }

#ifdef ROBOT_GRID_CHASSIS
    const auto start = GridChassisTest::routeGridForZone(zone)->layout.parking;
    Current_X = start.x;
    Current_Y = start.y;
#else
    Current_X = MoveSquence[POINT_START].x;
    Current_Y = MoveSquence[POINT_START].y;
#endif
    CurrentRad = PI / 2; // 两个启停区的车头都朝场地+Y

    Serial.print("Selected start zone: ");
    Serial.println(zone);
    Serial_TJCHMI.print("page run\xff\xff\xff");
    char statusCommand[40];
    snprintf(statusCommand, sizeof(statusCommand),
             "t1.txt=\"ZONE%d ARM INIT\"\xff\xff\xff", zone);
    Serial_TJCHMI.print(statusCommand);
    Serial_TJCHMI.print("x0.val=0\xff\xff\xff");
    Serial_TJCHMI.print("t3.txt=\"\"\xff\xff\xff");
    // 选择启停区并确认后立即自检；自检完成后才允许一键启动。
    moveState = ARM_INITIALIZE;
#ifdef ROBOT_GRID_CHASSIS
    prepareGridPlan(zone);
#endif
}

void updateScreenInput()
{
#ifdef ROBOT_GRID_CHASSIS
    using Event = GridChassisTest::ScreenInput::Event;
    for (uint8_t read = 0; read < RobotConfig::DISPLAY_RX_BYTES_PER_LOOP && Serial_TJCHMI.available(); ++read)
    {
        const auto incoming = static_cast<uint8_t>(Serial_TJCHMI.read());
        if (moveState != START_WAIT && moveState != ARM_INITIALIZE) continue;
        switch (gridScreenInput.read(incoming))
        {
        case Event::Obstacles:
            Serial.print("OBS mask="); Serial.println(gridScreenInput.mask());
            if (startZoneSelected)
            {
                startFlag = false;
                if (prepareGridPlan(selectedStartZone) && moveState == START_WAIT)
                    Serial_TJCHMI.print("t1.txt=\"GRID READY\"\xff\xff\xff");
            }
            break;
        case Event::InvalidObstacles:
            Serial.println("OBS_INVALID");
            break;
        case Event::Zone1:
            selectStartZone(1);
            break;
        case Event::Zone2:
            selectStartZone(2);
            break;
        case Event::Showcase:
            selectStartZone(3);
            break;
        case Event::None:
            break;
        }
    }
#else
    while (Serial_TJCHMI.available())
    {
        const uint8_t incoming = static_cast<uint8_t>(Serial_TJCHMI.read());
        if (incoming == '\n')
        {
            continue;
        }
        if (incoming == '\r')
        {
            screenRxBuffer[screenRxLength] = '\0';
            if (strcmp(screenRxBuffer, "SEL:1") == 0)
            {
                selectStartZone(1);
            }
            else if (strcmp(screenRxBuffer, "SEL:2") == 0)
            {
                selectStartZone(2);
            }
            else if (strcmp(screenRxBuffer, "SEL:3") == 0)
            {
                selectStartZone(3);
            }
            screenRxLength = 0;
            continue;
        }

        // TJC数值属性可能按4字节小端格式输出：
        // SEL:3 = 53 45 4C 3A 03 00 00 00 0D 0A。
        if (incoming >= 1 && incoming <= 3 &&
            screenRxLength == 4 &&
            memcmp(screenRxBuffer, "SEL:", 4) == 0)
        {
            selectStartZone(incoming);
            screenRxLength = 0;
            continue;
        }

        // 兼容 ASCII 数字 1、2、3，忽略 0x00 和 0xFF。
        if (incoming >= 0x20 && incoming <= 0x7E)
        {
            if (screenRxLength < sizeof(screenRxBuffer) - 1)
            {
                screenRxBuffer[screenRxLength++] = incoming;
                if (screenRxLength == 5 &&
                    memcmp(screenRxBuffer, "SEL:", 4) == 0 &&
                    screenRxBuffer[4] >= '1' && screenRxBuffer[4] <= '3')
                {
                    selectStartZone(screenRxBuffer[4] - '0');
                    screenRxLength = 0;
                }
            }
            else
            {
                screenRxLength = 0;
            }
        }
    }
#endif
}

bool motorsStopped()
{
    return chassis.isIdle();
}

float shortestAngle(float angle)
{
    while (angle > PI)
    {
        angle -= 2.0f * PI;
    }
    while (angle < -PI)
    {
        angle += 2.0f * PI;
    }
    return angle;
}

double shortestAngleDouble(double angle)
{
    while (angle > M_PI)
    {
        angle -= 2.0 * M_PI;
    }
    while (angle < -M_PI)
    {
        angle += 2.0 * M_PI;
    }
    return angle;
}

void updateImu()
{
    while (Serial_WTIMU.available())
    {
        JY901.CopeSerialData(Serial_WTIMU.read());
    }

    // CopeSerialData按字节调用，只有收到新的0x53角度帧后才更新一次航向。
    if (JY901.angleUpdateCount == lastProcessedImuAngleFrame)
    {
        return;
    }
    lastProcessedImuAngleFrame = JY901.angleUpdateCount;

    const double rawYaw = static_cast<double>(JY901.stcAngle.Angle[2]) /
                          32768.0 * M_PI;
    if (!imuYawInitialized)
    {
        lastRawImuYawRad = rawYaw;
        // 以启动后第一帧为相对零点。HWT101执行Z轴复位后可能仍残留数度偏置，
        // 若直接使用该原始值，物理90度会被程序误认为95度并最终反向修到85度。
        continuousImuYawRad = 0.0;
        imuYawInitialized = true;
    }
    else
    {
        // 先消除+180/-180度跳变，再累计连续角度；比例补偿必须在展开后进行。
        continuousImuYawRad += shortestAngleDouble(rawYaw - lastRawImuYawRad);
        lastRawImuYawRad = rawYaw;
    }

    // 陀螺仪相对角以启动朝向为0度，直接提供给串口屏显示。
    // 底盘内部航向再加场地偏置：相对0度对应场地+Y方向（PI/2）。
    const double measuredRelativeYaw = continuousImuYawRad * ChassisHeadingConfig::IMU_ANGLE_SCALE;
    CurrentYaw = static_cast<float>(shortestAngleDouble(measuredRelativeYaw) *
                                    180.0 / M_PI);
    CurrentRad = static_cast<float>(shortestAngleDouble(
        measuredRelativeYaw + static_cast<double>(IMU_FIELD_OFFSET_RAD)));
    imuSampleSequence++;
    imuReady = true;
#ifdef ROBOT_GRID_CHASSIS
    gridImuSampleAt = millis();
#endif
}

void resetHeadingStability()
{
    headingStableSamples = 0;
    headingStableSince = 0;
    lastHeadingStableSample = imuSampleSequence;
}

bool headingIsStable(float headingError)
{
    if (fabsf(headingError) > FINAL_HEADING_TOLERANCE_RAD)
    {
        resetHeadingStability();
        return false;
    }

    if (imuSampleSequence != lastHeadingStableSample)
    {
        lastHeadingStableSample = imuSampleSequence;
        if (headingStableSamples == 0)
        {
            headingStableSince = millis();
        }
        if (headingStableSamples < UINT8_MAX)
        {
            headingStableSamples++;
        }
    }

    return headingStableSamples >= HEADING_STABLE_SAMPLES &&
           millis() - headingStableSince >= HEADING_STABLE_MS;
}

void updateImuDisplay()
{
    if (!startZoneSelected || !imuReady ||
        millis() - lastImuDisplayTime < IMU_DISPLAY_INTERVAL_MS)
    {
        return;
    }

    lastImuDisplayTime = millis();
    char angleCommand[48];
    const long yawScaled = lroundf(CurrentYaw * IMU_DISPLAY_SCALE);
    snprintf(angleCommand, sizeof(angleCommand),
             "x0.vvs=%u\xff\xff\xffx0.val=%ld\xff\xff\xff",
             IMU_DISPLAY_DECIMALS, yawScaled);
    Serial_TJCHMI.print(angleCommand);
}

uint32_t waitTimeAt(RoutePointId point)
{
    switch (point)
    {
    case POINT_QR:
    case POINT_RETURN_QR:
    case POINT_RAW:
    case POINT_COARSE:
    case POINT_TEMPORARY:
        // 功能区到达后或任务完成后均不增加业务停留时间。
        return 0;
    default:
        return NORMAL_WAIT_MS;
    }
}

bool isWorkAreaPoint(RoutePointId point)
{
    return point == POINT_RAW ||
           point == POINT_COARSE ||
           point == POINT_TEMPORARY;
}

bool isClockwiseOnlyCorner(RoutePointId point)
{
    return point == POINT_COARSE_TEMP_CORNER ||
           point == POINT_TEMP_RAW_CORNER;
}

int8_t workAreaIndex(RoutePointId point)
{
    switch (point)
    {
    case POINT_RAW:
        return 0;
    case POINT_COARSE:
        return 1;
    case POINT_TEMPORARY:
        return 2;
    default:
        return -1;
    }
}

void resetArmToWorkZero(RoutePointId areaPoint)
{
    if (!ENABLE_ARM_INITIALIZATION || !armHardwareReady)
    {
        return;
    }

    // M5/M6/M7异步回工作零位，底盘可同时驶离功能区。
    arm.beginAreaReset(areaPoint == POINT_RAW);
    armBaseStowed = false;
}

void prepareM7ForNextWorkArea(RoutePointId leavingPoint)
{
    if (!ENABLE_VISION_PICKUP || !armHardwareReady)
    {
        return;
    }

    if (leavingPoint == POINT_TEMPORARY)
    {
        // 只有第一批暂存后经拐点去第二批原料；第二批暂存后是最终返程。
        if (routeIndex + 1 < ROUTE_COUNT &&
#ifdef ROBOT_GRID_CHASSIS
            ROUTE[routeIndex + 1].point == POINT_RAW)
#else
            ROUTE[routeIndex + 1].point == POINT_TEMP_RAW_CORNER)
#endif
        {
            arm.beginRawAreaTravel();
        }
        return;
    }
    if (leavingPoint != POINT_RAW && leavingPoint != POINT_COARSE)
    {
        return;
    }

    // 原料 -> 粗加工，以及粗加工 -> 暂存（含途中拐点）都提前准备M7。
    // 第二批暂存区只识别第一层2号环物料，使用独立识别深度。
    const bool secondTemporaryArrival =
        leavingPoint == POINT_COARSE && workAreaVisitCount[2] == 1;
    arm.beginDigitAreaTravel(
        secondTemporaryArrival,
        secondTemporaryArrival
            ? ArmConfig::TEMPORARY_SECOND_SCAN_POSITION_TENTH_MM : -1.0f);
}

void prepareM7AfterRawDepartureTurn()
{
    if (!rawDepartureM7Pending) return;
    rawDepartureM7Pending = false;
    Serial.println("RAW DEPARTURE: heading confirmed, prepare M7");
    prepareM7ForNextWorkArea(POINT_RAW);
}

void beginWorkAreaTaskAfterArrival(RoutePointId point);
TaskPlanner::AreaPlan rawPlanForBatch(uint8_t batch);
#ifdef ROBOT_GRID_CHASSIS
void beginStraightDepartureToNextPoint();
#endif

bool prepareWorkAreaHardwareOnArrival(RoutePointId point)
{
    if ((point != POINT_COARSE && point != POINT_TEMPORARY) ||
        !ENABLE_ARM_INITIALIZATION || !armHardwareReady)
    {
        return true;
    }
    if (arm.prepareDigitAreaOnArrival())
    {
        return true;
    }
    Serial.println("WORK AREA ARRIVAL ERROR: ID5 vision avoidance preparation failed");
    Serial_TJCHMI.print("t1.txt=\"ARMERR\"\xff\xff\xff");
    moveState = ARM_ERROR;
    return false;
}

void finishRoutePointArrival()
{
    if (ROUTE[routeIndex].point == POINT_RAW && ENABLE_VISION_PICKUP && armHardwareReady)
    {
        // 本次到站尚未计数，直接取即将抓取的批次。
        const auto batch = min<uint8_t>(workAreaVisitCount[0], TaskPlanner::SECOND_BATCH_INDEX);
        const auto plan = rawPlanForBatch(batch);
        arm.beginRawArrivalColorMemory(taskCodeReady ? plan.colors : nullptr);
    }
    if (ROUTE[routeIndex].point == POINT_FINISH)
    {
        // 终点保留实际漂移角度，不执行航向校准。
        moveState = FINISHED;
    }
    else if (isWorkAreaPoint(ROUTE[routeIndex].point))
    {
        if (arm.resetComplete())
        {
            if (!prepareWorkAreaHardwareOnArrival(ROUTE[routeIndex].point))
            {
                return;
            }
#ifdef ROBOT_GRID_CHASSIS
            beginWorkAreaTaskAfterArrival(ROUTE[routeIndex].point);
#else
            if (ROUTE[routeIndex].point == POINT_TEMPORARY)
            {
                // 暂存区到达后保留实际车身方向，不读取陀螺仪校准作业角。
                beginWorkAreaTaskAfterArrival(POINT_TEMPORARY);
            }
            else
            {
                // 原料区和粗加工区到达后仍校准到各自作业方向。
                beginHeadingCorrection(ROUTE[routeIndex].heading,
                                       WORK_AREA_ARRIVAL);
            }
#endif
        }
        else
        {
            Serial.println("WORK AREA ARRIVAL: wait for asynchronous arm reset");
            moveState = ARM_RESET_WAIT;
        }
    }
    else
    {
#ifdef ROBOT_GRID_CHASSIS
        if (REQUIRE_QR_RESULT && ROUTE[routeIndex].point == POINT_QR)
        {
            if (taskCodeReady)
            {
                beginStraightDepartureToNextPoint();
                return;
            }
            // 继续接收途中未完成的帧，从二维码停车点建立往返搜索的位移基准。
            qrSearchOriginForwardMm = chassis.forwardMotorPositionMm();
            qrSearchBraking = false;
            qrCenterSearchOffsetMm = 0.0f;
            qrCenterSearchTargetOffsetMm = activeQrSearchDistanceMm;
            stateTime = millis();
            Serial_TJCHMI.print("t1.txt=\"QR SEARCH\"\xff\xff\xff");
            moveState = QR_CENTER_SEARCH_COMMAND;
        }
#else
        // 二维码区、地图中心和终点都不执行航向校准。
        const bool firstCenterWithoutQr =
            REQUIRE_QR_RESULT && routeIndex == 1 &&
            ROUTE[routeIndex].point == POINT_CENTER && !taskCodeReady;
        if (firstCenterWithoutQr)
        {
            qrCenterSearchOffsetMm = 0.0f;
            qrCenterSearchTargetOffsetMm = activeQrSearchDistanceMm;
            Serial.println("QR CENTER SEARCH: no valid code, start +/-200 mm motion");
            Serial_TJCHMI.print("t1.txt=\"QR SEARCH\"\xff\xff\xff");
            moveState = QR_CENTER_SEARCH_COMMAND;
        }
#endif
        else
        {
            stateTime = millis();
            moveState = POINT_WAIT;
        }
    }
}

void moveArmToWorkArea(RoutePointId point)
{
    if (!ENABLE_ARM_INITIALIZATION || !armHardwareReady)
    {
        return;
    }

    const int8_t areaIndex = workAreaIndex(point);
    if (areaIndex < 0)
    {
        return;
    }

    // 每个工作区依次进入两次；超过两次时保持使用第二批参数，避免数组越界。
    const uint8_t batchIndex = min(workAreaVisitCount[areaIndex],
                                   static_cast<uint8_t>(1));
    Serial.print("ARM WORK ZERO: batch/area=");
    Serial.print(batchIndex + 1);
    Serial.print('/');
    Serial.println(areaIndex);

    const bool firstRawArrival =
        point == POINT_RAW && workAreaVisitCount[areaIndex] == 0;
    if (firstRawArrival)
    {
        if (arm.rawPickupTravelReady())
        {
            // 途中已回M5工作零位并绑定原料控制对象，M7保持最高位识别。
            Serial.println("ARM WORK ZERO: keep prepared raw controllers and high M7 position");
        }
        else
        {
            Serial.println("ARM WORK ZERO: first raw arrival, release stowed pose");
            arm.setStowed(false);
        }
        armBaseStowed = false;
    }
    else
    {
        // 后续功能区之间已经保持工作姿态，明确不再发送M5工作位命令。
        Serial.println("ARM WORK ZERO: already active, skip M5 command");
    }

    if (workAreaVisitCount[areaIndex] < 2)
    {
        ++workAreaVisitCount[areaIndex];
    }
}

void updateQrScanner()
{
    if (!qrScanEnabled || taskCodeReady)
    {
        return;
    }

    QRcode_scanning();
    if (scanFlag)
    {
        Serial.print("QR raw data: ");
        Serial.println(receivedData);

        if (return_qr_int())
        {
            taskCodeReady = true;
            char displayCommand[80];
            // 天问/TJC文本框使用\r换行：156+123+\r516+231
            snprintf(displayCommand, sizeof(displayCommand),
                     "t3.txt=\"%.8s\\r%s\"\xff\xff\xff",
                     receivedData, receivedData + 8);
            Serial_TJCHMI.print(displayCommand);
            Serial.println("QR task code valid");
            Serial_TJCHMI.print("t1.txt=\"QROK\"\xff\xff\xff");
        }
        else
        {
            Serial.println("QR task code invalid, scan again");
            Serial_TJCHMI.print("t1.txt=\"QRERR\"\xff\xff\xff");
            scanFlag = false;
        }
    }
}

void beginQrDepartureScan()
{
    // 开始本轮扫码时清空残留字节和上一轮解析状态。
    while (Serial_QR.available())
    {
        Serial_QR.read();
    }
    scanFlag = false;
    dataIndex = 0;
    receivedData[0] = '\0';
    taskCodeReady = false;
    qrScanEnabled = true;

#ifdef ROBOT_GRID_CHASSIS
    Serial.println("GRID QR scan enabled on departure to QR stop");
#else
    Serial.println("QR scan enabled while leaving QR zone");
#endif
    Serial_TJCHMI.print("t1.txt=\"SCAN...\"\xff\xff\xff");
    Serial_TJCHMI.print("t3.txt=\"\"\xff\xff\xff");
}

#ifndef ROBOT_GRID_CHASSIS
bool isFirstQrDeparture()
{
    // ROUTE[0]是首次到达二维码区，ROUTE[1]驶向中心点并在途中扫码。
    return routeIndex == 1 && ROUTE[routeIndex].point == POINT_CENTER;
}
#endif

bool isFirstRawArrival()
{
#ifdef ROBOT_GRID_CHASSIS
    return routeIndex == 1 && ROUTE[routeIndex].point == POINT_RAW;
#else
    return routeIndex == 2 && ROUTE[routeIndex].point == POINT_RAW;
#endif
}

#ifndef ROBOT_GRID_CHASSIS
const CAR_GOAL_POINT &routeTargetAt(size_t targetRouteIndex)
{
    const RoutePointId point = ROUTE[targetRouteIndex].point;
    const bool useSecondRoundMap =
        targetRouteIndex >= SECOND_ROUND_MAP_BEGIN_ROUTE_INDEX &&
        targetRouteIndex <= SECOND_ROUND_MAP_END_ROUTE_INDEX;
    return useSecondRoundMap ? MoveSquenceRound2[point]
                             : MoveSquence[point];
}
#endif

void beginWorkAreaTaskAfterArrival(RoutePointId point)
{
    moveArmToWorkArea(point);
    stateTime = millis();

    if (REQUIRE_QR_RESULT && isFirstRawArrival() && !taskCodeReady)
    {
        moveState = WAIT_QR_RESULT;
    }
    else if (ENABLE_VISION_PICKUP && point == POINT_RAW)
    {
        moveState = RAW_PICKUP;
    }
    else if (ENABLE_VISION_PICKUP && point == POINT_COARSE)
    {
        moveState = COARSE_PROCESS;
    }
    else if (ENABLE_VISION_PICKUP && point == POINT_TEMPORARY)
    {
        moveState = TEMPORARY_PROCESS;
    }
    else
    {
        moveState = POINT_WAIT;
    }
}

void beginStraightDepartureToNextPoint()
{
    // 二维码任务码确认后、离开首轮地图中心去原料区时先回M5工作零位。
    // 原料控制对象绑定排在M5完成后，M7保持最高位；扫码路段仍保持原姿态。
    const bool leavingForFirstRaw =
        taskCodeReady && routeIndex + 1 < ROUTE_COUNT &&
#ifdef ROBOT_GRID_CHASSIS
        ROUTE[routeIndex].point == POINT_QR &&
#else
        ROUTE[routeIndex].point == POINT_CENTER &&
#endif
        ROUTE[routeIndex + 1].point == POINT_RAW;
    if (leavingForFirstRaw && ENABLE_ARM_INITIALIZATION &&
        armHardwareReady)
    {
#ifdef ROBOT_GRID_CHASSIS
        Serial.println("GRID QR DEPARTURE: start M5-only reset");
#else
        Serial.println("CENTER DEPARTURE: start M5-only reset");
#endif
        arm.beginBaseResetOnly();
        if (ENABLE_VISION_PICKUP)
        {
            arm.beginRawAreaTravel();
        }
    }

#ifdef ROBOT_GRID_CHASSIS
    ++routeIndex;
    stateTime = millis();
    moveState = MOVE_COMMAND;
#else
    const CAR_GOAL_POINT &nextTarget = routeTargetAt(routeIndex + 1);
    const float deltaX = nextTarget.x - Current_X;
    const float deltaY = nextTarget.y - Current_Y;
    const float forwardHeading = atan2f(deltaY, deltaX);
    const float backwardHeading = shortestAngle(forwardHeading + PI);
    const float forwardTurn = fabsf(shortestAngle(forwardHeading - CurrentRad));
    const float backwardTurn = fabsf(shortestAngle(backwardHeading - CurrentRad));

    // 路点8、9离开时固定选择倒车航向：在当前折线路径上，两次主转向均为
    // 俯视顺时针约90度（负角度），同时下一段长直线仍只前进/后退、不横移。
    const bool clockwiseOnlyCorner =
        isClockwiseOnlyCorner(ROUTE[routeIndex].point);
    const bool useBackward =
        clockwiseOnlyCorner || backwardTurn < forwardTurn;
    straightTravelDirection = useBackward ? -1.0f : 1.0f;
    const float travelHeading = useBackward ? backwardHeading : forwardHeading;

    Serial.print("STRAIGHT DEPARTURE: from/to/mode/heading(deg)=");
    Serial.print(static_cast<int>(ROUTE[routeIndex].point));
    Serial.print('/');
    Serial.print(static_cast<int>(ROUTE[routeIndex + 1].point));
    Serial.print('/');
    Serial.print(useBackward ? "BACKWARD/" : "FORWARD/");
    Serial.println(travelHeading * 180.0f / PI, 2);
    if (clockwiseOnlyCorner)
    {
        Serial.println("CORNER TURN POLICY: clockwise-only 90-degree turn");
    }
    beginHeadingCorrection(travelHeading, STRAIGHT_TRAVEL_DEPARTURE);
#endif
}

#ifdef ROBOT_GRID_CHASSIS
void recordGridQrSearchPosition()
{
    const auto &qr = GridChassisTest::routeGridForZone(selectedStartZone)->layout.workStops[0];
    const auto direction = GridChassisTest::directionOf(qr.facing);
    qrCenterSearchOffsetMm = (chassis.forwardMotorPositionMm() - qrSearchOriginForwardMm) / qrSearchPositionScale;
    Current_X = qr.position.x + direction.x * qrCenterSearchOffsetMm;
    Current_Y = qr.position.y + direction.y * qrCenterSearchOffsetMm;
}

void finishGridQrSearch()
{
    recordGridQrSearchPosition();
    if (fabsf(qrCenterSearchOffsetMm) > 0.01f)
    {
        const auto obstacles = GridChassisTest::obstaclesFromMask(gridScreenInput.mask());
        if (!gridNavigator.replanQrDeparture(obstacles.map(), Current_X, Current_Y))
        {
            stopGridChassis("QR_NO_SAFE_DEPARTURE");
            Serial_TJCHMI.print("t1.txt=\"NO PATH\"\xff\xff\xff");
            return;
        }
    }
    Serial.print("GRID QR DEPARTURE X/Y(mm)=");
    Serial.print(Current_X, 2);
    Serial.print('/');
    Serial.println(Current_Y, 2);
    beginStraightDepartureToNextPoint();
}
#endif

void finishHeadingCorrection()
{
    Rot_PID.PID_Init(HEADING_PID_KP, HEADING_PID_KI,
                     HEADING_PID_KD, HEADING_PID_MAX_I,
                     HEADING_PID_MAX_OUT);

    resetHeadingStability();

    if (headingCorrectionPurpose == STRAIGHT_TRAVEL_DEPARTURE)
    {
        // 当前路点已对准下一条直线；进入下一路点后只允许前进或后退。
        prepareM7AfterRawDepartureTurn();
        ++routeIndex;
        straightTravelPrepared = true;
        moveState = routeIndex < ROUTE_COUNT ? MOVE_COMMAND : FINISHED;
        return;
    }

    // 原料区和粗加工区航向严格校准完成后，再执行该区域任务。
    if (isWorkAreaPoint(ROUTE[routeIndex].point))
    {
        beginWorkAreaTaskAfterArrival(ROUTE[routeIndex].point);
    }
    else
    {
        stateTime = millis();
        moveState = POINT_WAIT;
    }
}

TaskPlanner::AreaPlan rawPlanForBatch(uint8_t batch)
{
    const TaskPlanner::TaskCode task =
        TaskPlanner::fromLegacyArrays(qr_int_str, qr_position);
    return TaskPlanner::makeRawPlan(task, batch);
}

bool grabCurrentRawBatch()
{
    const uint8_t batch = min<uint8_t>(workAreaVisitCount[0] - 1, TaskPlanner::SECOND_BATCH_INDEX);
    const auto plan = rawPlanForBatch(batch);
    Serial.print("RAW PICK ORDER: QR group ");
    Serial.print(batch == TaskPlanner::FIRST_BATCH_INDEX ? 1 : 3);
    Serial.print(", colors=");
    for (uint8_t item = 0; item < TaskPlanner::ITEMS_PER_BATCH; ++item)
    {
        if (item > 0)
        {
            Serial.print('/');
        }
        Serial.print(plan.colors[item]);
    }
    Serial.println(" -> storage slots 1/2/3");
    Serial_TJCHMI.print("t1.txt=\"RAW PICK\"\xff\xff\xff");
    const bool passed = arm.pickRawBatch(plan.colors, plan.sourceSlots,
                                         batch == TaskPlanner::SECOND_BATCH_INDEX);
    if (passed)
    {
        dataIndex = (batch + 1) * TaskPlanner::ITEMS_PER_BATCH;
    }
    return passed;
}

void RobotApp_Setup()
{
    Serial.begin(115200);
    Serial_TJCHMI.begin(RobotConfig::DISPLAY_BAUDRATE);
    Serial_QR.begin(QR_BAUDRATE);
    delay(200);
#ifdef ROBOT_GRID_CHASSIS
    Serial.println("GRID WAIT_OBS then SEL:1 or SEL:2; SEL:3 starts showcase");
#else
    Serial_TJCHMI.print("page prepare\xff\xff\xff");
    Serial.println("Waiting for start-zone selection: SEL:1 or SEL:2; SEL:3 starts showcase");
#endif

    chassis.begin();
    IMU_Init();
    // 上电只复位储料盘舵机；M5/M6/M7仍等待选定启停区后再初始化。
    if (ENABLE_ARM_INITIALIZATION && !storageController.moveToInitialAvoidance())
    {
        Serial.println("POWER-ON WARNING: storage tray reset failed; retry during arm init");
    }
    Rot_PID.PID_Init(ChassisHeadingConfig::HEADING_PID_KP, ChassisHeadingConfig::HEADING_PID_KI,
                     ChassisHeadingConfig::HEADING_PID_KD, ChassisHeadingConfig::HEADING_PID_MAX_I,
                     ChassisHeadingConfig::HEADING_PID_MAX_OUT);
    Current_X = MoveSquence[POINT_START].x;
    Current_Y = MoveSquence[POINT_START].y;
    CurrentRad = PI / 2; // 启停区1/2均初始面向场地+Y
    pinMode(START_BTN, INPUT_PULLUP);
    startButtonRawState = digitalRead(START_BTN);
    startButtonStableState = startButtonRawState;
    startButtonChangedTime = millis();
    stateTime = millis();
}

void RobotApp_Loop()
{
    // 每个状态只在首次进入时输出一次，便于现场串口追踪完整流程。
    static MoveState lastLoggedState = static_cast<MoveState>(255);
    if (moveState != lastLoggedState)
    {
        Diagnostics::logState("ROBOT", moveStateName(moveState));
        lastLoggedState = moveState;
    }

    if (moveState == SHOWCASE)
    {
        Showcase_Loop();
        return;
    }

    // 底盘动作只设置目标，必须持续service()输出脉冲。
#ifdef ROBOT_GRID_CHASSIS
    updateImu();
    const bool gridMotionActive =
        moveState == MOVE_WAIT ||
        moveState == QR_CENTER_SEARCH_COMMAND || moveState == QR_CENTER_SEARCH_WAIT;
    if (gridMotionActive && !gridImuFresh()) stopGridChassis("IMU_FRAME_TIMEOUT");
#endif
    chassis.service();
    arm.service();
    updateQrScanner();
    if (ENABLE_VISION_PICKUP && routeIndex < ROUTE_COUNT &&
        ROUTE[routeIndex].point == POINT_RAW && motorsStopped())
        arm.serviceRawArrivalColorMemory();
#ifndef ROBOT_GRID_CHASSIS
    updateImu();
#endif
    updateImuDisplay();
    updateScreenInput();
    updateStartButton();

    switch (moveState)
    {
    case SHOWCASE:
        break;

    case START_WAIT:
        if (startZoneSelected && armHardwareReady && startFlag)
        {
            startFlag = false;
            // 选区准备时伸出的 M6 在发车前收回，保持行驶时原有的机械臂外廓。
            if (ENABLE_ARM_INITIALIZATION && armBaseStowed && ArmConfig::M6_START_EXTENSION_TENTH_MM > 0.5f)
                arm.moveHorizontalTo(0.0f);
            gripperController.openForStart();
            stateTime = millis();
            Serial_TJCHMI.print("t1.txt=\"START\"\xff\xff\xff");
            moveState = START_DELAY;
        }
        break;

    case ARM_INITIALIZE:
        if (ENABLE_ARM_INITIALIZATION && !armHardwareReady)
        {
            // 串口屏确认启停区后只初始化机械臂，不执行启动自检运动。
            delay(ARM_POWER_STABILIZE_MS);
            armHardwareReady = arm.begin();
        }
        // 临时关闭机械臂时仍允许只测试底盘。
        if (!ENABLE_ARM_INITIALIZATION)
        {
            armHardwareReady = true;
        }
        if (ENABLE_ARM_INITIALIZATION && armHardwareReady)
        {
            // 先闭爪，随后 M5 转动与 M6 伸出并行。
            gripperController.closeForStartPreparation();
            if (!armBaseStowed)
            {
                arm.setStowed(true);
                armBaseStowed = true;
            }
        }
        // 机械臂初始化可能造成瞬时压降；出发前重新复位并使能四个底盘驱动器。
        chassis.reenableOutputs();
#ifdef ROBOT_GRID_CHASSIS
        if (!gridNavigator.planReady())
            showGridPlanBlock();
        else
#endif
        Serial_TJCHMI.print(ENABLE_ARM_INITIALIZATION
                                ? "t1.txt=\"ARM OK - READY\"\xff\xff\xff"
                                : "t1.txt=\"READY\"\xff\xff\xff");
        moveState = START_WAIT;
        break;

    case START_DELAY:
#ifdef ROBOT_GRID_CHASSIS
        if (gridImuFresh() && millis() - stateTime >= START_DELAY_MS)
        {
            if (!gridNavigator.planReady())
            {
                stopGridChassis("NO_SAFE_MISSION_PATH");
                break;
            }
            // 实车起步朝场地 +Y，沿用当前新鲜角度帧作为本次网格航向基准。
            updateImu();
            if (!gridImuFresh())
            {
                stopGridChassis("IMU_FRAME_TIMEOUT");
                break;
            }
            continuousImuYawRad = 0.0;
            CurrentRad = PI / 2.0f;
            CurrentYaw = 0.0f;
            Serial_TJCHMI.print("t1.txt=\"RUN\"\xff\xff\xff");
            if (REQUIRE_QR_RESULT) beginQrDepartureScan();
            stateTime = millis();
            moveState = MOVE_COMMAND;
        }
        else if (millis() - stateTime >= GridChassisTest::Config::IMU_START_TIMEOUT_MS)
        {
            stopGridChassis("IMU_START_TIMEOUT");
        }
#else
        if (imuReady && millis() - stateTime >= START_DELAY_MS)
        {
            Serial_TJCHMI.print("t1.txt=\"RUN\"\xff\xff\xff");
            moveState = MOVE_COMMAND;
        }
#endif
        break;

#ifdef ROBOT_GRID_CHASSIS
    case MOVE_COMMAND:
        // 功能区作业会阻塞主循环，离站前在车轮静止时等陀螺仪恢复新帧。
        if (!gridImuFresh())
        {
            if (millis() - stateTime >= GridChassisTest::Config::IMU_START_TIMEOUT_MS)
                stopGridChassis("IMU_DEPARTURE_TIMEOUT");
            break;
        }
        if (gridNavigator.startLeg(routeIndex, Current_X, Current_Y, imuSampleSequence))
            moveState = MOVE_WAIT;
        else
            stopGridChassis("LEG_START_POSITION");
        break;

    case MOVE_WAIT:
    {
        const auto progress = gridNavigator.service(CurrentRad, imuSampleSequence, Current_X, Current_Y);
        if (progress != GridRobot::Progress::Fault &&
            (gridNavigator.travelTurnConfirmed() || progress == GridRobot::Progress::Arrived))
        {
            prepareM7AfterRawDepartureTurn();
        }
        if (progress == GridRobot::Progress::Arrived)
            finishRoutePointArrival();
        else if (progress == GridRobot::Progress::Fault)
            stopGridChassis("LEG_EXECUTION");
        break;
    }
#else
    case MOVE_COMMAND:
    {
        const CAR_GOAL_POINT &target = routeTargetAt(routeIndex);
        if (!routeSegmentActive)
        {
            routeSegmentActive = true;
        }

        const float remainingX = target.x - Current_X;
        const float remainingY = target.y - Current_Y;
        const float remainingDistance = hypotf(remainingX, remainingY);
        const bool initialQrScanTravel = isFirstQrDeparture();

        if (remainingDistance < 0.01f)
        {
            routeSegmentActive = false;
            straightTravelPrepared = false;
            finishRoutePointArrival();
            break;
        }

        // 行驶阶段只按功能区坐标平移，不读取IMU航向做途中校正。
        moveChunkX = remainingX;
        moveChunkY = remainingY;
        finalMoveChunk = true;

        const float moveRpm = isFirstQrDeparture() && !taskCodeReady
                                  ? QR_SCAN_MOVE_RPM
                                  : MOVE_RPM;
        const bool outboundStartToQrStraightOnly = routeIndex == 0;
        if (outboundStartToQrStraightOnly)
        {
            // 去程保持纯前进/后退；最终返程严格使用RETURN_ZONE_X/Y两个坐标。
            chassis.moveLocal(moveChunkY * POSITION_SCALE, 0.0f,
                              moveRpm, ACCEL_TIME_S);
        }
        else if (initialQrScanTravel)
        {
            // 唯一允许横移的路段：首次离开二维码区并在行驶中扫码。
            chassis.moveGlobal(moveChunkX * POSITION_SCALE,
                               moveChunkY * POSITION_SCALE,
                               moveRpm,
                               ACCEL_TIME_S);
        }
        else if (straightTravelPrepared)
        {
            // 其他所有路段只允许前进或后退，横向分量固定为0。
            chassis.moveLocal(straightTravelDirection *
                                  remainingDistance * POSITION_SCALE,
                              0.0f, moveRpm, ACCEL_TIME_S);
            straightTravelPrepared = false;
        }
        else
        {
            Serial.println("ROUTE ERROR: straight travel heading was not prepared");
            moveState = ARM_ERROR;
            break;
        }
        moveState = MOVE_WAIT;
        break;
    }

    case MOVE_WAIT:
        if (motorsStopped())
        {
            // 用已执行的功能区间指令更新开环坐标，不进行途中航向检查。
            Current_X += moveChunkX;
            Current_Y += moveChunkY;

            if (finalMoveChunk)
            {
                const CAR_GOAL_POINT &target = routeTargetAt(routeIndex);
                Current_X = target.x;
                Current_Y = target.y;
                routeSegmentActive = false;
                finishRoutePointArrival();
            }
            else
            {
                moveState = MOVE_COMMAND;
            }
        }
        break;
#endif

    case QR_CENTER_SEARCH_COMMAND:
    {
#ifdef ROBOT_GRID_CHASSIS
        if (taskCodeReady)
        {
            finishGridQrSearch();
            break;
        }
        if (millis() - stateTime < GridRobot::QR_SCAN_SETTLE_MS) break;
#else
        // 若相机恰好在下一段搜索动作下发前完成识别，小车本来就在中心，直接继续路线。
        if (taskCodeReady && fabsf(qrCenterSearchOffsetMm) < 0.01f)
        {
            Serial.println("QR CENTER SEARCH: code ready at center");
            beginStraightDepartureToNextPoint();
            break;
        }
#endif

        const float travelMm =
            qrCenterSearchTargetOffsetMm - qrCenterSearchOffsetMm;
        Serial.print("QR CENTER SEARCH: current/target/travel(mm)=");
        Serial.print(qrCenterSearchOffsetMm);
        Serial.print('/');
        Serial.print(qrCenterSearchTargetOffsetMm);
        Serial.print('/');
        Serial.println(travelMm);
        chassis.moveLocal(travelMm * qrSearchPositionScale, 0.0f,
                          QR_CENTER_SEARCH_RPM, ACCEL_TIME_S);
        moveState = QR_CENTER_SEARCH_WAIT;
        break;
    }

    case QR_CENTER_SEARCH_WAIT:
#ifdef ROBOT_GRID_CHASSIS
        if (taskCodeReady && !motorsStopped() && !qrSearchBraking)
        {
            chassis.brake();
            qrSearchBraking = true;
        }
#endif
        if (motorsStopped())
        {
#ifdef ROBOT_GRID_CHASSIS
            if (taskCodeReady)
            {
                finishGridQrSearch();
                break;
            }
            recordGridQrSearchPosition();
#else
            qrCenterSearchOffsetMm = qrCenterSearchTargetOffsetMm;
            if (taskCodeReady)
            {
                // 扫码成功后按当前相对偏移回到地图中心，再恢复正式路线。
                Serial.print("QR CENTER SEARCH: code ready, return(mm)=");
                Serial.println(-qrCenterSearchOffsetMm);
                chassis.moveLocal(-qrCenterSearchOffsetMm * qrSearchPositionScale,
                                  0.0f, QR_CENTER_SEARCH_RPM,
                                  ACCEL_TIME_S);
                moveState = QR_CENTER_RETURN_WAIT;
                break;
            }
#endif
            qrCenterSearchTargetOffsetMm = qrCenterSearchTargetOffsetMm > 0.0f
                ? -activeQrSearchDistanceMm : activeQrSearchDistanceMm;
            moveState = QR_CENTER_SEARCH_COMMAND;
        }
        break;

#ifndef ROBOT_GRID_CHASSIS
    case QR_CENTER_RETURN_WAIT:
        if (motorsStopped())
        {
            qrCenterSearchOffsetMm = 0.0f;
            const CAR_GOAL_POINT &center = routeTargetAt(routeIndex);
            Current_X = center.x;
            Current_Y = center.y;
            Serial.println("QR CENTER SEARCH: returned to map center");
            Serial_TJCHMI.print("t1.txt=\"QROK\"\xff\xff\xff");
            beginStraightDepartureToNextPoint();
        }
        break;
#endif

    case WAIT_QR_RESULT:
        if (taskCodeReady)
        {
            // 中心等待点已删除；首轮原料区直接承接扫码完成后的抓取任务。
            moveState = ENABLE_VISION_PICKUP ? RAW_PICKUP : POINT_WAIT;
            stateTime = millis();
        }
        break;

#ifdef ROBOT_GRID_CHASSIS
    case ROTATE_COMMAND:
    case ROTATE_WAIT:
        stopGridChassis("UNEXPECTED_LEGACY_ROTATION");
        break;
#else
    case ROTATE_COMMAND:
    {
        if (!imuReady)
        {
            break;
        }

        // 显式构造最短圆周误差，避免目标与当前角跨越-180/+180时绕远路。
        const float headingError = shortestAngle(rotationTarget - CurrentRad);
        Rot_PID.PID_Calc(CurrentRad + headingError, CurrentRad);
        if (fabsf(headingError) <= FINAL_HEADING_TOLERANCE_RAD)
        {
            if (headingIsStable(headingError))
            {
                finishHeadingCorrection();
            }
        }
        else
        {
            const uint8_t maxRotationCommands =
                1 + MAX_ROTATION_FINE_ADJUSTMENTS;
            if (rotationCommandCount >= maxRotationCommands)
            {
                Serial.print("Rotation fine-adjust limit reached, residual(deg): ");
                Serial.println(headingError * 180.0f / PI, 4);
                Serial_TJCHMI.print("t1.txt=\"ANGLE RETRY\"\xff\xff\xff");
                Rot_PID.PID_Init(HEADING_PID_KP, HEADING_PID_KI,
                                 HEADING_PID_KD, HEADING_PID_MAX_I,
                                 HEADING_PID_MAX_OUT);
                beginHeadingCorrection(rotationTarget,
                                       headingCorrectionPurpose);
                break;
            }

            const float remainingRotationTravel =
                MAX_ROTATION_TRAVEL_RAD - rotationCommandedTravelRad;
            if (remainingRotationTravel <= 0.0001f)
            {
                Serial.print("Rotation one-turn limit reached, residual(deg): ");
                Serial.println(headingError * 180.0f / PI, 4);
                Serial_TJCHMI.print("t1.txt=\"ANGLE RETRY\"\xff\xff\xff");
                Rot_PID.PID_Init(HEADING_PID_KP, HEADING_PID_KI,
                                 HEADING_PID_KD, HEADING_PID_MAX_I,
                                 HEADING_PID_MAX_OUT);
                beginHeadingCorrection(rotationTarget,
                                       headingCorrectionPurpose);
                break;
            }

            resetHeadingStability();
            float correctionRpm = ROTATE_RPM;
            if (fabsf(headingError) < 0.1f)
            {
                correctionRpm = max(8.0f,
                                    ROTATE_RPM * fabsf(headingError) / 0.1f);
            }

            const float theoreticalImuYaw =
                shortestAngle(rotationTarget - IMU_FIELD_OFFSET_RAD);
            Serial.print("IMU target/measured/error(deg): ");
            Serial.print(theoreticalImuYaw * 180.0f / PI, 2);
            Serial.print('/');
            Serial.print(CurrentYaw, IMU_DISPLAY_DECIMALS);
            Serial.print('/');
            Serial.println(headingError * 180.0f / PI, 2);

            // 恢复最短路径正反转：第一次按完整误差到位，之后最多两次PID微调。
            float rotationCommand = rotationCommandCount == 0
                                        ? headingError
                                        : Rot_PID.output;
            if (fabsf(rotationCommand) > remainingRotationTravel)
            {
                rotationCommand = copysignf(remainingRotationTravel,
                                            rotationCommand);
            }
            rotationCommandedTravelRad += fabsf(rotationCommand);
            ++rotationCommandCount;
            chassis.rotate(rotationCommand, correctionRpm, ACCEL_TIME_S);
            rotationStoppedTime = 0;
            moveState = ROTATE_WAIT;
        }
        break;
    }

    case ROTATE_WAIT:
        if (motorsStopped())
        {
            if (rotationStoppedTime == 0)
            {
                rotationStoppedTime = millis();
            }
            else if (millis() - rotationStoppedTime >= ROTATION_SETTLE_MS)
            {
                rotationStoppedTime = 0;
                // 重新读取实际角度，由ROTATE_COMMAND判断完成或继续微调。
                moveState = ROTATE_COMMAND;
            }
        }
        else
        {
            rotationStoppedTime = 0;
        }
        break;
#endif

    case RAW_PICKUP:
        // 每次到达原料区抓取当前批次的3个物料。
        // 第一次使用任务码0..2，第二次自动使用3..5。
        if (grabCurrentRawBatch())
        {
            Serial_TJCHMI.print("t1.txt=\"PICK OK\"\xff\xff\xff");
            stateTime = millis();
            moveState = POINT_WAIT;
        }
        else
        {
            Serial_TJCHMI.print("t1.txt=\"ARMERR\"\xff\xff\xff");
            moveState = ARM_ERROR;
        }
        break;

    case COARSE_PROCESS:
    {
        const uint8_t batch = min<uint8_t>(workAreaVisitCount[1] - 1, 1);
        const TaskPlanner::TaskCode task =
            TaskPlanner::fromLegacyArrays(qr_int_str, qr_position);
        const TaskPlanner::AreaPlan plan = TaskPlanner::makeCoarsePlan(task, batch);
        const auto &digit1Compensation = selectedStartZone == 2
            ? Digit1PredictionConfig::Zone2::Coarse::VALUE
            : Digit1PredictionConfig::Zone1::Coarse::VALUE;
        Serial_TJCHMI.print("t1.txt=\"COARSE\"\xff\xff\xff");
        if (arm.processDigitArea(plan.sourceSlots, plan.targetDigits, true, digit1Compensation))
        {
            stateTime = millis();
            moveState = POINT_WAIT;
        }
        else
        {
            Serial_TJCHMI.print("t1.txt=\"ARMERR\"\xff\xff\xff");
            moveState = ARM_ERROR;
        }
        break;
    }

    case TEMPORARY_PROCESS:
    {
        const uint8_t batch = min<uint8_t>(workAreaVisitCount[2] - 1, 1);
        const TaskPlanner::TaskCode task =
            TaskPlanner::fromLegacyArrays(qr_int_str, qr_position);
        const TaskPlanner::AreaPlan plan =
            TaskPlanner::makeTemporaryPlan(task, batch);
        const auto &digit1Compensation = selectedStartZone == 2
            ? Digit1PredictionConfig::Zone2::Temporary::VALUE
            : Digit1PredictionConfig::Zone1::Temporary::VALUE;
        Serial_TJCHMI.print("t1.txt=\"TEMP PUT\"\xff\xff\xff");
        if (arm.processDigitArea(plan.sourceSlots,
                                 plan.targetDigits,
                                 false,
                                 digit1Compensation,
                                 batch == 1,
                                 batch == 1
                                     ? ArmConfig::TEMPORARY_SECOND_PLACE_POSITION_TENTH_MM : -1.0f,
                                 batch == 1 ? plan.colors : nullptr,
                                 batch == 1
                                     ? ArmConfig::TEMPORARY_SECOND_SCAN_POSITION_TENTH_MM : -1.0f))
        {
            stateTime = millis();
            moveState = POINT_WAIT;
        }
        else
        {
            Serial_TJCHMI.print("t1.txt=\"ARMERR\"\xff\xff\xff");
            moveState = ARM_ERROR;
        }
        break;
    }

    case ARM_RESET_WAIT:
        if (arm.resetComplete())
        {
            Serial.println("WORK AREA ARRIVAL: arm reset complete");
            if (!prepareWorkAreaHardwareOnArrival(ROUTE[routeIndex].point))
            {
                break;
            }
#ifdef ROBOT_GRID_CHASSIS
            beginWorkAreaTaskAfterArrival(ROUTE[routeIndex].point);
#else
            if (ROUTE[routeIndex].point == POINT_TEMPORARY)
            {
                // 即使等待过异步机械臂复位，暂存区到达后仍跳过航向校准。
                beginWorkAreaTaskAfterArrival(POINT_TEMPORARY);
            }
            else
            {
                beginHeadingCorrection(ROUTE[routeIndex].heading,
                                       WORK_AREA_ARRIVAL);
            }
#endif
        }
        break;

    case ARM_ERROR:
        // 识别超时或对准失败时保持停车；按一次启动键重试当前物料。
        if (startFlag)
        {
            startFlag = false;
            Serial_TJCHMI.print("t1.txt=\"RETRY\"\xff\xff\xff");
            switch (ROUTE[routeIndex].point)
            {
            case POINT_RAW:
                moveState = RAW_PICKUP;
                break;
            case POINT_COARSE:
                moveState = COARSE_PROCESS;
                break;
            case POINT_TEMPORARY:
                moveState = TEMPORARY_PROCESS;
                break;
            default:
                moveState = POINT_WAIT;
                break;
            }
        }
        break;

    case POINT_WAIT:
        if (millis() - stateTime >= waitTimeAt(ROUTE[routeIndex].point))
        {
#ifndef ROBOT_GRID_CHASSIS
            // 首次在二维码区停车结束后，离开二维码区时才允许扫码。
            if (REQUIRE_QR_RESULT && routeIndex == 0 &&
                ROUTE[routeIndex].point == POINT_QR)
            {
                beginQrDepartureScan();
            }
#endif

            if (routeIndex + 1 >= ROUTE_COUNT)
            {
                moveState = FINISHED;
            }
            else
            {
                const bool leavingWorkArea =
                    isWorkAreaPoint(ROUTE[routeIndex].point);
                if (leavingWorkArea)
                {
                    // 全部物料处理完成后，同时启动机械臂和ID5储料盘复位。
                    // 机械臂复位必须先发出异步命令，储料盘等待期间会持续服务M5。
                    resetArmToWorkZero(ROUTE[routeIndex].point);
                    if (ENABLE_ARM_INITIALIZATION && armHardwareReady)
                    {
                        storageController.moveToInitialAvoidance();
                    }
                    // 必须在ID5出口复位之后排队，避免覆盖途中视觉避让命令。
                    const auto leavingPoint = ROUTE[routeIndex].point;
                    if (leavingPoint == POINT_RAW)
                        rawDepartureM7Pending = ENABLE_VISION_PICKUP && armHardwareReady;
                    else
                        prepareM7ForNextWorkArea(leavingPoint);
                }

#ifdef ROBOT_GRID_CHASSIS
                beginStraightDepartureToNextPoint();
#else
                const bool initialQrScanDeparture =
                    routeIndex == 0 && ROUTE[routeIndex].point == POINT_QR;
                if (initialQrScanDeparture)
                {
                    // 首次二维码扫描阶段保留横移，直接进入该路段。
                    ++routeIndex;
                    moveState = MOVE_COMMAND;
                }
                else
                {
                    // 功能区任务结束后立即转向；中心点等中转点也在发车前对准下一直线。
                    beginStraightDepartureToNextPoint();
                }
#endif
            }
        }
        break;

    case FINISHED:
        // 完成后只切换一次到统计页面，随后保持停止。
        if (!finishPageShown)
        {
            Serial_TJCHMI.print("page count\xff\xff\xff");
            finishPageShown = true;
        }
        break;
#ifdef ROBOT_GRID_CHASSIS
    case GRID_CHASSIS_ERROR:
        break;
#endif
    }
}
