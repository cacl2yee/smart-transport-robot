#ifndef OPS_CHASSIS_TEST_ROUTE_H
#define OPS_CHASSIS_TEST_ROUTE_H

#include "OpsControlCore.h"

// 仅用于opschassistest。独立复制启停区1地图；不引用/改动正式任务地图。
// 单位：mm、rad；地图左下角(0,0)，+X向右，+Y向上，逆时针为正。
namespace OpsChassisTestRoute
{
constexpr float TRANSIT_YAW = OpsTest::PI_RAD / 2.0f;

// 两轮统一使用启停区1第一轮坐标，每个地点只在此处定义一次。
// 改动这里的作业点或拐点，会同时作用于两轮；与正式任务参数保持隔离。
namespace Map
{
constexpr OpsTest::Pose START = {2220.0f, 2175.0f, TRANSIT_YAW};
constexpr OpsTest::Pose QR = {2220.0f, 1200.0f, TRANSIT_YAW};
constexpr OpsTest::Pose CENTER = {1200.0f, 1200.0f, TRANSIT_YAW};
constexpr OpsTest::Pose RAW = {1220.0f, 2065.0f, OpsTest::PI_RAD};
constexpr OpsTest::Pose COARSE = {1260.0f, 400.0f, 0.0f};
constexpr OpsTest::Pose TEMPORARY = {420.0f, 1180.0f, -TRANSIT_YAW};
constexpr OpsTest::Pose COARSE_TEMP_CORNER = {440.0f, 390.0f, TRANSIT_YAW};
constexpr OpsTest::Pose TEMP_RAW_CORNER = {400.0f, 1880.0f, TRANSIT_YAW};
constexpr OpsTest::Pose RETURN_QR = {2250.0f, 1200.0f, TRANSIT_YAW};
constexpr OpsTest::Pose FINISH = {2220.0f, 2245.0f, TRANSIT_YAW};
} // namespace Map
constexpr OpsTest::Pose START = Map::START;

// 名称、目标位姿、途中保持原航向、离开此点固定倒车、到点校准航向。
// 两个拐点不先转到名义90度；直接按下一段的固定倒车航向转向。
constexpr OpsTest::RouteTarget TARGETS[] = {
    {"QR",               Map::QR,                  true,  false, false},
    {"CENTER_OUT",       Map::CENTER,              true,  false, false},
    {"RAW_R1",           Map::RAW,                 false, false, true},
    {"COARSE_R1",        Map::COARSE,              false, false, true},
    {"COARSE_CORNER_R1", Map::COARSE_TEMP_CORNER,  false, true,  false},
    {"TEMP_R1",          Map::TEMPORARY,           false, false, true},
    {"RAW_CORNER_R2",    Map::TEMP_RAW_CORNER,     false, true,  false},
    {"RAW_R2",           Map::RAW,                 false, false, true},
    {"COARSE_R2",        Map::COARSE,              false, false, true},
    {"COARSE_CORNER_R2", Map::COARSE_TEMP_CORNER,  false, true,  false},
    {"TEMP_R2",          Map::TEMPORARY,           false, false, true},
    {"CENTER_RETURN",    Map::CENTER,              false, false, false},
    {"QR_RETURN",        Map::RETURN_QR,           false, false, false},
    {"FINISH",           Map::FINISH,              false, false, true},
};
constexpr size_t TARGET_COUNT = sizeof(TARGETS) / sizeof(TARGETS[0]);
} // namespace OpsChassisTestRoute
#endif
