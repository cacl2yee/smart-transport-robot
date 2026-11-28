#ifndef REWIND_ROUTE_CONFIG_H
#define REWIND_ROUTE_CONFIG_H

#include <Arduino.h>
#include "MoveByPosition.h"

namespace RouteConfig
{
// 单位：ms。区分节点业务停留时间，不包含电机实际运动和机械稳定等待。
constexpr uint32_t START_DELAY_MS = 300;
constexpr uint32_t NORMAL_WAIT_MS = 100;

// [实机必调] 单位：mm。作用：启停区、回程二维码和最终停车坐标。
// 风险：坐标超出灰色车道会直接导致比赛结束。
constexpr float START_ZONE_X = 2220.0f;
constexpr float START_ZONE_1_Y = 2175.0f;
constexpr float START_ZONE_2_Y = 155.0f;
constexpr float RETURN_QR_ZONE_1_X = 2250.0f;
constexpr float RETURN_QR_ZONE_1_Y = 1200.0f;
constexpr float RETURN_QR_ZONE_2_X = 2150.0f;
constexpr float RETURN_QR_ZONE_2_Y = 1200.0f;
constexpr float RETURN_ZONE_1_X = 2220.0f;
constexpr float RETURN_ZONE_1_Y = 2245.0f;
constexpr float RETURN_ZONE_2_X = 2250.0f;
constexpr float RETURN_ZONE_2_Y = 150.0f;

// 单位：rad。场地坐标系：0=+X，PI/2=+Y，PI=-X，-PI/2=-Y。
constexpr float TRANSIT_HEADING_RAD = PI / 2.0f;
constexpr float RAW_WORK_HEADING_RAD = PI;
constexpr float COARSE_WORK_HEADING_RAD = 0.0f;
constexpr float TEMP_WORK_HEADING_RAD = -PI / 2.0f;

struct RouteNode
{
    RoutePointId point;
    float heading;
};

#ifdef ROBOT_GRID_CHASSIS
constexpr RouteNode ROUTE[] = {
    {POINT_QR, TRANSIT_HEADING_RAD},
    {POINT_RAW, RAW_WORK_HEADING_RAD},
    {POINT_TEMPORARY, TEMP_WORK_HEADING_RAD},
    {POINT_COARSE, COARSE_WORK_HEADING_RAD},
    {POINT_RAW, RAW_WORK_HEADING_RAD},
    {POINT_TEMPORARY, TEMP_WORK_HEADING_RAD},
    {POINT_COARSE, COARSE_WORK_HEADING_RAD},
    {POINT_FINISH, TRANSIT_HEADING_RAD}};
#else
constexpr RouteNode ROUTE[] = {
    // 去程：二维码区离开后仍经过中心点，行驶中完成扫码，再进入首轮原料区。
    {POINT_QR, TRANSIT_HEADING_RAD},
    {POINT_CENTER, TRANSIT_HEADING_RAD},
    {POINT_RAW, RAW_WORK_HEADING_RAD},

    // 第一轮经中心到暂存区；返回中心后沿纵向通道去粗加工区。
    {POINT_CENTER, TRANSIT_HEADING_RAD},
    {POINT_TEMPORARY, TEMP_WORK_HEADING_RAD},
    {POINT_CENTER, TRANSIT_HEADING_RAD},
    {POINT_COARSE_LANE_CORNER, TRANSIT_HEADING_RAD},
    {POINT_COARSE, COARSE_WORK_HEADING_RAD},

    // 粗加工区沿原朝向退出，再经纵向通道返回原料区。
    {POINT_COARSE_LANE_CORNER, TRANSIT_HEADING_RAD},
    {POINT_RAW, RAW_WORK_HEADING_RAD},

    // 第二轮采用相同的作业顺序。
    {POINT_CENTER, TRANSIT_HEADING_RAD},
    {POINT_TEMPORARY, TEMP_WORK_HEADING_RAD},
    {POINT_CENTER, TRANSIT_HEADING_RAD},
    {POINT_COARSE_LANE_CORNER, TRANSIT_HEADING_RAD},
    {POINT_COARSE, COARSE_WORK_HEADING_RAD},

    // 第二轮粗加工区作业结束后，经地图中心前往返程二维码区。
    {POINT_COARSE_LANE_CORNER, TRANSIT_HEADING_RAD},
    {POINT_CENTER, TRANSIT_HEADING_RAD},
    {POINT_RETURN_QR, TRANSIT_HEADING_RAD},
    {POINT_FINISH, TRANSIT_HEADING_RAD}};
#endif

constexpr size_t ROUTE_COUNT = sizeof(ROUTE) / sizeof(ROUTE[0]);

#ifndef ROBOT_GRID_CHASSIS
// 第二轮地图从第二次取料用到第二次粗加工离开停车点的拐点。
constexpr size_t SECOND_ROUND_MAP_BEGIN_ROUTE_INDEX = 9;
constexpr size_t SECOND_ROUND_MAP_END_ROUTE_INDEX = 15;
static_assert(ROUTE[SECOND_ROUND_MAP_BEGIN_ROUTE_INDEX].point == POINT_RAW &&
              ROUTE[SECOND_ROUND_MAP_END_ROUTE_INDEX].point == POINT_COARSE_LANE_CORNER);
#endif
} // namespace RouteConfig

#endif
