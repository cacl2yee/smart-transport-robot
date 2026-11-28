#pragma once

#include "Config.h"
#include "GridChassisTest/Planner.h"

namespace GridRobot
{
constexpr std::size_t FIRST_RAW_LEG = 1;
constexpr std::size_t SECOND_RAW_LEG = 4;
static_assert(QR_APPROACH_LATERAL_TRIM_MM >= 0 &&
              QR_APPROACH_LATERAL_TRIM_MM <= GridChassisTest::MAX_LATERAL_TRIM_MM,
              "QR approach trim must fit the grid lateral travel limit");
constexpr bool workMovementsClear(const GridChassisTest::Map &map,
                                  const GridChassisTest::MapLayout &layout = GridChassisTest::ZONE_1_LAYOUT)
{
    using namespace GridChassisTest;
    const auto &qrStop = layout.workStops[0];
    const auto &rawStop = layout.workStops[FIRST_RAW_LEG];
    const Point qr = qrStop.position;
    const Point direction = directionOf(qrStop.facing);
    const int qrDx = direction.x * QR_SEARCH_DISTANCE_MM;
    const int qrDy = direction.y * QR_SEARCH_DISTANCE_MM;
    const Point raw = rawStop.position;
    return map.translationClearBetween({qr.x - qrDx, qr.y - qrDy}, {qr.x + qrDx, qr.y + qrDy},
                                       bodyHalfExtents(qrStop.facing)) &&
           map.translationClearBetween(raw, {raw.x + RAW_APPROACH_DIRECTION_X * RAW_APPROACH_LIMIT_MM,
                                             raw.y + RAW_APPROACH_DIRECTION_Y * RAW_APPROACH_LIMIT_MM},
                                       bodyHalfExtents(rawStop.facing));
}

constexpr bool planMission(const GridChassisTest::Map &map, const GridChassisTest::RouteGrid &grid,
                           GridChassisTest::Mission &mission)
{
    // 粗加工区和原料区的作业朝向相反，返回原料区也使用常规网格规划。
    return workMovementsClear(map, grid.layout) &&
           GridChassisTest::planMission(map, grid, mission, GridChassisTest::LEG_COUNT,
                                        true, QR_APPROACH_LATERAL_TRIM_MM);
}
}
