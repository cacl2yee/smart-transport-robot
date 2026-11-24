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
static_assert(GridChassisTest::WORK_STOPS[SECOND_RAW_LEG - 1].cell == GridChassisTest::TEMPORARY_STOP.cell &&
              GridChassisTest::WORK_STOPS[SECOND_RAW_LEG].cell == GridChassisTest::RAW_STOP.cell,
              "The single-turn leg must connect the first temporary stop to the second raw stop");

constexpr bool workMovementsClear(const GridChassisTest::Map &map)
{
    using namespace GridChassisTest;
    const Point qr = QR_STOP.position;
    const Point direction = directionOf(QR_STOP.facing);
    const int qrDx = direction.x * QR_SEARCH_DISTANCE_MM;
    const int qrDy = direction.y * QR_SEARCH_DISTANCE_MM;
    const Point raw = RAW_STOP.position;
    return map.translationClearBetween({qr.x - qrDx, qr.y - qrDy}, {qr.x + qrDx, qr.y + qrDy},
                                       bodyHalfExtents(QR_STOP.facing)) &&
           map.translationClearBetween(raw, {raw.x + RAW_APPROACH_DIRECTION_X * RAW_APPROACH_LIMIT_MM,
                                             raw.y + RAW_APPROACH_DIRECTION_Y * RAW_APPROACH_LIMIT_MM},
                                       bodyHalfExtents(RAW_STOP.facing));
}

constexpr bool planMission(const GridChassisTest::Map &map, GridChassisTest::Cell start,
                           GridChassisTest::Mission &mission)
{
    return workMovementsClear(map) && GridChassisTest::planMission(map, start, mission, SECOND_RAW_LEG, true,
                                                                  QR_APPROACH_LATERAL_TRIM_MM);
}
}
