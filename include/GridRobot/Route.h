#pragma once

#include "Config.h"
#include "GridChassisTest/Planner.h"

namespace GridRobot
{
static_assert(GridChassisTest::validObstacleIds(OBSTACLE_IDS), "Choose distinct obstacle IDs from O01 through O25");
constexpr auto OBSTACLES = GridChassisTest::makeObstacles(OBSTACLE_IDS);
constexpr GridChassisTest::Map MAP{OBSTACLES.data(), OBSTACLES.size()};

constexpr GridChassisTest::Cell parkingCell(uint8_t zone)
{
    return zone == 1 ? GridChassisTest::START_1 : zone == 2 ? GridChassisTest::START_2 : GridChassisTest::NO_CELL;
}

constexpr bool workMovementsClear(const GridChassisTest::Map &map)
{
    using namespace GridChassisTest;
    const Point qr = centerOf(QR_STOP.cell);
    const Point direction = directionOf(QR_STOP.facing);
    const int qrDx = direction.x * QR_SEARCH_DISTANCE_MM;
    const int qrDy = direction.y * QR_SEARCH_DISTANCE_MM;
    const Point raw = centerOf(RAW_STOP.cell);
    return map.translationClearBetween({qr.x - qrDx, qr.y - qrDy}, {qr.x + qrDx, qr.y + qrDy}) &&
           map.translationClearBetween(raw, {raw.x + RAW_APPROACH_DIRECTION_X * RAW_APPROACH_LIMIT_MM,
                                             raw.y + RAW_APPROACH_DIRECTION_Y * RAW_APPROACH_LIMIT_MM});
}

constexpr bool planMission(uint8_t zone, GridChassisTest::Mission &mission)
{
    return workMovementsClear(MAP) && GridChassisTest::planMission(MAP, parkingCell(zone), mission);
}
}
