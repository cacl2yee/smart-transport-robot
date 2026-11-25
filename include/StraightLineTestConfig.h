#pragma once

#include "GridChassisTest/Config.h"
#include "GridChassisTest/PositionConfig.h"

namespace StraightLineTestConfig
{
namespace Grid = GridChassisTest;
namespace Map = Grid::Zone1Map;

constexpr bool USE_POSITION_COMPENSATION = false;
constexpr uint32_t COARSE_PAUSE_MS = 500;
constexpr int DISTANCE_MM = Map::RAW_POSITION.y - Map::COARSE_POSITION.y;
constexpr float DRIVE_DISTANCE_MM = DISTANCE_MM * (USE_POSITION_COMPENSATION
    ? Grid::PositionConfig::POSITION_SCALE_Y : 1.0f);

static_assert(Map::RAW_POSITION.x == Map::COARSE_POSITION.x && DISTANCE_MM > 0,
              "Straight line test requires the raw stop directly north of the coarse stop");
static_assert(Grid::Map{}.translationClearBetween(Map::RAW_POSITION, Map::COARSE_POSITION),
              "Straight line test route crosses a fixed obstacle or field boundary");
}
