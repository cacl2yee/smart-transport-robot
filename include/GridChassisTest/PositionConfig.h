#pragma once

#include "Map.h"

namespace GridChassisTest::PositionConfig
{
// 地图坐标轴的位移标定，轮组指令距离等于规划距离乘对应系数。
constexpr float POSITION_SCALE_X = 1.02f; // 场地 +X / -X
constexpr float POSITION_SCALE_Y = 1.02f; // 场地 +Y / -Y

static_assert(POSITION_SCALE_X > 0 && POSITION_SCALE_Y > 0, "Position scales must be positive");

constexpr float scaleFor(Facing facing)
{
    return directionOf(facing).x != 0 ? POSITION_SCALE_X : POSITION_SCALE_Y;
}

constexpr float lateralScaleFor(Facing facing)
{
    return directionOf(facing).x != 0 ? POSITION_SCALE_Y : POSITION_SCALE_X;
}
}
