#pragma once

#include "MapPositions.h"

namespace GridChassisTest::Zone1Map
{
// 车体中心的场地坐标，单位 mm。
constexpr Point PARKING_POSITION{2250, 2250};
constexpr Point QR_POSITION{2030, 1170};
constexpr Point RAW_POSITION{1190, 2125};
constexpr Point COARSE_POSITION{1190, 432};
constexpr Point TEMPORARY_POSITION{392, 1245};

constexpr MapPositions POSITIONS{PARKING_POSITION, QR_POSITION, RAW_POSITION, COARSE_POSITION, TEMPORARY_POSITION};
}
