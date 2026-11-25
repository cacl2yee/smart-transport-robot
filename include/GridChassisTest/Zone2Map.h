#pragma once

#include "MapPositions.h"

namespace GridChassisTest::Zone2Map
{
// 车体中心的场地坐标，单位 mm。
constexpr Point PARKING_POSITION{2250, 161};
constexpr Point QR_POSITION{2030, 1170};
constexpr Point RAW_POSITION{1190, 2093};
constexpr Point COARSE_POSITION{1190, 400};
constexpr Point TEMPORARY_POSITION{360, 1245};

constexpr MapPositions POSITIONS{PARKING_POSITION, QR_POSITION, RAW_POSITION, COARSE_POSITION, TEMPORARY_POSITION};
}
