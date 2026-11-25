#pragma once

namespace GridChassisTest
{
struct Point { int x, y; };

struct MapPositions
{
    Point parking;
    Point qr;
    Point raw;
    Point coarse;
    Point temporary;
};
}
