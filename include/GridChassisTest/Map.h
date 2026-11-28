#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "Heading.h"
#include "Zone1Map.h"
#include "Zone2Map.h"

namespace GridChassisTest
{
using Cell = uint16_t;
constexpr Cell NO_CELL = 0;
constexpr int FIELD_MM = 2400;
constexpr int SIDE = 75;
constexpr int CELL_MM = FIELD_MM / SIDE;
constexpr std::size_t CELL_COUNT = SIDE * SIDE;
static_assert(FIELD_MM % SIDE == 0 && CELL_COUNT < UINT16_MAX, "Invalid grid dimensions");

struct Box { int minX, minY, maxX, maxY; };
struct Obstacle { Point center; int radius; };
constexpr Box FIELD_BOUNDS{0, 0, FIELD_MM, FIELD_MM};

// 原点在左下，X 向右，Y 向上。行列从 0 开始，格号从 1 开始。
constexpr Cell cellAt(int column, int row)
{
    return column >= 0 && column < SIDE && row >= 0 && row < SIDE
        ? static_cast<Cell>(row * SIDE + column + 1) : NO_CELL;
}
constexpr Cell cellContaining(Point p)
{
    return p.x >= 0 && p.y >= 0 && p.x < FIELD_MM && p.y < FIELD_MM
        ? cellAt(p.x / CELL_MM, p.y / CELL_MM) : NO_CELL;
}
constexpr bool validCell(Cell cell) { return cell != NO_CELL && cell <= CELL_COUNT; }
constexpr int columnOf(Cell cell) { return (cell - 1) % SIDE; }
constexpr int rowOf(Cell cell) { return (cell - 1) / SIDE; }
constexpr Point centerOf(Cell cell)
{
    return {columnOf(cell) * CELL_MM + CELL_MM / 2, rowOf(cell) * CELL_MM + CELL_MM / 2};
}

// 独立的障碍放置层。O01 从左下角起，先向右，再向上逐行编号。
using ObstacleId = uint8_t;
using ObstacleMask = uint32_t;
constexpr int OBSTACLE_GRID_SIDE = 5;
constexpr int OBSTACLE_SLOT_COUNT = OBSTACLE_GRID_SIDE * OBSTACLE_GRID_SIDE;
static_assert(OBSTACLE_SLOT_COUNT < 32, "Obstacle mask must fit in 32 bits");
constexpr ObstacleMask MAX_OBSTACLE_MASK = (ObstacleMask{1} << OBSTACLE_SLOT_COUNT) - 1;
constexpr int OBSTACLE_SLOT_MM = FIELD_MM / OBSTACLE_GRID_SIDE;
constexpr int OBSTACLE_DIAMETER_PERCENT = 10; // 圆形障碍直径占放置格边长的百分比。
constexpr int OBSTACLE_DIAMETER_MM = OBSTACLE_SLOT_MM * OBSTACLE_DIAMETER_PERCENT / 100;
constexpr int OBSTACLE_RADIUS_MM = OBSTACLE_DIAMETER_MM / 2;
static_assert(FIELD_MM % OBSTACLE_GRID_SIDE == 0 && OBSTACLE_SLOT_MM % CELL_MM == 0 &&
              OBSTACLE_DIAMETER_PERCENT > 0 && OBSTACLE_DIAMETER_PERCENT <= 100 &&
              (OBSTACLE_SLOT_MM * OBSTACLE_DIAMETER_PERCENT) % 200 == 0,
              "Obstacle grid must align with the fine grid and use an integral radius");

constexpr bool validObstacleId(ObstacleId id) { return id > 0 && id <= OBSTACLE_SLOT_COUNT; }
constexpr bool obstacleSelected(ObstacleMask mask, ObstacleId id)
{
    return validObstacleId(id) && (mask & (ObstacleMask{1} << (id - 1))) != 0;
}
constexpr Point obstacleCenter(ObstacleId id)
{
    if (!validObstacleId(id)) return {-1, -1};
    const int index = id - 1;
    return {(index % OBSTACLE_GRID_SIDE) * OBSTACLE_SLOT_MM + OBSTACLE_SLOT_MM / 2,
            (index / OBSTACLE_GRID_SIDE) * OBSTACLE_SLOT_MM + OBSTACLE_SLOT_MM / 2};
}
constexpr Cell obstacleCenterCell(ObstacleId id) { return cellContaining(obstacleCenter(id)); }

// 仅列出的编号放置实障碍。例如 14 表示 O14。可调整数组长度来增减数量。
constexpr std::array<ObstacleId, 2> DEMO_OBSTACLE_IDS{13, 18};

template<std::size_t Count>
constexpr bool validObstacleIds(const std::array<ObstacleId, Count> &ids)
{
    for (std::size_t i = 0; i < ids.size(); ++i)
    {
        if (!validObstacleId(ids[i])) return false;
        for (std::size_t j = 0; j < i; ++j)
            if (ids[i] == ids[j]) return false;
    }
    return true;
}
static_assert(validObstacleIds(DEMO_OBSTACLE_IDS), "Choose distinct obstacle IDs from O01 through O25");

template<std::size_t Count>
constexpr auto makeObstacles(const std::array<ObstacleId, Count> &ids)
{
    std::array<Obstacle, Count> obstacles{};
    for (std::size_t i = 0; i < obstacles.size(); ++i)
        obstacles[i] = {obstacleCenter(ids[i]), OBSTACLE_RADIUS_MM};
    return obstacles;
}
constexpr auto DEMO_OBSTACLES = makeObstacles(DEMO_OBSTACLE_IDS);

// 赛题图 1 的黄色禁行区，以及粗加工区和暂存区的场内占地。
constexpr Box NO_DRIVE_AREAS[] = {
    {550, 550, 1000, 1000}, {1400, 550, 1850, 1000},
    {550, 1400, 1000, 1850}, {1400, 1400, 1850, 1850},
    {910, 0, 1490, 150},    // 粗加工区
    {0, 910, 150, 1490},    // 暂存区
};
constexpr Box PARKING_ZONES[] = {{2100, 2100, 2400, 2400}, {2100, 0, 2400, 300}};

// 车身坐标 X 向前、Y 向左，长宽单位为 mm。
constexpr int BODY_LENGTH_MM = 300;
constexpr int BODY_WIDTH_MM = 250;
constexpr int BODY_HALF_LENGTH_MM = (BODY_LENGTH_MM + 1) / 2;
constexpr int BODY_HALF_WIDTH_MM = (BODY_WIDTH_MM + 1) / 2;
constexpr int BODY_MAX_HALF_MM = BODY_HALF_LENGTH_MM > BODY_HALF_WIDTH_MM ? BODY_HALF_LENGTH_MM : BODY_HALF_WIDTH_MM;
constexpr int CLEARANCE_MM = 10;
static_assert(BODY_LENGTH_MM > 0 && BODY_LENGTH_MM <= FIELD_MM &&
              BODY_WIDTH_MM > 0 && BODY_WIDTH_MM <= FIELD_MM, "Invalid body dimensions");

constexpr int turnRadiusTenthMm()
{
    // 车体外接圆向上取到 0.1 mm，再加余量。
    const int x = BODY_LENGTH_MM * 5, y = BODY_WIDTH_MM * 5;
    int radius = x > y ? x : y;
    while (radius * radius < x * x + y * y) ++radius;
    return radius + CLEARANCE_MM * 10;
}
constexpr int TURN_RADIUS_TENTH_MM = turnRadiusTenthMm();
constexpr int TURN_RADIUS_MM = (TURN_RADIUS_TENTH_MM + 9) / 10;

enum class Facing : uint8_t { East, North, West, South };
constexpr int yawDeg(Facing facing)
{ return facing == Facing::South ? -90 : static_cast<int>(facing) * 90; }
constexpr Point directionOf(Facing facing)
{
    constexpr Point directions[] = {{1, 0}, {0, 1}, {-1, 0}, {0, -1}};
    return directions[static_cast<int>(facing)];
}

constexpr Point bodyHalfExtents(Facing facing)
{
    return directionOf(facing).x != 0 ? Point{BODY_HALF_LENGTH_MM, BODY_HALF_WIDTH_MM}
                                     : Point{BODY_HALF_WIDTH_MM, BODY_HALF_LENGTH_MM};
}

constexpr Facing START_FACING = Facing::North;
// 普通出库与最终入位相对停车点的横向距离。
constexpr int PARKING_SIDE_SHIFT_MM = 120;
// 出库轨迹相对前进或倒车方向、朝场地内侧横移的夹角，单位为度。
constexpr float PARKING_DEPARTURE_ANGLE_DEG = 60.0f;
static_assert(PARKING_SIDE_SHIFT_MM > 0, "Parking shift must move toward the inner lane");
static_assert(PARKING_DEPARTURE_ANGLE_DEG > 0.0f && PARKING_DEPARTURE_ANGLE_DEG < 90.0f,
              "Parking departure angle must be between 0 and 90 degrees");

constexpr Point shiftedParkingPosition(Point parking)
{
    return {parking.x - PARKING_SIDE_SHIFT_MM, parking.y};
}

constexpr double parkingLongitudinalRatio(double angleDeg)
{
    // 网格坐标在编译期生成，C++17 需要可在常量表达式中求值的正弦。
    const auto sine = [](double radians) constexpr {
        const double negativeSquared = -radians * radians;
        double term = radians;
        double sum = term;
        for (int n = 2; n <= 16; n += 2)
        {
            term *= negativeSquared / (n * (n + 1));
            sum += term;
        }
        return sum;
    };
    const double angle = angleDeg * (PI_RAD / 180.0);
    return sine(PI_RAD / 2.0 - angle) / sine(angle);
}

constexpr double PARKING_DEPARTURE_LONGITUDINAL_RATIO =
    parkingLongitudinalRatio(PARKING_DEPARTURE_ANGLE_DEG);

constexpr Point parkingDepartureAt(Point parking, int laneX)
{
    const int lateral = parking.x - laneX;
    if (lateral <= 0) return {laneX, parking.y};
    const double requested = lateral * PARKING_DEPARTURE_LONGITUDINAL_RATIO;
    // 毫米坐标至少保留 1 mm 的纵向位移，超出场地的请求交给净空检查拒绝。
    const int longitudinal = requested >= FIELD_MM ? FIELD_MM :
        (requested < 0.5 ? 1 : static_cast<int>(requested + 0.5));
    return {laneX, parking.y + (parking.y < FIELD_MM / 2 ? longitudinal : -longitudinal)};
}

constexpr Box parkingFieldBounds(Point parking)
{
    const Point half = bodyHalfExtents(START_FACING);
    const Box footprint{parking.x - half.x, parking.y - half.y, parking.x + half.x, parking.y + half.y};
    return {footprint.minX < 0 ? footprint.minX : 0, footprint.minY < 0 ? footprint.minY : 0,
            footprint.maxX > FIELD_MM ? footprint.maxX : FIELD_MM,
            footprint.maxY > FIELD_MM ? footprint.maxY : FIELD_MM};
}

// 行列采用首个标定坐标，其余采用格中心。标定格另外保存精确停车坐标。
using CalibratedPositions = std::array<Point, 6>;
constexpr auto planningAxis(const CalibratedPositions &positions, bool horizontal)
{
    std::array<int, SIDE> coordinates{};
    std::array<bool, SIDE> calibrated{};
    for (int i = 0; i < SIDE; ++i) coordinates[i] = i * CELL_MM + CELL_MM / 2;
    for (const Point point : positions)
    {
        const int value = horizontal ? point.x : point.y;
        if (value < 0 || value >= FIELD_MM) continue;
        const int index = value / CELL_MM;
        if (calibrated[index]) continue;
        coordinates[index] = value;
        calibrated[index] = true;
    }
    return coordinates;
}
struct Stop
{
    const char *name;
    Point position;
    Facing facing;
    Cell cell = cellContaining(position);
};
constexpr std::size_t WORK_STOP_COUNT = 7;
constexpr std::size_t LEG_COUNT = WORK_STOP_COUNT + 1;

struct MapLayout
{
    Point parking, handoff;
    CalibratedPositions calibratedPositions;
    std::array<int, SIDE> planningX, planningY;
    std::array<Stop, WORK_STOP_COUNT> workStops;

    constexpr explicit MapLayout(const MapPositions &positions)
        : parking(positions.parking), handoff(shiftedParkingPosition(parking)),
          calibratedPositions{parking, handoff, positions.qr, positions.raw, positions.coarse, positions.temporary},
          planningX(planningAxis(calibratedPositions, true)), planningY(planningAxis(calibratedPositions, false)),
          workStops{{{"QR", positions.qr, Facing::North},
                     {"RAW", positions.raw, Facing::West},
                     {"TEMPORARY", positions.temporary, Facing::South},
                     {"COARSE", positions.coarse, Facing::East},
                     {"RAW", positions.raw, Facing::West},
                     {"TEMPORARY", positions.temporary, Facing::South},
                     {"COARSE", positions.coarse, Facing::East}}} {}

    constexpr Point positionOf(Cell cell) const
    {
        for (const Point point : calibratedPositions)
            if (cell == cellContaining(point)) return point;
        return {planningX[columnOf(cell)], planningY[rowOf(cell)]};
    }

    constexpr bool positionsFitField() const
    {
        for (const Point point : calibratedPositions)
            if (!validCell(cellContaining(point))) return false;
        return true;
    }
};

inline constexpr MapLayout ZONE_1_LAYOUT{Zone1Map::POSITIONS};
inline constexpr MapLayout ZONE_2_LAYOUT{Zone2Map::POSITIONS};
static_assert(ZONE_1_LAYOUT.positionsFitField() && ZONE_2_LAYOUT.positionsFitField(),
              "Each calibrated position must be inside the field");

constexpr Box expanded(Box box, int mm)
{
    return {box.minX - mm, box.minY - mm, box.maxX + mm, box.maxY + mm};
}
constexpr bool overlaps(Box a, Box b)
{
    return a.minX < b.maxX && a.maxX > b.minX && a.minY < b.maxY && a.maxY > b.minY;
}
constexpr int square(int n) { return n * n; }
constexpr int pointBoxDistanceSquared(Point p, Box box)
{
    const int dx = p.x < box.minX ? box.minX - p.x : (p.x > box.maxX ? p.x - box.maxX : 0);
    const int dy = p.y < box.minY ? box.minY - p.y : (p.y > box.maxY ? p.y - box.maxY : 0);
    return square(dx) + square(dy);
}

struct Map
{
    const Obstacle *obstacles = nullptr;
    std::size_t obstacleCount = 0;

    // 调用方没有车头朝向时，用包住两种轴向轮廓的正方形检查。
    constexpr bool translationClear(Cell from, Cell to, Point half = {BODY_MAX_HALF_MM, BODY_MAX_HALF_MM},
                                    const MapLayout &layout = ZONE_1_LAYOUT) const
    {
        if (!validCell(from) || !validCell(to)) return false;
        return translationClearBetween(layout.positionOf(from), layout.positionOf(to), half);
    }

    constexpr bool translationClearBetween(Point a, Point b, Point half = {BODY_MAX_HALF_MM, BODY_MAX_HALF_MM}) const
    {
        if (a.x != b.x && a.y != b.y) return false;
        return sweptTranslationClear(a, b, half);
    }

    constexpr bool sweptTranslationClear(Point a, Point b, Point half = {BODY_MAX_HALF_MM, BODY_MAX_HALF_MM},
                                         Box bounds = FIELD_BOUNDS) const
    {
        const Box sweep{(a.x < b.x ? a.x : b.x) - half.x, (a.y < b.y ? a.y : b.y) - half.y,
                        (a.x > b.x ? a.x : b.x) + half.x, (a.y > b.y ? a.y : b.y) + half.y};
        if (sweep.minX < bounds.minX || sweep.minY < bounds.minY ||
            sweep.maxX > bounds.maxX || sweep.maxY > bounds.maxY)
            return false;
        for (const Box &area : NO_DRIVE_AREAS)
            if (overlaps(sweep, expanded(area, CLEARANCE_MM))) return false;
        for (std::size_t i = 0; i < obstacleCount; ++i)
        {
            const auto &obstacle = obstacles[i];
            if (pointBoxDistanceSquared(obstacle.center, sweep) < square(obstacle.radius + CLEARANCE_MM))
                return false;
        }
        return true;
    }

    constexpr bool turnClear(Cell cell, const MapLayout &layout = ZONE_1_LAYOUT) const
    {
        return validCell(cell) && turnClearAt(layout.positionOf(cell));
    }

    constexpr bool turnClearAt(Point p) const
    {
        if (p.x < TURN_RADIUS_MM || p.y < TURN_RADIUS_MM ||
            p.x > FIELD_MM - TURN_RADIUS_MM || p.y > FIELD_MM - TURN_RADIUS_MM) return false;
        for (const Box &area : NO_DRIVE_AREAS)
            if (100 * pointBoxDistanceSquared(p, area) < square(TURN_RADIUS_TENTH_MM)) return false;
        for (std::size_t i = 0; i < obstacleCount; ++i)
        {
            const auto &obstacle = obstacles[i];
            if (100 * (square(p.x - obstacle.center.x) + square(p.y - obstacle.center.y)) <
                square(TURN_RADIUS_TENTH_MM + 10 * obstacle.radius)) return false;
        }
        return true;
    }

};

struct ObstacleTable
{
    std::array<Obstacle, OBSTACLE_SLOT_COUNT> entries{};
    std::size_t count = 0;

    constexpr Map map() const { return {entries.data(), count}; }
};

constexpr ObstacleTable obstaclesFromMask(ObstacleMask mask)
{
    ObstacleTable table;
    for (ObstacleId id = 1; id <= OBSTACLE_SLOT_COUNT; ++id)
    {
        if (obstacleSelected(mask, id))
            table.entries[table.count++] = {obstacleCenter(id), OBSTACLE_RADIUS_MM};
    }
    return table;
}

constexpr Map DEMO_MAP{DEMO_OBSTACLES.data(), DEMO_OBSTACLES.size()};
}
