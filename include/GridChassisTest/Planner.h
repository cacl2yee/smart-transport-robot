#pragma once

#include "Map.h"

namespace GridChassisTest
{
using RouteNode = uint16_t;
constexpr int FACING_COUNT = 4;
constexpr int MAX_LATERAL_TRIM_MM = 32;
constexpr int MIN_LONGITUDINAL_TO_LATERAL_RATIO = 4;
constexpr std::size_t ROUTE_AXIS_CAPACITY = SIDE + CalibratedPositions{}.size() + 1;
static_assert(MAX_LATERAL_TRIM_MM >= 0 && MIN_LONGITUDINAL_TO_LATERAL_RATIO >= 1,
              "Invalid lateral alignment limits");

struct RouteAxis
{
    std::array<int, ROUTE_AXIS_CAPACITY> values{};
    int count = SIDE;
};

constexpr void insertRouteCoordinate(RouteAxis &axis, int value)
{
    int index = 0;
    while (index < axis.count && axis.values[index] < value) ++index;
    if (index != axis.count && axis.values[index] == value) return;
    for (int i = axis.count; i > index; --i) axis.values[i] = axis.values[i - 1];
    axis.values[index] = value;
    ++axis.count;
}

// 一个规划格可以穿过多条线，每个工位都在自己的标定 X/Y 交点上。
constexpr RouteAxis routeAxis(const std::array<int, SIDE> &base, const CalibratedPositions &positions, bool horizontal)
{
    RouteAxis axis;
    for (int i = 0; i < SIDE; ++i) axis.values[i] = base[i];
    for (const Point point : positions)
        insertRouteCoordinate(axis, horizontal ? point.x : point.y);
    return axis;
}

struct RouteGrid
{
    const MapLayout &layout;
    RouteAxis x, y;

    constexpr explicit RouteGrid(const MapLayout &mapLayout)
        : layout(mapLayout), x(routeAxis(layout.planningX, layout.calibratedPositions, true)),
          y(routeAxis(layout.planningY, layout.calibratedPositions, false))
    {
        const Point departure = parkingDepartureAt(layout.parking, layout.handoff.x);
        if (validCell(cellContaining(departure))) insertRouteCoordinate(y, departure.y);
    }

    constexpr std::size_t nodeCount() const { return x.count * y.count * FACING_COUNT; }
};

inline constexpr RouteGrid ZONE_1_GRID{ZONE_1_LAYOUT};
inline constexpr RouteGrid ZONE_2_GRID{ZONE_2_LAYOUT};
constexpr std::size_t ROUTE_NODE_CAPACITY = ROUTE_AXIS_CAPACITY * ROUTE_AXIS_CAPACITY * FACING_COUNT;
static_assert(ROUTE_NODE_CAPACITY <= UINT16_MAX, "Invalid grid and heading count");

constexpr const RouteGrid *routeGridForZone(uint8_t zone)
{
    if (zone == 1) return &ZONE_1_GRID;
    if (zone == 2) return &ZONE_2_GRID;
    return nullptr;
}

constexpr int routeAxisIndex(const RouteAxis &axis, int coordinate)
{
    int low = 0, high = axis.count;
    while (low < high)
    {
        const int mid = low + (high - low) / 2;
        if (axis.values[mid] < coordinate) low = mid + 1;
        else high = mid;
    }
    return low < axis.count && axis.values[low] == coordinate ? low : -1;
}

constexpr RouteNode routeNodeAt(int column, int row, Facing facing, const RouteGrid &grid)
{
    return column >= 0 && column < grid.x.count && row >= 0 && row < grid.y.count &&
           static_cast<int>(facing) < FACING_COUNT
        ? static_cast<RouteNode>((row * grid.x.count + column) * FACING_COUNT + static_cast<int>(facing) + 1) : 0;
}

constexpr RouteNode nodeAtPosition(Point point, Facing facing, const RouteGrid &grid = ZONE_1_GRID)
{
    return routeNodeAt(routeAxisIndex(grid.x, point.x), routeAxisIndex(grid.y, point.y), facing, grid);
}
constexpr RouteNode nodeAt(Cell cell, Facing facing, const RouteGrid &grid = ZONE_1_GRID)
{
    return validCell(cell) ? nodeAtPosition(grid.layout.positionOf(cell), facing, grid) : 0;
}
constexpr int routeLocationOf(RouteNode node) { return (node - 1) / FACING_COUNT; }
constexpr Point routePositionOf(RouteNode node, const RouteGrid &grid = ZONE_1_GRID)
{
    const int index = routeLocationOf(node);
    return {grid.x.values[index % grid.x.count], grid.y.values[index / grid.x.count]};
}
constexpr Cell cellOf(RouteNode node, const RouteGrid &grid = ZONE_1_GRID) { return cellContaining(routePositionOf(node, grid)); }
constexpr Facing facingOf(RouteNode node) { return static_cast<Facing>((node - 1) % FACING_COUNT); }
constexpr bool validNode(RouteNode node, const RouteGrid &grid) { return node != 0 && node <= grid.nodeCount(); }

struct Path
{
    // 仅保存直行段的端点与转向节点。
    std::array<RouteNode, CELL_COUNT> nodes{};
    std::size_t count = 0;
};

struct Mission
{
    std::array<Path, LEG_COUNT> legs{};
    Point departure{};
    bool directQrApproach = false;
};

struct Travel
{
    int forwardMm;
    int leftMm;
};

constexpr Travel travelBetween(Point from, Point to, Facing facing)
{
    const Point direction = directionOf(facing);
    const int dx = to.x - from.x, dy = to.y - from.y;
    return {dx * direction.x + dy * direction.y, -dx * direction.y + dy * direction.x};
}

constexpr Travel travelBetween(RouteNode from, RouteNode to, const RouteGrid &grid = ZONE_1_GRID)
{
    if (facingOf(from) != facingOf(to)) return {0, 0};
    return travelBetween(routePositionOf(from, grid), routePositionOf(to, grid), facingOf(from));
}

constexpr int forwardDistance(RouteNode from, RouteNode to, const RouteGrid &grid = ZONE_1_GRID)
{
    const auto travel = travelBetween(from, to, grid);
    return travel.leftMm == 0 ? travel.forwardMm : 0;
}

constexpr bool travelAllowed(Travel travel)
{
    const int forward = travel.forwardMm < 0 ? -travel.forwardMm : travel.forwardMm;
    const int lateral = travel.leftMm < 0 ? -travel.leftMm : travel.leftMm;
    return forward != 0 && lateral <= MAX_LATERAL_TRIM_MM &&
           forward >= lateral * MIN_LONGITUDINAL_TO_LATERAL_RATIO;
}

// BFS 保留前进、倒车与原地转向，并允许在纵向行驶中向目标路线做有限横向修正。
constexpr bool plan(const Map &map, RouteNode from, RouteNode to, Path &path, const RouteGrid &grid = ZONE_1_GRID,
                    bool usesParkingLane = false)
{
    path.count = 0;
    if (!validNode(from, grid) || !validNode(to, grid)) return false;
    const Point start = routePositionOf(from, grid), goal = routePositionOf(to, grid);
    const int parkingLaneX = usesParkingLane ? grid.layout.handoff.x : -1;
    const Box parkingBounds = usesParkingLane ? parkingFieldBounds(grid.layout.parking) : FIELD_BOUNDS;
    const auto travelClear = [&](Point a, Point b, Facing facing, Point half)
    {
        // 只在与启停区横移相接的车道上按停车轮廓放宽边沿，原地旋转仍走完整净空检查。
        const bool inParkingLane = facing == START_FACING && a.x == parkingLaneX && b.x == parkingLaneX;
        return map.sweptTranslationClear(a, b, half, inParkingLane ? parkingBounds : FIELD_BOUNDS);
    };
    if (!travelClear(start, start, facingOf(from), bodyHalfExtents(facingOf(from))) ||
        !travelClear(goal, goal, facingOf(to), bodyHalfExtents(facingOf(to)))) return false;

    std::array<RouteNode, ROUTE_NODE_CAPACITY + 1> parent{};
    std::array<RouteNode, ROUTE_NODE_CAPACITY> queue{};
    std::size_t first = 0, count = 1;
    const int goalLocation = routeLocationOf(to);
    const int goalColumn = goalLocation % grid.x.count, goalRow = goalLocation / grid.x.count;
    const bool allowLateralTrim = start.x != goal.x && start.y != goal.y;
    parent[from] = from;
    queue[0] = from;
    while (first < count && parent[to] == 0)
    {
        const RouteNode current = queue[first++];
        const Point position = routePositionOf(current, grid);
        const Facing facing = facingOf(current);
        const Point direction = directionOf(facing);
        const Point half = bodyHalfExtents(facing);
        const int location = routeLocationOf(current);
        const int column = location % grid.x.count, row = location / grid.x.count;
        const auto enqueueTravel = [&](RouteNode next)
        {
            if (next == 0 || parent[next] != 0 || !travelClear(position, routePositionOf(next, grid), facing, half)) return;
            parent[next] = current;
            queue[count++] = next;
        };
        enqueueTravel(routeNodeAt(column + direction.x, row + direction.y, facing, grid));
        enqueueTravel(routeNodeAt(column - direction.x, row - direction.y, facing, grid));
        const bool horizontal = direction.x != 0;
        const int lateralDelta = horizontal ? goal.y - position.y : goal.x - position.x;
        const int lateral = lateralDelta < 0 ? -lateralDelta : lateralDelta;
        if (allowLateralTrim && lateral != 0 && lateral <= MAX_LATERAL_TRIM_MM)
        {
            const auto &axis = horizontal ? grid.x : grid.y;
            const int index = horizontal ? column : row;
            for (int step : {1, -1})
            {
                for (int i = index + step; i >= 0 && i < axis.count; i += step)
                {
                    const int forward = (axis.values[i] - axis.values[index]) * step;
                    if (forward < lateral * MIN_LONGITUDINAL_TO_LATERAL_RATIO) continue;
                    enqueueTravel(horizontal ? routeNodeAt(i, goalRow, facing, grid)
                                             : routeNodeAt(goalColumn, i, facing, grid));
                    break;
                }
            }
        }
        if (map.turnClearAt(position))
        {
            for (int offset : {1, 3})
            {
                const auto nextFacing = static_cast<Facing>((static_cast<int>(facing) + offset) % FACING_COUNT);
                const RouteNode next = routeNodeAt(column, row, nextFacing, grid);
                if (parent[next] != 0) continue;
                parent[next] = current;
                queue[count++] = next;
            }
        }
    }
    if (parent[to] == 0) return false;

    std::size_t length = 1;
    path.nodes[0] = to;
    int nextDirection = 0;
    for (RouteNode node = to; node != from;)
    {
        const RouteNode previous = parent[node];
        const int distance = forwardDistance(previous, node, grid);
        const int direction = (distance > 0) - (distance < 0);
        if (node != to && (direction == 0 || direction != nextDirection))
        {
            if (length == path.nodes.size()) return false;
            path.nodes[length++] = node;
        }
        nextDirection = direction;
        node = previous;
    }
    if (from != to)
    {
        if (length == path.nodes.size()) return false;
        path.nodes[length++] = from;
    }
    for (std::size_t i = 0; i < length / 2; ++i)
    {
        const auto node = path.nodes[i];
        path.nodes[i] = path.nodes[length - 1 - i];
        path.nodes[length - 1 - i] = node;
    }
    std::size_t kept = 1;
    for (std::size_t i = 1; i < length; ++i)
    {
        const RouteNode next = path.nodes[i];
        if (kept >= 2)
        {
            const RouteNode start = path.nodes[kept - 2], middle = path.nodes[kept - 1];
            const auto before = travelBetween(start, middle, grid), after = travelBetween(middle, next, grid);
            // 把修正并入同向直行段前，再检查整段新扫掠范围。
            if (before.forwardMm * after.forwardMm > 0 && ((before.leftMm == 0) != (after.leftMm == 0)) &&
                travelAllowed(travelBetween(start, next, grid)) &&
                travelClear(routePositionOf(start, grid), routePositionOf(next, grid), facingOf(start), bodyHalfExtents(facingOf(start))))
            {
                path.nodes[kept - 1] = next;
                continue;
            }
        }
        path.nodes[kept++] = next;
    }
    path.count = kept;
    return true;
}

constexpr bool planSingleTurn(const Map &map, RouteNode from, RouteNode to, Path &path, const RouteGrid &grid = ZONE_1_GRID)
{
    path.count = 0;
    if (!validNode(from, grid) || !validNode(to, grid)) return false;
    const Facing entryFacing = facingOf(from), exitFacing = facingOf(to);
    const Point entryHalf = bodyHalfExtents(entryFacing), exitHalf = bodyHalfExtents(exitFacing);
    const bool horizontalFirst = directionOf(entryFacing).x != 0;
    if (horizontalFirst == (directionOf(exitFacing).x != 0)) return false;

    const Point start = routePositionOf(from, grid), goal = routePositionOf(to, grid);
    const Point nominalCorner = horizontalFirst ? Point{goal.x, start.y} : Point{start.x, goal.y};
    int bestTrim = 2 * MAX_LATERAL_TRIM_MM + 1;
    for (int x = 0; x < grid.x.count; ++x)
    {
        const int offsetX = grid.x.values[x] - nominalCorner.x;
        const int trimX = offsetX < 0 ? -offsetX : offsetX;
        if (trimX > MAX_LATERAL_TRIM_MM) continue;
        for (int y = 0; y < grid.y.count; ++y)
        {
            const int offsetY = grid.y.values[y] - nominalCorner.y;
            const int trimY = offsetY < 0 ? -offsetY : offsetY;
            if (trimY > MAX_LATERAL_TRIM_MM || trimX + trimY >= bestTrim) continue;

            const RouteNode entry = routeNodeAt(x, y, entryFacing, grid), exit = routeNodeAt(x, y, exitFacing, grid);
            if ((from != entry && !travelAllowed(travelBetween(from, entry, grid))) ||
                (exit != to && !travelAllowed(travelBetween(exit, to, grid)))) continue;
            const Point corner = routePositionOf(entry, grid);
            if (!map.turnClearAt(corner) || !map.sweptTranslationClear(start, corner, entryHalf) ||
                !map.sweptTranslationClear(corner, goal, exitHalf)) continue;

            path.count = 0;
            path.nodes[path.count++] = from;
            if (entry != from) path.nodes[path.count++] = entry;
            path.nodes[path.count++] = exit;
            if (to != exit) path.nodes[path.count++] = to;
            bestTrim = trimX + trimY;
            if (bestTrim == 0) return true;
        }
    }
    return path.count != 0;
}

constexpr bool parkingApproachClear(const Map &map, Point from, Point to, Box bounds = FIELD_BOUNDS)
{
    const Point half = bodyHalfExtents(START_FACING);
    if (map.sweptTranslationClear(from, to, half, bounds)) return true;
    if (from.x == to.x || from.y == to.y || !validCell(cellContaining(from)) || !validCell(cellContaining(to)))
        return false;

    // 沿同一条斜线分段检查，以免把整段外侧未经过的区域计入扫掠范围。
    const int dx = from.x < to.x ? to.x - from.x : from.x - to.x;
    const int dy = from.y < to.y ? to.y - from.y : from.y - to.y;
    const int distance = dx > dy ? dx : dy;
    const int pieces = (distance + CELL_MM - 1) / CELL_MM;
    for (int i = 0; i < pieces; ++i)
    {
        const int x0 = from.x * (pieces - i) + to.x * i, x1 = x0 + to.x - from.x;
        const int y0 = from.y * (pieces - i) + to.y * i, y1 = y0 + to.y - from.y;
        const Point lower{(x0 < x1 ? x0 : x1) / pieces, (y0 < y1 ? y0 : y1) / pieces};
        const Point upper{((x0 > x1 ? x0 : x1) + pieces - 1) / pieces,
                          ((y0 > y1 ? y0 : y1) + pieces - 1) / pieces};
        if (!map.sweptTranslationClear(lower, upper, half, bounds)) return false;
    }
    return true;
}

constexpr bool chooseQrLane(const Map &map, Point parking, Point &departure, int preferredTrimMm = 0,
                            const Stop &qrStop = ZONE_1_LAYOUT.workStops[0])
{
    if (qrStop.facing != START_FACING) return false;
    const Point qr = qrStop.position;
    const Box bounds = parkingFieldBounds(parking);
    const auto tryLane = [&](int x) {
        const Point candidate = parkingDepartureAt(parking, x);
        if (x >= parking.x || !travelAllowed(travelBetween(candidate, qr, START_FACING)) ||
            !parkingApproachClear(map, parking, candidate, bounds) ||
            !parkingApproachClear(map, candidate, qr, bounds)) return false;
        departure = candidate;
        return true;
    };

    // 先斜向到原接入列，剩余横向修正并入二维码区的直线路段。
    const int shiftToQr = parking.x - qr.x;
    const int trimToBlend = preferredTrimMm < shiftToQr ? preferredTrimMm : shiftToQr;
    if (trimToBlend > 0 && trimToBlend <= MAX_LATERAL_TRIM_MM && tryLane(qr.x + trimToBlend)) return true;

    // 预留方案净空不足时，再按偏移从小到大尝试其他路线。
    for (int trim = 0; trim <= MAX_LATERAL_TRIM_MM; ++trim)
    {
        for (int x : {qr.x + trim, qr.x - trim})
            if (tryLane(x)) return true;
    }
    return false;
}

constexpr bool planMission(const Map &map, const RouteGrid &grid, Mission &mission, std::size_t singleTurnLeg = LEG_COUNT,
                           bool preferDirectQr = false, int preferredQrTrimMm = 0)
{
    const auto &layout = grid.layout;
    const Point parking = layout.parking;
    const Box bounds = parkingFieldBounds(parking);
    if (!map.sweptTranslationClear(layout.handoff, parking, bodyHalfExtents(START_FACING), bounds))
        return false;
    mission.departure = parkingDepartureAt(parking, layout.handoff.x);
    mission.directQrApproach = preferDirectQr &&
        chooseQrLane(map, parking, mission.departure, preferredQrTrimMm, layout.workStops[0]);
    if (!mission.directQrApproach && !parkingApproachClear(map, parking, mission.departure, bounds))
        return false;
    RouteNode current = nodeAtPosition(mission.departure, START_FACING, grid);
    for (std::size_t i = 0; i < WORK_STOP_COUNT; ++i)
    {
        const Stop &stop = layout.workStops[i];
        if (!map.turnClearAt(stop.position)) return false;
        const RouteNode goal = nodeAtPosition(stop.position, stop.facing, grid);
        Path &path = mission.legs[i];
        if (i == 0 && mission.directQrApproach)
        {
            path.nodes[0] = goal;
            path.count = 1;
        }
        else if (i == singleTurnLeg ? !planSingleTurn(map, current, goal, path, grid)
                                    : !plan(map, current, goal, path, grid, i == 0))
            return false;
        current = goal;
    }
    const RouteNode returnLane = nodeAtPosition(layout.handoff, START_FACING, grid);
    return plan(map, current, returnLane, mission.legs[WORK_STOP_COUNT], grid, true);
}
}
