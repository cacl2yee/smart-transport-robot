#pragma once

#include "Map.h"

namespace GridChassisTest
{
using RouteNode = uint16_t;
constexpr int FACING_COUNT = 4;
constexpr int MAX_LATERAL_TRIM_MM = 32;
constexpr int MIN_LONGITUDINAL_TO_LATERAL_RATIO = 4;
constexpr std::size_t ROUTE_AXIS_CAPACITY = SIDE + sizeof(CALIBRATED_POSITIONS) / sizeof(Point);
static_assert(MAX_LATERAL_TRIM_MM >= 0 && MIN_LONGITUDINAL_TO_LATERAL_RATIO >= 1,
              "Invalid lateral alignment limits");

struct RouteAxis
{
    std::array<int, ROUTE_AXIS_CAPACITY> values{};
    int count = SIDE;
};

// 一个规划格可以穿过多条线，每个工位都在自己的标定 X/Y 交点上。
constexpr RouteAxis routeAxis(const std::array<int, SIDE> &base, bool horizontal)
{
    RouteAxis axis;
    for (int i = 0; i < SIDE; ++i) axis.values[i] = base[i];
    for (const Point point : CALIBRATED_POSITIONS)
    {
        const int value = horizontal ? point.x : point.y;
        int index = 0;
        while (index < axis.count && axis.values[index] < value) ++index;
        if (index != axis.count && axis.values[index] == value) continue;
        for (int i = axis.count; i > index; --i) axis.values[i] = axis.values[i - 1];
        axis.values[index] = value;
        ++axis.count;
    }
    return axis;
}

constexpr RouteAxis ROUTE_X = routeAxis(PLANNING_X, true);
constexpr RouteAxis ROUTE_Y = routeAxis(PLANNING_Y, false);
constexpr std::size_t ROUTE_NODE_COUNT = ROUTE_X.count * ROUTE_Y.count * FACING_COUNT;
static_assert(ROUTE_NODE_COUNT <= UINT16_MAX, "Invalid grid and heading count");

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

constexpr RouteNode routeNodeAt(int column, int row, Facing facing)
{
    return column >= 0 && column < ROUTE_X.count && row >= 0 && row < ROUTE_Y.count &&
           static_cast<int>(facing) < FACING_COUNT
        ? static_cast<RouteNode>((row * ROUTE_X.count + column) * FACING_COUNT + static_cast<int>(facing) + 1) : 0;
}

constexpr RouteNode nodeAtPosition(Point point, Facing facing)
{
    return routeNodeAt(routeAxisIndex(ROUTE_X, point.x), routeAxisIndex(ROUTE_Y, point.y), facing);
}
constexpr RouteNode nodeAt(Cell cell, Facing facing)
{
    return validCell(cell) ? nodeAtPosition(positionOf(cell), facing) : 0;
}
constexpr int routeLocationOf(RouteNode node) { return (node - 1) / FACING_COUNT; }
constexpr Point routePositionOf(RouteNode node)
{
    const int index = routeLocationOf(node);
    return {ROUTE_X.values[index % ROUTE_X.count], ROUTE_Y.values[index / ROUTE_X.count]};
}
constexpr Cell cellOf(RouteNode node) { return cellContaining(routePositionOf(node)); }
constexpr Facing facingOf(RouteNode node) { return static_cast<Facing>((node - 1) % FACING_COUNT); }
constexpr bool validNode(RouteNode node) { return node != 0 && node <= ROUTE_NODE_COUNT; }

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

constexpr Travel travelBetween(RouteNode from, RouteNode to)
{
    if (facingOf(from) != facingOf(to)) return {0, 0};
    return travelBetween(routePositionOf(from), routePositionOf(to), facingOf(from));
}

constexpr int forwardDistance(RouteNode from, RouteNode to)
{
    const auto travel = travelBetween(from, to);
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
constexpr bool plan(const Map &map, RouteNode from, RouteNode to, Path &path)
{
    path.count = 0;
    if (!validNode(from) || !validNode(to)) return false;
    const Point start = routePositionOf(from), goal = routePositionOf(to);
    if (!map.translationClearBetween(start, start, bodyHalfExtents(facingOf(from))) ||
        !map.translationClearBetween(goal, goal, bodyHalfExtents(facingOf(to)))) return false;

    std::array<RouteNode, ROUTE_NODE_COUNT + 1> parent{};
    std::array<RouteNode, ROUTE_NODE_COUNT> queue{};
    std::size_t first = 0, count = 1;
    const int goalLocation = routeLocationOf(to);
    const int goalColumn = goalLocation % ROUTE_X.count, goalRow = goalLocation / ROUTE_X.count;
    const bool allowLateralTrim = start.x != goal.x && start.y != goal.y;
    parent[from] = from;
    queue[0] = from;
    while (first < count && parent[to] == 0)
    {
        const RouteNode current = queue[first++];
        const Point position = routePositionOf(current);
        const Facing facing = facingOf(current);
        const Point direction = directionOf(facing);
        const Point half = bodyHalfExtents(facing);
        const int location = routeLocationOf(current);
        const int column = location % ROUTE_X.count, row = location / ROUTE_X.count;
        const auto enqueueTravel = [&](RouteNode next)
        {
            if (next == 0 || parent[next] != 0 || !map.sweptTranslationClear(position, routePositionOf(next), half)) return;
            parent[next] = current;
            queue[count++] = next;
        };
        enqueueTravel(routeNodeAt(column + direction.x, row + direction.y, facing));
        enqueueTravel(routeNodeAt(column - direction.x, row - direction.y, facing));
        const bool horizontal = direction.x != 0;
        const int lateralDelta = horizontal ? goal.y - position.y : goal.x - position.x;
        const int lateral = lateralDelta < 0 ? -lateralDelta : lateralDelta;
        if (allowLateralTrim && lateral != 0 && lateral <= MAX_LATERAL_TRIM_MM)
        {
            const auto &axis = horizontal ? ROUTE_X : ROUTE_Y;
            const int index = horizontal ? column : row;
            for (int step : {1, -1})
            {
                for (int i = index + step; i >= 0 && i < axis.count; i += step)
                {
                    const int forward = (axis.values[i] - axis.values[index]) * step;
                    if (forward < lateral * MIN_LONGITUDINAL_TO_LATERAL_RATIO) continue;
                    enqueueTravel(horizontal ? routeNodeAt(i, goalRow, facing)
                                             : routeNodeAt(goalColumn, i, facing));
                    break;
                }
            }
        }
        if (map.turnClearAt(position))
        {
            for (int offset : {1, 3})
            {
                const RouteNode next = routeNodeAt(column, row, static_cast<Facing>((static_cast<int>(facing) + offset) % FACING_COUNT));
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
        const int distance = forwardDistance(previous, node);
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
            const auto before = travelBetween(start, middle), after = travelBetween(middle, next);
            // 把修正并入同向直行段前，再检查整段新扫掠范围。
            if (before.forwardMm * after.forwardMm > 0 && ((before.leftMm == 0) != (after.leftMm == 0)) &&
                travelAllowed(travelBetween(start, next)) &&
                map.sweptTranslationClear(routePositionOf(start), routePositionOf(next), bodyHalfExtents(facingOf(start))))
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

constexpr bool planSingleTurn(const Map &map, RouteNode from, RouteNode to, Path &path)
{
    path.count = 0;
    if (!validNode(from) || !validNode(to)) return false;
    const Facing entryFacing = facingOf(from), exitFacing = facingOf(to);
    const Point entryHalf = bodyHalfExtents(entryFacing), exitHalf = bodyHalfExtents(exitFacing);
    const bool horizontalFirst = directionOf(entryFacing).x != 0;
    if (horizontalFirst == (directionOf(exitFacing).x != 0)) return false;

    const Point start = routePositionOf(from), goal = routePositionOf(to);
    const Point nominalCorner = horizontalFirst ? Point{goal.x, start.y} : Point{start.x, goal.y};
    int bestTrim = 2 * MAX_LATERAL_TRIM_MM + 1;
    for (int x = 0; x < ROUTE_X.count; ++x)
    {
        const int offsetX = ROUTE_X.values[x] - nominalCorner.x;
        const int trimX = offsetX < 0 ? -offsetX : offsetX;
        if (trimX > MAX_LATERAL_TRIM_MM) continue;
        for (int y = 0; y < ROUTE_Y.count; ++y)
        {
            const int offsetY = ROUTE_Y.values[y] - nominalCorner.y;
            const int trimY = offsetY < 0 ? -offsetY : offsetY;
            if (trimY > MAX_LATERAL_TRIM_MM || trimX + trimY >= bestTrim) continue;

            const RouteNode entry = routeNodeAt(x, y, entryFacing), exit = routeNodeAt(x, y, exitFacing);
            if ((from != entry && !travelAllowed(travelBetween(from, entry))) ||
                (exit != to && !travelAllowed(travelBetween(exit, to)))) continue;
            const Point corner = routePositionOf(entry);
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

constexpr bool qrApproachClear(const Map &map, Point from, Point to)
{
    const Point half = bodyHalfExtents(START_FACING);
    if (map.sweptTranslationClear(from, to, half)) return true;
    if (from.x == to.x || from.y == to.y || !validCell(cellContaining(from)) || !validCell(cellContaining(to)))
        return false;

    // 沿同一条斜线分段检查，以免把整段外侧未经过的区域计入扫掠范围。
    const int distance = from.y < to.y ? to.y - from.y : from.y - to.y;
    const int pieces = (distance + CELL_MM - 1) / CELL_MM;
    for (int i = 0; i < pieces; ++i)
    {
        const int x0 = from.x * (pieces - i) + to.x * i, x1 = x0 + to.x - from.x;
        const int y0 = from.y * (pieces - i) + to.y * i, y1 = y0 + to.y - from.y;
        const Point lower{(x0 < x1 ? x0 : x1) / pieces, (y0 < y1 ? y0 : y1) / pieces};
        const Point upper{((x0 > x1 ? x0 : x1) + pieces - 1) / pieces,
                          ((y0 > y1 ? y0 : y1) + pieces - 1) / pieces};
        if (!map.sweptTranslationClear(lower, upper, half)) return false;
    }
    return true;
}

constexpr bool chooseQrLane(const Map &map, Point parking, Point &departure, int preferredTrimMm = 0)
{
    if (QR_STOP.facing != START_FACING) return false;
    const Point qr = QR_STOP.position;
    const auto tryLane = [&](int x) {
        const Point candidate{x, parking.y};
        if (x > parking.x || !travelAllowed(travelBetween(candidate, qr, START_FACING)) ||
            !map.translationClearBetween(parking, candidate, bodyHalfExtents(START_FACING)) ||
            !qrApproachClear(map, candidate, qr)) return false;
        departure = candidate;
        return true;
    };

    // 出库先消除大部分横向距离，把预留的修正并入到二维码区的直行。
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

constexpr bool planMission(const Map &map, Cell start, Mission &mission, std::size_t singleTurnLeg = LEG_COUNT,
                           bool preferDirectQr = false, int preferredQrTrimMm = 0)
{
    if (start != START_1 && start != START_2) return false;
    const Cell handoff = parkingHandoff(start);
    if (!map.translationClear(start, handoff, bodyHalfExtents(START_FACING))) return false;
    const RouteNode origin = nodeAt(handoff, START_FACING);
    mission.departure = positionOf(handoff);
    mission.directQrApproach = preferDirectQr &&
        chooseQrLane(map, positionOf(start), mission.departure, preferredQrTrimMm);
    RouteNode current = origin;
    for (std::size_t i = 0; i < WORK_STOP_COUNT; ++i)
    {
        const Stop &stop = WORK_STOPS[i];
        if (!map.turnClearAt(stop.position)) return false;
        const RouteNode goal = nodeAtPosition(stop.position, stop.facing);
        Path &path = mission.legs[i];
        if (i == 0 && mission.directQrApproach)
        {
            path.nodes[0] = goal;
            path.count = 1;
        }
        else if (i == singleTurnLeg ? !planSingleTurn(map, current, goal, path) : !plan(map, current, goal, path))
            return false;
        current = goal;
    }
    return plan(map, current, origin, mission.legs[WORK_STOP_COUNT]);
}
}
