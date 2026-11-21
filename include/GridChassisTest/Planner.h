#pragma once

#include "Map.h"

namespace GridChassisTest
{
using RouteNode = uint16_t;
constexpr int FACING_COUNT = 4;
constexpr std::size_t ROUTE_NODE_COUNT = CELL_COUNT * FACING_COUNT;
static_assert(ROUTE_NODE_COUNT <= UINT16_MAX, "Invalid grid and heading count");

constexpr RouteNode nodeAt(Cell cell, Facing facing)
{
    return validCell(cell) && static_cast<int>(facing) < FACING_COUNT
        ? static_cast<RouteNode>((cell - 1) * FACING_COUNT + static_cast<int>(facing) + 1) : 0;
}
constexpr Cell cellOf(RouteNode node) { return (node - 1) / FACING_COUNT + 1; }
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
};

constexpr int forwardDistance(RouteNode from, RouteNode to)
{
    if (facingOf(from) != facingOf(to)) return 0;
    const Point a = positionOf(cellOf(from)), b = positionOf(cellOf(to));
    const Point direction = directionOf(facingOf(from));
    const int dx = b.x - a.x, dy = b.y - a.y;
    if (dx * direction.y != dy * direction.x) return 0;
    return dx * direction.x + dy * direction.y;
}

// 用格号和车头朝向做 BFS。平移只沿当前航向，转向在当前格完成。
constexpr bool plan(const Map &map, RouteNode from, RouteNode to, Path &path)
{
    path.count = 0;
    if (!validNode(from) || !validNode(to) || !map.translationClear(cellOf(from), cellOf(from)) ||
        !map.translationClear(cellOf(to), cellOf(to))) return false;

    std::array<RouteNode, ROUTE_NODE_COUNT + 1> parent{};
    std::array<RouteNode, ROUTE_NODE_COUNT> queue{};
    std::size_t first = 0, count = 1;
    parent[from] = from;
    queue[0] = from;
    while (first < count && parent[to] == 0)
    {
        const RouteNode current = queue[first++];
        const Cell cell = cellOf(current);
        const Facing facing = facingOf(current);
        const Point direction = directionOf(facing);
        const int column = columnOf(cell), row = rowOf(cell);
        const Cell adjacent[] = {cellAt(column + direction.x, row + direction.y),
                                 cellAt(column - direction.x, row - direction.y)};
        for (Cell other : adjacent)
        {
            const RouteNode next = nodeAt(other, facing);
            if (next == 0 || parent[next] != 0 || !map.translationClear(cell, other)) continue;
            parent[next] = current;
            queue[count++] = next;
        }
        if (map.turnClear(cell))
        {
            for (int offset : {1, 3})
            {
                const RouteNode next = nodeAt(cell, static_cast<Facing>((static_cast<int>(facing) + offset) % FACING_COUNT));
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
    path.count = length;
    return true;
}

constexpr bool planMission(const Map &map, Cell start, Mission &mission)
{
    if (start != START_1 && start != START_2) return false;
    const Cell handoff = parkingHandoff(start);
    if (!map.translationClear(start, handoff)) return false;
    const RouteNode origin = nodeAt(handoff, START_FACING);
    RouteNode current = origin;
    for (std::size_t i = 0; i < WORK_STOP_COUNT; ++i)
    {
        const Stop &stop = WORK_STOPS[i];
        if (!map.turnClear(stop.cell)) return false;
        const RouteNode goal = nodeAt(stop.cell, stop.facing);
        if (!plan(map, current, goal, mission.legs[i])) return false;
        current = goal;
    }
    return plan(map, current, origin, mission.legs[WORK_STOP_COUNT]);
}
}
