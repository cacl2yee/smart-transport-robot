#include "GridChassisTest/Planner.h"
#include "GridChassisTest/Heading.h"
#include "GridRobot/Route.h"

using namespace GridChassisTest;

constexpr bool uniqueCellNumbers()
{
    for (Cell id = 1; id <= CELL_COUNT; ++id)
        if (cellContaining(centerOf(id)) != id || cellAt(columnOf(id), rowOf(id)) != id) return false;
    return cellAt(-1, 0) == NO_CELL && cellAt(SIDE, 0) == NO_CELL &&
           cellContaining({FIELD_MM, FIELD_MM}) == NO_CELL;
}
static_assert(uniqueCellNumbers(), "All 1600 cells have unique, reversible numbers");
static_assert(OBSTACLE_SLOT_COUNT == 25 && OBSTACLE_SLOT_MM == 480 && OBSTACLE_DIAMETER_MM == 240,
              "Obstacle placement covers the field with half-cell diameter circles");
constexpr bool allObstacleSlotsMapToFineGrid()
{
    std::array<bool, CELL_COUNT> seen{};
    for (ObstacleId id = 1; id <= OBSTACLE_SLOT_COUNT; ++id)
    {
        const Cell cell = obstacleCenterCell(id);
        if (!validCell(cell) || seen[cell - 1]) return false;
        seen[cell - 1] = true;
    }
    return obstacleCenterCell(0) == NO_CELL && obstacleCenterCell(26) == NO_CELL &&
           obstacleCenterCell(1) == 165 && obstacleCenterCell(14) == 829 &&
           obstacleCenterCell(18) == 1141 && obstacleCenterCell(25) == 1477;
}
static_assert(allObstacleSlotsMapToFineGrid(), "All obstacle IDs map to distinct fine-grid centers with consistent boundary rules");
static_assert(START_1 == 1518 && START_2 == 118, "Both start zones use the same cell numbering");
static_assert(parkingHandoff(START_1) == 1516 && parkingHandoff(START_2) == 116,
              "Short parking shifts connect the original start cells to the inner lane");

constexpr Mission demonstration(Cell start)
{
    Mission mission;
    return planMission(DEMO_MAP, start, mission) ? mission : Mission{};
}

constexpr bool safeMission(const Mission &mission, Cell start, const Map &map = DEMO_MAP)
{
    const Cell handoff = parkingHandoff(start);
    if (!map.translationClear(start, handoff) || !map.translationClear(handoff, start)) return false;
    const RouteNode origin = nodeAt(handoff, START_FACING);
    RouteNode at = origin;
    for (std::size_t leg = 0; leg < LEG_COUNT; ++leg)
    {
        const Path &path = mission.legs[leg];
        const RouteNode goal = leg < WORK_STOP_COUNT ? nodeAt(WORK_STOPS[leg].cell, WORK_STOPS[leg].facing) : origin;
        if (path.count < 2 || path.nodes[0] != at || path.nodes[path.count - 1] != goal) return false;
        if (leg < WORK_STOP_COUNT && !map.turnClear(cellOf(goal))) return false;
        for (std::size_t i = 1; i < path.count; ++i)
        {
            const RouteNode from = path.nodes[i - 1], to = path.nodes[i];
            const Cell a = cellOf(from), b = cellOf(to);
            if (a == b)
            {
                const int turn = (int(facingOf(to)) - int(facingOf(from)) + 4) % 4;
                if ((turn != 1 && turn != 3) || !map.turnClear(a)) return false;
            }
            else
            {
                const int forward = forwardDistance(from, to);
                if ((forward != CELL_MM && forward != -CELL_MM) || !map.translationClear(a, b)) return false;
            }
        }
        for (std::size_t i = 0; i + 1 < path.count;)
        {
            const std::size_t end = endOfStraight(path, i);
            if (end == i)
            {
                if (cellOf(path.nodes[i]) != cellOf(path.nodes[i + 1])) return false;
                ++i;
                continue;
            }
            if (forwardDistance(path.nodes[i], path.nodes[end]) == 0 ||
                !map.translationClear(cellOf(path.nodes[i]), cellOf(path.nodes[end]))) return false;
            i = end;
        }
        at = goal;
    }
    return at == origin;
}

constexpr Mission START_1_DEMO = demonstration(START_1);
constexpr Mission START_2_DEMO = demonstration(START_2);
static_assert(safeMission(START_1_DEMO, START_1) && safeMission(START_2_DEMO, START_2),
              "Both missions must use only clear longitudinal travel and in-place turns between the parking shifts");

constexpr bool completesBothRounds(const Mission &mission, Cell start)
{
    const Cell expected[] = {QR_STOP.cell, RAW_STOP.cell, COARSE_STOP.cell, TEMPORARY_STOP.cell,
                             RAW_STOP.cell, COARSE_STOP.cell, TEMPORARY_STOP.cell, parkingHandoff(start)};
    if (mission.legs.size() != sizeof(expected) / sizeof(expected[0])) return false;
    for (std::size_t i = 0; i < mission.legs.size(); ++i)
    {
        const Path &path = mission.legs[i];
        if (path.count < 2 || cellOf(path.nodes[path.count - 1]) != expected[i]) return false;
    }
    return true;
}
static_assert(completesBothRounds(START_1_DEMO, START_1) && completesBothRounds(START_2_DEMO, START_2),
              "One QR visit, two raw/coarse/temporary rounds and return only after round two");

constexpr bool gridRobotMission(uint8_t zone)
{
    Mission mission;
    const Cell start = GridRobot::parkingCell(zone);
    return GridRobot::planMission(zone, mission) && safeMission(mission, start, GridRobot::MAP) &&
           completesBothRounds(mission, start);
}
static_assert(gridRobotMission(1) && gridRobotMission(2),
              "The full robot must be able to plan both rounds with its QR and raw work motions checked");
static_assert(GridRobot::parkingCell(0) == NO_CELL, "The full robot must require a selected parking zone");

constexpr bool gridRobotLocalMovementClearance()
{
    const Point raw = centerOf(RAW_STOP.cell);
    const auto blockedQr = makeObstacles(std::array<ObstacleId, 1>{15});
    return GridRobot::workMovementsClear(GridRobot::MAP) &&
           !GridRobot::workMovementsClear({blockedQr.data(), blockedQr.size()}) &&
           !GridRobot::MAP.translationClearBetween(raw, {raw.x, raw.y + 100}) &&
           !DEMO_MAP.translationClearBetween({1200, 1200}, {1200, 1200});
}
static_assert(gridRobotLocalMovementClearance(), "Scanning and raw approach must fit the grid work sites");

constexpr bool obstacleForcesDetour()
{
    const Cell raw = RAW_STOP.cell, coarse = COARSE_STOP.cell;
    Path direct;
    const auto from = nodeAt(raw, RAW_STOP.facing), target = nodeAt(coarse, COARSE_STOP.facing);
    if (!plan(Map{}, from, target, direct)) return false;
    const auto translationSteps = [](const Path &p) constexpr {
        std::size_t count = 0;
        for (std::size_t i = 1; i < p.count; ++i) if (cellOf(p.nodes[i]) != cellOf(p.nodes[i - 1])) ++count;
        return count;
    };
    return Map{}.translationClear(raw, coarse) && !DEMO_MAP.translationClear(raw, coarse) &&
        translationSteps(direct) == 28 && translationSteps(START_1_DEMO.legs[2]) == 54;
}
static_assert(obstacleForcesDetour(), "Raw to coarse must route around the obstacle rather than cross it");

constexpr bool refusesBlockedMissions()
{
    Mission mission;
    const Cell handoff = parkingHandoff(START_1);
    const Obstacle parkingObstacle[] = {{{1970, 2250}, 25}};
    const Map blockedParking{parkingObstacle, 1};
    if (!blockedParking.translationClear(START_1, START_1) || blockedParking.translationClear(START_1, handoff) ||
        planMission(blockedParking, START_1, mission)) return false;

    Path path = START_1_DEMO.legs[0];
    const auto parkedNorth = nodeAt(START_1, Facing::North);
    const auto handoffNorth = nodeAt(handoff, Facing::North);
    // The old parking column allows the dedicated side shift, but the road planner must reject it.
    if (!DEMO_MAP.translationClear(START_1, handoff) || DEMO_MAP.turnClear(START_1) ||
        plan(DEMO_MAP, parkedNorth, handoffNorth, path) || path.count != 0) return false;

    // Test a disconnected map with clear endpoints, then test an invalid endpoint.
    const Obstacle barrier[] = {{{1200, 1200}, 1100}};
    const Map disconnected{barrier, 1};
    const Cell farCorner = cellContaining({150, 150});
    if (!disconnected.translationClear(START_1, START_1) || !disconnected.translationClear(farCorner, farCorner) ||
        plan(disconnected, parkedNorth, nodeAt(farCorner, Facing::North), path) || path.count != 0) return false;
    if (plan(DEMO_MAP, 0, handoffNorth, path) || path.count != 0) return false;
    return plan(DEMO_MAP, parkedNorth, parkedNorth, path) && path.count == 1 && path.nodes[0] == parkedNorth;
}
static_assert(refusesBlockedMissions(), "Reject blocked parking, disallowed sideways travel and disconnected routes before motion");

constexpr bool headingWrapAndFreshness()
{
    HeadingReference heading;
    if (heading.fresh(0, 300)) return false;
    heading.sample(32700, UINT32_MAX - 20);
    heading.align(90 * RADIANS_PER_DEGREE);
    heading.sample(-32700, 20); // Forward across the sensor's +180/-180 seam.
    const float degrees = heading.mapYaw(1) / RADIANS_PER_DEGREE;
    if (degrees < 90.7f || degrees > 90.8f || heading.sequence() != 2 ||
        !heading.fresh(320, 300) || heading.fresh(321, 300)) return false;
    const double error = shortestAngle((-179.0 - 179.0) * PI_RAD / 180.0);
    return error > 1.99 * PI_RAD / 180.0 && error < 2.01 * PI_RAD / 180.0;
}
static_assert(headingWrapAndFreshness(), "IMU heading must unwrap, preserve the shortest turn, and time out across millis rollover");

constexpr bool headingNeedsFreshStoppedFrames()
{
    HeadingArrival arrival;
    constexpr float tolerance = 0.3f * RADIANS_PER_DEGREE;
    arrival.reset(10); // Last sample taken while the wheels were still turning.
    if (arrival.observe(0, 10, 100, tolerance, 3, 0) != HeadingResult::Waiting ||
        arrival.observe(0, 11, 110, tolerance, 3, 0) != HeadingResult::Waiting ||
        arrival.observe(0, 11, 120, tolerance, 3, 0) != HeadingResult::Waiting ||
        arrival.observe(2 * tolerance, 12, 130, tolerance, 3, 0) != HeadingResult::Correct) return false;
    arrival.reset(13);
    return arrival.observe(0, 13, 140, tolerance, 3, 0) == HeadingResult::Waiting &&
           arrival.observe(0, 14, 150, tolerance, 3, 0) == HeadingResult::Waiting &&
           arrival.observe(0, 15, 160, tolerance, 3, 0) == HeadingResult::Waiting &&
           arrival.observe(-tolerance, 16, 170, tolerance, 3, 0) == HeadingResult::Reached;
}
static_assert(headingNeedsFreshStoppedFrames(), "Work dwell must wait for three distinct in-tolerance frames after the wheels stop");
