#include "GridChassisTest/Planner.h"
#include "GridChassisTest/Heading.h"
#include "GridChassisTest/ScreenInput.h"
#include "GridRobot/Route.h"

using namespace GridChassisTest;

constexpr Cell START_1 = cellContaining(ZONE_1_LAYOUT.parking);
constexpr Cell START_2 = cellContaining(ZONE_2_LAYOUT.parking);
constexpr auto &QR_STOP = ZONE_1_LAYOUT.workStops[0];
constexpr auto &RAW_STOP = ZONE_1_LAYOUT.workStops[1];
constexpr auto &TEMPORARY_STOP = ZONE_1_LAYOUT.workStops[2];
constexpr auto &COARSE_STOP = ZONE_1_LAYOUT.workStops[3];

constexpr bool newWorkOrder(const MapLayout &layout, const MapPositions &positions)
{
    const auto &stops = layout.workStops;
    for (std::size_t first : {std::size_t{1}, GridRobot::SECOND_RAW_LEG})
    {
        if (stops[first].cell != cellContaining(positions.raw) ||
            stops[first + 1].cell != cellContaining(positions.temporary) ||
            stops[first + 2].cell != cellContaining(positions.coarse)) return false;
    }
    return true;
}
static_assert(newWorkOrder(ZONE_1_LAYOUT, Zone1Map::POSITIONS) &&
              newWorkOrder(ZONE_2_LAYOUT, Zone2Map::POSITIONS),
              "Each round visits raw, temporary, then coarse in both start zones");

constexpr bool uniqueCellNumbers()
{
    for (Cell id = 1; id <= CELL_COUNT; ++id)
        if (cellContaining(centerOf(id)) != id || cellContaining(ZONE_1_LAYOUT.positionOf(id)) != id ||
            cellContaining(ZONE_2_LAYOUT.positionOf(id)) != id ||
            cellAt(columnOf(id), rowOf(id)) != id) return false;
    return cellAt(-1, 0) == NO_CELL && cellAt(SIDE, 0) == NO_CELL &&
           cellContaining({FIELD_MM, FIELD_MM}) == NO_CELL;
}
static_assert(SIDE == 75 && CELL_MM == 32 && CELL_COUNT == 5625 && uniqueCellNumbers(),
              "All 5625 cells have unique, reversible numbers on the 32mm grid");
static_assert(OBSTACLE_SLOT_COUNT == 25 && OBSTACLE_SLOT_MM == 480 && OBSTACLE_DIAMETER_MM == 48 &&
              OBSTACLE_RADIUS_MM == 24, "Obstacle circles have a diameter of 10% of each placement cell");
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
           obstacleCenterCell(1) == 533 && obstacleCenterCell(14) == 2828 &&
           obstacleCenterCell(18) == 3938 && obstacleCenterCell(25) == 5093;
}
static_assert(allObstacleSlotsMapToFineGrid(), "All obstacle IDs map to distinct fine-grid centers with consistent boundary rules");
static_assert(validCell(START_1) && validCell(START_2) && START_1 != START_2,
              "Both calibrated start zones have distinct grid cells");
static_assert(ZONE_1_LAYOUT.parking.x - ZONE_1_LAYOUT.handoff.x == 120 &&
              ZONE_2_LAYOUT.parking.x - ZONE_2_LAYOUT.handoff.x == 120 &&
              ZONE_1_LAYOUT.parking.y == ZONE_1_LAYOUT.handoff.y &&
              ZONE_2_LAYOUT.parking.y == ZONE_2_LAYOUT.handoff.y,
              "Each 120mm parking shift preserves its own calibrated Y coordinate");

constexpr bool parkingOverhangKeepsObstacleChecks()
{
    const Point half = bodyHalfExtents(START_FACING);
    const Point parking{2250, half.y - 30};
    const Point handoff = shiftedParkingPosition(parking);
    const Box bounds = parkingFieldBounds(parking);
    const Map map;
    const Obstacle obstacle{{handoff.x, handoff.y}, 24};
    const Map blocked{&obstacle, 1};
    const Point outside{handoff.x, handoff.y - 1};
    return !map.sweptTranslationClear(parking, handoff, half) &&
           map.sweptTranslationClear(parking, handoff, half, bounds) &&
           !blocked.sweptTranslationClear(parking, handoff, half, bounds) &&
           !map.sweptTranslationClear(handoff, outside, half, bounds) && !map.turnClearAt(handoff);
}
static_assert(parkingOverhangKeepsObstacleChecks(), "Parking permits only its calibrated overhang and retains obstacle and rotation checks");

constexpr bool rectangularBodyFollowsHeading()
{
    const Map map;
    const Point nearSouth{500, BODY_HALF_WIDTH_MM};
    const Point nearWest{BODY_HALF_WIDTH_MM, 500};
    const Point east = bodyHalfExtents(Facing::East), north = bodyHalfExtents(Facing::North);
    const int cornerRadius = TURN_RADIUS_TENTH_MM - CLEARANCE_MM * 10;
    const int cornerSquared = square(BODY_LENGTH_MM * 5) + square(BODY_WIDTH_MM * 5);
    return map.sweptTranslationClear(nearSouth, nearSouth, east) &&
           !map.sweptTranslationClear(nearSouth, nearSouth, north) &&
           map.sweptTranslationClear(nearWest, nearWest, north) &&
           !map.sweptTranslationClear(nearWest, nearWest, east) &&
           square(cornerRadius) >= cornerSquared && square(cornerRadius - 1) < cornerSquared;
}
static_assert(rectangularBodyFollowsHeading(), "Translation swaps the rectangular footprint with heading, and turns cover its corners");

constexpr bool lateralTrimUsesBoundedTravel()
{
    const Point start{1168, 1230}, goal{1230, 1245};
    const Obstacle obstacle{{1200, 1235}, 24};
    const Map blocked{&obstacle, 1};
    return travelAllowed({62, 15}) && travelAllowed({-62, -15}) &&
           !travelAllowed({59, 15}) && !travelAllowed({500, 33}) && !travelAllowed({0, 15}) &&
           Map{}.sweptTranslationClear(start, goal) && !blocked.sweptTranslationClear(start, goal);
}
static_assert(lateralTrimUsesBoundedTravel(), "Lateral corrections must respect distance and clearance limits");

static_assert(static_cast<int>(120 * parkingLongitudinalRatio(30.0) + 0.5) == 208 &&
              static_cast<int>(120 * parkingLongitudinalRatio(45.0) + 0.5) == 120 &&
              static_cast<int>(120 * parkingLongitudinalRatio(60.0) + 0.5) == 69,
              "Departure angle is measured from the longitudinal direction");

constexpr bool qrEntryPrefersAlignedLane()
{
    const Point parking = ZONE_1_LAYOUT.parking;
    const Point aligned = parkingDepartureAt(parking, QR_STOP.position.x);
    const Point preferred = parkingDepartureAt(parking, QR_STOP.position.x + 20);
    Point departure{};
    if (!chooseQrLane(Map{}, parking, departure) || departure.x != aligned.x || departure.y != aligned.y) return false;
    return chooseQrLane(Map{}, parking, departure, 20) &&
           departure.x == preferred.x && departure.y == preferred.y;
}
static_assert(qrEntryPrefersAlignedLane(), "QR entry keeps the departure column at the configured angle");

constexpr bool parkingDiagonalChecksSweptFootprint()
{
    const Point parking{2250, 2250}, departure{2030, 2030};
    const Point half = bodyHalfExtents(START_FACING);
    const Obstacle edge{{departure.x - half.x - 20, parking.y}, OBSTACLE_RADIUS_MM};
    const Map restricted{&edge, 1};
    if (restricted.sweptTranslationClear(parking, departure, half) ||
        !parkingApproachClear(restricted, parking, departure, parkingFieldBounds(parking)))
        return false;

    const Obstacle onDiagonal{{departure.x, departure.y - half.y + OBSTACLE_RADIUS_MM}, OBSTACLE_RADIUS_MM};
    return !parkingApproachClear({&onDiagonal, 1}, parking, departure, parkingFieldBounds(parking));
}
static_assert(parkingDiagonalChecksSweptFootprint(), "Parking diagonal checks the swept footprint against obstacles");

constexpr bool singleTurnPath(const Path &path, const RouteGrid &grid = ZONE_1_GRID)
{
    return path.count == 4 && travelAllowed(travelBetween(path.nodes[0], path.nodes[1], grid)) &&
           routeLocationOf(path.nodes[1]) == routeLocationOf(path.nodes[2]) &&
           facingOf(path.nodes[1]) != facingOf(path.nodes[2]) &&
           travelAllowed(travelBetween(path.nodes[2], path.nodes[3], grid));
}

constexpr bool secondRawLegCanTrimAroundCorner()
{
    const auto from = nodeAtPosition(TEMPORARY_STOP.position, TEMPORARY_STOP.facing);
    const auto to = nodeAtPosition(RAW_STOP.position, RAW_STOP.facing);
    const Point corner{TEMPORARY_STOP.position.x, RAW_STOP.position.y};
    const Obstacle edge{{corner.x - TURN_RADIUS_MM - OBSTACLE_RADIUS_MM + 2, corner.y}, OBSTACLE_RADIUS_MM};
    const Map restricted{&edge, 1};
    Path path;
    if (restricted.turnClearAt(corner) || !planSingleTurn(restricted, from, to, path) ||
        !singleTurnPath(path) || travelBetween(path.nodes[2], to).leftMm == 0) return false;
    const auto aligned = nodeAtPosition(corner, TEMPORARY_STOP.facing);
    if (!planSingleTurn(Map{}, aligned, to, path) || path.count != 3 ||
        routeLocationOf(path.nodes[0]) != routeLocationOf(path.nodes[1])) return false;
    const auto blocked = makeObstacles(std::array<ObstacleId, 1>{16});
    return !planSingleTurn({blocked.data(), blocked.size()}, from, to, path) && path.count == 0;
}
static_assert(secondRawLegCanTrimAroundCorner(), "Use lateral correction to retain one turn, and reject a blocked one-turn route");

constexpr Mission demonstration(const RouteGrid &grid)
{
    Mission mission;
    return planMission(DEMO_MAP, grid, mission) ? mission : Mission{};
}

constexpr bool safeMission(const Mission &mission, const RouteGrid &grid, const Map &map = DEMO_MAP)
{
    const auto &stops = grid.layout.workStops;
    const Point parking = grid.layout.parking;
    const Point lane = grid.layout.handoff;
    const Box parkingBounds = parkingFieldBounds(parking);
    const Point parkingHalf = bodyHalfExtents(START_FACING);
    const Point expectedDeparture = parkingDepartureAt(parking, mission.departure.x);
    if (mission.departure.x >= parking.x || mission.departure.y != expectedDeparture.y ||
        !parkingApproachClear(map, parking, mission.departure, parkingBounds) ||
        !map.sweptTranslationClear(lane, parking, parkingHalf, parkingBounds))
        return false;
    const RouteNode origin = nodeAtPosition(lane, START_FACING, grid);
    RouteNode at = nodeAtPosition(mission.departure, START_FACING, grid);
    std::size_t firstLeg = 0;
    if (mission.directQrApproach)
    {
        const auto &qrStop = stops[0];
        at = nodeAtPosition(qrStop.position, qrStop.facing, grid);
        const Path &qr = mission.legs[0];
        if (qr.count != 1 || qr.nodes[0] != at || !map.turnClearAt(qrStop.position) ||
            !travelAllowed(travelBetween(mission.departure, qrStop.position, START_FACING)) ||
            !parkingApproachClear(map, mission.departure, qrStop.position, parkingBounds)) return false;
        firstLeg = 1;
    }
    for (std::size_t leg = firstLeg; leg < LEG_COUNT; ++leg)
    {
        const Path &path = mission.legs[leg];
        const RouteNode goal = leg < WORK_STOP_COUNT
            ? nodeAtPosition(stops[leg].position, stops[leg].facing, grid) : origin;
        if (path.count < 2 || path.nodes[0] != at || path.nodes[path.count - 1] != goal) return false;
        if (leg < WORK_STOP_COUNT && !map.turnClearAt(routePositionOf(goal, grid))) return false;
        for (std::size_t i = 1; i < path.count; ++i)
        {
            const RouteNode from = path.nodes[i - 1], to = path.nodes[i];
            const Point a = routePositionOf(from, grid), b = routePositionOf(to, grid);
            if (routeLocationOf(from) == routeLocationOf(to))
            {
                const int turn = (int(facingOf(to)) - int(facingOf(from)) + 4) % 4;
                if ((turn != 1 && turn != 3) || !map.turnClearAt(a)) return false;
            }
            else
            {
                const auto travel = travelBetween(from, to, grid);
                const auto facing = facingOf(from);
                const bool inParkingLane = (leg == 0 || leg == WORK_STOP_COUNT) &&
                    facing == START_FACING && a.x == lane.x && b.x == lane.x;
                if (!travelAllowed(travel) || !map.sweptTranslationClear(a, b, bodyHalfExtents(facing),
                        inParkingLane ? parkingBounds : FIELD_BOUNDS)) return false;
                if (i + 1 < path.count && travel.leftMm == 0)
                {
                    const int next = forwardDistance(to, path.nodes[i + 1], grid);
                    if (next != 0 && (travel.forwardMm > 0) == (next > 0)) return false;
                }
            }
        }
        at = goal;
    }
    return at == origin;
}

constexpr Mission START_1_DEMO = demonstration(ZONE_1_GRID);
constexpr Mission START_2_DEMO = demonstration(ZONE_2_GRID);
static_assert(safeMission(START_1_DEMO, ZONE_1_GRID) && safeMission(START_2_DEMO, ZONE_2_GRID),
              "Both missions must use clear travel within lateral limits and in-place turns between parking shifts");

constexpr bool completesBothRounds(const Mission &mission, const RouteGrid &grid)
{
    for (std::size_t i = 0; i < mission.legs.size(); ++i)
    {
        const Path &path = mission.legs[i];
        if (path.count == 0) return false;
        const auto target = routePositionOf(path.nodes[path.count - 1], grid);
        const auto expected = i < WORK_STOP_COUNT ? grid.layout.workStops[i].position : grid.layout.handoff;
        if (target.x != expected.x || target.y != expected.y) return false;
    }
    return true;
}
static_assert(completesBothRounds(START_1_DEMO, ZONE_1_GRID) && completesBothRounds(START_2_DEMO, ZONE_2_GRID),
              "One QR visit, two raw/temporary/coarse rounds and return only after round two");

template<std::size_t N>
constexpr ScreenInput::Event feedScreen(ScreenInput &input, const char (&bytes)[N])
{
    using Event = ScreenInput::Event;
    Event result = Event::None;
    for (std::size_t i = 0; i + 1 < N; ++i)
    {
        const auto event = input.read(bytes[i]);
        if (event != Event::None) result = event;
    }
    return result;
}

constexpr bool screenProtocol()
{
    using Event = ScreenInput::Event;
    ScreenInput input;
    if (input.obstaclesReceived() || feedScreen(input, "\r\n\r") != Event::None) return false;
    if (feedScreen(input, "\rOBS:") != Event::None || input.obstaclesReceived() ||
        feedScreen(input, "0\r\n") != Event::Obstacles || !input.obstaclesReceived() || input.mask() != 0) return false;
    if (feedScreen(input, "SEL:1") != Event::Zone1 ||
        feedScreen(input, "\rSEL:\x02\x00\x00\x00\r\n") != Event::Zone2) return false;
    if (feedScreen(input, "SEL:3") != Event::Showcase ||
        feedScreen(input, "\rSEL:\x03\x00\x00\x00\r\n") != Event::Showcase ||
        feedScreen(input, "SEL:4\r\n") != Event::None || input.mask() != 0) return false;
    if (feedScreen(input, "\x01\xff\xff\xff" "e\x03\x02\x00\xff\xff\xff" "SEL:1") != Event::Zone1 ||
        feedScreen(input, "SEL:\x00\x02\x00\x00") != Event::Zone2) return false;
    if (feedScreen(input, "\rOBS:33554431\r\n") != Event::Obstacles || input.mask() != MAX_OBSTACLE_MASK) return false;
    if (feedScreen(input, "\rOBS:33554432\r\n") != Event::InvalidObstacles ||
        feedScreen(input, "\rOBS:42949672960\r\n") != Event::InvalidObstacles ||
        feedScreen(input, "\rOBS:12x\r\n") != Event::InvalidObstacles ||
        feedScreen(input, "\rOBS:-1\r\n") != Event::InvalidObstacles ||
        feedScreen(input, "\rOBS:1\n2\r\n") != Event::InvalidObstacles ||
        feedScreen(input, "\rOBS:1\x00\r\n") != Event::InvalidObstacles ||
        feedScreen(input, "\rOBS:\r\n") != Event::InvalidObstacles || input.mask() != MAX_OBSTACLE_MASK) return false;
    return feedScreen(input, "\rOBS:0000000000\r\n") == Event::Obstacles &&
           input.obstaclesReceived() && input.mask() == 0;
}
static_assert(screenProtocol(), "TJC must distinguish an empty obstacle table, malformed frames and both SEL encodings");

constexpr bool screenMaskMapsEverySlot()
{
    const auto all = obstaclesFromMask(MAX_OBSTACLE_MASK);
    if (all.count != 25 || obstaclesFromMask(0).count != 0) return false;
    for (ObstacleId slot = 1; slot <= OBSTACLE_SLOT_COUNT; ++slot)
    {
        const auto single = obstaclesFromMask(ObstacleMask{1} << (slot - 1));
        const auto center = all.entries[slot - 1].center;
        if (single.count != 1 || single.entries[0].center.x != center.x || single.entries[0].center.y != center.y ||
            center.x != 480 * ((slot - 1) % 5) + 240 || center.y != 480 * ((slot - 1) / 5) + 240 ||
            all.entries[slot - 1].radius != OBSTACLE_RADIUS_MM) return false;
    }
    return true;
}
static_assert(screenMaskMapsEverySlot(), "All 25 mask bits must map to the matching obstacle centers");

constexpr bool gridRobotMission(uint8_t zone)
{
    Mission mission;
    ScreenInput input;
    if (feedScreen(input, "\rOBS:135168\r\n") != ScreenInput::Event::Obstacles) return false;
    const auto obstacles = obstaclesFromMask(input.mask());
    const auto map = obstacles.map();
    const auto &grid = *routeGridForZone(zone);
    const auto &stops = grid.layout.workStops;
    return obstacles.count == 2 &&
           GridRobot::planMission(map, grid, mission) && safeMission(mission, grid, map) &&
           mission.directQrApproach && mission.departure.x == stops[0].position.x + GridRobot::QR_APPROACH_LATERAL_TRIM_MM &&
           completesBothRounds(mission, grid);
}
static_assert(gridRobotMission(1) && gridRobotMission(2),
              "The full robot must be able to plan both rounds with its QR and raw work motions checked");
static_assert(routeGridForZone(0) == nullptr && routeGridForZone(1) == &ZONE_1_GRID && routeGridForZone(2) == &ZONE_2_GRID,
              "The selected parking zone chooses its own map");

constexpr bool separateMapCoordinates()
{
    auto positions = Zone2Map::POSITIONS;
    positions.qr.y += 3;
    positions.raw.x += 2;
    positions.coarse.y += 4;
    positions.temporary.x += 5;
    const MapLayout layout(positions);
    const RouteGrid grid(layout);
    Mission mission;
    return GridRobot::planMission(Map{}, grid, mission) && safeMission(mission, grid, Map{}) &&
           completesBothRounds(mission, grid) && completesBothRounds(START_1_DEMO, ZONE_1_GRID) &&
           !completesBothRounds(START_1_DEMO, grid);
}
static_assert(separateMapCoordinates(), "A separately calibrated zone plans and reaches each of its precise coordinates");

constexpr bool zoneOneWithObstacles8And20()
{
    ScreenInput input;
    if (feedScreen(input, "\rOBS:524416\r\n") != ScreenInput::Event::Obstacles ||
        feedScreen(input, "SEL:1") != ScreenInput::Event::Zone1) return false;
    const auto table = obstaclesFromMask(input.mask());
    const auto map = table.map();
    Mission mission;
    return table.count == 2 && map.turnClear(COARSE_STOP.cell) &&
           GridRobot::planMission(map, ZONE_1_GRID, mission) &&
           !mission.directQrApproach &&
           safeMission(mission, ZONE_1_GRID, map) && completesBothRounds(mission, ZONE_1_GRID);
}
static_assert(zoneOneWithObstacles8And20(), "The reported screen settings must permit both rounds from zone one");

constexpr bool obstacleReplacementRecoversBlockedRoute()
{
    ScreenInput input;
    Mission mission;
    if (feedScreen(input, "\rOBS:33554431\r\n") != ScreenInput::Event::Obstacles) return false;
    const auto blocked = obstaclesFromMask(input.mask());
    if (planMission(blocked.map(), ZONE_1_GRID, mission) ||
        GridRobot::planMission(blocked.map(), ZONE_1_GRID, mission)) return false;
    if (feedScreen(input, "\rOBS:0\r\n") != ScreenInput::Event::Obstacles) return false;
    const auto clear = obstaclesFromMask(input.mask());
    return clear.count == 0 && clear.map().sweptTranslationClear(RAW_STOP.position, COARSE_STOP.position) &&
           GridRobot::planMission(clear.map(), ZONE_1_GRID, mission) && safeMission(mission, ZONE_1_GRID, clear.map());
}
static_assert(obstacleReplacementRecoversBlockedRoute(), "A new obstacle table must replace a blocked map before planning");

constexpr bool gridRobotLocalMovementClearance()
{
    const Point raw = RAW_STOP.position;
    const Point half = bodyHalfExtents(RAW_STOP.facing);
    const auto blockedQr = makeObstacles(std::array<ObstacleId, 1>{15});
    const Obstacle blockedRaw{{raw.x, raw.y + GridRobot::RAW_APPROACH_LIMIT_MM + half.y}, 1};
    return GridRobot::workMovementsClear(DEMO_MAP) &&
           !GridRobot::workMovementsClear({blockedQr.data(), blockedQr.size()}) &&
           !GridRobot::workMovementsClear({&blockedRaw, 1}) &&
           !DEMO_MAP.translationClearBetween(raw, {raw.x, FIELD_MM - half.y + 1}, half) &&
           !DEMO_MAP.translationClearBetween({1200, 1200}, {1200, 1200});
}
static_assert(gridRobotLocalMovementClearance(), "Scanning and raw approach must fit the grid work sites");

constexpr bool obstacleForcesDetour()
{
    const Point raw = RAW_STOP.position, coarse = COARSE_STOP.position;
    Path direct, detour;
    const auto from = nodeAtPosition(raw, RAW_STOP.facing), target = nodeAtPosition(coarse, COARSE_STOP.facing);
    if (!plan(Map{}, from, target, direct) || !plan(DEMO_MAP, from, target, detour)) return false;
    const auto travelMm = [](const Path &p) constexpr {
        int distance = 0;
        for (std::size_t i = 1; i < p.count; ++i)
        {
            const auto travel = travelBetween(p.nodes[i - 1], p.nodes[i]);
            distance += (travel.forwardMm < 0 ? -travel.forwardMm : travel.forwardMm) +
                        (travel.leftMm < 0 ? -travel.leftMm : travel.leftMm);
        }
        return distance;
    };
    return Map{}.sweptTranslationClear(raw, coarse) && !DEMO_MAP.sweptTranslationClear(raw, coarse) &&
        travelMm(detour) > travelMm(direct);
}
static_assert(obstacleForcesDetour(), "Raw to coarse must route around the obstacle rather than cross it");

constexpr bool refusesBlockedMissions()
{
    Mission mission;
    const Cell handoff = cellContaining(ZONE_1_LAYOUT.handoff);
    const Point half = bodyHalfExtents(START_FACING);
    const Point handoffPosition = ZONE_1_LAYOUT.handoff;
    const Obstacle parkingObstacle[] = {{{handoffPosition.x - half.x - 25, handoffPosition.y}, 25}};
    const Map blockedParking{parkingObstacle, 1};
    if (!blockedParking.translationClear(START_1, START_1, half) || blockedParking.translationClear(START_1, handoff, half) ||
        planMission(blockedParking, ZONE_1_GRID, mission)) return false;

    Path path = START_1_DEMO.legs[0];
    const auto parkedNorth = nodeAt(START_1, Facing::North);
    const auto handoffNorth = nodeAt(handoff, Facing::North);
    // The old parking column allows the dedicated side shift, but the road planner must reject it.
    if (!DEMO_MAP.translationClear(START_1, handoff, half) || DEMO_MAP.turnClear(START_1) ||
        plan(DEMO_MAP, parkedNorth, handoffNorth, path) || path.count != 0) return false;

    // Test a disconnected map with clear endpoints, then test an invalid endpoint.
    const Obstacle barrier[] = {{{1200, 1200}, 1100}};
    const Map disconnected{barrier, 1};
    const Cell farCorner = cellContaining({BODY_MAX_HALF_MM + CELL_MM, BODY_MAX_HALF_MM + CELL_MM});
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
    const double reverseError = shortestAngle((179.0 + 179.0) * PI_RAD / 180.0);
    return error > 1.99 * PI_RAD / 180.0 && error < 2.01 * PI_RAD / 180.0 &&
           reverseError < -1.99 * PI_RAD / 180.0 && reverseError > -2.01 * PI_RAD / 180.0;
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
