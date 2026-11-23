#pragma once

#include "Chassis.h"
#include "GridChassisTest/Heading.h"
#include "GridRobot/Route.h"

namespace GridRobot
{
enum class Progress { Moving, Arrived, Fault };

class Navigator
{
public:
    explicit Navigator(Chassis &chassis) : chassis_(chassis) {}

    bool prepare(const GridChassisTest::Map &map, GridChassisTest::Cell start);
    bool planReady() const { return GridChassisTest::validCell(parking_); }
    bool startLeg(std::size_t leg, float x, float y, uint32_t sequence);
    Progress service(float yaw, uint32_t sequence, float &x, float &y);

private:
    enum class Phase { Dispatch, DepartureShift, Drive, DepartureHeading, Turn, StopHeading, ParkingShift };

    void recordPosition(GridChassisTest::Point point, float &x, float &y);
    void shiftAtParking(bool departing);
    void beginHeading(GridChassisTest::Facing facing, uint32_t sequence, Phase phase);
    Progress serviceHeading(float yaw, uint32_t sequence, bool allowCorrection);

    Chassis &chassis_;
    GridChassisTest::Mission mission_;
    GridChassisTest::Cell parking_ = GridChassisTest::NO_CELL;
    std::size_t leg_ = 0, pathIndex_ = 0;
    Phase phase_ = Phase::Dispatch;
    GridChassisTest::HeadingArrival headingArrival_;
    float targetYaw_ = 0, turnTravel_ = 0;
    uint32_t turnStartedAt_ = 0, turnStoppedAt_ = 0;
    uint8_t turnCommands_ = 0;
    bool turning_ = false;
};
}
