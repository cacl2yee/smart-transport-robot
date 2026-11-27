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

    bool prepare(const GridChassisTest::Map &map, uint8_t zone);
    bool planReady() const { return grid_ != nullptr; }
    bool replanQrDeparture(const GridChassisTest::Map &map, float x, float y);
    bool startLeg(std::size_t leg, float x, float y, uint32_t sequence);
    const GridChassisTest::Path &currentPath() const { return mission_.legs[leg_]; }
    bool travelTurnConfirmed() const { return travelTurnConfirmed_; }
    Progress service(float yaw, uint32_t sequence, float &x, float &y);

private:
    enum class Phase { Dispatch, DepartureShift, Drive, DepartureHeading, Turn, StopHeading, ParkingShift };

    void recordPosition(GridChassisTest::Point point, float &x, float &y);
    void shiftAtParking(bool departing);
    void drive(GridChassisTest::Travel travel, GridChassisTest::Facing facing);
    void beginHeading(GridChassisTest::Facing facing, uint32_t sequence, Phase phase, float plannedTurn = 0.0f);
    Progress serviceHeading(float yaw, uint32_t sequence, float correctionLimitRad = GridChassisTest::PI_RAD);

    Chassis &chassis_;
    GridChassisTest::Mission mission_;
    const GridChassisTest::RouteGrid *grid_ = nullptr;
    float qrStartX_ = 0, qrStartY_ = 0;
    bool qrDepartureReplanned_ = false;
    float qrStartCorrectionLimitRad_ = 0;
    std::size_t leg_ = 0, pathIndex_ = 0;
    bool travelTurnConfirmed_ = false;
    Phase phase_ = Phase::Dispatch;
    GridChassisTest::HeadingArrival headingArrival_;
    float targetYaw_ = 0, turnTravel_ = 0, plannedTurn_ = 0;
    uint32_t turnStartedAt_ = 0, turnStoppedAt_ = 0;
    uint8_t turnCommands_ = 0;
    bool turning_ = false;
};
}
