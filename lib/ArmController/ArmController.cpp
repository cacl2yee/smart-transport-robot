#include "ArmController.h"
#include "FinalTask.h"

bool ArmController::begin() { return FinalTask_InitArm(); }
void ArmController::moveBaseTo(float value) { FinalTask_MoveBaseTo(value); }
void ArmController::moveHorizontalTo(float value) { FinalTask_MoveHorizontalTo(value); }
void ArmController::moveVerticalTo(float value) { FinalTask_MoveVerticalTo(value); }
void ArmController::setStowed(bool stowed) { FinalTask_SetArmStowed(stowed); }
void ArmController::beginAreaReset(bool rawArea) { FinalTask_BeginAreaArmReset(rawArea); }
bool ArmController::beginBaseResetOnly() { return FinalTask_BeginBaseResetOnly(); }
void ArmController::service() { FinalTask_ServiceArmReset(); }
bool ArmController::resetComplete() const { return FinalTask_ArmResetComplete(); }
void ArmController::beginRawAreaTravel() { FinalTask_BeginRawAreaTravel(); }
bool ArmController::rawPickupTravelReady() const { return FinalTask_RawPickupTravelReady(); }
void ArmController::beginRawArrivalColorMemory(const uint8_t colors[3]) { FinalTask_BeginRawArrivalColorMemory(colors); }
void ArmController::serviceRawArrivalColorMemory() { FinalTask_ServiceRawArrivalColorMemory(); }
void ArmController::beginDigitAreaTravel(bool reuseCoordinates,
                                         float scanPosition, bool useBlackScan)
{
    FinalTask_BeginDigitAreaTravel(reuseCoordinates, scanPosition, useBlackScan);
}
bool ArmController::prepareDigitAreaOnArrival() { return FinalTask_PrepareDigitAreaOnArrival(); }

bool ArmController::pickRawBatch(const uint8_t colors[3],
                                 const uint8_t slots[3],
                                 bool secondRoundArrival)
{
    return FinalTask_PickRawBatch(colors, slots, secondRoundArrival);
}

void ArmController::clearPickBackCoordinates() { FinalTask_ClearPickBackCoordinates(); }

bool ArmController::processDigitArea(const uint8_t sourceSlots[3],
                                     const uint8_t targetDigits[3],
                                     bool pickBack,
                                     const Digit1PredictionConfig::Compensation &digit1Compensation,
                                     float sideM6Extension,
                                     bool reuseCoordinates,
                                     float placePosition,
                                     float scanPosition,
                                     const uint8_t colors[3])
{
    return FinalTask_ProcessDigitArea(sourceSlots, targetDigits, pickBack, digit1Compensation,
                                      sideM6Extension, reuseCoordinates, placePosition, scanPosition, colors);
}
