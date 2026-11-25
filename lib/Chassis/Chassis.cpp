#include "Chassis.h"
#include "MoveByPosition.h"
#include <cstdlib>

void Chassis::begin()
{
    Motor_Init();
}

void Chassis::reenableOutputs()
{
    Motor_ReenableOutputs();
}

void Chassis::service()
{
    RunMotors();
}

bool Chassis::isIdle() const
{
    return !stepper1.isRunning() && !stepper2.isRunning() &&
           !stepper3.isRunning() && !stepper4.isRunning();
}

void Chassis::brake()
{
    AccelStepper *const wheels[] = {&stepper1, &stepper2, &stepper3, &stepper4};
    for (auto *wheel : wheels)
    {
        const long target = wheel->targetPosition();
        const long remaining = wheel->distanceToGo();
        if (wheel->speed() == 0.0f) wheel->moveTo(wheel->currentPosition());
        else
        {
            wheel->stop();
            // 若轮组已在为原目标减速，保持原来的停车位置上限。
            if (std::labs(wheel->distanceToGo()) > std::labs(remaining)) wheel->moveTo(target);
        }
    }
}

void Chassis::stopImmediately()
{
    AccelStepper *const wheels[] = {&stepper1, &stepper2, &stepper3, &stepper4};
    for (auto *wheel : wheels) wheel->setCurrentPosition(wheel->currentPosition());
    CarState = IDLE;
}

float Chassis::forwardMotorPositionMm() const
{
    const long steps = motor1_CW * stepper1.currentPosition() + motor2_CW * stepper2.currentPosition() +
                       motor3_CW * stepper3.currentPosition() + motor4_CW * stepper4.currentPosition();
    return steps / (4.0f * PulseNum_mm);
}

void Chassis::moveLocal(float forwardMm, float leftMm,
                        float speedRpm, float accelerationTimeS)
{
    MoveCar(forwardMm, leftMm, speedRpm, accelerationTimeS);
}

void Chassis::moveGlobal(float fieldXmm, float fieldYmm,
                         float speedRpm, float accelerationTimeS)
{
    Global_MoveCar(fieldXmm, fieldYmm, speedRpm, accelerationTimeS);
}

void Chassis::rotate(float angleRad, float speedRpm,
                     float accelerationTimeS)
{
    RotateCar(angleRad, speedRpm, accelerationTimeS);
}
