#pragma once

#include <cstddef>
#include <cstdlib>

namespace GridChassisTest
{
template <typename Stepper>
void commandWheelMoves(Stepper *const (&wheels)[4], const long (&steps)[4],
                       float maxSpeed, float accelerationTimeS)
{
    long longest = 0;
    for (const long distance : steps)
        if (std::labs(distance) > longest) longest = std::labs(distance);

    for (std::size_t i = 0; i < 4; ++i)
    {
        if (steps[i] != 0)
        {
            const float speed = maxSpeed * (static_cast<float>(std::labs(steps[i])) / longest);
            wheels[i]->setMaxSpeed(speed);
            wheels[i]->setAcceleration(speed / accelerationTimeS);
        }
        wheels[i]->move(steps[i]);
    }
}
}
