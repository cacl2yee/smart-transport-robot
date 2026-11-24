#include "Chassis.h"
#include "StraightLineTestConfig.h"

namespace
{
namespace Drive = GridChassisTest::Config;
namespace Test = StraightLineTestConfig;

enum class State { Ready, DriverSettle, Outbound, CoarsePause, Returning, Stopped };
Chassis chassis;
State state = State::Ready;
uint32_t stateSince = 0;
bool buttonSample = HIGH, buttonStable = HIGH;
uint32_t buttonChangedAt = 0;

bool startButtonPressed(uint32_t now)
{
    const bool level = digitalRead(Drive::START_BUTTON_PIN);
    if (level != buttonSample)
    {
        buttonSample = level;
        buttonChangedAt = now;
    }
    if (level == buttonStable || now - buttonChangedAt < Drive::BUTTON_DEBOUNCE_MS) return false;
    buttonStable = level;
    return level == LOW;
}
}

void setup()
{
    pinMode(Drive::ENABLE_PIN, OUTPUT);
    digitalWrite(Drive::ENABLE_PIN, HIGH);
    pinMode(Drive::START_BUTTON_PIN, INPUT_PULLUP);
    buttonSample = buttonStable = digitalRead(Drive::START_BUTTON_PIN);
    Serial.begin(Drive::CONSOLE_BAUD);
    Serial.print("STRAIGHT LINE TEST: place at raw stop, face -Y, press PB9. Command mm per leg: ");
    Serial.println(Test::DRIVE_DISTANCE_MM, 1);
}

void loop()
{
    const uint32_t now = millis();
    if (startButtonPressed(now))
    {
        if (state == State::Ready)
        {
            chassis.begin();
            stateSince = millis();
            state = State::DriverSettle;
            return;
        }
        if (state != State::Stopped)
        {
            digitalWrite(Drive::ENABLE_PIN, HIGH);
            state = State::Stopped;
            Serial.println("STOPPED: reset after placing the chassis at the raw stop");
        }
    }

    switch (state)
    {
    case State::DriverSettle:
        if (now - stateSince < Drive::DRIVER_SETTLE_MS) break;
        chassis.moveLocal(Test::DRIVE_DISTANCE_MM, 0.0f, Drive::MOVE_RPM, Drive::ACCELERATION_TIME_S);
        state = State::Outbound;
        break;
    case State::Outbound:
        chassis.service();
        if (!chassis.isIdle()) break;
        Serial.println("AT COARSE STOP");
        stateSince = millis();
        state = State::CoarsePause;
        break;
    case State::CoarsePause:
        if (now - stateSince < Test::COARSE_PAUSE_MS) break;
        chassis.moveLocal(-Test::DRIVE_DISTANCE_MM, 0.0f, Drive::MOVE_RPM, Drive::ACCELERATION_TIME_S);
        state = State::Returning;
        break;
    case State::Returning:
        chassis.service();
        if (!chassis.isIdle()) break;
        state = State::Ready;
        Serial.println("COMPLETE: returned to raw stop, press PB9 to repeat");
        break;
    case State::Ready:
    case State::Stopped:
        break;
    }
}
