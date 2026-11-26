#include <Arduino.h>
#include <FashionStar_UartServo.h>

namespace
{
constexpr uint8_t GRIPPER_SERVO_ID = 4;
constexpr uint8_t SERVO_RX_PIN = PC7;
constexpr uint8_t SERVO_TX_PIN = PC6;
constexpr uint32_t SERVO_BAUDRATE = 115200;

// ID4 夹爪舵机保持在闭合测试角度，单位 degree。
constexpr float GRIPPER_HOLD_ANGLE_DEG = -10.0f;
constexpr uint16_t GRIPPER_MOVE_TIME_MS = 300;
constexpr uint16_t GRIPPER_POWER_MW = 400;
constexpr uint32_t COMMAND_REFRESH_MS = 1000;

HardwareSerial servoSerial(SERVO_RX_PIN, SERVO_TX_PIN);
FSUS_Protocol servoProtocol(&servoSerial, SERVO_BAUDRATE);
FSUS_Servo gripperServo(GRIPPER_SERVO_ID, &servoProtocol);
uint32_t lastCommandAt = 0;

void commandGripperHold()
{
    gripperServo.setAngle(GRIPPER_HOLD_ANGLE_DEG,
                          GRIPPER_MOVE_TIME_MS,
                          GRIPPER_POWER_MW);
    lastCommandAt = millis();
    Serial.print("ID4 gripper: HOLD ");
    Serial.print(GRIPPER_HOLD_ANGLE_DEG);
    Serial.println(" deg command sent");
}
} // namespace

void setup()
{
    Serial.begin(115200);
    delay(200);

    servoProtocol.init(&servoSerial, SERVO_BAUDRATE);
    gripperServo.init();

    if (!gripperServo.isOnline)
    {
        Serial.println("ERROR: ID4 gripper servo is offline");
        return;
    }

    Serial.println("ID4 gripper closed-position hold test ready");
    commandGripperHold();
}

void loop()
{
    if (gripperServo.isOnline && millis() - lastCommandAt >= COMMAND_REFRESH_MS)
    {
        commandGripperHold();
    }
    delay(1);
}
