#ifndef REWIND_ARM_ACTION_CONFIG_H
#define REWIND_ARM_ACTION_CONFIG_H

#include <Arduino.h>

// 按动作独立调参：各命名空间都写出自己的数值，不从其他动作复制引用。
// M5位置/偏移：0.1 degree；M6/M7位置：0.1 mm；ID4/ID5角度：degree。
// M7正值表示相对高位零点向下的深度。M5速度/加速度为step/s、step/s²。
// TTL速度沿用驱动器协议单位；加速度最终限幅到0..255。
// TIME_COEFFICIENT沿用原流程：等待乘以该值，速度除以该值，加速度除以其平方。
// 名为EXTRA_WAIT/BEFORE_*的直接delay仍用原始ms，夹爪时间是否缩放见各处注释。
namespace ArmActionConfig
{
struct Motion
{
    float timeCoefficient;
    float m5MaxSpeed;
    float m5Acceleration;
    uint16_t m6Velocity;
    uint16_t m6Acceleration;
    uint32_t m6SettleMs;
    uint16_t m7LiftVelocity;
    uint16_t m7LiftAcceleration;
    uint32_t m7SettleMs;
};

// 动作内部临时选择自己的运动参数；退出时还原，防止下个动作沿用上一组参数。
class MotionScope
{
public:
    MotionScope(const Motion *&active, float &coefficient, const Motion &selected)
        : active_(active), coefficient_(coefficient),
          previous_(active), previousCoefficient_(coefficient)
    {
        active_ = &selected;
        coefficient_ = selected.timeCoefficient;
    }
    ~MotionScope()
    {
        active_ = previous_;
        coefficient_ = previousCoefficient_;
    }
    MotionScope(const MotionScope &) = delete;
    MotionScope &operator=(const MotionScope &) = delete;
private:
    const Motion *&active_;
    float &coefficient_;
    const Motion *previous_;
    float previousCoefficient_;
};

struct GroundPlaceProfile
{
    const Motion *motion;
    float position;
    uint16_t velocity;
    uint16_t acceleration;
    uint32_t extraWaitMs;
    uint32_t settleMs;
    int releaseAngle;
    uint16_t releaseTimeMs; // 原openMax()为300ms，不乘时间系数
    uint16_t releasePowerMw; // 原openMax()为0，保留舵机既有语义
    uint32_t releaseSettleMs; // 乘本动作TIME_COEFFICIENT
    const float *m5Offsets;
    const float *m6Offsets;
};

struct GripperCommand
{
    int angle;
    uint16_t timeMs;
    uint16_t powerMw;
};

struct PickupGrip
{
    GripperCommand open, close;
    uint32_t openSettleMs, beforeCloseMs, afterCloseMs;
};

struct TrayPickupProfile
{
    const Motion *motion;
    float trayAngle, m5Angle, m6Position, m7Depth;
    uint16_t traySpeed, downVelocity, downAcceleration;
    PickupGrip gripper;
};

struct GroundPickProfile
{
    const Motion *motion;
    float approachDepth, pickupDepth;
    uint16_t approachVelocity, approachAcceleration, downVelocity, downAcceleration;
    uint32_t extraTravelWaitMs;
    PickupGrip gripper;
    const float *m5Offsets;
    const float *m6Offsets;
};

struct TrayDropProfile
{
    const Motion *motion;
    float depth;
    uint16_t velocity, acceleration, traySpeed;
    GripperCommand release;
    uint32_t beforeReleaseMs, afterReleaseMs;
};

// 从原料转盘夹取（含原料视觉对准）
namespace RawPick
{
constexpr float TIME_COEFFICIENT = 1.0f;
constexpr float M5_MAX_SPEED_PPS = 10000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 400;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_SCAN_POSITION_TENTH_MM = 0.0f; // 原料识别固定在M7最高位，不再使用中间识别深度
constexpr float M7_PICK_POSITION_TENTH_MM = 630.0f; // 现在位夹取深度
constexpr float M7_PICK_PREVIOUS_POSITION_TENTH_MM = 430.0f; // 上一个位夹取深度
constexpr float M7_PICK_NEXT_POSITION_TENTH_MM = 430.0f; // 下一个位夹取深度
constexpr float M6_INITIAL_POSITION_TENTH_MM = 30.0f; // 首件识别预伸
constexpr uint16_t M7_PICK_VELOCITY = 65535;
constexpr uint16_t M7_PICK_ACCELERATION = 255;
constexpr int GRIPPER_OPEN_ANGLE_DEG = -105;
constexpr uint16_t GRIPPER_OPEN_TIME_MS = 150; // 不乘时间系数，保留原openMax命令
constexpr uint16_t GRIPPER_OPEN_POWER_MW = 0;
constexpr uint32_t GRIPPER_OPEN_SETTLE_MS = 200;
constexpr int SECOND_ROUND_ENTRY_OPEN_ANGLE_DEG = -90;
constexpr uint16_t SECOND_ROUND_ENTRY_OPEN_TIME_MS = 200; // 乘时间系数
constexpr uint16_t SECOND_ROUND_ENTRY_OPEN_POWER_MW = 400;
constexpr int GRIPPER_CLOSE_ANGLE_DEG = -14;
constexpr uint16_t GRIPPER_CLOSE_TIME_MS = 20;// 乘时间系数
constexpr uint16_t GRIPPER_CLOSE_POWER_MW = 500;
constexpr uint32_t BEFORE_GRIPPER_CLOSE_MS = 100; // 不乘时间系数
constexpr uint32_t AFTER_GRIPPER_CLOSE_MS = 300;
constexpr uint32_t M7_ARRIVAL_TIMEOUT_MS = 100; // 查询超时，不乘时间系数
constexpr uint32_t PICK_HEIGHT_STABLE_MS = 100;
constexpr uint32_t PICKUP_FRAME_WAIT_MS = 200;
constexpr float HIGH_POSITION_Y_OFFSET_MM = 10.0f;
constexpr float VISION_X_GAIN = 1.0f;
constexpr int8_t BASE_DIRECTION_SIGN = 1;
constexpr int8_t HORIZONTAL_DIRECTION_SIGN = -1;
constexpr uint32_t VISION_SETTLE_MS = 80;
constexpr uint32_t MATERIAL_SEARCH_TIMEOUT_MS = 0; // 0=原料区识别/抓取不限时
constexpr float REFERENCE_CENTER_RADIUS_PX = 12.0f;
constexpr float REFERENCE_STABILITY_DELTA_PX = 4.0f;
constexpr float REFERENCE_DISTANT_RADIUS_PX = 17.0f;
constexpr float PICK_COLOR_CENTER_RADIUS_PX = 28.0f;
constexpr uint32_t REFERENCE_STABLE_TIME_MS = 90;
constexpr uint32_t REFERENCE_FRAME_GAP_MS = 150;
constexpr uint32_t DETECTION_TO_GRIP_LIMIT_MS = 0; // 兼容保留，不设置抓取时长上限
} // namespace RawPick

// 原料夹起后放入储料盘
namespace RawToStorage
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 300;
// 仅原料夹起后、转向储料盘前的M6收回；与伸出/视觉补偿参数独立。
constexpr uint16_t M6_RETRACT_VELOCITY = 7200; // 原6000，提高20%
constexpr uint16_t M6_RETRACT_ACCELERATION = 110;
constexpr uint32_t M6_RETRACT_SETTLE_MS = 270; // 原300，小幅缩短；仍乘本动作时间系数
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 380.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 255;
constexpr uint16_t ID5_SPEED = 200;
constexpr int GRIPPER_RELEASE_ANGLE_DEG = -50;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 200; // 乘时间系数
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 400;
constexpr uint32_t BEFORE_RELEASE_MS = 60; // 不乘时间系数
constexpr uint32_t AFTER_RELEASE_MS = 300;
constexpr uint32_t POST_PICK_HIGH_HOLD_MS = 100;
// 三个槽位按1/2/3号排列；取盘与两条入盘路径各自独立。
constexpr float ID5_SLOT_ANGLES_DEG[3] = {-79.0f, -5.0f, 78.0f};
constexpr float M5_SLOT_ANGLES_TENTH_DEG[3] = {-1080.0f, -1100.0f, -1090.0f};
constexpr float M6_SLOT_POSITIONS_TENTH_MM[3] = {0.0f, -20.0f, -20.0f};
} // namespace RawToStorage

// 从储料盘夹取（整车及PickStorageTest）
namespace StoragePick
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 300;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 400.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 250;
constexpr uint16_t ID5_SPEED = 200;
constexpr uint32_t BEFORE_GRIPPER_CLOSE_MS = 40; // 不乘时间系数
constexpr int GRIPPER_OPEN_ANGLE_DEG = -42;
constexpr uint16_t GRIPPER_OPEN_TIME_MS = 300;
constexpr uint16_t GRIPPER_OPEN_POWER_MW = 400;
constexpr uint32_t GRIPPER_OPEN_SETTLE_MS = 200;
constexpr int GRIPPER_CLOSE_ANGLE_DEG = -14;
constexpr uint16_t GRIPPER_CLOSE_TIME_MS = 150;
constexpr uint16_t GRIPPER_CLOSE_POWER_MW = 500;
constexpr uint32_t AFTER_GRIPPER_CLOSE_MS = 90;
// 三个槽位按1/2/3号排列；取盘与两条入盘路径各自独立。
constexpr float ID5_SLOT_ANGLES_DEG[3] = {-79.0f, -5.0f, 78.0f};
constexpr float M5_SLOT_ANGLES_TENTH_DEG[3] = {-1080.0f, -1100.0f, -1090.0f};
constexpr float M6_SLOT_POSITIONS_TENTH_MM[3] = {0.0f, -20.0f, -20.0f};
} // namespace StoragePick

// 从地面夹取（粗加工区取回）
namespace GroundPick
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 30000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_APPROACH_POSITION_TENTH_MM = 1300.0f;
constexpr float M7_POSITION_TENTH_MM = 1470.0f; // 与放置深度独立，禁止从识别深度推导
constexpr uint16_t M7_APPROACH_VELOCITY = 3000;
constexpr uint16_t M7_APPROACH_ACCELERATION = 255;
constexpr uint16_t M7_DOWN_VELOCITY = 3000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t EXTRA_M7_TRAVEL_WAIT_MS = 50; // 不乘时间系数
constexpr uint32_t BEFORE_GRIPPER_CLOSE_MS = 100; // 不乘时间系数
constexpr int GRIPPER_OPEN_ANGLE_DEG = -42;
constexpr uint16_t GRIPPER_OPEN_TIME_MS = 300;
constexpr uint16_t GRIPPER_OPEN_POWER_MW = 400;
constexpr uint32_t GRIPPER_OPEN_SETTLE_MS = 200;
constexpr int GRIPPER_CLOSE_ANGLE_DEG = -14;
constexpr uint16_t GRIPPER_CLOSE_TIME_MS = 150;
constexpr uint16_t GRIPPER_CLOSE_POWER_MW = 500;
constexpr uint32_t AFTER_GRIPPER_CLOSE_MS = 50;
// 基于视觉/耦合坐标的额外机械校准量，按1/2/3号环排列；默认不偏移。
constexpr float M5_TARGET_OFFSETS_TENTH_DEG[3] = {0.0f, 0.0f, 0.0f};
constexpr float M6_TARGET_OFFSETS_TENTH_MM[3] = {0.0f, 0.0f, 0.0f};
constexpr GroundPickProfile PROFILE = {&MOTION,
    M7_APPROACH_POSITION_TENTH_MM, M7_POSITION_TENTH_MM,
    M7_APPROACH_VELOCITY, M7_APPROACH_ACCELERATION, M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION,
    EXTRA_M7_TRAVEL_WAIT_MS,
    {{GRIPPER_OPEN_ANGLE_DEG, GRIPPER_OPEN_TIME_MS, GRIPPER_OPEN_POWER_MW},
     {GRIPPER_CLOSE_ANGLE_DEG, GRIPPER_CLOSE_TIME_MS, GRIPPER_CLOSE_POWER_MW},
     GRIPPER_OPEN_SETTLE_MS, BEFORE_GRIPPER_CLOSE_MS, AFTER_GRIPPER_CLOSE_MS},
    M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
} // namespace GroundPick

// 放到粗加工区地面
namespace GroundPlace
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 1440.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 5000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t EXTRA_M7_TRAVEL_WAIT_MS = 500; // 不乘时间系数
constexpr uint32_t BEFORE_RELEASE_MS = 200; // 不乘时间系数
constexpr int GRIPPER_RELEASE_ANGLE_DEG = -80;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 300; // 不乘时间系数，保留原openMax命令
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 0;
constexpr uint32_t AFTER_RELEASE_MS = 200;
// 基于视觉/耦合坐标的额外机械校准量，按1/2/3号环排列；默认不偏移。
constexpr float M5_TARGET_OFFSETS_TENTH_DEG[3] = {0.0f, 0.0f, 0.0f};
constexpr float M6_TARGET_OFFSETS_TENTH_MM[3] = {0.0f, 0.0f, 0.0f};
constexpr GroundPlaceProfile PROFILE = {&MOTION, M7_POSITION_TENTH_MM,
    M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION, EXTRA_M7_TRAVEL_WAIT_MS, BEFORE_RELEASE_MS,
    GRIPPER_RELEASE_ANGLE_DEG, GRIPPER_RELEASE_TIME_MS, GRIPPER_RELEASE_POWER_MW,
    AFTER_RELEASE_MS, M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
} // namespace GroundPlace

// 第一轮暂存区地面放置
namespace TemporaryPlace
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 2000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 1440.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 5000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t EXTRA_M7_TRAVEL_WAIT_MS = 500; // 不乘时间系数
constexpr uint32_t BEFORE_RELEASE_MS = 200; // 不乘时间系数
constexpr int GRIPPER_RELEASE_ANGLE_DEG = -80;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 300; // 不乘时间系数，保留原openMax命令
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 0;
constexpr uint32_t AFTER_RELEASE_MS = 200;
// 基于视觉/耦合坐标的额外机械校准量，按1/2/3号环排列；默认不偏移。
constexpr float M5_TARGET_OFFSETS_TENTH_DEG[3] = {0.0f, 0.0f, 0.0f};
constexpr float M6_TARGET_OFFSETS_TENTH_MM[3] = {0.0f, 0.0f, 0.0f};
constexpr GroundPlaceProfile PROFILE = {&MOTION, M7_POSITION_TENTH_MM,
    M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION, EXTRA_M7_TRAVEL_WAIT_MS, BEFORE_RELEASE_MS,
    GRIPPER_RELEASE_ANGLE_DEG, GRIPPER_RELEASE_TIME_MS, GRIPPER_RELEASE_POWER_MW,
    AFTER_RELEASE_MS, M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
} // namespace TemporaryPlace

// 第二轮暂存区码垛放置
namespace TemporaryStack
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 2000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 800.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 5000;
constexpr uint16_t M7_DOWN_ACCELERATION = 120;
constexpr uint32_t EXTRA_M7_TRAVEL_WAIT_MS = 500; // 不乘时间系数
constexpr uint32_t BEFORE_RELEASE_MS = 200; // 不乘时间系数
constexpr int GRIPPER_RELEASE_ANGLE_DEG = -80;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 300; // 不乘时间系数，保留原openMax命令
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 0;
constexpr uint32_t AFTER_RELEASE_MS = 200;
// 基于视觉/耦合坐标的额外机械校准量，按1/2/3号环排列；默认不偏移。
constexpr float M5_TARGET_OFFSETS_TENTH_DEG[3] = {0.0f, 0.0f, 0.0f};
constexpr float M6_TARGET_OFFSETS_TENTH_MM[3] = {0.0f, 0.0f, 0.0f};
constexpr GroundPlaceProfile PROFILE = {&MOTION, M7_POSITION_TENTH_MM,
    M7_DOWN_VELOCITY, M7_DOWN_ACCELERATION, EXTRA_M7_TRAVEL_WAIT_MS, BEFORE_RELEASE_MS,
    GRIPPER_RELEASE_ANGLE_DEG, GRIPPER_RELEASE_TIME_MS, GRIPPER_RELEASE_POWER_MW,
    AFTER_RELEASE_MS, M5_TARGET_OFFSETS_TENTH_DEG, M6_TARGET_OFFSETS_TENTH_MM};
} // namespace TemporaryStack

// 地面取回后放入储料盘
namespace GroundToStorage
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 380.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 255;
constexpr uint16_t ID5_SPEED = 200;
constexpr int GRIPPER_RELEASE_ANGLE_DEG = -42;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 300; // 乘时间系数
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 400;
constexpr uint32_t BEFORE_RELEASE_MS = 60; // 不乘时间系数
constexpr uint32_t AFTER_RELEASE_MS = 200;
// 三个槽位按1/2/3号排列；取盘与两条入盘路径各自独立。
constexpr float ID5_SLOT_ANGLES_DEG[3] = {-79.0f, -5.0f, 78.0f};
constexpr float M5_SLOT_ANGLES_TENTH_DEG[3] = {-1080.0f, -1100.0f, -1090.0f};
constexpr float M6_SLOT_POSITIONS_TENTH_MM[3] = {0.0f, -20.0f, -20.0f};
} // namespace GroundToStorage

// 独立StorageTest放盘（保留原测试时序）
namespace StoragePlaceTest
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 508.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 20000;
constexpr uint16_t M7_DOWN_ACCELERATION = 100;
constexpr uint16_t ID5_SPEED = 400;
constexpr int GRIPPER_RELEASE_ANGLE_DEG = -50;
constexpr uint16_t GRIPPER_RELEASE_TIME_MS = 300; // 乘时间系数
constexpr uint16_t GRIPPER_RELEASE_POWER_MW = 400;
constexpr uint32_t BEFORE_RELEASE_MS = 40; // 不乘时间系数
constexpr uint32_t AFTER_RELEASE_MS = 200;
constexpr int GRIPPER_CLOSE_ANGLE_DEG = -14;
constexpr uint16_t GRIPPER_CLOSE_TIME_MS = 150;
constexpr uint16_t GRIPPER_CLOSE_POWER_MW = 500;
constexpr uint32_t AFTER_GRIPPER_CLOSE_MS = 90;
// 三个槽位按1/2/3号排列；取盘与两条入盘路径各自独立。
constexpr float ID5_SLOT_ANGLES_DEG[3] = {-79.0f, -5.0f, 78.0f};
constexpr float M5_SLOT_ANGLES_TENTH_DEG[3] = {-1080.0f, -1100.0f, -1090.0f};
constexpr float M6_SLOT_POSITIONS_TENTH_MM[3] = {0.0f, -20.0f, -20.0f};
} // namespace StoragePlaceTest

// 粗加工/首轮暂存数字识别
namespace DigitScan
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 2000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 1300.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 65535;
constexpr uint16_t M7_DOWN_ACCELERATION = 225;
constexpr float M6_INITIAL_POSITION_TENTH_MM = 300.0f;
constexpr uint32_t M6_PRE_EXTEND_WAIT_MS = 100;
constexpr float VISION_X_GAIN = 3.0f;
constexpr float VISION_Y_GAIN = 4.0f;
constexpr int8_t BASE_DIRECTION_SIGN = 1;
constexpr int8_t HORIZONTAL_DIRECTION_SIGN = -1;
constexpr float DIGIT3_M5_OFFSET_TENTH_DEG = -450.0f;
constexpr float PUTTEST_SIDE_M6_EXTENSION_TENTH_MM = 360.0f;
constexpr float COARSE_SIDE_M6_EXTENSION_TENTH_MM = 360.0f;
constexpr float TEMPORARY_SIDE_M6_EXTENSION_TENTH_MM = 360.0f;
constexpr float CENTER_TOLERANCE_PX = 2.0f;
constexpr uint8_t STABLE_FRAME_COUNT = 2;
constexpr uint32_t ALIGN_TIMEOUT_MS = 30000;
constexpr uint32_t VISION_SETTLE_MS = 120;
constexpr int GRIPPER_OPEN_ANGLE_DEG = -110;
constexpr uint16_t GRIPPER_OPEN_TIME_MS = 300;
constexpr uint16_t GRIPPER_OPEN_POWER_MW = 400;
constexpr uint32_t GRIPPER_OPEN_SETTLE_MS = 200;
} // namespace DigitScan

// 第二轮暂存2号环物料圆心识别
namespace TemporaryScan
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 2000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
constexpr float M7_POSITION_TENTH_MM = 1180.0f;
constexpr uint16_t M7_DOWN_VELOCITY = 65535;
constexpr uint16_t M7_DOWN_ACCELERATION = 225;
constexpr float GROUND_REFERENCE_POSITION_TENTH_MM = 1300.0f; // 圆心像素换算使用的原地面参考，不跟随数字识别深度
constexpr float VISION_X_GAIN = 3.0f;
constexpr float VISION_Y_GAIN = 4.0f;
constexpr int8_t BASE_DIRECTION_SIGN = 1;
constexpr int8_t HORIZONTAL_DIRECTION_SIGN = -1;
constexpr float CENTER_TOLERANCE_PX = 3.0f;
constexpr uint8_t STABLE_FRAME_COUNT = 4;
constexpr uint32_t ALIGN_TIMEOUT_MS = 15000;
constexpr uint32_t VISION_SETTLE_MS = 120;
} // namespace TemporaryScan

// 数字区离场复位及通用轴接口
namespace Reset
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 100;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 500;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
} // namespace Reset

// 原料区离场复位
namespace RawReset
{
constexpr float TIME_COEFFICIENT = 0.7f;
constexpr float M5_MAX_SPEED_PPS = 120000.0f;
constexpr float M5_ACCELERATION_PPS2 = 50000.0f;
constexpr uint16_t M6_VELOCITY = 6000;
constexpr uint16_t M6_ACCELERATION = 44;
constexpr uint32_t M6_SETTLE_MS = 500;
constexpr uint16_t M7_LIFT_VELOCITY = 65535;
constexpr uint16_t M7_LIFT_ACCELERATION = 255;
constexpr uint32_t M7_SETTLE_MS = 300;
constexpr Motion MOTION = {TIME_COEFFICIENT, M5_MAX_SPEED_PPS, M5_ACCELERATION_PPS2,
    M6_VELOCITY, M6_ACCELERATION, M6_SETTLE_MS,
    M7_LIFT_VELOCITY, M7_LIFT_ACCELERATION, M7_SETTLE_MS};
} // namespace RawReset
} // namespace ArmActionConfig

#endif

