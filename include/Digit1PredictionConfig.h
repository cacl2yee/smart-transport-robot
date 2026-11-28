#ifndef DIGIT1_PREDICTION_CONFIG_H
#define DIGIT1_PREDICTION_CONFIG_H

// 识别数字2、3后，在平面上按P1=2*P2-P3推算数字1。
// 以下补偿只叠加到数字1的几何结果，随后仍检查M5/M6行程限位。
// 每个场景独立写出数值；修改一组不会改变其他组。
namespace Digit1PredictionConfig
{
struct Compensation
{
    float m5TenthDeg;
    float m6TenthMm;
};

// M5 单位 0.1°，正值增大角度。M6 单位 0.1 mm，正值为伸出。
namespace Zone1
{
namespace Coarse
{
constexpr float M5_COMPENSATION_TENTH_DEG = -20.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 30.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Coarse

namespace Temporary
{
constexpr float M5_COMPENSATION_TENTH_DEG = -25.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 30.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Temporary
} // namespace Zone1

namespace Zone2
{
namespace Coarse
{
constexpr float M5_COMPENSATION_TENTH_DEG = -15.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 25.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Coarse

namespace Temporary
{
constexpr float M5_COMPENSATION_TENTH_DEG = -25.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 35.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Temporary
} // namespace Zone2

namespace Showcase
{
constexpr float M5_COMPENSATION_TENTH_DEG = -25.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 33.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Showcase

// 独立 puttest 环境。
namespace PutTest
{
constexpr float M5_COMPENSATION_TENTH_DEG = -15.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 27.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace PutTest
} // namespace Digit1PredictionConfig
#endif
