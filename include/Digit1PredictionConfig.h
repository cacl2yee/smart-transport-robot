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

// 整车粗加工区，以及Showcase的粗加工放置/夹回。
namespace Coarse
{
// 单位0.1度：正值增大M5底座角，负值减小；-15表示-1.5度。
constexpr float M5_COMPENSATION_TENTH_DEG = -15.0f;
// 单位0.1mm：正值使M6伸长，负值收回；27表示向外2.7mm。
constexpr float M6_COMPENSATION_TENTH_MM = 27.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Coarse

// 第一轮暂存区地面放置；第二轮单点耦合继承本轮坐标，不重复补偿。
namespace Temporary
{
constexpr float M5_COMPENSATION_TENTH_DEG = -15.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 27.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace Temporary

// 独立puttest环境，仅调整这一组不会改变整车/Showcase。
namespace PutTest
{
constexpr float M5_COMPENSATION_TENTH_DEG = -15.0f;
constexpr float M6_COMPENSATION_TENTH_MM = 27.0f;
constexpr Compensation VALUE = {M5_COMPENSATION_TENTH_DEG, M6_COMPENSATION_TENTH_MM};
} // namespace PutTest
} // namespace Digit1PredictionConfig
#endif
