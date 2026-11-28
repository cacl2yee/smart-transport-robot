#ifndef REWIND_ARM_CONTROLLER_H
#define REWIND_ARM_CONTROLLER_H

#include <Arduino.h>
#include "Digit1PredictionConfig.h"

class ArmController
{
public:
    bool begin();

    // M5机械臂底座步进电机，单位：0.1 degree。
    void moveBaseTo(float angleTenthDegree);

    // M6水平伸缩轴，单位：0.1 mm。
    void moveHorizontalTo(float positionTenthMm);

    // M7垂直升降轴，单位：0.1 mm。
    void moveVerticalTo(float positionTenthMm);

    void setStowed(bool stowed);
    void beginAreaReset(bool rawArea);
    bool beginBaseResetOnly();
    void service();
    bool resetComplete() const;
    // 在去原料区的路上准备控制对象。
    void beginRawAreaTravel();
    bool rawPickupTravelReady() const;
    void beginRawArrivalColorMemory(const uint8_t colors[3]);
    void serviceRawArrivalColorMemory();
    // 离开原料区/粗加工区后，复位结束即在行驶中准备下一次识别姿态。
    // scanPositionTenthMm为M7下降深度，负值使用普通数字区识别位置。
    // 第二轮暂存区固定预转向2号环物料。
    void beginDigitAreaTravel(bool reuseTemporaryCoordinates = false,
                              float scanPositionTenthMm = -1.0f);
    bool prepareDigitAreaOnArrival();

    bool pickRawBatch(const uint8_t colors[3], const uint8_t slots[3],
                      bool secondRoundArrival = false);
    // 展示每轮重新识别数字2、3前清除粗加工参考；不改变暂存区记录或硬件姿态。
    void clearCoarseCoordinates();
    bool processDigitArea(const uint8_t sourceSlots[3],
                          const uint8_t targetDigits[3],
                          bool pickBack,
                          const Digit1PredictionConfig::Compensation &digit1Compensation,
                          bool reuseTemporaryCoordinates = false,
                          float placePositionTenthMm = -1.0f,
                          const uint8_t targetColors[3] = nullptr,
                          float scanPositionTenthMm = -1.0f);
};

#endif
