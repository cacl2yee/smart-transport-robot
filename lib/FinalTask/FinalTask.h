#ifndef FINAL_TASK_H
#define FINAL_TASK_H

#include <Arduino.h>
#include "Digit1PredictionConfig.h"

// 初始化最终任务机械臂。上电位置必须为：M5工作零位、M6近端、M7高位。
bool FinalTask_InitArm();

// 将储料盘舵机复位到初始避让角（当前为-91度）。可在完整机械臂初始化前调用。
bool FinalTask_ResetStorageTray();

// 离区复位和ID5出口复位发出后调用；Service在复位和M5预定位完成后
// 异步降低M7，与底盘行驶并行。ID5途中保持出口复位角，到站才转出。
// 第二批最终放料区固定按2号环预转M5，使用独立识别位置。
// scanPosition单位为0.1mm下降深度，负值使用本次识别配置的位置；不阻塞等待运动完成。
void FinalTask_BeginDigitAreaTravel(bool reuseStackingCoordinates = false,
                                   float scanPosition = -1.0f,
                                   bool useBlackScan = false);

// 到达粗加工区/暂存区时承接途中识别姿态，并在保持M7高度时转出ID5。
// 没有途中准备时保留原初始化；识别前仅等待ID5剩余停稳时间。
bool FinalTask_PrepareDigitAreaOnArrival();

// 首次扫码完成后去原料区、第一批最终放料后返回原料区时排队。
// Service等待M5/M6/M7复位后绑定原料区控制对象，M7保持最高位、ID5保持出口复位角。
void FinalTask_BeginRawAreaTravel();
bool FinalTask_RawPickupTravelReady();
// 原料区停车后启动颜色记忆，在等待作业期间接收相机图像。
void FinalTask_BeginRawArrivalColorMemory(const uint8_t colors[3]);
void FinalTask_ServiceRawArrivalColorMemory();

// 启停区准备动作：选区后先闭合夹爪，M5随后旋转；启动键按下后再松开。
void FinalTask_CloseGripperForStart();
void FinalTask_OpenGripperForStart();

// 行驶/作业姿态切换。收起角度单位为0.1度。
void FinalTask_SetArmStowed(bool stowed);

// 功能区任务结束后异步复位机械臂；主循环必须持续调用Service。
// rawArea=true表示刚离开原料区，false表示粗加工区或暂存区。
void FinalTask_BeginAreaArmReset(bool rawArea);
// 首轮二维码确认后离开地图中心时，仅异步复位M5到工作零位。
// 不初始化、不使能、不清零M6/M7，也不等待。
bool FinalTask_BeginBaseResetOnly();
void FinalTask_ServiceArmReset();
bool FinalTask_ArmResetComplete();

// 机械臂轴语义接口。M5/M6/M7分别以0.1 degree、0.1 mm、0.1 mm为单位。
void FinalTask_MoveBaseTo(float angleTenthDegree);
void FinalTask_MoveHorizontalTo(float positionTenthMm);
void FinalTask_MoveVerticalTo(float positionTenthMm);

// 夹爪与ID5储料盘舵机语义接口。
void FinalTask_OpenGripperForGroundPick();
void FinalTask_CloseGripperForHolding();
void FinalTask_OpenGripperFully();
void FinalTask_MoveStorageToSlot(uint8_t slotNumber);

// 按colors顺序从原料转盘抓取，并分别放入storageSlots指定的储料盘。
// 抓取参数和首件固定坐标规则全部沿用ArmTest。
bool FinalTask_PickRawBatch(const uint8_t colors[3],
                            const uint8_t storageSlots[3],
                            bool secondRoundArrival = false);

// 清除放后取回作业的坐标参考，使下一次展示重新识别数字2、3。
void FinalTask_ClearPickBackCoordinates();

// colors、sourceSlots、targetDigits逐项对应，均按二维码处理顺序排列。
// pickBack=true时夹回原储料盘。叠放时基于2号环物料圆心校准第一层的三个坐标。
// sideM6Extension为侧边数字搜索伸长量，placePosition和scanPosition为各自的M7下降深度。
// 三者均为0.1mm，负值使用默认参数。
bool FinalTask_ProcessDigitArea(const uint8_t sourceSlots[3],
                                const uint8_t targetDigits[3],
                                bool pickBack,
                                const Digit1PredictionConfig::Compensation &digit1Compensation,
                                float sideM6Extension = -1.0f,
                                bool reuseStackingCoordinates = false,
                                float placePosition = -1.0f,
                                float scanPosition = -1.0f,
                                const uint8_t colors[3] = nullptr);

#endif
