#ifndef FINAL_TASK_H
#define FINAL_TASK_H

#include <Arduino.h>
#include "RawMaterialMemory.h"

// 初始化最终任务机械臂。上电位置必须为：M5工作零位、M6近端、M7高位。
bool FinalTask_InitArm();

// 将储料盘舵机复位到初始避让角（当前为-91度）。可在完整机械臂初始化前调用。
bool FinalTask_ResetStorageTray();

// 离区复位和ID5出口复位发出后调用；Service在复位和M5预定位完成后
// 异步降低M7，与底盘行驶并行。ID5途中保持出口复位角，到站才转出。
// 第二批暂存区固定按2号环预转M5，使用独立识别位置。
// scanPosition单位为0.1mm下降深度，负值使用普通识别位置；不阻塞等待运动完成。
void FinalTask_BeginDigitAreaTravel(bool reuseTemporaryCoordinates = false,
                                   float scanPosition = -1.0f);

// 到达粗加工区/暂存区时承接途中识别姿态，并在保持M7高度时转出ID5。
// 没有途中准备时保留原初始化；识别前仅等待ID5剩余停稳时间。
bool FinalTask_PrepareDigitAreaOnArrival();

// 首次扫码完成后去原料区、第一批暂存后返回原料区时排队。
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

// 原料区记忆变化回调，到站及抓取时更新屏幕。
void FinalTask_SetRawMaterialMemoryListener(RawMaterialMemory::Listener listener);

// 清除粗加工坐标参考，使下一次粗加工/展示重新识别数字2、3。
// 只清除软件有效标志，不清零电机坐标，也不改变暂存区参考。
void FinalTask_ClearCoarseCoordinates();

// sourceSlots指定取料储料盘，targetDigits指定对应的目标数字位置。
// pickBack=true时再夹回原储料盘；reuseTemporaryCoordinates=true时只识别
// 2号环物料圆心，用新旧2号环的平面偏移耦合第一次暂存的三个坐标。
// placePosition与scanPosition分别指定
// 放置和颜色识别时的M7下降深度，单位0.1mm，互不推导；负值使用对应动作默认值。
// 第二次暂存区仅校准2号环圆心，不过滤颜色；三件物料沿用原任务放置顺序。
// targetColors保留用于接口兼容，不影响圆心校准。
bool FinalTask_ProcessDigitArea(const uint8_t sourceSlots[3],
                                const uint8_t targetDigits[3],
                                bool pickBack,
                                bool reuseTemporaryCoordinates = false,
                                float placePosition = -1.0f,
                                const uint8_t targetColors[3] = nullptr,
                                float scanPosition = -1.0f);

#endif
