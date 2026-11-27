#ifndef REWIND_SHOWCASE_RUNTIME_H
#define REWIND_SHOWCASE_RUNTIME_H

// 展示环境入口：每次按PB9执行一轮“储料盘放到地面，再从地面取回”。
// 每轮重新识别数字2、3并预测数字1，不复用上一轮粗加工坐标。
// 完成机械臂与储料盘复位后等待下一次按键；长按不重复执行。
void Showcase_Setup();
void Showcase_Loop();

// 整车已初始化串口和底盘，屏幕选择展示后立即开始第一轮。
void Showcase_StartFromScreen();

#endif
