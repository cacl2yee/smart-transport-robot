# 整车代码阅读与调试指南

本页按当前「决赛第一阶段」分支说明程序调用关系和调试入口。操作步骤见 [README](../README.md)，阶段动作见 [整车架构](ARCHITECTURE.md)。

## 从编译环境找到入口

[platformio.ini](../platformio.ini) 的 `build_src_filter` 决定入口。默认 `stm32h750` 和 `stm32h750grid` 均使用 [src/main.cpp](../src/main.cpp)。后者定义 `ROBOT_GRID_CHASSIS`，启用屏幕障碍表和网格导航。两个整车环境在 [RobotApp.cpp](../lib/RobotApp/RobotApp.cpp) 调用同一套抓取与放料任务接口。

| 要追踪的功能 | 从这里开始 |
|---|---|
| 启停区选择、按键、扫码、切换到各功能区 | `RobotApp_Loop()`、`updateScreenInput()`、`beginWorkAreaTaskAfterArrival()` |
| 网格选线和运动单位 | [GridRobotNavigator](../lib/GridRobotNavigator/)、[Planner.h](../include/GridChassisTest/Planner.h)、[Chassis](../lib/Chassis/Chassis.cpp) |
| 固定节点运行 | [RouteConfig.h](../include/RouteConfig.h)、[MoveByPosition.h](../lib/MoveByPosition/MoveByPosition.h) |
| 原料批次 | `FinalTask_PickRawBatch()` → `pickRecognizedMaterial()` |
| 地面放料、回存、码垛 | `FinalTask_ProcessDigitArea()` → 取盘、放置、地面取回与回存动作 |
| 比赛之外的单项试验 | [src/tests](../src/tests/) 中与环境同名的入口 |

### 两种车体路线

网格地图使用 75×75 个规划格和实际标定坐标。规划状态考虑车体中心和朝向，生成平移与转向动作，并对车身轮廓、障碍及扫掠范围做检查。允许在前进或倒车的直行段叠加受限的小横向修正。`GridChassisTest::Config` 为底盘参数源，[Zone1Map.h](../include/GridChassisTest/Zone1Map.h) 和 [Zone2Map.h](../include/GridChassisTest/Zone2Map.h) 为两份停车标定。

固定节点路线由 `RouteConfig::ROUTE` 排列。各区坐标来自 `MoveByPosition.h`，根据选区和路线索引使用对应轮次的地图。平移比例、转向速度和 IMU 参数在 [MotionConfig.h](../include/MotionConfig.h)。两种底盘用脉冲执行距离，按最短角误差处理航向跨 ±180° 的情况。网格车以新鲜 HWT101 帧检查到站和转向结果。独立 OPS 测试采用另一套反馈和路线，见 [OPS 底盘独立测试](OPS_CHASSIS_TEST.md)。

## 二维码怎样变成每轮任务

[Scan.cpp](../lib/Scan/Scan.cpp) 接收字符串。[TaskPlanner.cpp](../lib/TaskPlanner/TaskPlanner.cpp) 的 `parseTaskCode()` 检查 15 个字符及分隔符。格式为 `CCC+PPP+CCC+PPP`。第 1、3 组是颜色，字符范围为 `1` 至 `6`。第 2、4 组是对应目标位置，数字为 `1` 至 `3`。色号枚举见 [MaixCam.h](../lib/MaixCam/MaixCam.h)。

任务 `234+213+432+231` 的第二轮先按二维码在粗加工区放下再取回，到暂存区按第一轮颜色匹配叠放。

| 批次 | 抓取顺序 | 车载储料盘 | 粗加工顺序 | 暂存目标 |
|---|---|---|---|---|
| 1 | 黄、蓝、绿 | 1、2、3 | 2、1、3 | 黄放 2，蓝放 1，绿放 3 |
| 2 | 绿、蓝、黄 | 1、2、3 | 2、3、1 | 绿叠 3，蓝叠 1，黄叠 2 |

`makeRawPlan()` 和 `makeCoarsePlan()` 依任务顺序组装颜色、槽位和数字位。`makeTemporaryPlan()` 第二轮由 `temporaryStackPosition()` 查找第一轮的同色数字，找不到同色时使用第二轮二维码目标。调试时可对照 `RAW PICK ORDER`、`COARSE PICK BACK ORDER` 和每件的槽号。

## 原料区视觉链

1. `FinalTask_BeginRawArrivalColorMemory()` 在原料区停车后开始接收颜色。原料串口帧由 [RawPickupRuntimeImpl.h](../lib/RawPickupRuntime/RawPickupRuntimeImpl.h) 解析为 `AA dx dy color BB`，两项偏差为有符号像素。
2. 同一运行模块在 M7 高位使用 M5/M6 对准物料，按中心半径和稳定时长锁定抓取参考。当前启用邻位，程序按记忆去对应物理工位，实测任务色到位后触发下探。
3. [RawMaterialMemory](../lib/RawMaterialMemory/RawMaterialMemory.h) 保存上、现、下三个逻辑颜色，闭爪后提交抓取记录并轮换。已闭爪状态只表示抓取动作完成，储料盘释放由后续状态执行。
4. `placeMaterialOnStorageSlot()` 在 M7 高位且 M6 收回后，先转 ID5，再让 M5 转到入盘角。松爪后先抬 M7，下一件按照更新后的颜色顺序恢复抓取姿态。
5. 整批结束后恢复底盘停车基准。离场时由机械臂和 ID5 复位流程衔接下一工作区的视觉准备。

常用的首件范围、时长、M6 视觉增益与各工位下探见 [原料区抓取与工位标定](RAW_MATERIAL_POSITIONING.md)。颜色记忆与邻位推算见 [颜色顺序记忆](RAW_MATERIAL_MEMORY.md)。

## 数字区视觉定位与地面取放

[DigitAreaRuntimeImpl.h](../lib/DigitAreaRuntime/DigitAreaRuntimeImpl.h) 负责数字帧接收和 `locateAllDigitPoses()`。数字帧为 `AC dx dy digit BC`，图像偏差为有符号像素。第一轮先定位数字 2，按实测位置预定位到数字 3，继续用视觉修正。数字 1 由 `predictDigit1Pose()` 将 2、3 转成平面坐标后计算，最后应用选区对应的预测补偿。

[DigitAreaTask.cpp](../lib/FinalTask/DigitAreaTask.cpp) 按区域选择坐标来源。第二轮粗加工区识别数字 2，比较前后两轮平面坐标。第二轮暂存区跟踪第一层中央工件圆心。两处都用 `coupleSecondRoundPoses()` 将锚点的平移偏差加到三个位置，转换回 M5/M6。

`takeMaterialFromStorageContinuous()` 从指定槽取料，`placeMaterialAtDepth()` 先在高位转 M5、伸 M6，再下降 M7 和松爪。粗加工区按放料顺序调用 `takeMaterialFromRecordedDigit()` 夹回，并用 `placeMaterialBackIntoStorage()` 回存原槽。暂存区保留物料，码垛读取独立的下探参数。日志 `COARSE DIGIT SEARCH`、`TEMP BATCH 2`、`COUPLED DIGIT` 可区分定位链和实际下放动作。

`puttest` 与 `showcase` 用于验证视觉对准和地面取放。调参时区分相机识别高度、取回时的两段 M7 下探、第一层的松爪深度与第二层叠放深度。见 [机械臂动作参数](ARM_ACTION_PARAMETERS.md#数字区视觉定位与码垛)。

## 按故障寻找代码和参数

| 故障范围 | 建议的读取顺序 |
|---|---|
| 选区后无法起步 | 查看 `WAIT_OBS`、`NO PATH` 或 `ARM OK - READY`。先核对屏幕帧和起始地图，再查 PB9、驱动器使能及 IMU 新帧。 |
| 去二维码区偏离或扫码后停顿 | 查看当前坐标和路段，确认是否已输出 `QR task code valid`。检查二维码口、码格式、进场微调和扫码后重新规划。 |
| 看见物料却迟迟不抓 | 先区分首个坐标尚未锁定与已锁定后等目标色。看日志里的 dx/dy、有效颜色、稳定时间和 M6 行程，才调整夹取参数。 |
| 放入或取出时碰槽 | 先确认处于哪类动作，再按对应三元定位调 ID5、M5、M6，最后验证 M7 深度和松爪。 |
| 第二轮叠放偏离 | 核对两轮的停车和航向、首层落点、当前 2 号环圆心、颜色映射与叠放偏移。高度另由 M7 叠放参数控制。 |

## 验证入口

可分别编译网格底盘、原料视觉和数字区取放环境。正式两轮联调前，用相同参数提交先验证一个指定槽和一个地面目标。

~~~powershell
pio run -e gridchassistest -e straightlinetest
pio run -e armtest -e puttest -e showcase
pio run -e stm32h750grid -e stm32h750
~~~

`tests/grid_chassis_contract.cpp` 检查网格与路径相关契约。`tests/test_raw_material_memory.py` 和 `tests/test_ops_control.py` 分别覆盖颜色记忆、OPS 帧及控制逻辑。软件构建和契约只验证程序行为与配置关系，最终停车、夹取和放料落点以实车为准。
