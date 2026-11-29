# 整车代码阅读与调试指南

本页按当前「决赛第二阶段」分支说明程序调用关系和调试入口。操作步骤见 [README](../README.md)，阶段动作见 [整车架构](ARCHITECTURE.md)。

## 从编译环境找到入口

[platformio.ini](../platformio.ini) 的 `build_src_filter` 决定入口。默认 `stm32h750` 和 `stm32h750grid` 均使用 [src/main.cpp](../src/main.cpp)。后者定义 `ROBOT_GRID_CHASSIS`，启用屏幕障碍表、网格导航和黑色物料的 Grid 参数。两个整车环境在 [RobotApp.cpp](../lib/RobotApp/RobotApp.cpp) 调用同一套抓取与放料任务接口。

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

[Scan.cpp](../lib/Scan/Scan.cpp) 接收字符串。[TaskPlanner.cpp](../lib/TaskPlanner/TaskPlanner.cpp) 的 `parseTaskCode()` 检查 15 字符格式 `CCC+PPP+CCC+PPP`。第 1、3 组是颜色，第 2、4 组是对应的位置。数字位必须为 `1` 至 `3`，颜色可用 `1,2,3,4,6,X`，每批最多一个黑色 `X`。相机颜色字节定义在 [MaterialColor.h](../include/MaterialColor.h)。

任务 `X34+213+43X+231` 的第二批在暂存区使用二维码给定的数字位，在粗加工区按第一批工件颜色匹配位置。

| 批次 | 取料顺序 | 储料盘槽位 | 暂存区放置顺序 | 粗加工目标 |
|---|---|---|---|---|
| 1 | 黑、蓝、绿 | 2、1、3 | 2、1、3 | 黑放 2，蓝放 1，绿放 3 |
| 2 | 绿、蓝、黑 | 1、3、2 | 2、3、1 | 绿叠 3，蓝叠 1，黑叠 2 |

`makeRawPlan()` 和 `makePickBackPlan()` 按本批任务顺序组装颜色、储料盘槽位和地面数字位。`makeStackingPlan()` 第二轮先按颜色找第一轮的数字，找不到时使用第二轮二维码给出的目标。以调试串口的 `FINAL RAW: color/slot`、`PICK BACK ORDER` 确认实际动作次序。

## 原料区视觉链

1. `FinalTask_BeginRawArrivalColorMemory()` 在原料区停车后开始接收颜色。原料串口帧由 [RawPickupRuntimeImpl.h](../lib/RawPickupRuntime/RawPickupRuntimeImpl.h) 解析为 `AA dx dy color BB`，两项偏差为有符号像素。
2. 同一运行模块在 M7 高位使用 M5/M6 对准物料，按中心半径和稳定时长锁定抓取参考。默认固定工位，进入范围的任务颜色触发下探。
3. [RawMaterialMemory](../lib/RawMaterialMemory/RawMaterialMemory.h) 保存上、现、下三个逻辑颜色，闭爪后提交抓取记录并轮换。已闭爪状态只表示抓取动作完成，储料盘释放由后续状态执行。
4. `placeMaterialOnStorageSlot()` 执行入盘。相邻两件间的 `prepareNextMaterialPickup()` 将臂回工作零位后预转 ID5。调试时同时观察 M7 抬升、M6 回收、M5 回零和 ID5 对槽的先后顺序。
5. 整批结束后，原料复位服务等待机械臂完成，再执行 ID5 离场复位。下一工作区继续等待复位完成后使用机械臂。

常用的首件范围、时长、M6 视觉增益与黑色下探见 [原料区抓取与工位标定](RAW_MATERIAL_POSITIONING.md)。颜色记忆与邻位推算见 [颜色顺序记忆](RAW_MATERIAL_MEMORY.md)。

## 数字区开环链

整车调用 `FinalTask_ProcessDigitArea(..., openLoop=true)` 时，根据 `makeOpenLoopDigitPoses()` 生成 M5/M6 目标。2 号以工作零位和预伸长为起点，3 号使用侧位偏移，1 号用 `predictDigit1Pose()` 将 2/3 的目标转成平面坐标后推算。目标随后叠加各放置动作的 M5/M6 偏移并受软件限位约束。

`takeMaterialFromStorageContinuous()` 先从当前槽取料。`placeMaterialAtDepth()` 在高位收臂、转 M5，接着伸 M6、下 M7、松 ID4。暂存区保存每件下发落点，地面取回时再应用对应抓取偏移。粗加工区第一轮记录落点，第二轮使用记录和独立的叠放高度。开环代码进入的名义目标和实际轴命令可以从 `DIGIT OPEN LOOP`、`MOVE M5` 和 `PLACE MATERIAL AT RECORDED DIGIT/DEPTH` 核对。

`puttest`、`blackdigit2test` 和 `showcase` 通过视觉定位测试取放，数字识别帧由 [DigitAreaRuntimeImpl.h](../lib/DigitAreaRuntime/DigitAreaRuntimeImpl.h) 解析。标定时保留环境名，区分用于视觉搜索的高度、用于整车开环的预伸长和用于实际放料的 M7 高度。参见 [动作参数](ARM_ACTION_PARAMETERS.md)。

## 按故障寻找代码和参数

| 故障范围 | 建议的读取顺序 |
|---|---|
| 选区后无法起步 | 查看 `WAIT_OBS`、`NO PATH` 或 `ARM OK - READY`。先核对屏幕帧和起始地图，再查 PB9、驱动器使能及 IMU 新帧。 |
| 去二维码区偏离或扫码后停顿 | 查看当前坐标和路段，确认是否已输出 `QR task code valid`。检查二维码口、码格式、进场微调和扫码后重新规划。 |
| 看见物料却迟迟不抓 | 先区分首个坐标尚未锁定与已锁定后等目标色。看日志里的 dx/dy、有效颜色、稳定时间和 M6 行程，才调整夹取参数。 |
| 放入或取出时碰槽 | 先确认处于哪类动作，再按对应三元定位调 ID5、M5、M6，最后验证 M7 深度和松爪。 |
| 第二轮叠放偏离 | 对照两轮的工位停车和航向、首层下发坐标、第二轮颜色映射及叠放组偏移；高度另由 M7 叠放参数控制。 |

## 验证入口

可分别编译网格底盘、原料视觉和黑色取放环境。正式两轮联调前，用相同参数提交先验证一个指定槽和一个地面目标。

~~~powershell
pio run -e gridchassistest -e straightlinetest
pio run -e armtest -e blackpicktest -e blackdigit2test
pio run -e stm32h750grid -e stm32h750
~~~

`tests/grid_chassis_contract.cpp` 检查网格与路径相关契约。`tests/test_raw_material_memory.py` 和 `tests/test_ops_control.py` 分别覆盖颜色记忆、OPS 帧及控制逻辑。软件构建和契约只验证程序行为与配置关系，最终停车、夹取和放料落点以实车为准。
