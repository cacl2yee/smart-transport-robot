# 参数调整索引

先从 [platformio.ini](../platformio.ini) 确认烧录环境，再从本页选择对应参数。相同的常量名可能在网格车、固定节点车和独立测试中各有一份。

## 现场现象与配置入口

| 现象或目标 | 优先检查 | 配置入口 |
|---|---|---|
| 整段 X 或 Y 行驶距离偏差 | 核对实际移动距离和通道坐标，分别标定地图轴补偿 | 网格 [PositionConfig.h](../include/GridChassisTest/PositionConfig.h) 的 `POSITION_SCALE_X/Y`，固定路线 [MotionConfig.h](../include/MotionConfig.h) 的 `POSITION_SCALE` |
| 只有某个功能区停车偏位 | 测车体中心相对目标点的 X/Y 偏差 | 网格 [Zone1Map.h](../include/GridChassisTest/Zone1Map.h) 或 [Zone2Map.h](../include/GridChassisTest/Zone2Map.h)；固定节点见 [MoveByPosition.h](../lib/MoveByPosition/MoveByPosition.h) 和 [RouteConfig.h](../include/RouteConfig.h) |
| 起步斜移或返场入位偏差 | 检查选区方向、启停点坐标和车身尺寸 | [Map.h](../include/GridChassisTest/Map.h) 的 `PARKING_DEPARTURE_ANGLE_DEG`、`PARKING_SIDE_SHIFT_MM` |
| 加快底盘平移或减少打滑 | 先测稳定段，再调启动斜坡 | 网格 [Config.h](../include/GridChassisTest/Config.h) 的 `MOVE_RPM`、`ACCELERATION_TIME_S` |
| 加快转向或减少过冲 | 用串口航向误差区分零位、惯性和容差问题 | 网格 `ROTATE_RPM`、`ROTATION_ACCELERATION_TIME_S`、`HEADING_PID_K*`、`FINAL_HEADING_TOLERANCE_RAD` |
| 串口屏显示 `NO PATH` | 核对地图及障碍表、起点、二维码搜索段与原料区预留段 | [Map.h](../include/GridChassisTest/Map.h)、[Planner.h](../include/GridChassisTest/Planner.h)、[GridRobot/Config.h](../include/GridRobot/Config.h) |
| 二维码进场或搜索范围不合适 | 观察读码成功点和可用直行净空 | 网格 `QR_APPROACH_LATERAL_TRIM_MM`、`QR_SEARCH_DISTANCE_MM`、`QR_SCAN_SETTLE_MS` 位于 [GridRobot/Config.h](../include/GridRobot/Config.h) |
| 选区后机械臂准备角和伸出量 | 在底盘起步前观察 M5、M6 的位置 | [ArmConfig.h](../include/ArmConfig.h) 的 `M5_STOW_ANGLE`、`M6_START_EXTENSION_TENTH_MM` |
| 原料区一直对不准或抓取过深 | 区分建立固定点、等待目标色和下降夹取 | [RawPick](../include/ArmActionConfig.h)、[原料区标定](RAW_MATERIAL_POSITIONING.md) |
| 原料颜色记录闪烁、缺色 | 检查学习范围、稳定帧和颜色编码 | [RawMaterialMemoryConfig.h](../include/RawMaterialMemoryConfig.h)、[颜色记忆](RAW_MATERIAL_MEMORY.md) |
| 邻位伸不到或底盘靠近太多 | 先确认邻位总开关，再查本环境累计上限和视觉增益 | [RawMaterialPositionConfig.h](../include/RawMaterialPositionConfig.h)、[RawMaterialChassisAssistConfig.h](../include/RawMaterialChassisAssistConfig.h) |
| ID5 对槽、速度、末位复位 | 先确认是原料入盘、取盘、地面回存还是离场复位 | [机械臂动作参数](ARM_ACTION_PARAMETERS.md#普通物料各动作的入口) |
| 粗加工或暂存区平面落点错误 | 验证车头朝向、停车点、数字 2/3 的实测中心与 1 号预测偏移 | [数字区视觉定位与码垛](ARM_ACTION_PARAMETERS.md#数字区视觉定位与码垛) |
| 放料、取回和叠放高度不一致 | 找该动作独立的 M7 深度 | [ArmActionConfig.h](../include/ArmActionConfig.h) 的 `GroundPlace`、`GroundPick`、`TemporaryPlace`、`TemporaryStack` |
| 暂存第二轮圆心和放置高度 | 先看中间环识别，再核对第二层下放深度 | [ArmActionConfig.h](../include/ArmActionConfig.h) 的 `TemporaryScan::M7_POSITION_TENTH_MM` 和 `TemporaryStack::M7_POSITION_TENTH_MM` |
| 展示或数字视觉测试识别偏差 | 检查 PE7/PE8 视觉输入、扫描姿态和稳定条件 | [VisionConfig.h](../include/VisionConfig.h)、`ArmActionConfig::DigitScan` |
| OPS 测试显示 `456` 或轨迹偏差 | 检查原始帧、坐标轴方向、倍率及反馈状态 | [OPS 独立测试](OPS_CHASSIS_TEST.md) |

## 单位和符号

| 配置类型 | 基本单位 | 示例 |
|---|---|---|
| 地图、场地、底盘距离 | mm | `TEMPORARY_POSITION{360,1245}` 是车体中心的场地坐标。 |
| 地图航向及 PID | 代码多用 rad，名称含 `_DEG` 的参数用度 | 场地 `+Y` 为约 1.571 rad 或 90°。 |
| M5 位置或偏移 | 0.1° | `-450` 表示 −45°。 |
| M6/M7 位置或偏移 | 0.1 mm | `300` 表示 30 mm，M7 为相对高位的下探量。 |
| 机械臂专用 `*_MM` | mm，函数会按需换算成 0.1 mm | `ANCHOR_TO_NEIGHBOR_APPROACH_MM=30` 为 30 mm。 |
| ID4、ID5 位置 | ° | ID4 闭爪基础值 −10°，ID5 2 号槽常用 −5°。 |
| 视觉误差、判稳、舵机功率 | px、帧、ms、mW | `LOCK_STABLE_MS` 与 `LOCK_CONFIRM_FRAMES` 同时满足才锁定邻位。 |
| 轮组速度与加速时间 | rpm、s | `MOVE_RPM=140`，`ACCELERATION_TIME_S=1.5`。 |

带 `*_SETTLE_MS` 的参数主要调轴动作完成后的停稳和相机读帧时机。带 `*_WAIT_MS` 的值可能是流程等待，也可能是在驱动器没有到位状态时使用的机械等待。M5 步进电子速度用脉冲单位，M6/M7 用 TTL 驱动命令单位，ID5 用 °/s。

## 推荐标定顺序

1. **轴与零位。** 检查 M5、M6、M7 零位和 ID4/ID5 绝对角方向，确认底盘四轮轮序、接线及车头方向。将每一组改动记成「环境 / 文件 / 参数 / 实测结果」。
2. **底盘。** 用已知直线距离复测两个场地轴，按「新比例 = 旧比例 × 指令距离 ÷ 实际距离」修正位移。再看转向和航向容差。底盘整体比例稳定后才调单个功能区停车点。
3. **储料盘。** 先确认各槽 ID5 角和 M5/M6 对中，再调入盘、取盘及回存的 M7 深度和夹爪。从 1 号到 3 号逐一验证。
4. **原料区。** 先测相机在 M7 高位是否能取得稳定色号，标定固定参考点与夹取深度，再核对同批三件顺序、邻位锁定以及离场复位。
5. **地面数字位。** 先让相机对准 2 号位，再标定 3 号侧位角和伸长。1 号由 2/3 的几何关系得到，最后用 `Digit1PredictionConfig` 按启停区与作业区细调。平面位置对齐后再调放置、取回及叠放的 M7。第二轮分别复测数字 2 锚点与暂存 2 号环圆心。
6. **整车复测。** 固定地图和障碍表，用同一组合法二维码跑完整两轮，沿串口状态确认抓取顺序、槽位、地面数字位和回停结果。

每次修改后以实际环境名重新编译，例如 `pio run -e stm32h750grid`。机架、轮径或物料变化时，先重复相关独立测试，再烧录整车版本。
