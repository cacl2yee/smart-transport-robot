# 机械臂与储料盘参数

正式作业以 [ArmActionConfig.h](../include/ArmActionConfig.h) 的各动作组为入口。黑色物料有独立的取料、入盘、取盘、放置和夹回参数。先确定出问题的动作，再改该动作读取的配置。

## 单位与轴

| 名称 | 作用 | 命令单位 |
|---|---|---|
| M5 | 机械臂底座 | 0.1°。例如 `-1100` 为 −110°。 |
| M6 | 水平伸缩 | 0.1 mm。正值向外伸，`300` 为 30 mm。 |
| M7 | 升降 | 0.1 mm。高位为 0，`630` 表示向下 63 mm。 |
| ID4 | 夹爪旋转舵机 | 绝对角度 °。开爪、闭爪、松料分别调。 |
| ID5 | 储料盘绝对角度舵机 | 圈内位置 °，速度指令 °/s。 |

[ArmConfig.h](../include/ArmConfig.h) 中 `M5_WORK_ANGLE=0` 是工作零位，`M5_STOW_ANGLE=1450` 和 `M6_START_EXTENSION_TENTH_MM=700` 控制选区后的准备姿态。M6 公共负向限位为 `M6_MIN_POSITION_TENTH_MM=-60`（−6 mm）。原料区正向上限 157 mm 在 [RawMaterialPositionConfig.h](../include/RawMaterialPositionConfig.h)，数字区和取盘后端的 `HORIZONTAL_MAX_POSITION=1700` 在 [StorageRuntimeImpl.h](../lib/StorageRuntime/StorageRuntimeImpl.h)。M5 后端的软件范围是 −180° 到 345°，实机可用范围取决于装配和周围净空。

## 普通物料各动作的入口

以下数值以当前分支为例。每个动作组选用自己的速度、夹爪角度和等待。

| 动作 | 参数组 | 常用调节点与当前值 |
|---|---|---|
| 原料盘夹取 | `RawPick` | `M7_PICK_POSITION_TENTH_MM=630`。可选邻位各自用 `M7_PICK_PREVIOUS_POSITION_TENTH_MM`、`M7_PICK_NEXT_POSITION_TENTH_MM`，均为 430。 |
| 原料区放入储料盘 | `RawToStorage` | `M7_POSITION_TENTH_MM=380`，ID5 速度 200°/s，松爪 −50°。 |
| 从储料盘取出 | `StoragePick` | `M7_POSITION_TENTH_MM=400`，ID5 速度 200°/s，张爪 −42°。 |
| 暂存区放到地面 | `GroundPlace` | `M7_POSITION_TENTH_MM=1440`，松爪 −80°。 |
| 暂存区从地面取回 | `GroundPick` | M6 先到位，M7 先下到 `M7_APPROACH_POSITION_TENTH_MM=1300`，再到 `M7_POSITION_TENTH_MM=1470` 闭爪。 |
| 从暂存区回存 | `GroundToStorage` | 入盘 M7 深度 38 mm，ID5 速度 200°/s，松爪 −42°。 |
| 粗加工区第一层 | `TemporaryPlace` | M7 深度 144 mm。代码沿用 `Temporary` 命名。 |
| 粗加工区第二层 | `TemporaryStack` | M7 深度 80 mm，使用第一层落点作为平面基准。 |
| 驶离工作区 | `RawReset` / `Reset` | 原料区用 `RawReset`，数字区用 `Reset`。ID5 回避让角的参数在 `StorageRuntimeImpl.h`。 |
| 独立放盘测试 | `StoragePlaceTest` | `storagetest` 的 M7 深度 50.8 mm，ID5 速度 400°/s。 |

`RawToStorage`、`StoragePick`、`GroundToStorage` 分别有一套三槽位姿。三套普通件配置当前使用相同的基础标定值，可以分动作修改。

| 参数 | 1 号 | 2 号 | 3 号 |
|---|---:|---:|---:|
| `ID5_SLOT_ANGLES_DEG` | −79° | −5° | 78° |
| `M5_SLOT_ANGLES_TENTH_DEG` | −1080 | −1100 | −1090 |
| `M6_SLOT_POSITIONS_TENTH_MM` | 0 | −20 | −20 |

调 ID5 使对应槽旋到进入位置，再用同动作的 M5/M6 对齐槽中心。原料每件入盘后先抬升 M7、收 M6、让 M5 回工作零位，再依据下一件目标槽提前转 ID5。提前转槽继续读取下一件所属入盘组的 `ID5_SPEED`。普通入盘动作使用 `RawToStorage::M6_RETRACT_VELOCITY`、`M6_RETRACT_ACCELERATION`、`M6_RETRACT_SETTLE_MS` 标定收臂。

功能区退出的 ID5 初始角由 [StorageRuntimeImpl.h](../lib/StorageRuntime/StorageRuntimeImpl.h) 的 `STORAGE_INITIAL_ANGLE`（−91°）决定。速度用 `STORAGE_SERVO_SPEED`（200°/s），停稳用 `STORAGE_RESET_SETTLE_MS`（500 ms）。调慢 ID5 后同时检查实际回位所需时间。

## 数字区开环放置

`stm32h750grid` 和 `stm32h750` 在 [DigitAreaTask.cpp](../lib/FinalTask/DigitAreaTask.cpp) 的 `makeOpenLoopDigitPoses()` 建立目标。这里沿用 [ArmActionConfig.h](../include/ArmActionConfig.h) 的 `DigitScan` 命名来读取原预伸长参数。

| 位置或动作 | 调参入口 | 当前规则 |
|---|---|---|
| 2 号地面位 | `DigitScan::M6_INITIAL_POSITION_TENTH_MM` | M5 工作零位，M6 为 300（30 mm）。 |
| 3 号地面位 | `DigitScan::DIGIT3_M5_OFFSET_TENTH_DEG` | 相对 2 号位转 −45°。 |
| 3 号的伸长量 | `TEMPORARY_SIDE_M6_EXTENSION_TENTH_MM` 或 `COARSE_SIDE_M6_EXTENSION_TENTH_MM` | 对应暂存、粗加工。当前各加 360（36 mm），基础目标合计 66 mm。 |
| 1 号地面位 | [Digit1PredictionConfig.h](../include/Digit1PredictionConfig.h) | 由 2、3 的 M5/M6 转成平面坐标，计算 `P1=2*P2-P3`，转回关节坐标再叠加选区、本作业区的补偿。 |
| 单数字位放置微调 | 相应放料组的 `M5_TARGET_OFFSETS_TENTH_DEG`、`M6_TARGET_OFFSETS_TENTH_MM` | 数组按数字 1、2、3 排列。 |
| 暂存地面取回 | `GroundPick` 的 M5/M6 偏移及两段 M7 深度 | 以当轮实际下发的放料坐标为基准。 |
| 粗加工第二层 | `TemporaryStack` | 沿用第一层记录的下发坐标，并应用叠放组的微调和高度。 |

开环放料直接使用上述位置和动作偏移。相机 Y 补偿、数字识别后的额外 M6 伸长以及第二轮底层圆心校正对应视觉流程。若三个位置整体偏移，先校对停车点与车头角度。若只有一个数字落点偏，再调该位的放置偏移。修改 2、3 号基础值也会改变 1 号推算值。

## 黑色物料

任务码用大写 `X`，储料盘用 2 号槽。各配置中的 M5/M6/M7 位置仍为 0.1°、0.1 mm。

| 动作 | 配置与当前值 |
|---|---|
| 原料高位识别后抓黑色 | [BlackPickupTestConfig.h](../include/BlackPickupTestConfig.h) 的 `M7_PICK_POSITION_TENTH_MM=530`，张爪 −80°、闭爪 −14°，闭爪命令 170 ms。 |
| 黑色入盘或从地面回存 | 同文件 `Place`，ID5 −5° / 200°/s，M5 −110°，M6 −2 mm，M7 下探 45 mm。 |
| 网格整车从 2 号槽取黑色 | [BlackDigit2TestConfig.h](../include/BlackDigit2TestConfig.h) 的 `TrayPick`，ID5 −5° / 200°/s，M7 下探 30 mm。 |
| 网格整车黑色地面放置 | 同文件 `Place`，M7 下探 126 mm。开环起始 M6 读取 `Scan::M6_INITIAL_POSITION_TENTH_MM`，当前 30 mm。 |
| 黑色从地面夹回、第二层叠放 | [BlackMaterialConfig.h](../include/BlackMaterialConfig.h) 的 `DigitPick`（最终下探 129 mm）和 `DigitPlace::STACK_M7_DEPTH_TENTH_MM`（62 mm）。网格叠放组合在 `GridDigit::STACK_PLACE`。 |
| 固定节点整车从 2 号槽取黑色及放置 | [BlackMaterialConfig.h](../include/BlackMaterialConfig.h) 的 `TrayPick`（取盘下探 39 mm）与 `DigitPlace`。 |

`blackpicktest` 验证从原料盘抓黑色入 2 号槽。测试 `blackdigit2test` 先用相机对准数字 2，再取出 2 号槽的黑色物料并放到地面。该测试的相机 X/Y 增益、稳定帧、搜索步长和识别 M7 高度在 `BlackDigit2TestConfig::Scan`。

## 速度、夹爪和等待怎么调

- M5 的 `M5_MAX_SPEED_PPS`、`M5_ACCELERATION_PPS2` 以步进脉冲每秒及每秒平方配置。抖动或到位偏差优先核对机械阻力和加速度。
- M6 的 `M6_VELOCITY`、`M6_ACCELERATION` 和 M7 的 `M7_LIFT_*`、`M7_DOWN_*` 沿用 TTL 驱动器速度、加速度命令单位。加速度下发时限幅至 0～255。动作后的固定等待由 `M6_SETTLE_MS`、`M7_SETTLE_MS` 分开设置。
- `TIME_COEFFICIENT` 对采用相位换算的参数生效。等待乘系数，速度除以系数，加速度除以系数的平方。直接 `delay` 的额外等候、部分夹爪命令使用原始毫秒值，按对应参数注释确认。
- 普通取料的 `GRIPPER_CLOSE_TIME_MS` 调 ID4 闭合命令时长，`AFTER_GRIPPER_CLOSE_MS` 调发出闭合命令到抬升前的等待。抓不牢先检查夹合物料时的角度、功率与停稳，再调速度。两套黑色测试分别调 `GRIPPER_CLOSE_TIME_MS` 或 `TrayPick::CLOSE`。
- 放下工件时查 `M7_POSITION_TENTH_MM`、`EXTRA_M7_TRAVEL_WAIT_MS`、`BEFORE_RELEASE_MS` 与 `GRIPPER_RELEASE_ANGLE_DEG`。先把释放位置调平，再调松爪时间和抬升前停留。

独立视觉测试的查找深度和容差见 `DigitScan`，相机 Y 修正及搜索时间见 [VisionConfig.h](../include/VisionConfig.h)。调试顺序可按 **单槽取放 → 原料单件 → 数字区单点 → 整车两轮** 逐步核对。
