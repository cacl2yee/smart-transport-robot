# 机械臂与储料盘参数

正式作业以 [ArmActionConfig.h](../include/ArmActionConfig.h) 的各动作组为入口。原料、储料盘、粗加工区与暂存区分别使用自己的取放参数。先确定出问题的动作，再改该动作读取的配置。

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
| 原料盘夹取 | `RawPick` | `M7_PICK_POSITION_TENTH_MM=630`。可选邻位各自用 `M7_PICK_PREVIOUS_POSITION_TENTH_MM`、`M7_PICK_NEXT_POSITION_TENTH_MM`，均为 600。 |
| 原料区放入储料盘 | `RawToStorage` | `M7_POSITION_TENTH_MM=370`，ID5 速度 400°/s，松爪 −50°。 |
| 从储料盘取出 | `StoragePick` | `M7_POSITION_TENTH_MM=390`，ID5 速度 400°/s，张爪 −42°。 |
| 粗加工区放到地面 | `GroundPlace` | `M7_POSITION_TENTH_MM=1480`，松爪 −80°。 |
| 粗加工区从地面取回 | `GroundPick` | M6 先到位，M7 先下到 `M7_APPROACH_POSITION_TENTH_MM=1300`，再到 `M7_POSITION_TENTH_MM=1460` 闭爪。 |
| 从粗加工区回存 | `GroundToStorage` | 入盘 M7 深度 37 mm，ID5 速度 400°/s，松爪 −42°。 |
| 暂存区第一层 | `TemporaryPlace` | M7 深度 148 mm。 |
| 暂存区第二层 | `TemporaryStack` | M7 深度 79 mm，使用第一层落点和第二轮圆心校正。 |
| 驶离工作区 | `RawReset` / `Reset` | 原料区用 `RawReset`，数字区用 `Reset`。ID5 回避让角的参数在 `StorageRuntimeImpl.h`。 |
| 独立放盘测试 | `StoragePlaceTest` | `storagetest` 的 M7 深度 34.5 mm，ID5 速度 400°/s。 |

`RawToStorage`、`StoragePick`、`GroundToStorage` 分别有一套三槽位姿。三套普通件配置当前使用相同的基础标定值，可以分动作修改。

| 参数 | 1 号 | 2 号 | 3 号 |
|---|---:|---:|---:|
| `ID5_SLOT_ANGLES_DEG` | −79° | −5° | 78° |
| `M5_SLOT_ANGLES_TENTH_DEG` | −1080 | −1100 | −1090 |
| `M6_SLOT_POSITIONS_TENTH_MM` | 0 | −20 | −20 |

调 ID5 使对应槽旋到进入位置，再用同动作的 M5/M6 对齐槽中心。在原料区，机械臂到高位并收回 M6 后，ID5 先转到当前目标槽，随后 M5 转到入盘角。普通入盘动作使用 `RawToStorage::M6_RETRACT_VELOCITY`、`M6_RETRACT_ACCELERATION`、`M6_RETRACT_SETTLE_MS` 标定收臂。

功能区退出的 ID5 初始角由 [StorageRuntimeImpl.h](../lib/StorageRuntime/StorageRuntimeImpl.h) 的 `STORAGE_INITIAL_ANGLE`（−91°）决定。速度用 `STORAGE_SERVO_SPEED`（400°/s），停稳用 `STORAGE_RESET_SETTLE_MS`（500 ms）。调慢 ID5 后同时检查实际回位所需时间。

## 数字区视觉定位与码垛

两个整车环境在 [DigitAreaTask.cpp](../lib/FinalTask/DigitAreaTask.cpp) 内执行数字对准和第二轮锚点校正，识别与动作参数可分开标定。

| 调整对象 | 参数入口 | 当前值或规则 |
|---|---|---|
| 2 号数字初始扫描 | `DigitScan::M6_INITIAL_POSITION_TENTH_MM`、`M7_POSITION_TENTH_MM` | M6 先预伸 30 mm，M7 用识别深度 130 mm。 |
| 3 号预定位 | `DigitScan::DIGIT3_M5_OFFSET_TENTH_DEG`、`COARSE_SIDE_M6_EXTENSION_TENTH_MM`、`TEMPORARY_SIDE_M6_EXTENSION_TENTH_MM` | 以实测数字 2 为基准，当前 M5 加 −45°，侧位 M6 加 36 mm。 |
| 画面偏差反馈 | `DigitScan::VISION_X_GAIN`、`VISION_Y_GAIN`、`BASE_DIRECTION_SIGN`、`HORIZONTAL_DIRECTION_SIGN` | X 调 M5，Y 调 M6，先确认方向再调倍率。 |
| 识别到位 | `DigitScan::CENTER_TOLERANCE_PX`、`STABLE_FRAME_COUNT`、`VISION_SETTLE_MS` | 当前 2 px、连续 2 帧，视觉修正后等待 120 ms 基础值。 |
| 未见目标时搜索 | [VisionConfig.h](../include/VisionConfig.h) 的 `DIGIT_SEARCH_M6_INTERVAL_MS`、`DIGIT_SEARCH_M6_STEP_TENTH_MM` | 当前 1000 ms 后交替改变 M6，步长 40 mm，受 M6 行程约束。 |
| 1 号预测 | [Digit1PredictionConfig.h](../include/Digit1PredictionConfig.h) | 识别 2、3 后转为平面坐标，用 `P1=2*P2-P3` 推算。按启停区和粗加工／暂存选择独立的 M5 和 M6 偏移。 |
| 地面放置、取回微调 | 各实际动作组的 `M5_TARGET_OFFSETS_TENTH_DEG`、`M6_TARGET_OFFSETS_TENTH_MM` | 数组按数字 1、2、3 排列。 |
| 第二轮粗加工 | `DigitScan` 的数字 2 识别参数 | 用第二次数字 2 和第一次数字 2 的平面差平移整组坐标。 |
| 第二轮暂存圆心识别 | `TemporaryScan::M7_POSITION_TENTH_MM=1100`、`VISION_X_GAIN`、`VISION_Y_GAIN`、`CENTER_TOLERANCE_PX` | M7 下探 110 mm，识别第一层中间工件的圆心。 |
| 第二轮暂存下放 | `TemporaryStack::M7_POSITION_TENTH_MM=790` | M7 下探 79 mm 后释放，独立于圆心识别深度。 |

先确认数字 2 和 3 可以稳定对准，再调数字 1 的预测偏移。若某次到站三个位置整体偏，再检查车体停车点和航向。若平面都正确但放料或夹取不稳，按对应动作的 M7 与夹爪参数处理。第二轮单点校正只调整平移，作业朝向由底盘陀螺仪保证。

## 速度、夹爪和等待怎么调

- M5 的 `M5_MAX_SPEED_PPS`、`M5_ACCELERATION_PPS2` 以步进脉冲每秒及每秒平方配置。抖动或到位偏差优先核对机械阻力和加速度。
- M6 的 `M6_VELOCITY`、`M6_ACCELERATION` 和 M7 的 `M7_LIFT_*`、`M7_DOWN_*` 沿用 TTL 驱动器速度、加速度命令单位。加速度下发时限幅至 0～255。动作后的固定等待由 `M6_SETTLE_MS`、`M7_SETTLE_MS` 分开设置。
- `TIME_COEFFICIENT` 对采用相位换算的参数生效。等待乘系数，速度除以系数，加速度除以系数的平方。直接 `delay` 的额外等候、部分夹爪命令使用原始毫秒值，按对应参数注释确认。
- 普通取料的 `GRIPPER_CLOSE_TIME_MS` 调 ID4 闭合命令时长，`AFTER_GRIPPER_CLOSE_MS` 调发出闭合命令到抬升前的等待。抓不牢先检查夹合物料时的角度、功率与停稳，再调速度。当前原料普通取料闭合命令为 170 ms，取盘或地面取回均为 150 ms 基础值。
- 放下工件时查 `M7_POSITION_TENTH_MM`、`EXTRA_M7_TRAVEL_WAIT_MS`、`BEFORE_RELEASE_MS` 与 `GRIPPER_RELEASE_ANGLE_DEG`。先把释放位置调平，再调松爪时间和抬升前停留。

`puttest` 使用 `DigitScan::PUTTEST_SIDE_M6_EXTENSION_TENTH_MM` 验证独立数字视觉放料。整车分别读取粗加工和暂存的侧位量。调试顺序可按 **单槽取放 → 原料单件 → 数字区单点 → 整车两轮** 逐步核对。
