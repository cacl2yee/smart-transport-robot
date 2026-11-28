# 机械臂动作独立参数

取放动作统一在 `include/ArmActionConfig.h` 调整。每个动作都有自己的数值，初始值相同也不互相引用。`ArmConfig.h` 中保留硬件布局、行程下限及整车接口别名；运行库中的 `Config::*` 为兼容名称，不再作为第二份调参入口。

## 按动作选择参数组

下表名称前均加 `ArmActionConfig::`。

| 参数组 | 使用场景 | M7当前目标（0.1mm） |
|---|---|---|
| `RawPick` | 原料转盘最高位识别，确认颜色后直接下降夹取 | 识别0（固定最高位）；夹取650 |
| `RawToStorage` | 原料夹起后放进储料盘 | 放置345 |
| `StoragePick` | 从储料盘夹取，整车及PickStorageTest | 夹取345 |
| `GroundPick` | 粗加工区从地面取回物料 | 接近1300；夹取1400 |
| `GroundPlace` | 放到粗加工区地面，及PutTest独立放置 | 放置1400 |
| `TemporaryPlace` | 第一轮暂存区平放 | 放置1400 |
| `TemporaryStack` | 第二轮暂存区码垛放置 | 放置750 |
| `GroundToStorage` | 地面取回后放进储料盘 | 放置345 |
| `StoragePlaceTest` | 独立StorageTest放置 | 放置345 |
| `DigitScan` | 粗加工和第一轮暂存数字识别、途中预下降 | 识别1300 |
| `TemporaryScan` | 第二轮暂存只识别2号环物料圆心、途中预下降 | 识别1100 |
| `Reset` | 数字区复位、通用轴控制 | 高位0 |
| `RawReset` | 原料区离场复位 | 高位0 |

`StoragePlaceTest` 单独保留，是因为原测试与整车回存的松爪角度、等待本来就不同。调试整车地面回存应修改 `GroundToStorage`，不能用StorageTest的值代替。原料区松爪角度为-50°、地面回存为-42°，本次均保持原值。

## 每组的运动参数

每组都独立声明以下参数，动作函数进入时选择本组，退出或提前返回时恢复原参数组。M5/M6以及安全抬升动作也读取当前组，避免只分开M7高度而仍共用速度。

| 参数 | 单位与作用 |
|---|---|
| `TIME_COEFFICIENT` | 时间系数，当前0.7；必须大于0，建议先维持原值 |
| `M5_MAX_SPEED_PPS` | M5最高脉冲速度，step/s |
| `M5_ACCELERATION_PPS2` | M5脉冲加速度，step/s² |
| `M6_VELOCITY` | M6协议速度，时间缩放后仅保留16位协议字段边界65535 |
| `M6_ACCELERATION` | M6协议加速度档位，时间缩放后限制在1..255以符合8位协议字段 |
| `M6_SETTLE_MS` | M6命令后的固定运动等待，乘时间系数 |
| `M7_LIFT_VELOCITY` | 本动作抬升M7的协议速度 |
| `M7_LIFT_ACCELERATION` | 本动作抬升M7的协议加速度 |
| `M7_SETTLE_MS` | M7命令后的固定运动等待，乘时间系数 |

原料夹起后、M7已升高、转向储料盘前的M6收回使用 `RawToStorage` 内独立的三项参数：

| 参数 | 当前值 | 作用 |
|---|---|---|
| `M6_RETRACT_VELOCITY` | 7200 | 收回协议速度，原6000，提高20% |
| `M6_RETRACT_ACCELERATION` | 110 | 收回协议加速度，原100 |
| `M6_RETRACT_SETTLE_MS` | 270ms | 收回后的运动等待，原300ms |

这三项仍使用 `RawToStorage::TIME_COEFFICIENT` 缩放；当前系数0.7时等待约189ms。`RawToStorage::M6_VELOCITY` 等通用项继续用于盘位伸出，视觉补偿使用 `RawPick` 运动参数。

原料旧代码将100000写入uint16_t，实际得到34464；将300写入uint8_t，实际得到44。M5速度和加速度已取消60000软件上限，分别按本动作配置值除以时间系数、时间系数的平方后直接下发给AccelStepper。M6/M7的TTL速度也已取消60000软件上限，时间缩放后仅保留1..65535的16位协议字段范围；加速度档位仍保留1..255的8位协议字段范围，防止超范围转换后回绕。修改主控无法让现有1字节加速度字段表示大于255的档位。协议字段范围不代表驱动器允许的最高转速，实际合法范围需按驱动器型号和固件确认。这里的速度和加速度是缩放前参数。

## 高度与槽位坐标

M7深度均从软件高位零点向下计，750表示下降75mm。增大表示下降更深，不是离地更高。不同动作的深度不再由其他动作计算，例如 `GroundPick::M7_POSITION_TENTH_MM` 和 `GroundPlace::M7_POSITION_TENTH_MM` 都写1400，但互不影响；放置深度也不再写成“识别深度+100”。

`RawToStorage`、`StoragePick`、`GroundToStorage`、`StoragePlaceTest` 各自拥有：

| 参数 | 意义 |
|---|---|
| `ID5_SLOT_ANGLES_DEG[3]` | 1/2/3号槽对应的ID5储料盘角度，degree |
| `M5_SLOT_ANGLES_TENTH_DEG[3]` | 三个槽对应的M5底座角度，0.1 degree |
| `M6_SLOT_POSITIONS_TENTH_MM[3]` | 三个槽对应的M6位置，0.1mm；仍受公共行程限制 |
| `ID5_SPEED` | 本动作转动储料盘的舵机速度 |
| `M7_POSITION_TENTH_MM` | 本动作夹取或放置深度 |
| `M7_DOWN_VELOCITY` / `M7_DOWN_ACCELERATION` | 本动作下降速度和加速度 |

地面的M5/M6目标由视觉坐标或第二轮耦合坐标提供，`GroundPick`、`GroundPlace`、`TemporaryPlace`、`TemporaryStack` 还可通过 `M5_TARGET_OFFSETS_TENTH_DEG[3]`、`M6_TARGET_OFFSETS_TENTH_MM[3]` 各自增加机械校准量。三个值依次对应1/2/3号环，默认均为0。第一轮暂存保存包含该组偏移的实际放置目标，供第二轮单点耦合使用。

## 夹爪和等待

夹取动作使用自己的 `GRIPPER_OPEN_*` 和 `GRIPPER_CLOSE_*`，放置动作使用自己的 `GRIPPER_RELEASE_*`。后缀 `ANGLE_DEG`、`TIME_MS`、`POWER_MW` 分别表示角度、命令时长和功率。

- `RawPick::GRIPPER_OPEN_TIME_MS` 为原 `openMax()` 的300ms，不乘时间系数；该命令功率仍为0。
- 地面三组放置的 `GRIPPER_RELEASE_TIME_MS` 同样保留原 `openMax()` 的300ms直接命令，功率为0。
- 储料盘夹取、地面夹取的张爪/闭爪时长，以及两条储料盘放置路径的松爪时长，乘本动作时间系数。
- `GRIPPER_OPEN_SETTLE_MS`、`AFTER_GRIPPER_CLOSE_MS`、`AFTER_RELEASE_MS` 乘本动作时间系数。
- `BEFORE_GRIPPER_CLOSE_MS`、`BEFORE_RELEASE_MS`、`EXTRA_M7_TRAVEL_WAIT_MS` 保持原有直接毫秒等待；原料到位查询 `M7_ARRIVAL_TIMEOUT_MS` 也不缩放。
- `RawPick::SECOND_ROUND_ENTRY_OPEN_*` 独立控制第二轮原料区入场张爪，不跟随正常闭爪时间变化。
- `RawToStorage::POST_PICK_HIGH_HOLD_MS` 控制原料夹起后、入盘前的高位短暂停留。

夹爪功率0沿用原舵机库的命令语义，未改成其他功率值。物料夹取和放置仍遵循原有安全顺序：旋转M5/ID5前先抬高M7、收回M6。地面夹取后的同一次抬升移到夹取函数末尾，使用 `GroundPick` 的抬升参数；随后的回存函数看到已在高位，会跳过重复抬升。

## 识别参数

`RawPick` 的视觉增益、首件稳定阈值和等待参数集中在本组；`MATERIAL_SEARCH_TIMEOUT_MS=0` 表示原料识别/抓取不限时，两组邻位的 `RawMaterialPositionConfig.h::SEARCH_TIMEOUT_MS` 同样设为0。`DigitScan` 与 `TemporaryScan` 分别有独立的视觉增益、容差、稳定帧数、等待、超时和M7识别速度。第二轮暂存仍只识别2号环，三件按原任务顺序码垛。改变识别参数不会改变独立的夹取或放置深度。

首次建立原料参考坐标的M6上限单独在 `RawMaterialPositionConfig.h::FirstReference::M6_MAX_POSITION_TENTH_MM` 设置，当前700（70mm）；邻位固定后使用原料区独立的总行程上限。

原料区的 `RawPick::M7_SCAN_POSITION_TENTH_MM` 固定为 0，首件 M5/M6 对准与后续等颜色均在最高位进行。确认目标后，M7 根据实际到达的固定工位选择下降深度，速度和加速度使用 `M7_PICK_VELOCITY`、`M7_PICK_ACCELERATION`。

现在位用 `M7_PICK_POSITION_TENTH_MM`，上一个用 `M7_PICK_PREVIOUS_POSITION_TENTH_MM`，下一个用 `M7_PICK_NEXT_POSITION_TENTH_MM`。单位均为 0.1 mm，正值表示从最高位向下的深度。

物理标定数据（相机安装高度、机械臂零臂长）、引脚、轴方向和行程限位不属于每次取放的动作参数，继续按原硬件配置管理。

## 识别2、3推算1的独立补偿

数字 1 的预测补偿参数在 `include/Digit1PredictionConfig.h`。整车按屏幕选择的启停区读取对应作业区的参数。

| 参数组（前缀 `Digit1PredictionConfig::`） | 生效场景 | M5 / M6 初始值 |
|---|---|---|
| `Zone1::Coarse` | 启停区 1 的粗加工区 | -25 / 35 |
| `Zone1::Temporary` | 启停区 1 的暂存区 | -25 / 35 |
| `Zone2::Coarse` | 启停区 2 的粗加工区 | -25 / 35 |
| `Zone2::Temporary` | 启停区 2 的暂存区 | -25 / 35 |
| `Showcase` | 展示放置与夹回 | -25 / 35 |
| `PutTest` | 独立放料测试 | -15 / 27 |

每组的 `M5_COMPENSATION_TENTH_DEG` 单位为 0.1°，例如 -25 表示角度减小 2.5°。`M6_COMPENSATION_TENTH_MM` 单位为 0.1 mm，例如 35 表示向外伸长 3.5 mm。

先将视觉记录的2、3号位转换到平面坐标，按`P1 = 2*P2 - P3`推算1号，再转换回M5/M6，叠加所选组的补偿，最后检查限位。2、3号位不叠加这组补偿。各动作已有的 `M5_TARGET_OFFSETS_TENTH_DEG[3]`、`M6_TARGET_OFFSETS_TENTH_MM[3]` 在取放时另行叠加，仍可分别调整。

粗加工区夹回使用已经补偿的记录姿态。第二轮粗加工和暂存区的单点耦合使用第一轮记录的坐标。展示每轮重新识别数字 2、3，并读取 `Showcase` 组。

## 验证与调参示例

储料盘夹取深度由345改为330，只改 `StoragePick::M7_POSITION_TENTH_MM`。原料入盘和地面回存仍分别读取自己的345。粗加工地面放置由1400改为1380，只改 `GroundPlace::M7_POSITION_TENTH_MM`；地面夹取、两轮暂存和数字识别保持各自的值。

配置检查运行 `python tests/test_arm_action_parameters.py`。检查通过交叉编译断言验证单组参数修改不会传播到其他组，并利用编译器对纯函数的常量折叠检查嵌套及提前返回时的参数恢复；不连接或驱动机器人。整车和十个独立入口仍需用PlatformIO编译，实际位置和运动效果需在实机上确认。
