# 智能搬运机器人

STM32H750 固件负责启停区选择、路线规划、二维码解析、原料抓取、暂存取回和粗加工码垛。本文按「决赛第二阶段」分支说明操作和标定。整车网格环境用步进脉冲执行平移，并以 HWT101 陀螺仪校正航向。数字区按现有 M5/M6 预定位开环放料。

## 选择固件环境

| 环境 | 用途 | 入口 |
|---|---|---|
| `stm32h750grid` | 整车两轮任务，按选区和障碍物输入规划路线 | [main.cpp](src/main.cpp) |
| `stm32h750` | 整车两轮任务，按固定节点和启停区地图行驶，PlatformIO 默认环境 | [main.cpp](src/main.cpp) |
| `gridchassistest` | 网格底盘独立验证，功能区到点停留 3 s | [GridChassisTest.cpp](src/tests/GridChassisTest.cpp) |
| `straightlinetest` | 按启停区 1 的原料区和粗加工区坐标跑直线往返 | [StraightLineTest.cpp](src/tests/StraightLineTest.cpp) |
| `opschassistest` | 按独立路线测试 OPS 修正及无反馈时的脉冲估算 | [OpsChassisTest.cpp](src/tests/OpsChassisTest.cpp) |
| `armtest` / `blackpicktest` | 原料区三件取料 / 单件黑色取料到 2 号槽 | [ArmTest.cpp](src/tests/ArmTest.cpp) |
| `storagetest` / `pickstoragetest` | 验证储料盘放料 / 取料 | [测试入口](src/tests/) |
| `puttest` / `blackdigit2test` | 验证视觉定位后地面放料 / 2 号槽黑色放到地面 2 号位 | [PutTest.cpp](src/tests/PutTest.cpp) |
| `showcase` | 停车演示数字识别、放料和按序取回 | [Showcase.cpp](src/tests/Showcase.cpp) |
| `moveonlytest` / `m5swingtest` / `m7digitheighttest` / `gripperclosedtest` / `lighttest` | 底盘固定路线、M5、M7、ID4、补光灯的独立验证 | [测试入口](src/tests/) |

在项目目录执行以下命令。烧录时选择对应环境，调试串口波特率为 115200。

~~~powershell
pio run -e stm32h750grid
pio run -e stm32h750grid -t upload
pio device monitor -e stm32h750grid
~~~

固件生成于 `.pio/build/stm32h750grid/firmware.bin`。项目的上传命令见 [platformio.ini](platformio.ini)，使用 CMSIS-DAP 和 SWD。机械臂上电前置于 M5 工作零位、M6 近端、M7 高位。

Windows 命令行找不到 `pio` 时，可使用 PlatformIO IDE 的终端。如果使用默认虚拟环境安装，也可以在项目目录执行 `& "$env:USERPROFILE/.platformio/penv/Scripts/platformio.exe" run -e stm32h750grid`。

## 整车操作

1. 按抽签的启停区摆车，车体中心对准对应地图的停车坐标，车头朝场地 `+Y`。
2. 网格整车在串口屏选好障碍后按 DONE。空场也要发送 `OBS:0`。随后发送所选启停区的 `SEL:1` 或 `SEL:2`。固定节点整车直接选启停区。屏幕显示 `WAIT OBS` 时检查障碍表，显示 `NO PATH` 时检查障碍、停车坐标和车辆净空。
3. 选区完成后，机械臂闭爪并准备起步姿态。按 PB9 启动，程序先收回 M6，再松爪发车。网格车接近二维码区时可读取任务码，码有效后用当前位置规划后续路线。
4. 每轮依次到原料区、暂存区、粗加工区。原料区按二维码颜色顺序抓三件并入盘。暂存区按数字位置放料，三件放完后按相同顺序夹回。粗加工区第一轮平放，第二轮叠到第一轮同色工件的位置。
5. 第二轮粗加工完毕后回到选定的启停区，运行结束进入统计页。整车待选区时收到 `SEL:3` 可进入停车展示。

任务码为 `CCC+PPP+CCC+PPP`。例如 `X34+213+43X+231` 中，首轮依次抓黑、蓝、绿，在暂存区依次放到 2、1、3 号位。普通颜色可用 `1`、`2`、`3`、`4`、`6`，黑色为大写 `X`。有黑色时为它保留储料盘 2 号槽，其余两件按任务顺序用 1、3 号槽。任务码会保留在运行页的二维码文本框。

## 常用调参

| 调什么 | 从哪里改 |
|---|---|
| 网格车跑偏、停车偏位 | 先检查地图 X/Y 位移补偿，再改各区停车点。[网格底盘和地图](docs/GRID_CHASSIS_TEST.md) |
| 平移、转向速度与加速时间 | 网格车用 [GridChassisTest/Config.h](include/GridChassisTest/Config.h)，固定节点车用 [MotionConfig.h](include/MotionConfig.h)。 |
| 原料区识别不到或抓偏 | 检查高位相机中心、建立参考的稳定时间和夹取 M7 深度。[原料区标定](docs/RAW_MATERIAL_POSITIONING.md) |
| ID4 开合、ID5 转盘、取盘和回存 | 按动作查 `ArmActionConfig` 或黑色专用配置。[机械臂调参](docs/ARM_ACTION_PARAMETERS.md) |
| 数字区落点偏移 | 先校停车点和作业朝向，再调 M5/M6 开环目标和 M7 放料深度。[开环放置](docs/ARM_ACTION_PARAMETERS.md#数字区开环放置) |
| 颜色顺序和日志 | 查相机帧、确认条件和闭爪后的记忆轮换。[原料颜色记忆](docs/RAW_MATERIAL_MEMORY.md) |

M1–M4 是底盘轮组，M5 是机械臂底座。M5 参数单位通常为 0.1°，M6/M7 为 0.1 mm。M7 从高位零点向下计量。ID4 是夹爪，ID5 是储料盘，两者角度单位为度。修改后用对应 PlatformIO 环境重新编译，再用相应独立测试验证。

## 文档导航

赛题文件包含场地调整、黑色工件和启停区要求。[决赛第二阶段要求与说明（PDF）](taskforagent/2026年智能搬运赛项决赛第二阶段要求与说明.pdf)

| 文档 | 内容 |
|---|---|
| [整车流程和架构](docs/ARCHITECTURE.md) | 从接收命令到回停的状态、动作与数据流 |
| [参数调整索引](docs/PARAMETERS.md) | 按现象查文件、参数、单位与调试步骤 |
| [机械臂动作参数](docs/ARM_ACTION_PARAMETERS.md) | 原料、储料盘、数字区、黑色物料及舵机的参数对应表 |
| [网格底盘与路径规划](docs/GRID_CHASSIS_TEST.md) | 输入协议、地图、障碍物配置、IMU 和单底盘测试 |
| [原料区工位标定](docs/RAW_MATERIAL_POSITIONING.md) | 默认固定点和可选邻位、底盘补偿、原料入盘时序 |
| [原料颜色顺序记忆](docs/RAW_MATERIAL_MEMORY.md) | 原料颜色确认、锁定、轮换、串口诊断 |
| [OPS 底盘独立测试](docs/OPS_CHASSIS_TEST.md) | 接线、反馈切换、速度参数和故障排查 |
| [代码解析与调试走读](docs/CODE_ANALYSIS_2026-10-31.md) | 对照源码定位各功能入口和当前赛题实现 |
