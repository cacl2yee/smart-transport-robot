# 智能搬运机器人

STM32H750 固件负责启停区选择、路线规划、二维码解析、原料抓取、粗加工区放料与取回，以及暂存区码垛。本文按「决赛第一阶段」分支的固件说明操作和标定。整车网格环境用步进脉冲执行平移，以 HWT101 校正航向，并使用视觉定位地面数字和第二轮的锚点。

## 选择固件环境

| 环境 | 用途 | 入口 |
|---|---|---|
| `stm32h750grid` | 整车两轮任务，按选区和障碍物输入规划路线 | [main.cpp](src/main.cpp) |
| `stm32h750` | 整车两轮任务，按固定节点和启停区地图行驶，PlatformIO 默认环境 | [main.cpp](src/main.cpp) |
| `gridchassistest` | 网格底盘独立验证，功能区到点停留 3 s | [GridChassisTest.cpp](src/tests/GridChassisTest.cpp) |
| `straightlinetest` | 按启停区 1 的原料区和粗加工区坐标跑直线往返 | [StraightLineTest.cpp](src/tests/StraightLineTest.cpp) |
| `opschassistest` | 按独立路线测试 OPS 修正及无反馈时的脉冲估算 | [OpsChassisTest.cpp](src/tests/OpsChassisTest.cpp) |
| `armtest` | 原料区三件取料，按黄、蓝、绿顺序独立验证 | [ArmTest.cpp](src/tests/ArmTest.cpp) |
| `storagetest` / `pickstoragetest` | 验证储料盘放料 / 取料 | [测试入口](src/tests/) |
| `puttest` | 验证数字识别、三个位姿推算，以及取盘后地面放料 | [PutTest.cpp](src/tests/PutTest.cpp) |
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
4. 每轮依次到原料区、粗加工区、暂存区。原料区按二维码颜色顺序抓三件，依次放入储料盘 1、2、3 号槽。粗加工区按数字位置放下三件，再按相同顺序夹回。暂存区第一轮平放三件，第二轮按第一轮的同色位置叠放。
5. 第一轮对准数字 2、3 后推算数字 1。第二轮粗加工定位数字 2，暂存区定位 2 号环底层物料圆心，分别用作本区的平移校正。第二轮暂存完毕后，整车返回所选启停区并显示统计页。整车待选区时收到 `SEL:3` 可进入停车展示。

任务码为 `CCC+PPP+CCC+PPP`，颜色字符为 `1` 至 `6`，地面数字为 `1` 至 `3`。例如 `234+213+432+231` 中，首轮依次抓黄、蓝、绿，在粗加工区依次放到 2、1、3 号位。运行页的二维码文本框持续显示已确认的任务码。

## 常用调参

| 调什么 | 从哪里改 |
|---|---|
| 网格车跑偏、停车偏位 | 先检查地图 X/Y 位移补偿，再改各区停车点。[网格底盘和地图](docs/GRID_CHASSIS_TEST.md) |
| 平移、转向速度与加速时间 | 网格车用 [GridChassisTest/Config.h](include/GridChassisTest/Config.h)，固定节点车用 [MotionConfig.h](include/MotionConfig.h)。 |
| 原料区识别不到或抓偏 | 检查高位相机中心、建立参考的稳定时间和夹取 M7 深度。[原料区标定](docs/RAW_MATERIAL_POSITIONING.md) |
| ID4 开合、ID5 转盘、取盘和回存 | 按动作查 `ArmActionConfig` 的独立参数组。[机械臂调参](docs/ARM_ACTION_PARAMETERS.md) |
| 数字区落点偏移 | 先校停车点、航向和数字识别中心，再按工位调视觉、M5/M6 偏移和 M7 放料深度。[数字区视觉定位](docs/ARM_ACTION_PARAMETERS.md#数字区视觉定位与码垛) |
| 颜色顺序和日志 | 查相机帧、确认条件和闭爪后的记忆轮换。[原料颜色记忆](docs/RAW_MATERIAL_MEMORY.md) |

M1–M4 是底盘轮组，M5 是机械臂底座。M5 参数单位通常为 0.1°，M6/M7 为 0.1 mm。M7 从高位零点向下计量。ID4 是夹爪，ID5 是储料盘，两者角度单位为度。修改后用对应 PlatformIO 环境重新编译，再用相应独立测试验证。

## 文档导航

第一阶段的任务要求和场地示意见[比赛命题与运行说明（PDF）](taskforagent/附件2-第十三届浙江省工创大赛-智能+工程创新赛道命题与运行（0710）.pdf)。

| 文档 | 内容 |
|---|---|
| [整车流程和架构](docs/ARCHITECTURE.md) | 从接收命令到回停的状态、动作与数据流 |
| [参数调整索引](docs/PARAMETERS.md) | 按现象查文件、参数、单位与调试步骤 |
| [机械臂动作参数](docs/ARM_ACTION_PARAMETERS.md) | 原料、储料盘、数字识别、粗加工和暂存码垛的参数对应表 |
| [网格底盘与路径规划](docs/GRID_CHASSIS_TEST.md) | 输入协议、地图、障碍物配置、IMU 和单底盘测试 |
| [原料区工位标定](docs/RAW_MATERIAL_POSITIONING.md) | 默认固定点和可选邻位、底盘补偿、原料入盘时序 |
| [原料颜色顺序记忆](docs/RAW_MATERIAL_MEMORY.md) | 原料颜色确认、锁定、轮换、串口诊断 |
| [OPS 底盘独立测试](docs/OPS_CHASSIS_TEST.md) | 接线、反馈切换、速度参数和故障排查 |
| [代码解析与调试走读](docs/CODE_ANALYSIS_2026-10-31.md) | 对照源码定位各功能入口和当前赛题实现 |
