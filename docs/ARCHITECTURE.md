# 整车架构与运行流程

本文描述 `stm32h750grid` 和 `stm32h750` 的正式任务。两者共用任务解析和机械臂动作，底盘选路由各自的环境决定。独立测试入口见 [README](../README.md#选择固件环境)。

## 模块与数据流

| 模块 | 职责 |
|---|---|
| [src/main.cpp](../src/main.cpp) | 连接 Arduino 的 `setup()`、`loop()` 与 RobotApp |
| [RobotApp](../lib/RobotApp/RobotApp.cpp) | 处理串口屏、PB9、扫码、IMU，推进整车状态机 |
| [Scan](../lib/Scan/Scan.cpp)、[TaskPlanner](../lib/TaskPlanner/TaskPlanner.cpp) | 读取二维码，验证四段任务格式，生成每批的颜色、槽号和目标数字位 |
| [Chassis](../lib/Chassis/Chassis.cpp)、[GridRobotNavigator](../lib/GridRobotNavigator/) | 轮组运动，网格路线执行，车体行驶方向和到站校正 |
| [ArmController](../lib/ArmController/ArmController.cpp)、[GripperController](../lib/GripperController/GripperController.cpp) | 机械臂轴、夹爪和储料盘的调用接口 |
| [RawPickupTask](../lib/FinalTask/RawPickupTask.cpp)、[RawPickupRuntime](../lib/RawPickupRuntime/RawPickupRuntimeImpl.h) | 原料相机识别、抓料、按序入盘和离场复位 |
| [DigitAreaTask](../lib/FinalTask/DigitAreaTask.cpp)、[StorageRuntime](../lib/StorageRuntime/StorageRuntimeImpl.h) | 开环目标位、取盘、地面放料、取回和叠放 |
| [DigitAreaRuntime](../lib/DigitAreaRuntime/DigitAreaRuntimeImpl.h) | 地面坐标和动作辅助函数，供正式作业和视觉测试共用 |

## 外设与坐标

表中引脚以 MCU 的收发方向为准。外设 TX 接主控 RX，外设 RX 接主控 TX。

| 外设 | 固件配置 |
|---|---|
| TJC 串口屏 | RX PB15，TX PB14，115200，接收障碍表和选区指令 |
| 扫码模块 | RX PE0，TX PE1，定义在 [Scan.h](../lib/Scan/Scan.h) |
| HWT101 | RX PD9，TX PD8，见 [JY901.h](../lib/JY901/JY901.h) |
| 原料视觉串口 | RX PE7，TX PE8，接收物料色号和图像中心偏差 |
| M6/M7 TTL 步进轴 | RX PA3，TX PA2，ID6 水平伸缩，ID7 竖直升降 |
| ID4/ID5 总线舵机 | RX PC7，TX PC6，ID4 为夹爪，ID5 为储料盘 |
| M5 机械臂底座 | STEP PB11，DIR PE15，EN PE10 |
| 网格环境调试串口 | RX PC11，TX PC10，115200 |
| 启动键 | PB9，低有效，消抖时间由 `RobotConfig.h` 配置 |

场地原点在左下角，`+X` 向右，`+Y` 向上。车体中心坐标用 mm。场地航向以 `+X` 为 0°，`+Y` 为 90°，`-X` 为 180°，`-Y` 为 −90°。机械臂 M5 使用自己的工作零位，角度命令通常为 0.1°，M6/M7 为 0.1 mm。M7 高位为 0，数值增大表示下降。

## 上电到出发

1. 网格版等待串口屏发来障碍表和启停区号。空表 `OBS:0` 也会标记接收完成。固定节点版等待选区。网格版根据选区选择地图并校验整条路线。
2. 选区后初始化机械臂和储料盘。ID4 闭爪，M5 转至 `M5_STOW_ANGLE`，M6 按 `M6_START_EXTENSION_TENTH_MM` 并行伸出。当前分别为 145°、70 mm。
3. PB9 启动后收回 M6，再松爪并准备底盘出发。正向摆车是地图对齐的前提，启动时以 IMU 读数对齐场地航向。
4. 第一轮出发去二维码区。网格车沿进场段读码，未读到时在二维码区搜索。读到合法任务码后，从当前行驶位置规划到原料区。数据格式和槽位规则见 [代码走读](CODE_ANALYSIS_2026-10-31.md#二维码怎样变成每轮任务)。

## 两轮作业

~~~mermaid
flowchart LR
    A[选区并启动] --> Q[二维码区读取任务]
    Q --> R[原料区按颜色取三件]
    R --> T[暂存区按数字放料并取回]
    T --> C[粗加工区放料]
    C -->|第一轮完成| R
    C -->|第二轮完成| F[返回启停区]
~~~

### 原料区 `RAW_PICKUP`

到站后保持 M7 高位并接收颜色帧。当前以固定工位为默认，先锁定适合抓取的 M5/M6 参考，随后等待任务色来到识别范围。命中后才下降抓取。黑色使用独立的 M7 深度和夹爪参数。

每件入盘后先抬 M7、收 M6、让 M5 回工作零位，再把 ID5 转到下一件的目标槽。第一件在实际入盘时对槽，下一件入盘前复查 ID5。整批完成后的离场复位先处理机械臂，再由服务循环让 ID5 回避让位并等待停稳。详见 [原料区标定](RAW_MATERIAL_POSITIONING.md)。

### 暂存区 `TEMPORARY_PROCESS`

按二维码从储料盘依次取三件。2 号地面位使用中间预伸长，3 号位使用中间预伸长加侧位量，1 号位由 2/3 号的平面坐标和选区补偿推算。取盘后转 M5、伸 M6、下降 M7，再松爪。三件放完后按相同顺序用下发的落点取回原槽。

### 粗加工区 `COARSE_PROCESS`

第一轮使用本区的开环预伸长配置平放，并记录各数字位的下发坐标。第二轮根据每件颜色匹配第一轮的目标数字，复用对应落点，使用较浅的叠放深度。行驶和到站准备中跳过数字扫描和圆心校正，停稳后直接开始取放。

### 离站与完成

底盘负责路段完成判定，机械臂通过 `arm.service()` 处理异步复位。下个工作区到站过早时，`ARM_RESET_WAIT` 会等动作链结束再绑定该区控制对象。网格车到站与转弯时用 HWT101 检查航向。第二轮作业结束后返回所选启停区，显示统计页。

## 异常与观察位置

| 状态或日志 | 读它能知道什么 |
|---|---|
| `WAIT OBS` | 网格车尚未收到完整合法的障碍表。确认 DONE 是否发送 `OBS:0` 或实际掩码。 |
| `NO PATH` | 起点、二维码搜索段、工作点净空或中间路径检查失败。核对选区、障碍表、车体尺寸和地图。 |
| `WAIT_QR_RESULT` | 任务码仍未通过检查。确认二维码读头串口、码格式和颜色字符。 |
| `RAW MEMORY previous/current/next` | 原料三个颜色记忆槽及观察结果，二维码文本框继续显示任务。 |
| `DIGIT OPEN LOOP` | 当前地面作业采用的 M5/M6 命令，输出的单位分别为 0.1°、0.1 mm。 |
| `ARMERR` | 机械臂初始化、坐标准备或区域任务失败。先查调试串口的具体错误，再按 PB9 重试当前区域。重试前核对已夹和已入盘的物料。 |
| `GRID_CHASSIS_ERROR` | 网格腿执行失败或航向数据问题。查第一个故障日志，再核对运动和 IMU 配置。 |

整车选区时收到 `SEL:3` 进入停车演示。独立 `showcase` 每次触发重新识别数字 2、3，再放下、取回和复位。视觉演示的参数入口与整车开环放料的区别见 [机械臂动作参数](ARM_ACTION_PARAMETERS.md)。
