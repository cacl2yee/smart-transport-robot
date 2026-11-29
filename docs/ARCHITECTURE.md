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
| [DigitAreaTask](../lib/FinalTask/DigitAreaTask.cpp)、[StorageRuntime](../lib/StorageRuntime/StorageRuntimeImpl.h) | 数字视觉定位、取盘、地面放料、取回和叠放 |
| [DigitAreaRuntime](../lib/DigitAreaRuntime/DigitAreaRuntimeImpl.h) | 数字相机帧解析、坐标推算和动作辅助函数，供正式作业和视觉测试共用 |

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
    R --> C[粗加工区放料并按序夹回]
    C --> T[暂存区放料]
    T -->|第一轮完成| R
    T -->|第二轮完成| F[返回启停区]
~~~

### 原料区 `RAW_PICKUP`

原料区停车后接收颜色帧。M7 保持高位，先用 M5/M6 校准一个抓取参考。当前已启用三工位邻位定位，程序根据颜色记忆选择现在／上一个／下一个位置，必要时预伸和补偿底盘。只有实测目标色满足抓取条件时才下降夹取。队列顺序来自二维码，储料盘固定按第 1、2、3 件使用 1、2、3 号槽。

入盘时抬升 M7、收回 M6，ID5 转到该件槽位，M5 再转到入盘角。伸缩和下探到放料位置后松开夹爪，再抬升 M7。连续夹取可复用工位参考，整批结束后恢复原停车基准并启动离场复位。详见 [原料区标定](RAW_MATERIAL_POSITIONING.md)。

### 粗加工区 `COARSE_PROCESS`

第一轮识别地面数字 2、3，并按平面关系推算 1 号。按目标数字从储料盘取三件并依次放下，再使用识别座标及抓取偏移按相同顺序夹回原槽。第二轮识别数字 2，比较它和第一轮的位置，计算整组平移。地面抓取时，M6 先到位，再分段下降 M7 并闭爪。

### 暂存区 `TEMPORARY_PROCESS`

第一轮定位数字 2、3 并推算 1，再按二维码放下三件并记录第一层的实际放料目标。第二轮根据颜色匹配第一轮的数字位，将新识别的 2 号环底层物料圆心作为平移锚点，修正三个落点。叠放 M7 深度独立于圆心识别高度。

### 行驶准备、离场与完成

底盘执行下一路段时，`arm.service()` 完成机械臂复位与视觉准备。离开原料区后先完成底盘转向和航向校正，再排队准备下一站的 M7 识别姿态。到数字区后转出 ID5，为相机留出视野。第二轮暂存区可提前将 M5 对准保存的 2 号环并将 M7 降到识别高度。到站过早时，`ARM_RESET_WAIT` 会等准备完成。第二轮暂存结束后回到所选启停区并显示统计页。

## 异常与观察位置

| 状态或日志 | 读它能知道什么 |
|---|---|
| `WAIT OBS` | 网格车尚未收到完整合法的障碍表。确认 DONE 是否发送 `OBS:0` 或实际掩码。 |
| `NO PATH` | 起点、二维码搜索段、工作点净空或中间路径检查失败。核对选区、障碍表、车体尺寸和地图。 |
| `WAIT_QR_RESULT` | 任务码仍未通过检查。确认二维码读头串口、码格式和颜色字符。 |
| `RAW MEMORY previous/current/next` | 原料三个颜色记忆槽及观察结果，二维码文本框继续显示任务。 |
| `COARSE DIGIT SEARCH` / `TEMP DIGIT SEARCH` | 第一轮数字 2、3 的搜索阶段及侧位预伸长。 |
| `COUPLED DIGIT` | 第二轮以锚点更新的 M5/M6 目标，输出单位为 0.1°、0.1 mm。 |
| `ARMERR` | 机械臂初始化、坐标准备或区域任务失败。先查调试串口的具体错误，再按 PB9 重试当前区域。重试前核对已夹和已入盘的物料。 |
| `GRID_CHASSIS_ERROR` | 网格腿执行失败或航向数据问题。查第一个故障日志，再核对运动和 IMU 配置。 |

整车选区时收到 `SEL:3` 进入停车演示。独立 `showcase` 每次触发重新识别数字 2、3，再放下、取回和复位。识别、放置与叠放的参数入口见 [机械臂动作参数](ARM_ACTION_PARAMETERS.md)。
