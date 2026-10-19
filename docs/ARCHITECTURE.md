# Smart Transport Robot架构与运行流程

## 依赖方向

```text
src/main.cpp
  -> RobotApp                 整车有限状态机
     -> Chassis               底盘命名接口
     -> ArmController         M5/M6/M7及区域任务接口
     -> GripperController     ID4夹爪和ID5储料盘接口
     -> TaskPlanner           任务码解析和两批任务映射
     -> Diagnostics           状态与故障日志
     -> RouteConfig           路线和场地坐标

ArmController / GripperController
  -> FinalTask
     -> RawPickupRuntime      原料视觉抓取兼容后端
     -> DigitAreaRuntime      数字区放置、取回和码垛兼容后端
        -> StorageRuntime     储料盘取放公共实现
```

`App_Vision`是独立工程。本项目只在`VisionController`和`VisionConfig`中定义既有协议字节，不包含、修改或烧录相机端源码。

## 轴与编号

- M5：机械臂底座步进电机，位置单位`0.1 degree`。
- M6：机械臂水平伸缩轴，位置单位`0.1 mm`。
- M7：机械臂垂直升降轴，位置单位`0.1 mm`。
- ID5储料盘：总线舵机。由`StorageController`管理。

业务层使用：

```cpp
arm.moveBaseTo(angleTenthDegree);
arm.moveHorizontalTo(positionTenthMm);
arm.moveVerticalTo(positionTenthMm);
gripperController.openForGroundPick();
storageController.moveToSlot(slotNumber);
```

## 整车状态流程

1. `START_WAIT`：等待串口屏选择启停区和PB9实体启动键。
2. `ARM_INITIALIZE`：初始化机械臂，夹爪闭合，M5收纳，重新使能底盘。
3. `START_DELAY`：等待IMU有效并完成出发前稳定等待。
4. `MOVE_COMMAND/MOVE_WAIT`：按`RouteConfig::ROUTE`下发并等待底盘线段。
5. `WAIT_QR_RESULT`：首次离开二维码区时等待合法任务码。
6. `ROTATE_COMMAND/ROTATE_WAIT`：IMU闭环航向校准，最多两次细调。
7. `RAW_PICKUP`：按当前批次颜色顺序抓三件并放入车载储料盘。
8. `COARSE_PROCESS`：按数字位置放置三件，再逆序取回储料盘。
9. `TEMPORARY_PROCESS`：第一批平放；第二批按第一批同色位置码垛。
10. `ARM_RESET_WAIT`：必要时等待异步M5/M6/M7复位及途中M7下降完成。
11. `ARM_ERROR`：保持停车，PB9只重试当前区域任务。
12. `FINISHED`：回到抽签启停区并切换统计页面。

每次进入状态时统一打印`[STATE][ROBOT] <STATE_NAME>`。

## 等待语义

- `*_MOVE_*`或轴驱动等待：实际电机运动时间。
- `*_SETTLE_MS`：电机到位后的机械振动稳定时间。
- `*_EXTRA_WAIT_MS`：针对特定实机动作增加的安全余量。
- `RouteConfig::*_WAIT_MS`：工作区任务结束后的路线业务停留时间。

数字区初始化分为两段：启停区执行一次完整的上电、轴使能、软件零点和储料盘复位；原料区到粗加工区、粗加工区到暂存区的路上，离区复位完成后重新绑定数字区通信对象，异步降低M7到识别高度，ID5储料盘保持出口复位角（-91度）。到达粗加工区/暂存区后才将ID5转到视觉识别角（88度），同时保留途中M7高度，不重复上电等待、轴使能或M6/M7清零。

### 行驶中M7识别姿态准备（2026-10-19）

`POINT_WAIT`先发出离区机械臂复位和ID5出口复位，再通过`arm.beginDigitAreaTravel()`排队下一次识别准备。主循环持续调用`arm.service()`，按以下顺序推进，不在M7运动期间阻塞底盘STEP脉冲：

1. 等待原料/数字区原有M5/M6/M7离区复位结束，再切换共享控制对象。
2. ID5保持出口复位角，不在途中转到识别角，也不等待识别角停稳。
3. 第二批暂存区在下降前，M5额外异步转到第一件同色底层物料的记录方向；M7此时保持高位，M6仍保持收回。
4. 用TTL异步下发M7识别深度，底盘继续行驶。两批粗加工和第一批暂存的深度是`PUT_LOWEST_POSITION=1300`（130mm）；第二批暂存使用独立参数`ArmConfig::TEMPORARY_SECOND_SCAN_POSITION_TENTH_MM=750`（75mm）。这些都是相对于软件高位零点的下降深度。
5. M7等待沿用现有`phaseDelayMs(VERTICAL_SETTLE_MS)`固定等待语义；若小车先到区域，`ARM_RESET_WAIT`仅等剩余时间。准备失败则在到站时进入现有错误状态。

到站后通过`FinalTask_PrepareDigitAreaOnArrival()`只下发一次ID5的88度识别角命令，保持M7识别高度及已准备好的M5方向；识别开始前等待ID5剩余200ms稳定时间。数字2识别跳过同高度的重复下降；第二批暂存首件承接途中已转好的M5方向和75mm扫描深度，到站后再伸M6进行圆心对准，避免先抬高再下降。首件之后的抓放、M5/ID5旋转和区域离场仍沿用原安全顺序。最终返程不安排M7预下降，独立测试入口保留到站下降流程。

该并行准备需要实机确认行驶净空及固定等待时间，软件完成标志仍不是M7物理到位反馈。

第二批暂存的识别和放置位置已拆成两个独立参数：识别使用`TEMPORARY_SECOND_SCAN_POSITION_TENTH_MM=750`，放置使用`TEMPORARY_SECOND_PLACE_POSITION_TENTH_MM=850`（85mm）。途中预下降、到站姿态校验和三次圆心对准统一读取识别位置；三次放料只读取放置位置，不再共用码垛高度补偿。`FinalTask_ProcessDigitArea`的可选位置参数均为直接下降深度，负值表示使用普通数字区的默认位置。

### 去原料区途中M7识别高度准备（2026-10-19）

- 首次二维码到原料区的路线上，保持QR到中心的扫码姿态；扫码确认后从中心驶向原料区时，先异步将M5从135度收纳位回到工作零位，再通过`arm.beginRawAreaTravel()`排队M7下降。
- 第一批暂存区结束后，沿用原M5/M6/M7离区复位和ID5出口复位，然后在“暂存区 -> 原料拐点 -> 第二批原料区”行驶中执行同样的M7下降。第二批暂存结束后的最终返程不触发此动作。
- 下降目标使用原料区`Config::PICK_REFERENCE_POSITION=225`，即相对高位零点下降22.5mm的识别位置。M6保持收回、ID5保持复位角；途中仅绑定原料区控制对象，原料相机留到到站时初始化。
- M7的运动及稳定余量异步计时约380ms（现有0.7时间系数下），底盘继续行驶；小车提前到达时，由`ARM_RESET_WAIT`等待剩余时间。初始化失败进入现有原料任务错误流程。
- 到达后不再执行会抬升M7的首次收纳解除动作，也不再次把原料区软件高度清为高位。首件保留途中22.5mm识别高度进入`0x18`视觉参考状态；圆心稳定并等到正确颜色后，再通过`0x24`下降到`VERTICAL_PICK_POSITION=650`（65mm）闭爪夹取。
- 每批首件跳过同一识别高度的重复下降；后两件、独立`ArmTest`和没有途中准备的错误重试保留原流程。所有物料均先在22.5mm识别，再下降到65mm夹取，相机比例换算继续读取当前M7指令深度。

## 行为保持边界

- 保持所有引脚、串口波特率、协议帧、方向位、路线坐标和动作顺序。
- 高层任务是可观察有限状态机；复杂单件抓放仍使用已验证兼容后端。
- 在没有实机轨迹和电流数据前，不把兼容后端中的阻塞动作强行改为并行动作。
- 后续替换单个兼容后端时，必须先保留旧后端、全环境编译并做实机A/B验证。
