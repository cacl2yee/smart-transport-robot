# 原料区抓取与工位标定

当前 [RawMaterialPositionConfig.h](../include/RawMaterialPositionConfig.h) 的 `ENABLED=false`，整车在每批建立一个固定工位，等待目标颜色来到该位置。颜色记忆独立开启，用法见 [原料颜色记忆](RAW_MATERIAL_MEMORY.md)。启用邻位后，才用上一个／下一个位置以及它们的底盘动态补偿。

## 默认固定点怎么工作

1. 到原料区后，机械臂使用工作零位下的参考，在 M7 高位开始接收相机色号和圆心偏差。M6 预伸由 `RawPick::M6_INITIAL_POSITION_TENTH_MM=30` 配置，即 3 mm。先在高位移动 M5、M6，让观测物料在中心范围内稳定。
2. 保存首个满足条件的 M5/M6 坐标。首个参考可以由本批任意可识别颜色建立。首件及后续物料都按二维码顺序等待各自目标色。
3. 当前目标色进入夹取范围后，按普通件或黑色件的相应 M7 高度下降并闭爪。夹取状态在闭爪后提交，随后抬至高位。
4. M6 收回，M5 到入盘角。第一件此时由 ID5 对准槽位，后续每件优先使用提前到位的槽。M6/M7 到放料位置后松爪。
5. 如还有下一件，M7 抬到高位、M6 收回、M5 回工作零位，ID5 再提前转到下一目标槽并等待。下一件抓取恢复已经保存的 M5/M6 参考。整批完成后恢复停车基准，离场时先机械臂复位，再让 ID5 回避让角。

主要执行代码为 [RawPickupTask.cpp](../lib/FinalTask/RawPickupTask.cpp) 和 [RawPickupRuntimeImpl.h](../lib/RawPickupRuntime/RawPickupRuntimeImpl.h)。工位锁定、颜色记录和入盘参数分别调节。盘位、M7 深度与 ID4/ID5 参数见 [机械臂动作参数](ARM_ACTION_PARAMETERS.md)。

### 固定工位参数

| 参数 | 当前值 | 调整时观察什么 |
|---|---|---|
| `RawPick::REFERENCE_CENTER_RADIUS_PX` | 12 px | 圆心进入该范围才开始计算首次锁定稳定时间。 |
| `RawPick::REFERENCE_STABILITY_DELTA_PX` / `REFERENCE_STABLE_TIME_MS` | 4 px / 90 ms | 圆心漂移和持续稳定条件。目标抖动时先看相机原始数据。 |
| `RawPick::REFERENCE_FRAME_GAP_MS` | 150 ms | 有效帧间隔过长时重新计时。 |
| `RawPick::REFERENCE_DISTANT_RADIUS_PX` | 17 px | 大偏差使用低频跟随。 |
| `RawPick::VISION_X_GAIN` | 1.0 | X 偏差转 M5 调节的倍率。方向由 `BASE_DIRECTION_SIGN` 决定。 |
| `Anchor::M6_VISION_GAIN` / `M6_CORRECTION_INTERVAL_MS` | 1.5 / 0 ms | `RawMaterialPositionConfig.h` 中的现在位 Y 修正与间隔。方向由 `RawPick::HORIZONTAL_DIRECTION_SIGN` 决定。 |
| `Anchor::M6_DISTANT_CORRECTION_INTERVAL_MS` | 700 ms | 大偏差跟随的独立间隔。 |
| `RawPick::PICK_COLOR_CENTER_RADIUS_PX` | 28 px | 固定位置等待任务色时，圆心允许范围。 |
| `FirstReference::M6_MAX_POSITION_TENTH_MM` | 700 | 首次参考的 M6 限制为 70 mm。 |
| `RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM` | 1570 | 原料区正向总行程上限 157 mm。 |
| `RawPick::MATERIAL_SEARCH_TIMEOUT_MS` | 0 | 持续等待原料识别。 |
| `RawPick::M7_PICK_POSITION_TENTH_MM` | 630 | 普通件现在位下探 63 mm。黑色由 `BlackPickupTestConfig` 单独设置 53 mm。 |

`RawPick` 在 [ArmActionConfig.h](../include/ArmActionConfig.h)。建立参考时，结合日志 `HIGH POSITION`、`PICKUP REFERENCE SAVED` 区分视觉偏差、稳定门槛与 M6 限位。参考已保存时，观察相机是否见到任务色及圆心是否在 28 px 内。夹取深度在识别正常且位置稳定后再调。

## 可选邻位抓取

启用邻位时，三物理工位分别记录「相对于原停车点的底盘靠近量、M5 角度、M6 伸长量」。颜色可以转到别的工位，坐标仍属于各自物理工位。锁定后复用坐标。接连在同一个工位抓取时，优先使用上次闭爪时的实际姿态。

| 参数 | 现在位 | 上一个位 | 下一个位 |
|---|---|---|---|
| 工位配置 | `Anchor` / `RawPick` | `Previous` | `Next` |
| M5 粗定位 | 首个固定参考 | 相对参考 +20° | 相对参考 −20° |
| M6 粗定位 | 首次预伸并视觉对准 | `M6_PREEXTEND_TO_MAX=true` | `M6_PREEXTEND_TO_MAX=true` |
| M6 视觉增益 / 间隔 | 1.5 / 0 ms | 2.0 / 700 ms | 2.0 / 700 ms |
| 首次锁定门槛 | 12 px、90 ms、漂移 4 px | 12 px、2 帧、70 ms、漂移 4 px | 12 px、2 帧、70 ms、漂移 4 px |
| 普通物料 M7 抓取深度 | 63 mm | 43 mm | 43 mm |

`Previous` 和 `Next` 的 `M5_ADD_TENTH_DEG` 与 `M6_ADD_TENTH_MM` 均以首个固定点为基准。关闭本侧 `M6_PREEXTEND_TO_MAX` 后才使用本侧 M6 加值，当前均为 1100（110 mm）。打开时预伸到原料区总行程上限。两侧 `CENTER_X_OFFSET_PX`、`CENTER_Y_OFFSET_PX`、`M5_VISION_SIGN`、`M6_VISION_SIGN`、`VISION_X_GAIN` 可分别标定。坐标锁定和抓取用不同半径，`PICK_CENTER_RADIUS_PX` 当前两侧均为 28 px。

现在位切换到待标定邻位时，可以将 M6 向目标位置预伸与底盘预靠近并行。当前预靠近 30 mm，仍受累计预算限制。两侧切换时按本工位记录的底盘位置移动，或者以当前靠近量作为尚未锁定工位的起始值。已锁定姿态只恢复记录的位置。

### 到位清帧与错色处理

`NeighborRetarget::POST_PREEXTENSION_WAIT_MS=700` 是未锁定邻位预伸长后的额外等待。预伸和等待完成后清掉旧帧，再根据实测颜色推算转盘相位。错色推算门槛为 `COLOR_CONFIRM_FRAMES=3`、`COLOR_CONFIRM_MS=90`。未锁定邻位原地等到目标色时，按 `TARGET_ARRIVAL_SETTLE_MS=500` 等待并用新的目标色帧标定。

目标色预计下一步转来时在当前工位等待。已经转走时按推算后的实际工位选位。实测和确认事件暂存在本轮夹取记录中，闭爪确认后提交。连续同一工位和已锁定邻位复用姿态时跳过首次预伸标定的额外等待。例子与日志见 [颜色记忆](RAW_MATERIAL_MEMORY.md)。

## 底盘补偿和回收

邻位补偿在 [RawMaterialChassisAssistConfig.h](../include/RawMaterialChassisAssistConfig.h) 独立配置。开环靠近按场地 `+Y`，换成车体的前后和左右分量后下发。每次底盘补偿保持当前 M6 伸长，重新识别前清除移动期间的旧帧。网格版使用地图轴的 X/Y 位移系数，固定节点版使用 `MotionConfig::POSITION_SCALE`。

| 参数 | 当前值 | 用途 |
|---|---|---|
| `MAX_APPROACH_MM` | 网格 50 mm，固定节点 100 mm | 相对该批原停车点的累计预算。网格源为 [GridRobot/Config.h](../include/GridRobot/Config.h) 的 `RAW_APPROACH_LIMIT_MM`。 |
| `OUTWARD_ERROR_PX` | 15 px | M6 到上限后，用带方向符号的 Y 像素误差判断是否还需靠近。 |
| `VISION_DISTANCE_GAIN` | 2.0 | 超过阈值的剩余像素误差乘当前高位 mm/px，再乘此增益。 |
| `MIN_STEP_MM` / `MAX_STEP_MM` | 2 / 50 mm | 一次视觉靠近的上下限，同时受剩余累计预算限制。 |
| `CONFIRM_FRAMES` / `CONFIRM_MS` | 3 帧 / 90 ms | 确认是本次任务色且确有伸长不足。 |
| `SPEED_RPM` / `ACCELERATION_TIME_S` / `SETTLE_MS` | 20 rpm / 0.8 s / 100 ms | 原料补偿的移动与停稳。 |
| `ANCHOR_TO_NEIGHBOR_APPROACH_MM` | 30 mm | 现在位去尚未锁定邻位的预靠近。 |
| `NO_COLOR_APPROACH_MM` / `NO_COLOR_WAIT_MS` | 20 mm / 500 ms | 适用邻位的无颜色搜索。有效颜色出现时重新计时，连续同位与固定现在位跳过。 |
| `M6_INWARD_ERROR_PX` | 15 px | 靠近后出现反向误差，达到确认条件则回收 M6。 |
| `M6_INWARD_MIN_STEP_MM` / `M6_INWARD_MAX_STEP_MM` / `M6_INWARD_MAX_TOTAL_MM` | 1 / 600 / 1300 mm | 回收计算的最小步长、单次与累计限幅。真实可回收距离还受已有 M6 位置和 −6 mm 负向限位约束。 |
| `GRIP_AT_ASSIST_LIMIT` | true | 底盘补偿、M6 都到上限且新帧确认目标色时允许夹取。 |

视觉靠近太小，检查相机误差是否超过阈值、确认帧是否齐全、剩余预算是否足够，再微调 `VISION_DISTANCE_GAIN`。到达预算后保持当前位置继续识别。靠近后出现伸过头的误差时，回收量用该工位的 `M6_VISION_GAIN`，并遵守其修正间隔。整批完成后才回到原料区的原停车点。

## 验证顺序

用 `armtest` 按 [RawPickupTestConfig.h](../include/RawPickupTestConfig.h) 中的测试序列跑三件，检查 **固定点锁定 → 按色抓取 → 入盘 → M5/M7 复位 → ID5 预转下一槽**。用 `blackpicktest` 单独看黑色深度、闭爪和 2 号槽。若启用邻位，依次确认上一个和下一个的角度、预伸后清帧、底盘补偿方向及最后返回停车点。
