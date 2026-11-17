智能搬运机器人固件的行为项目。

- `src/main.cpp` 仅保留Arduino入口和应用调度。
- 正式模块位于 `lib/`，测试入口位于 `src/tests/`。
- 机械臂取放参数统一在 `include/ArmActionConfig.h` 按动作独立调节，详见[机械臂动作参数说明](docs/ARM_ACTION_PARAMETERS.md)。
- 原料区增加“上一个／现在／下一个”颜色编号记忆；两色可补出第三色，在二维码区显示，参数见 `include/RawMaterialMemoryConfig.h`，详见[记忆功能说明](docs/RAW_MATERIAL_MEMORY.md)。
- 原料区上一个／下一个位置的M5/M6偏移和独立识别参数在 `include/RawMaterialPositionConfig.h`；尚未标定，默认关闭邻位移动，详见[标定与坐标锁定说明](docs/RAW_MATERIAL_POSITIONING.md)。
