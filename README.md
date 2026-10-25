智能搬运机器人固件的行为项目。

- `src/main.cpp` 仅保留Arduino入口和应用调度。
- 正式模块位于 `lib/`，测试入口位于 `src/tests/`。
- 机械臂取放参数统一在 `include/ArmActionConfig.h` 按动作独立调节，详见[机械臂动作参数说明](docs/ARM_ACTION_PARAMETERS.md)。
