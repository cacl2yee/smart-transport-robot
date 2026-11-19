智能搬运机器人固件的行为项目。

- `src/main.cpp` 仅保留Arduino入口和应用调度。
- 正式模块位于 `lib/`，测试入口位于 `src/tests/`。
- 机械臂取放参数统一在 `include/ArmActionConfig.h` 按动作独立调节，详见[机械臂动作参数说明](docs/ARM_ACTION_PARAMETERS.md)。
- 原料区增加“上一个／现在／下一个”颜色编号记忆；两色可补出第三色，在二维码区显示，参数见 `include/RawMaterialMemoryConfig.h`，详见[记忆功能说明](docs/RAW_MATERIAL_MEMORY.md)。
- 原料取料时，移动到邻位、预伸长和下降前确认均不提前刷新数字；闭爪完成后一次性提交记忆，中途失败则恢复抓取前记录。
- 原料区上一个／下一个位置的M5/M6偏移和独立识别参数在 `include/RawMaterialPositionConfig.h`；M6达上限仍够不到时按相机反馈动态靠近，累计最多100mm，底盘参数独立在 `include/RawMaterialChassisAssistConfig.h`，详见[标定与坐标锁定说明](docs/RAW_MATERIAL_POSITIONING.md)。
- 原料识别不限时；底盘补偿时保持M6当前伸长量。底盘到100mm且M6到上限后，新识别到目标色便直接下降夹取。
- 原料三个位置分别锁定底盘偏移与M5/M6姿态，下一目标直接复用对应坐标；现在位使用最初原点，整批完成后统一退回原停车点。
- 现在位转邻位时M6不先复位，与底盘并行前往目标；未锁定邻位M6直接预伸至最大行程，底盘预靠近30mm，距离独立在 `RawMaterialChassisAssistConfig.h::ANCHOR_TO_NEIGHBOR_APPROACH_MM`，已锁定邻位仍使用保存坐标。
- 每次闭爪后只轮换颜色所在位置，下一目标按新映射选择姿态；连续同位复用上次实际夹取坐标，20mm无颜色搜索仅用于非连续同位的邻位定位。邻位间不先退回现在位，按已存目标坐标或当前底盘位置继续定位。
- 原料夹起后的M6收回使用 `ArmActionConfig.h::RawToStorage::M6_RETRACT_*` 独立参数；底盘靠近后伸过头可按相机反馈小步回收M6，参数在 `RawMaterialChassisAssistConfig.h::M6_INWARD_*`。
- 首个原料参考的M6独立限制700（70mm）；到位清帧后用独立数据区推算颜色相位，目标即将转来时按当前颜色预定位等待，否则直接前往目标当前工位；仅实际夹取时校准并提交颜色记录，已锁定姿态不变。上一个／下一个位的坐标锁定分别设为2帧、30ms，参数独立在 `RawMaterialPositionConfig.h`。
