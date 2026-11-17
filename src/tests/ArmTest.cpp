#include <Arduino.h>
#include "RawPickupRuntime.h"
#include "RawMaterialMemoryDisplay.h"
#include "RobotConfig.h"

namespace
{
HardwareSerial memoryScreen(RobotConfig::DISPLAY_RX_PIN, RobotConfig::DISPLAY_TX_PIN);
void showMemory(const RawMaterialMemory::Snapshot &memory)
{
    const auto command = RawMaterialMemory::displayCommand(memory);
    memoryScreen.print(command.data);
}
}

// 抓取仍调用原运行库；此处只把新增记忆接到二维码显示区。
void setup()
{
    RawPickupTest_Setup();
    if (RawMaterialMemoryConfig::ENABLED)
    {
        memoryScreen.begin(RobotConfig::DISPLAY_BAUDRATE);
        memoryScreen.print("page run\xFF\xFF\xFF");
        RawPickupTest_SetMemoryListener(showMemory);
        showMemory(RawMaterialMemory::Snapshot{});
    }
}
void loop() { RawPickupTest_Loop(); }
