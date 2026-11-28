#ifndef REWIND_RAW_PICKUP_TEST_CONFIG_H
#define REWIND_RAW_PICKUP_TEST_CONFIG_H

#include "MaterialColor.h"

namespace RawPickupTestConfig
{
// 依次放入储料盘 1/2/3 号槽。测试先夹第二阶段的黑色工件。
constexpr uint8_t PICK_COLOR_SEQUENCE[] = {Black, Blue, Green};
}

#endif
