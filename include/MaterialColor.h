#ifndef REWIND_MATERIAL_COLOR_H
#define REWIND_MATERIAL_COLOR_H

#include <cstdint>

// 对应 MaixCam 回传的类别字节。黑色统一保留大写 X（ASCII 0x58）。
enum MaterialColor : uint8_t
{
    Red = 1,
    Yellow = 2,
    Blue = 3,
    Green = 4,
    LightBlue = 6,
    Black = 'X'
};

constexpr bool isMaterialColor(int color)
{
    return (color >= Red && color <= Green) || color == LightBlue || color == Black;
}

#endif
