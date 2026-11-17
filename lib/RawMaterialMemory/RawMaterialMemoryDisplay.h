#ifndef REWIND_RAW_MATERIAL_MEMORY_DISPLAY_H
#define REWIND_RAW_MATERIAL_MEMORY_DISPLAY_H

#include "RawMaterialMemory.h"

namespace RawMaterialMemory
{
struct DisplayCommand
{
    char data[Config::DISPLAY_COMMAND_CAPACITY] = {};
    std::size_t size = 0;
    constexpr void append(char ch)
    {
        if (size + 1 < sizeof(data)) { data[size++] = ch; data[size] = '\0'; }
    }
    constexpr void append(const char *text) { while (*text) append(*text++); }
    constexpr void appendPosition(const Position &value)
    {
        append(value.color > 0 && value.color <= Config::MAX_COLOR
            ? static_cast<char>('0' + value.color) : Config::UNKNOWN_DIGIT);
    }
};
constexpr DisplayCommand displayCommand(const Snapshot &state)
{
    DisplayCommand command;
    command.append(Config::DISPLAY_COMPONENT); command.append(".txt=\"");
    command.append(Config::DISPLAY_HEADER); command.append("\\r ");
    command.appendPosition(state.previous); command.append("  ");
    command.appendPosition(state.current); command.append("  "); command.appendPosition(state.next);
    command.append('"');
    command.append('\xFF'); command.append('\xFF'); command.append('\xFF');
    return command;
}
static_assert(Config::DISPLAY_COMMAND_CAPACITY >= 80, "Memory display command buffer too small");
}
#endif
