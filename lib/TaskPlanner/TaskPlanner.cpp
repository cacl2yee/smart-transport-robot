#include "TaskPlanner.h"
#include "MaterialColor.h"
#include <algorithm>
#include <cstring>

namespace TaskPlanner
{
bool parseTaskCode(const char *encoded, TaskCode &task)
{
    if (encoded == nullptr || std::strlen(encoded) != ENCODED_LENGTH ||
        encoded[3] != '+' || encoded[7] != '+' || encoded[11] != '+')
    {
        return false;
    }

    constexpr uint8_t COLOR_OFFSETS[ITEM_COUNT] = {0, 1, 2, 8, 9, 10};
    constexpr uint8_t POSITION_OFFSETS[ITEM_COUNT] = {4, 5, 6, 12, 13, 14};
    TaskCode parsed;
    bool blackSeen[ITEM_COUNT / ITEMS_PER_BATCH] = {};
    for (uint8_t index = 0; index < ITEM_COUNT; ++index)
    {
        const char colorCode = encoded[COLOR_OFFSETS[index]];
        if (colorCode != Black && (colorCode < '1' || colorCode > '6'))
        {
            return false;
        }
        const int color = colorCode == Black ? colorCode : colorCode - '0';
        const char position = encoded[POSITION_OFFSETS[index]];
        if (!isMaterialColor(color) || position < '1' || position > '3')
        {
            return false;
        }
        if (color == Black)
        {
            bool &seenInBatch = blackSeen[index / ITEMS_PER_BATCH];
            if (seenInBatch) return false;
            seenInBatch = true;
        }
        parsed.colors[index] = static_cast<uint8_t>(color);
        parsed.positions[index] = static_cast<uint8_t>(position - '0');
    }
    task = parsed;
    return true;
}

uint8_t stackPosition(const TaskCode &task, uint8_t secondBatchIndex)
{
    secondBatchIndex = constrain(secondBatchIndex, 3, 5);
    for (uint8_t firstBatchIndex = 0; firstBatchIndex < 3; ++firstBatchIndex)
    {
        if (task.colors[firstBatchIndex] == task.colors[secondBatchIndex])
        {
            return task.positions[firstBatchIndex];
        }
    }
    return task.positions[secondBatchIndex];
}

TaskCode fromLegacyArrays(const int colors[ITEM_COUNT],
                          const int positions[ITEM_COUNT])
{
    TaskCode task;
    for (uint8_t index = 0; index < ITEM_COUNT; ++index)
    {
        task.colors[index] = static_cast<uint8_t>(colors[index]);
        task.positions[index] = static_cast<uint8_t>(positions[index]);
    }
    return task;
}

void assignStorageSlots(const uint8_t colors[ITEMS_PER_BATCH], uint8_t slots[ITEMS_PER_BATCH])
{
    const bool hasBlack = std::find(colors, colors + ITEMS_PER_BATCH, Black) != colors + ITEMS_PER_BATCH;
    uint8_t nextSlot = 1;
    for (uint8_t item = 0; item < ITEMS_PER_BATCH; ++item)
    {
        if (colors[item] == Black)
        {
            slots[item] = BLACK_STORAGE_SLOT;
        }
        else
        {
            if (hasBlack && nextSlot == BLACK_STORAGE_SLOT) ++nextSlot;
            slots[item] = nextSlot++;
        }
    }
}

AreaPlan makeRawPlan(const TaskCode &task, uint8_t batchIndex)
{
    AreaPlan plan;
    const uint8_t normalizedBatch = constrain(
        batchIndex, FIRST_BATCH_INDEX, SECOND_BATCH_INDEX);
    const uint8_t colorAndPositionOffset = normalizedBatch * ITEMS_PER_BATCH;
    for (uint8_t item = 0; item < ITEMS_PER_BATCH; ++item)
    {
        // 第一/第三组的第N位颜色就是本批第N个夹取目标。
        plan.colors[item] = task.colors[colorAndPositionOffset + item];

        // 第二/第四组三位数给出地面数字位。
        plan.targetDigits[item] = task.positions[colorAndPositionOffset + item];
    }
    assignStorageSlots(plan.colors, plan.sourceSlots);
    return plan;
}

AreaPlan makePickBackPlan(const TaskCode &task, uint8_t batchIndex)
{
    return makeRawPlan(task, batchIndex);
}

AreaPlan makeStackingPlan(const TaskCode &task, uint8_t batchIndex)
{
    AreaPlan plan = makeRawPlan(task, batchIndex);
    if (batchIndex == 0)
    {
        return plan;
    }

    for (uint8_t item = 0; item < ITEMS_PER_BATCH; ++item)
    {
        plan.targetDigits[item] =
            stackPosition(task, item + ITEMS_PER_BATCH);
    }
    return plan;
}
} // namespace TaskPlanner
