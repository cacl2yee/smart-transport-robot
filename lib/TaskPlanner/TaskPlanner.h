#ifndef REWIND_TASK_PLANNER_H
#define REWIND_TASK_PLANNER_H

#include <Arduino.h>

namespace TaskPlanner
{
constexpr uint8_t ITEM_COUNT = 6;
constexpr uint8_t ENCODED_LENGTH = 15;
constexpr uint8_t ITEMS_PER_BATCH = 3;
constexpr uint8_t FIRST_BATCH_INDEX = 0;
constexpr uint8_t SECOND_BATCH_INDEX = 1;
constexpr uint8_t BLACK_STORAGE_SLOT = 2;

struct TaskCode
{
    uint8_t colors[ITEM_COUNT] = {0};
    uint8_t positions[ITEM_COUNT] = {0};
};

// 解析格式 CCC+PPP+CCC+PPP。
// 颜色接受 '1'～'4'、'6' 和 'X'，每批最多一个 'X'；位置接受 '1'～'3'。
bool parseTaskCode(const char *encoded, TaskCode &task);

// 返回第二批某颜色在第一批中的最终放置位置；找不到时使用第二批二维码位置。
uint8_t stackPosition(const TaskCode &task, uint8_t secondBatchIndex);

struct AreaPlan
{
    uint8_t colors[ITEMS_PER_BATCH] = {0};
    uint8_t sourceSlots[ITEMS_PER_BATCH] = {0};
    uint8_t targetDigits[ITEMS_PER_BATCH] = {0};
};

TaskCode fromLegacyArrays(const int colors[ITEM_COUNT],
                          const int positions[ITEM_COUNT]);

// 原料区计划严格按照二维码颜色组排列：
// batchIndex=0读取第1组三位颜色，batchIndex=1读取第3组三位颜色。
// 盘位按物料颜色分配，二维码第2/4组给出对应的地面目标位置。
void assignStorageSlots(const uint8_t colors[ITEMS_PER_BATCH], uint8_t slots[ITEMS_PER_BATCH]);
AreaPlan makeRawPlan(const TaskCode &task, uint8_t batchIndex);
AreaPlan makePickBackPlan(const TaskCode &task, uint8_t batchIndex);
AreaPlan makeStackingPlan(const TaskCode &task, uint8_t batchIndex);
} // namespace TaskPlanner

#endif
