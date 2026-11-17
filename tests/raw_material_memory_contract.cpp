#include "RawMaterialMemoryDisplay.h"
using namespace RawMaterialMemory;

constexpr uint8_t colors[] = {2, 3, 4};
constexpr bool positions(const Snapshot &s, int previous, int current, int next)
{ return s.previous.color == previous && s.current.color == current && s.next.color == next; }
constexpr bool confirm(Memory &memory, uint8_t color, uint32_t at)
{
    memory.observe(color, 0, 0, at);
    memory.observe(color, 0, 0, at + 30);
    return memory.observe(color, 0, 0, at + 60);
}

constexpr bool clockwiseMemory()
{
    Memory memory; memory.reset(colors);
    if (confirm(memory, 3, 100) || memory.snapshot().referenceValid) return false;
    memory.fixReference(3, 123, 30);
    if (!positions(memory.snapshot(), 0, 3, 0) || memory.snapshot().referenceM5TenthDeg != 123 ||
        memory.snapshot().referenceM6TenthMm != 30) return false;
    if (confirm(memory, 3, 200)) return false; // 同一颜色反复上报不能转动记忆。
    if (!confirm(memory, 2, 300) || !positions(memory.snapshot(), 3, 2, 4) || !memory.snapshot().next.inferred) return false;
    if (!confirm(memory, 4, 400) || !positions(memory.snapshot(), 2, 4, 3) || memory.snapshot().current.inferred) return false;
    if (!confirm(memory, 3, 500) || !positions(memory.snapshot(), 4, 3, 2)) return false;
    const auto revision = memory.snapshot().revision;
    return !confirm(memory, 3, 2000) && memory.snapshot().revision == revision;
}
static_assert(clockwiseMemory(), "Reference first, advance clockwise once per new color, infer the third and wrap cyclically");

constexpr bool pickupDoesNotWaitForMemory()
{
    Memory memory; memory.reset(colors); memory.fixReference(3, 0, 30);
    if (!memory.markPicked(3, 1) || !positions(memory.snapshot(), 3, 0, 0) || !memory.snapshot().previous.picked) return false;
    if (!memory.confirmColor(2) || !positions(memory.snapshot(), 3, 2, 4)) return false;
    if (!memory.snapshot().previous.picked || memory.snapshot().previous.storageSlot != 1) return false;
    if (!memory.markPicked(2, 2) || !memory.markPicked(4, 3)) return false;
    const auto &s = memory.snapshot();
    if (!positions(s, 4, 3, 2) || !s.previous.picked || !s.current.picked || !s.next.picked ||
        s.previous.storageSlot != 3 || s.current.storageSlot != 1 || s.next.storageSlot != 2) return false;
    memory.reset(colors);
    if (!positions(memory.snapshot(), 0, 0, 0) || memory.snapshot().referenceValid) return false;
    memory.fixReference(2, 0, 30);
    return !memory.snapshot().current.picked;
}
static_assert(pickupDoesNotWaitForMemory(), "Original pickup may immediately confirm color and log capture without waiting for memory debounce");

constexpr bool rotateExactlyOnceAfterPick()
{
    Memory memory; memory.reset(colors); memory.fixReference(3, 0, 30);
    confirm(memory, 2, 100);
    if (!positions(memory.snapshot(), 3, 2, 4)) return false;
    if (!memory.markPicked(2, 1) || !positions(memory.snapshot(), 2, 4, 3)) return false;
    const auto revision = memory.snapshot().revision;
    if (memory.markPicked(2, 1) || memory.snapshot().revision != revision) return false;
    if (confirm(memory, 2, 200) || !positions(memory.snapshot(), 2, 4, 3)) return false;
    // 绿色到达当前位仅确认预测，不再把同一步多轮换一次。
    memory.observe(4, 0, 0, 300);
    if (!positions(memory.snapshot(), 2, 4, 3) || memory.snapshot().current.inferred) return false;
    if (!memory.markPicked(4, 2) || !positions(memory.snapshot(), 4, 3, 2)) return false;
    memory.confirmColor(3);
    return memory.markPicked(3, 3) && positions(memory.snapshot(), 3, 2, 4);
}
static_assert(rotateExactlyOnceAfterPick(), "Each completed pickup advances once; duplicate callbacks, stale images and the expected next color cannot double-advance");

constexpr bool paletteInference()
{
    Memory memory;
    const uint8_t secondBatch[] = {6, 1, 5};
    memory.reset(secondBatch); memory.fixReference(1, 0, 30);
    if (!confirm(memory, 5, 100) || !positions(memory.snapshot(), 1, 5, 6)) return false;
    const uint8_t repeatedColors[] = {2, 2, 3};
    memory.reset(repeatedColors); memory.fixReference(2, 0, 30);
    confirm(memory, 3, 200);
    if (!positions(memory.snapshot(), 2, 3, 0)) return false; // 不同三色条件不满足，不伪造第三个。
    memory.reset(colors); memory.fixReference(3, 0, 30);
    confirm(memory, 6, 300);
    if (!positions(memory.snapshot(), 3, 6, 0)) return false;
    memory.reset(colors); memory.fixReference(3, 0, 30);
    confirm(memory, 2, 400); confirm(memory, 3, 500);
    return positions(memory.snapshot(), 2, 3, 4) && memory.snapshot().next.inferred;
}
static_assert(paletteInference(), "Use this QR batch's three distinct colors, retain unknown on ambiguity and deduplicate contradictory sightings");

constexpr bool noisyFrames()
{
    Memory memory; memory.reset(colors); memory.fixReference(3, 0, 30);
    memory.observe(2, 0, 0, 100); memory.observe(4, 0, 0, 130);
    memory.observe(2, 0, 0, 160); memory.observe(2, 0, 0, 190);
    if (!positions(memory.snapshot(), 0, 3, 0)) return false;
    memory.observe(2, 28, 1, 220); // 圆形距离超过28像素。
    memory.observe(2, 0, 0, 250); memory.observe(2, 0, 0, 280);
    if (!memory.observe(2, 0, 0, 310) || !positions(memory.snapshot(), 3, 2, 4)) return false;
    memory.observe(4, 0, 0, 400); memory.observe(4, 0, 0, 430);
    if (memory.observe(4, 0, 0, 700)) return false;
    if (!positions(memory.snapshot(), 3, 2, 4)) return false; // 长时间丢帧只清候选，不清已有记忆。
    memory.observe(0, 0, 0, 720);
    if (memory.observe(4, 0, 0, 750) || memory.observe(4, 0, 0, 750) || memory.observe(4, 0, 0, 750)) return false;
    return !memory.markPicked(0, 1) && !memory.markPicked(4, 0);
}
static_assert(noisyFrames(), "Filter flicker, distance, stale frames and repeated timestamps without moving or erasing known slots");

constexpr bool clockRollover()
{
    Memory memory; memory.reset(colors); memory.fixReference(3, 0, 30);
    memory.observe(2, 0, 0, UINT32_MAX - 40);
    memory.observe(2, 0, 0, UINT32_MAX - 10);
    return memory.observe(2, 0, 0, 20) && positions(memory.snapshot(), 3, 2, 4);
}
static_assert(clockRollover(), "Memory debounce handles millis rollover");

constexpr bool equal(const char *a, const char *b)
{
    for (int i = 0; i < 96; ++i)
    {
        if (a[i] != b[i]) return false;
        if (a[i] == '\0') return true;
    }
    return false;
}
constexpr bool screenCommand()
{
    Snapshot state;
    state.previous = {3, true, 1, false};
    state.current = {2, false, 0, false};
    state.next = {4, false, 0, true};
    const auto command = displayCommand(state);
    const char expected[] = "run.t3.txt=\"\xC9\xCF \xCF\xD6 \xCF\xC2\\r 3  2  4\"\xFF\xFF\xFF";
    if (!equal(command.data, expected) || command.size != sizeof(expected) - 1) return false;
    const auto blank = displayCommand(Snapshot{});
    return equal(blank.data, "run.t3.txt=\"\xC9\xCF \xCF\xD6 \xCF\xC2\\r 0  0  0\"\xFF\xFF\xFF");
}
static_assert(screenCommand(), "QR display uses Chinese labels plus digits only, literal TJC newlines and three FF terminators");
