#include "RawMaterialMemoryDisplay.h"
using namespace RawMaterialMemory;

constexpr uint8_t colors[] = {2, 3, 4};
constexpr bool positions(const Snapshot &s, int previous, int current, int next)
{ return s.previous.color == previous && s.current.color == current && s.next.color == next; }
template <typename MemoryType>
constexpr bool confirm(MemoryType &memory, uint8_t color, uint32_t at)
{
    memory.observe(color, 0, 0, at);
    memory.observe(color, 0, 0, at + 30);
    return memory.observe(color, 0, 0, at + 60);
}

constexpr bool clockwiseMemory()
{
    Memory memory; memory.reset(colors);
    if (!confirm(memory, 3, 100) || memory.snapshot().referenceValid ||
        !positions(memory.snapshot(), 0, 3, 0)) return false;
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
static_assert(clockwiseMemory(), "Learn before fixing the reference, advance once per new color and infer the third");

constexpr bool earlyMemorySurvivesReferenceLock()
{
    PickupMemory memory; memory.reset(colors);
    if (!confirm(memory, 3, 100) || !confirm(memory, 2, 200) ||
        !positions(memory.snapshot(), 3, 2, 4) || !memory.snapshot().next.inferred ||
        memory.snapshot().referenceValid || memory.beginPickup()) return false;

    memory.observe(3, 0, 0, 300);
    memory.observe(3, 0, 0, 330);
    memory.discardUnconfirmedObservation();
    if (memory.observe(3, 0, 0, 360) || !positions(memory.snapshot(), 3, 2, 4)) return false;

    // 相机固定坐标时又看到蓝色，即使中间漏掉一色，也保留已学到的三色顺序。
    if (!memory.fixReference(3, 123, 30) || !memory.snapshot().referenceValid ||
        !positions(memory.snapshot(), 4, 3, 2) || !memory.snapshot().previous.inferred ||
        memory.siteForColor(3) != Site::Anchor) return false;
    if (!memory.beginPickup() || memory.confirmColor(3) || !positions(memory.snapshot(), 4, 3, 2)) return false;
    return memory.markPicked(3, 1) && positions(memory.snapshot(), 3, 2, 4) &&
        memory.snapshot().previous.picked && !memory.pickupPending();
}
static_assert(earlyMemorySurvivesReferenceLock(), "Fixing the first pose aligns the learned order and keeps pickup transactional");

constexpr bool arrivalMemoryAcceptsTaskColorsLater()
{
    PickupMemory memory;
    memory.reset();
    if (!confirm(memory, 3, 100) || !confirm(memory, 2, 200) ||
        !positions(memory.snapshot(), 3, 2, 0)) return false;
    memory.setBatchColors(colors);
    return positions(memory.snapshot(), 3, 2, 4) && memory.snapshot().next.inferred &&
           !memory.snapshot().referenceValid;
}
static_assert(arrivalMemoryAcceptsTaskColorsLater(), "A late QR palette fills the third color without resetting arrival observations");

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

constexpr bool neighborDisplayWaitsForGrip()
{
    PickupMemory memory; memory.reset(colors); memory.fixReference(3, 123, 30);
    if (!confirm(memory, 2, 100) || !positions(memory.snapshot(), 3, 2, 4)) return false;
    const auto before = memory.snapshot();
    const auto screenBefore = displayCommand(before);
    if (!memory.beginPickup() || memory.beginPickup()) return false;
    int notifications = 0;
    notifications += memory.focusSite(Site::Next); // Arm goes to the next site.
    notifications += confirm(memory, 3, 120); // Another color passes during pre-extension.
    if (memory.siteForColor(3) != Site::Previous || memory.siteForColor(4) != Site::Next) return false;
    notifications += confirm(memory, 4, 200);       // Recognition during pre-extension.
    notifications += memory.confirmColor(4);      // Target accepted before M7 descends.
    if (notifications != 0 || !memory.pickupPending() || memory.snapshot().revision != before.revision ||
        !positions(memory.snapshot(), 3, 2, 4) || !equal(displayCommand(memory.snapshot()).data, screenBefore.data))
        return false;
    // This callback represents closeGripperAndWait() completing, not merely recognition.
    notifications += memory.markPicked(4, 1);
    if (notifications != 1 || memory.pickupPending() || !positions(memory.snapshot(), 2, 4, 3) ||
        !memory.snapshot().current.picked || memory.snapshot().current.storageSlot != 1 ||
        memory.siteForColor(4) != Site::Anchor || memory.siteForColor(3) != Site::Next) return false;
    const auto committedRevision = memory.snapshot().revision;
    if (memory.markPicked(4, 1) || memory.snapshot().revision != committedRevision) return false;
    memory.cancelPickup(); // The runtime cleanup must not undo a completed grip.
    return positions(memory.snapshot(), 2, 4, 3) && memory.snapshot().revision == committedRevision;
}
static_assert(neighborDisplayWaitsForGrip(), "Focus, pre-extension recognition and pre-descent confirmation cannot change digits; completed grip publishes once");

constexpr bool abortedPickupDoesNotRotate()
{
    PickupMemory memory; memory.reset(colors); memory.fixReference(3, 123, 30);
    confirm(memory, 2, 100);
    const auto before = memory.snapshot();
    memory.beginPickup();
    if (memory.focusSite(Site::Previous) || memory.confirmColor(3)) return false;
    confirm(memory, 4, 200); // Even contradictory transit frames are tentative.
    if (!positions(memory.snapshot(), 3, 2, 4)) return false;
    memory.cancelPickup();
    if (memory.pickupPending() || !positions(memory.snapshot(), 3, 2, 4) ||
        memory.snapshot().revision != before.revision || memory.siteForColor(3) != Site::Previous ||
        memory.siteForColor(2) != Site::Anchor || memory.siteForColor(4) != Site::Next) return false;
    memory.beginPickup();
    memory.focusSite(Site::Previous);
    memory.confirmColor(3);
    if (!memory.markPicked(3, 1) || !memory.snapshot().next.picked || memory.siteForColor(3) != Site::Next)
        return false;
    memory.beginPickup();
    memory.reset(colors);
    return !memory.pickupPending() && !memory.snapshot().referenceValid && positions(memory.snapshot(), 0, 0, 0);
}
static_assert(abortedPickupDoesNotRotate(), "Aborted pickup rolls back tentative colors, site focus and history; previous-site pickup and new-batch reset remain correct");

constexpr bool ordinaryFramesKeepSelectedSite()
{
    constexpr Site sites[] = {Site::Previous, Site::Next};
    for (const auto site : sites)
    {
        PickupMemory memory; memory.reset(colors); memory.fixReference(3, 0, 300);
        confirm(memory, 2, 100); // Previous/current/next = 3/2/4.
        const auto before = memory.snapshot();
        const uint8_t target = site == Site::Previous ? 3 : 4;
        const uint8_t other = site == Site::Previous ? 4 : 3;
        if (!memory.beginPickup()) return false;
        int notifications = memory.focusSite(site);
        notifications += confirm(memory, other, 200);
        notifications += confirm(memory, 2, 300);
        notifications += confirm(memory, other, 400);
        if (notifications != 0 || memory.siteForColor(target) != site || !memory.pickupPending() ||
            memory.snapshot().revision != before.revision || !positions(memory.snapshot(), 3, 2, 4) ||
            memory.snapshot().previous.picked || memory.snapshot().current.picked || memory.snapshot().next.picked)
            return false;
        notifications += memory.confirmColor(target);
        if (notifications != 0 || memory.siteForColor(target) != site) return false;
        notifications += memory.markPicked(target, 1);
        if (notifications != 1 || memory.pickupPending() || !positions(memory.snapshot(), 2, 4, 3)) return false;
        const auto &picked = site == Site::Previous ? memory.snapshot().next : memory.snapshot().current;
        if (!picked.picked || picked.storageSlot != 1) return false;
    }
    return true;
}
static_assert(ordinaryFramesKeepSelectedSite(), "Ordinary observations keep the selected site and digits unchanged; retargeting requires a separate post-extension event");
