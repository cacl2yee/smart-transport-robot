#include "RawMaterialTracking.h"
using namespace RawMaterialTracking;
using RawMaterialMemory::PickupMemory;
using RawMaterialPositioning::Positions;

constexpr PickupMemory learned(uint8_t previous, uint8_t current, uint8_t next)
{
    const uint8_t palette[] = {previous, current, next};
    PickupMemory memory;
    memory.reset(palette); memory.fixReference(previous, 100, 300); memory.confirmColor(current);
    return memory;
}
constexpr bool colors(const PickupMemory &m, int previous, int current, int next)
{
    const auto &s = m.snapshot();
    return s.previous.color == previous && s.current.color == current && s.next.color == next;
}
constexpr Decision confirm(Tracker &tracker, uint8_t color, uint32_t at)
{
    Decision d;
    for (uint32_t i = 0; i <= Config::COLOR_CONFIRM_MS + Config::COLOR_CONFIRM_FRAMES; ++i)
    {
        d = tracker.observe(color, at + i);
        if (d.action != Action::Confirming) return d;
    }
    return d;
}

constexpr bool onlyFreshKnownColorsAfterArrival()
{
    auto memory = learned(4, 3, 1);
    Tracker tracker;
    if (!tracker.seed(memory.predictionSource(), 1)) return false;
    tracker.begin(Site::Next);
    for (int i = 0; i < 8; ++i) if (tracker.observe(3, 100 + i * 30).action != Action::Inactive) return false;
    if (tracker.colorAt(Site::Next) != 1) return false;
    tracker.preextensionComplete();
    if (tracker.observe(0, 400).action != Action::Inactive || tracker.observe(255, 420).action != Action::Inactive ||
        tracker.observe(6, 440).action != Action::Inactive || tracker.observe(3, 450, false).action != Action::Inactive)
        return false;
    const auto d = confirm(tracker, 3, 500);
    return d.action == Action::WaitHere && d.destination == Site::Next &&
        tracker.colorAt(Site::Previous) == 1 && tracker.colorAt(Site::Anchor) == 4 &&
        tracker.colorAt(Site::Next) == 3 && colors(memory, 4, 3, 1);
}
static_assert(onlyFreshKnownColorsAfterArrival(), "Motion, invalid and foreign colors cannot change the separate prediction; a confirmed arrival observation solves the actual phase");

constexpr bool blueAtNextWaitsForRed()
{
    auto memory = learned(4, 3, 1);
    const auto before = memory.snapshot();
    memory.beginPickup(); memory.focusSite(Site::Next);
    Tracker tracker; tracker.seed(memory.predictionSource(), 1);
    tracker.begin(Site::Next); tracker.preextensionComplete();
    const auto d = confirm(tracker, 3, 100);
    if (d.action != Action::WaitHere || !tracker.waitingAt(Site::Next)) return false;
    // Repeated blue images keep the same phase; they cannot produce blind extra rotations.
    for (int i = 0; i < 10; ++i)
        if (tracker.observe(3, 200 + i * 30).action != Action::WaitHere || tracker.colorAt(Site::Next) != 3)
            return false;
    if (tracker.observe(0, 600).action != Action::Inactive || !tracker.waitingAt(Site::Next)) return false;
    constexpr RawMaterialPositioning::Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    Positions poses;
    poses.lock(Site::Anchor, {100, 300}, limits);
    if (!colors(memory, 4, 3, 1) || memory.snapshot().revision != before.revision ||
        memory.siteForColor(1) != Site::Next) return false;
    if (tracker.observe(1, 900).action != Action::Target || tracker.waitingAt(Site::Next)) return false;
    if (!poses.lock(Site::Next, {-100, 1100}, limits, false, 60)) return false;
    // Align to the real red-at-next capture, then publish a single normal post-grip turn.
    if (!memory.confirmTrackedColor(Site::Next, 1) || !colors(memory, 4, 3, 1)) return false;
    if (!memory.markPicked(1, 1) || !colors(memory, 3, 1, 4) || !memory.snapshot().current.picked) return false;
    if (poses.lock(Site::Next, {500, 900}, limits, false, 90) ||
        poses.get(Site::Next).pose.m5 != -100 || poses.get(Site::Next).chassisApproachMm != 60) return false;
    const auto revision = memory.snapshot().revision;
    return !memory.markPicked(1, 1) && memory.snapshot().revision == revision;
}
static_assert(blueAtNextWaitsForRed(), "431 at next seeing blue waits for red; capture commits 314 and fixed poses remain immutable");

constexpr bool previousAt341DistinguishesRedAndGreen()
{
    const auto memory = learned(3, 4, 1);
    Tracker tracker;
    if (!tracker.seed(memory.predictionSource(), 3) || tracker.destination() != Site::Previous) return false;
    tracker.begin(Site::Previous);
    if (tracker.observe(1, 100).action != Action::Inactive) return false;
    tracker.preextensionComplete();
    if (confirm(tracker, 1, 200).action != Action::WaitHere || !tracker.waitingAt(Site::Previous)) return false;

    auto blueArrives = tracker;
    if (blueArrives.observe(3, 500).action != Action::Target || blueArrives.waitingAt(Site::Previous)) return false;

    const auto greenPasses = confirm(tracker, 4, 500);
    return greenPasses.action == Action::Move && greenPasses.destination == Site::Next &&
        colors(memory, 3, 4, 1);
}
static_assert(previousAt341DistinguishesRedAndGreen(), "341 and target blue: red at previous waits for blue, green retargets to next");

constexpr bool greenAtNextGoesToRedAtAnchor()
{
    auto memory = learned(4, 3, 1);
    memory.beginPickup();
    Tracker tracker; tracker.seed(memory.predictionSource(), 1);
    tracker.begin(Site::Next); tracker.preextensionComplete();
    const auto d = confirm(tracker, 4, 100);
    if (d.action != Action::Move || d.destination != Site::Anchor || tracker.colorAt(Site::Anchor) != 1 ||
        tracker.colorAt(Site::Previous) != 3 || tracker.colorAt(Site::Next) != 4) return false;
    if (tracker.observe(4, 300).action != Action::Inactive || !colors(memory, 4, 3, 1)) return false;
    tracker.begin(Site::Anchor);
    if (tracker.observe(3, 400).action != Action::Inactive) return false;
    tracker.preextensionComplete();
    if (tracker.observe(1, 500).action != Action::Target || !memory.confirmTrackedColor(Site::Anchor, 1)) return false;
    return colors(memory, 4, 3, 1) && memory.markPicked(1, 1) && colors(memory, 1, 4, 3) &&
        memory.snapshot().previous.picked;
}
static_assert(greenAtNextGoesToRedAtAnchor(), "431 at next seeing green routes directly to anchor; capture uses actual 314 phase and commits 143 without changing digits in transit");

constexpr bool blueAtAnchorGoesToPreviousEvenIfUnlocked()
{
    auto memory = learned(4, 1, 3);
    memory.beginPickup();
    Tracker tracker; tracker.seed(memory.predictionSource(), 1);
    tracker.begin(Site::Anchor); tracker.preextensionComplete();
    const auto d = confirm(tracker, 3, 100);
    // Routing deliberately has no dependency on whether the destination has a saved pose.
    if (d.action != Action::Move || d.destination != Site::Previous || tracker.colorAt(Site::Previous) != 1 ||
        tracker.colorAt(Site::Anchor) != 3 || tracker.colorAt(Site::Next) != 4) return false;
    tracker.begin(Site::Previous);
    if (tracker.observe(1, 300).action != Action::Inactive) return false;
    tracker.preextensionComplete();
    if (tracker.observe(1, 400).action != Action::Target || !memory.confirmTrackedColor(Site::Previous, 1)) return false;
    return memory.markPicked(1, 1) && colors(memory, 3, 4, 1) && memory.snapshot().next.picked;
}
static_assert(blueAtAnchorGoesToPreviousEvenIfUnlocked(), "413 at anchor seeing blue means red is previous; go there regardless of coordinate cache, never detour to next");

constexpr bool cancelAndResetPreserveCommittedHistory()
{
    auto memory = learned(4, 3, 1);
    const auto before = memory.snapshot();
    memory.beginPickup();
    Tracker tracker; tracker.seed(memory.predictionSource(), 1);
    tracker.begin(Site::Next); tracker.preextensionComplete();
    if (confirm(tracker, 4, 100).action != Action::Move || !memory.confirmTrackedColor(Site::Anchor, 1)) return false;
    memory.cancelPickup(); tracker.reset();
    if (!colors(memory, 4, 3, 1) || memory.snapshot().revision != before.revision || tracker.active() ||
        tracker.destination() != Site::Unknown || memory.snapshot().previous.picked) return false;
    RawMaterialMemory::Snapshot invalid;
    if (tracker.seed(invalid, 1)) return false;
    invalid = memory.snapshot(); invalid.next.color = invalid.current.color;
    if (tracker.seed(invalid, 1) || tracker.seed(memory.snapshot(), 6)) return false;
    return tracker.seed(memory.snapshot(), 1) && memory.snapshot().referenceM5TenthDeg == 100 &&
        memory.snapshot().referenceM6TenthMm == 300;
}
static_assert(cancelAndResetPreserveCommittedHistory(), "Prediction and even pre-grip reconciliation can roll back; incomplete, duplicate or unrelated palettes never produce a route");

constexpr bool initialLearningStillSelectsPlannedNeighbor()
{
    const auto memory = learned(4, 3, 1);
    Tracker tracker; tracker.seed(memory.predictionSource(), 1);
    tracker.begin(Site::Anchor); tracker.preextensionComplete();
    const auto d = tracker.observe(3, 100);
    return d.action == Action::Move && d.destination == Site::Next && tracker.colorAt(Site::Anchor) == 3;
}
static_assert(initialLearningStillSelectsPlannedNeighbor(), "Finishing initial three-color learning must first go to the planned neighbor, not prematurely infer its phase from the anchor view");

constexpr bool phaseConfirmationFiltersFlickerAndGaps()
{
    const auto memory = learned(4, 3, 1);
    Tracker tracker; tracker.seed(memory.predictionSource(), 1);
    tracker.begin(Site::Next); tracker.preextensionComplete();
    if (tracker.observe(4, 100).action != Action::Confirming ||
        tracker.observe(4, 100).action != Action::Confirming ||
        tracker.observe(3, 101).action != Action::Confirming || tracker.colorAt(Site::Next) != 1) return false;
    if (tracker.observe(4, 102 + Config::FRAME_GAP_MS).action != Action::Confirming || tracker.colorAt(Site::Next) != 1)
        return false;
    tracker.begin(Site::Next); tracker.preextensionComplete();
    return confirm(tracker, 3, UINT32_MAX - 45).action == Action::WaitHere && tracker.colorAt(Site::Next) == 3;
}
static_assert(phaseConfirmationFiltersFlickerAndGaps(), "Only continuous stable mismatches alter phase; repeated timestamps and frame gaps cannot fake confirmation, including millis wrap");
