#include "RawMaterialPositioning.h"
using namespace RawMaterialPositioning;

constexpr Limits limits{-1800, 3450, -60, 1500};
constexpr bool fixedPositions()
{
    Positions positions;
    Config::Profile previous = Config::Previous::SETTINGS;
    Config::Profile next = Config::Next::SETTINGS;
    previous.m5OffsetTenthDeg = 200; previous.m6OffsetTenthMm = 800;
    next.m5OffsetTenthDeg = -300; next.m6OffsetTenthMm = 2000;
    if (positions.target(Site::Previous, previous, limits).locked) return false;
    if (!positions.lock(Site::Anchor, {100, 300}, limits)) return false;
    const auto p = positions.target(Site::Previous, previous, limits);
    const auto n = positions.target(Site::Next, next, limits);
    if (p.pose.m5 != 300 || p.pose.m6 != 1100 || p.locked || p.m6AtMaximum) return false;
    if (n.pose.m5 != -200 || n.pose.m6 != 1500 || !n.m6AtMaximum) return false;
    if (!positions.lock(Site::Previous, {320, 1120}, limits)) return false;
    if (positions.lock(Site::Previous, {900, 1400}, limits)) return false;
    previous.m5OffsetTenthDeg = 1000;
    const auto saved = positions.target(Site::Previous, previous, limits);
    if (!saved.locked || saved.pose.m5 != 320 || saved.pose.m6 != 1120) return false;
    if (!positions.lock(Site::Next, {5000, 1300}, limits, true)) return false;
    const auto capped = positions.get(Site::Next);
    if (capped.pose.m5 != 3450 || capped.pose.m6 != 1500 || !capped.m6AtMaximum) return false;
    if (positions.lock(Site::Unknown, {}, limits)) return false;
    positions.reset();
    return !positions.get(Site::Anchor).locked && !positions.get(Site::Previous).locked &&
        !positions.get(Site::Next).locked && clampPose({-5000, -100}, limits).m6 == -60;
}
static_assert(fixedPositions(), "Offsets use the first reference, clamp at travel limits, and never overwrite a locked site");

constexpr bool siteIdentity()
{
    const uint8_t colors[] = {2, 3, 4};
    RawMaterialMemory::Memory memory; memory.reset(colors); memory.fixReference(3, 100, 300);
    memory.confirmColor(2);
    if (memory.siteForColor(2) != Site::Anchor || memory.siteForColor(3) != Site::Previous ||
        memory.siteForColor(4) != Site::Next) return false;
    memory.markPicked(2, 1);
    if (memory.snapshot().current.site != Site::Next || memory.siteForColor(3) != Site::Previous) return false;
    if (!memory.focusSite(Site::Previous) || memory.snapshot().current.color != 3) return false;
    if (memory.focusSite(Site::Previous)) return false;
    memory.markPicked(3, 2);
    memory.focusSite(Site::Anchor);
    if (memory.snapshot().current.color != 2 || memory.siteForColor(4) != Site::Next) return false;
    memory.confirmColor(4); // A physical turntable advance changes colors, not fixed arm site IDs.
    return memory.snapshot().current.site == Site::Anchor && memory.siteForColor(4) == Site::Anchor &&
        memory.siteForColor(0) == Site::Unknown && !memory.focusSite(Site::Unknown);
}
static_assert(siteIdentity(), "Captured-color cursor rotation and camera focus preserve immutable physical coordinate IDs");

constexpr bool visionGate()
{
    const auto v = Config::Previous::SETTINGS.vision;
    LockGate gate;
    if (gate.observe(2, 3, 0, 0, 100, v, false)) return false;
    if (gate.observe(3, 3, 0, 0, 110, v, false) || gate.observe(3, 3, 0, 0, 110, v, false)) return false;
    if (gate.observe(3, 3, 0, 0, 150, v, false)) return false;
    if (!gate.observe(3, 3, 0, 0, 210, v, false)) return false;
    gate.reset();
    gate.observe(3, 3, 0, 0, 300, v, false);
    gate.observe(3, 3, 0, 0, 330, v, false);
    if (gate.observe(3, 3, 0, 0, 600, v, false)) return false; // Frame gap restarts confirmation.
    if (gate.observe(3, 3, 8, 0, 650, v, false)) return false; // Centered but drifting restarts it too.
    if (gate.observe(3, 3, 8, 0, 690, v, false)) return false;
    if (!gate.observe(3, 3, 8, 0, 750, v, false)) return false;
    gate.reset();
    gate.observe(3, 3, 0, 80, 800, v, false);
    if (gate.observe(3, 3, 0, 80, 900, v, false)) return false; // Y is required away from the M6 limit.
    gate.observe(3, 3, 0, 80, 1000, v, true);
    gate.observe(3, 3, 0, 90, 1040, v, true);
    if (!gate.observe(3, 3, 0, 100, 1100, v, true)) return false;
    return !gate.observe(3, 3, 20, 100, 1200, v, true); // X remains required at the M6 limit.
}
static_assert(visionGate(), "Neighbor lock requires target color, stable frames, radius and drift; M6 cap only relaxes Y");

constexpr bool clockWrap()
{
    LockGate gate; const auto v = Config::Next::SETTINGS.vision;
    gate.observe(4, 4, 0, 0, UINT32_MAX - 60, v, false);
    gate.observe(4, 4, 0, 0, UINT32_MAX - 20, v, false);
    return gate.observe(4, 4, 0, 0, 40, v, false);
}
static_assert(clockWrap(), "Neighbor stability timers support millis rollover");
static_assert(profile(Site::Anchor) == nullptr && profile(Site::Unknown) == nullptr,
              "Original reference uses the original recognition parameters");
