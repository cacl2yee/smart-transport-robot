#include "RawMaterialPositioning.h"
using namespace RawMaterialPositioning;

constexpr Limits limits{-1800, 3450, -60, Config::M6_MAX_POSITION_TENTH_MM};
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
    if (n.pose.m5 != -200 || n.pose.m6 != limits.m6Max || !n.m6AtMaximum) return false;
    if (!positions.lock(Site::Previous, {320, 1120}, limits)) return false;
    if (positions.lock(Site::Previous, {900, 1400}, limits)) return false;
    previous.m5OffsetTenthDeg = 1000;
    const auto saved = positions.target(Site::Previous, previous, limits);
    if (!saved.locked || saved.pose.m5 != 320 || saved.pose.m6 != 1120) return false;
    if (!positions.lock(Site::Next, {5000, 1300}, limits, true)) return false;
    const auto capped = positions.get(Site::Next);
    if (capped.pose.m5 != 3450 || capped.pose.m6 != limits.m6Max || !capped.m6AtMaximum) return false;
    if (positions.lock(Site::Unknown, {}, limits)) return false;
    positions.reset();
    return !positions.get(Site::Anchor).locked && !positions.get(Site::Previous).locked &&
        !positions.get(Site::Next).locked && clampPose({-5000, -100}, limits).m6 == -60;
}
static_assert(fixedPositions(), "Offsets use the first reference, clamp at travel limits, and never overwrite a locked site");

constexpr bool independentFirstReferenceLimit()
{
    const float firstMaximum = std::min(limits.m6Max, Config::FirstReference::M6_MAX_POSITION_TENTH_MM);
    if (horizontalMaximum(false, limits.m6Max) != firstMaximum ||
        horizontalMaximum(true, limits.m6Max) != limits.m6Max || horizontalMaximum(false, 500) > 500) return false;
    Positions poses;
    if (!poses.lock(Site::Anchor, {0, limits.m6Max * 2}, limits) ||
        poses.get(Site::Anchor).pose.m6 != firstMaximum) return false;
    if (!poses.lock(Site::Next, {200, limits.m6Max * 2}, limits) ||
        poses.get(Site::Next).pose.m6 != limits.m6Max) return false;
    return poses.get(Site::Anchor).pose.m6 <= Config::FirstReference::M6_MAX_POSITION_TENTH_MM;
}
static_assert(independentFirstReferenceLimit(), "Initial positioning uses its independent M6 cap, while neighbor poses retain the full mechanical limit");

constexpr bool siteIdentity()
{
    const uint8_t colors[] = {2, 3, 4};
    RawMaterialMemory::Memory memory; memory.reset(colors); memory.fixReference(3, 100, 300);
    memory.confirmColor(2);
    if (memory.siteForColor(2) != Site::Anchor || memory.siteForColor(3) != Site::Previous ||
        memory.siteForColor(4) != Site::Next) return false;
    memory.markPicked(2, 1);
    if (memory.snapshot().current.site != Site::Anchor || memory.siteForColor(3) != Site::Next ||
        memory.siteForColor(4) != Site::Anchor || memory.siteForColor(2) != Site::Previous) return false;
    if (!memory.focusSite(Site::Next) || memory.snapshot().current.color != 4 || memory.snapshot().next.color != 3) return false;
    if (memory.focusSite(Site::Next)) return false;
    memory.confirmColor(3); // Camera focus changes do not rotate the triangle.
    memory.markPicked(3, 2);
    if (memory.siteForColor(4) != Site::Previous || memory.siteForColor(3) != Site::Anchor ||
        memory.siteForColor(2) != Site::Next) return false;
    memory.focusSite(Site::Previous);
    memory.confirmColor(4);
    if (!memory.markPicked(4, 3)) return false;
    return memory.snapshot().current.site == Site::Anchor && memory.siteForColor(2) == Site::Anchor &&
        memory.snapshot().previous.site == Site::Previous && memory.snapshot().next.site == Site::Next &&
        memory.siteForColor(0) == Site::Unknown && !memory.focusSite(Site::Unknown);
}
static_assert(siteIdentity(), "Each pickup moves colors to their new fixed spatial sites; camera focus never rotates the saved poses");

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
