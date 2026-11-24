#include "RawMaterialChassisAssist.h"
#include "RawMaterialPositioning.h"
using namespace RawMaterialChassisAssist;

static_assert(needsApproach(Site::Previous, true, 3, 3, -40, -1), "Outward target at M6 limit needs assistance");
static_assert(needsApproach(Site::Next, true, 3, 3, 40, 1), "Both independent M6 vision directions are supported");
static_assert(!needsApproach(Site::Anchor, true, 3, 3, -40, -1), "Original fixed point must not move");
static_assert(!needsApproach(Site::Next, false, 3, 3, -40, -1), "M6 must first reach its maximum");
static_assert(!needsApproach(Site::Next, true, 2, 3, -40, -1), "Other colors cannot move the chassis");
static_assert(!needsApproach(Site::Next, true, 0, 0, -40, -1), "No detection cannot prove unreachable");
static_assert(!needsApproach(Site::Next, true, 3, 3, 40, -1), "Inward residual cannot cause outward assistance");
static_assert(!needsApproach(Site::Next, true, 3, 3, -10, -1), "Reachable targets retain the original pickup");
static_assert(!needsApproach(Site::Next, true, 3, 3, -40, -1, false), "Assistance can be independently disabled");

constexpr bool confirmedOutward()
{
    Assist assist;
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 100) != Decision::Confirming) return false;
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 100) != Decision::Confirming) return false;
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 140) != Decision::Confirming) return false;
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 200) != Decision::Move) return false;
    assist.reached(10);
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 210) != Decision::Confirming) return false;
    if (assist.observe(Site::Next, true, 2, 3, -40, -1, 250) != Decision::None) return false;
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 260) != Decision::Confirming) return false;
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 500) != Decision::Confirming) return false;
    assist.observe(Site::Next, true, 3, 3, -40, -1, 540);
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 600) != Decision::Move) return false;
    assist.reached(Config::MAX_APPROACH_MM);
    assist.observe(Site::Next, true, 3, 3, -40, -1, 700);
    assist.observe(Site::Next, true, 3, 3, -40, -1, 740);
    if (assist.observe(Site::Next, true, 3, 3, -40, -1, 800) != Decision::Exhausted) return false;
    return assist.observe(Site::Next, true, 3, 3, -5, -1, 810) == Decision::None;
}
static_assert(confirmedOutward(), "Require consecutive target frames and time, reset after motion or bad/gapped frames, stop at the configured limit");

constexpr bool closeTo(float a, float b) { return a - b < 0.001f && b - a < 0.001f; }

constexpr bool dynamicDistance()
{
    Assist assist;
    // Keep the contract valid after independently tuning camera gain and per-move bounds.
    const float scale = 1.0f / Config::VISION_DISTANCE_GAIN;
    const float medium = (Config::MIN_STEP_MM + Config::MAX_STEP_MM) * 0.5f;
    const float closePixels = Config::OUTWARD_ERROR_PX + Config::MIN_STEP_MM * 0.5f;
    const float mediumPixels = Config::OUTWARD_ERROR_PX + medium;
    const float farPixels = Config::OUTWARD_ERROR_PX + Config::MAX_STEP_MM * 2;
    if (!closeTo(assist.nextDistance(closePixels, scale), Config::MIN_STEP_MM)) return false;
    if (!closeTo(assist.nextDistance(mediumPixels, scale), medium)) return false;
    if (!closeTo(assist.nextDistance(farPixels, scale), Config::MAX_STEP_MM)) return false;
    if (Config::MAX_STEP_MM > Config::MIN_STEP_MM &&
        assist.nextDistance(mediumPixels, scale * 0.5f) >= medium) return false;
    if (assist.nextDistance(Config::OUTWARD_ERROR_PX, 1) != 0 || assist.nextDistance(farPixels, 0) != 0) return false;
    assist.reached(Config::MAX_APPROACH_MM - Config::MIN_STEP_MM * 0.5f);
    if (assist.nextDistance(farPixels, scale) != Config::MAX_APPROACH_MM) return false;
    assist.reached(Config::MAX_APPROACH_MM + 100);
    if (assist.distance() != Config::MAX_APPROACH_MM ||
        assist.nextDistance(farPixels, scale) != Config::MAX_APPROACH_MM) return false;
    assist.reached(0);
    return assist.distance() == 0 && closeTo(assist.nextDistance(mediumPixels, scale), medium);
}
static_assert(dynamicDistance(), "Camera error controls each increment; tuned per-move bounds and cumulative budget always hold");

constexpr bool gripAtBothLimits()
{
    Assist assist;
    if (assist.shouldGripAtLimit(Site::Next, true, 3, 3)) return false;
    assist.reached(Config::MAX_APPROACH_MM - 1);
    if (assist.shouldGripAtLimit(Site::Next, true, 3, 3)) return false;
    // The former 50mm limit must no longer trigger early grip when configured for 100mm.
    assist.reached(50);
    if (Config::MAX_APPROACH_MM > 50 && assist.shouldGripAtLimit(Site::Next, true, 3, 3)) return false;
    assist.reached(Config::MAX_APPROACH_MM);
    return assist.shouldGripAtLimit(Site::Next, true, 3, 3) &&
        assist.shouldGripAtLimit(Site::Previous, true, 2, 2) &&
        !assist.shouldGripAtLimit(Site::Next, false, 3, 3) &&
        !assist.shouldGripAtLimit(Site::Next, true, 2, 3) &&
        !assist.shouldGripAtLimit(Site::Next, true, 0, 0) &&
        !assist.shouldGripAtLimit(Site::Anchor, true, 3, 3);
}
static_assert(gripAtBothLimits(), "Grip directly only at both travel limits and on a fresh target color; reject wrong/no color and the original site");

constexpr bool cacheChassisWithoutChangingArm()
{
    RawMaterialPositioning::Positions positions;
    constexpr RawMaterialPositioning::Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    if (!positions.lock(Site::Next, {200, limits.m6Max}, limits, true, 25)) return false;
    if (positions.get(Site::Next).chassisApproachMm != 25) return false;
    if (positions.lock(Site::Next, {300, 1300}, limits, false, Config::MAX_APPROACH_MM)) return false;
    const auto saved = positions.get(Site::Next);
    if (saved.chassisApproachMm != 25 || saved.pose.m5 != 200 || saved.pose.m6 != limits.m6Max) return false;
    positions.lock(Site::Anchor, {0, 200}, limits, false, 30);
    if (positions.get(Site::Anchor).chassisApproachMm != 30) return false;
    // Save the chassis coordinate even if M6 is below its limit at a fixed site.
    positions.lock(Site::Previous, {-200, 1100}, limits, false, Config::MAX_APPROACH_MM + 100);
    if (positions.get(Site::Previous).m6AtMaximum ||
        positions.get(Site::Previous).chassisApproachMm != Config::MAX_APPROACH_MM) return false;
    positions.reset();
    return !positions.get(Site::Next).locked && positions.get(Site::Next).chassisApproachMm == 0;
}
static_assert(cacheChassisWithoutChangingArm(), "Keep complete poses immutable, including the first reference established after an initial no-color approach");

constexpr bool reuseThreeFixedPoses()
{
    RawMaterialPositioning::Positions positions;
    constexpr RawMaterialPositioning::Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    positions.lock(Site::Anchor, {100, 300}, limits);
    positions.lock(Site::Previous, {300, 1100}, limits, false, 30);
    positions.lock(Site::Next, {-100, limits.m6Max}, limits, true, 60);
    Assist chassis;
    const auto next = positions.get(Site::Next);
    if (chassis.deltaTo(next.chassisApproachMm) != 60) return false;
    chassis.reached(next.chassisApproachMm);
    const auto anchor = positions.get(Site::Anchor);
    if (chassis.deltaTo(anchor.chassisApproachMm) != -60 || anchor.pose.m5 != 100 || anchor.pose.m6 != 300) return false;
    chassis.reached(anchor.chassisApproachMm);
    const auto previous = positions.get(Site::Previous);
    if (chassis.deltaTo(previous.chassisApproachMm) != 30 || previous.pose.m5 != 300 || previous.pose.m6 != 1100) return false;
    chassis.reached(previous.chassisApproachMm);
    if (chassis.deltaTo(next.chassisApproachMm) != 30) return false; // Neighbor to neighbor: only their difference.
    chassis.reached(next.chassisApproachMm);
    if (chassis.deltaTo(next.chassisApproachMm) != 0 || next.pose.m5 != -100 || next.pose.m6 != limits.m6Max) return false;
    // Recalibration attempts cannot alter any part of a saved pose.
    if (positions.lock(Site::Next, {500, 500}, limits, false, 90)) return false;
    if (positions.get(Site::Next).chassisApproachMm != 60) return false;
    return chassis.deltaTo(0) == -60; // Batch exit returns to the first parking reference.
}
static_assert(reuseThreeFixedPoses(), "Next-to-anchor retreats, anchor-to-previous approaches, neighbors move by their saved coordinate difference");

constexpr bool selectPoseAfterTurn()
{
    const uint8_t colors[] = {2, 3, 4};
    RawMaterialMemory::PickupMemory memory; memory.reset(colors); memory.fixReference(3, 100, 300);
    memory.confirmColor(2); // Previous/current/next = 3/2/4.
    RawMaterialPositioning::Positions poses;
    constexpr RawMaterialPositioning::Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    poses.lock(Site::Anchor, {100, 300}, limits);
    poses.lock(Site::Previous, {300, 1100}, limits, false, 30);
    poses.lock(Site::Next, {-100, limits.m6Max}, limits, true, 60);
    memory.beginPickup(); memory.focusSite(Site::Anchor); memory.markPicked(2, 1);
    // After the turn, color 3 moved from previous to next: use the next pose, not its old pose.
    if (memory.siteForColor(3) != Site::Next || poses.get(memory.siteForColor(3)).chassisApproachMm != 60) return false;
    memory.beginPickup(); memory.focusSite(Site::Next); memory.confirmColor(3); memory.markPicked(3, 2);
    // Another turn moves color 4 from current to previous.
    if (memory.siteForColor(4) != Site::Previous || poses.get(memory.siteForColor(4)).chassisApproachMm != 30) return false;
    return poses.get(Site::Anchor).pose.m5 == 100 && poses.get(Site::Next).pose.m5 == -100;
}
static_assert(selectPoseAfterTurn(), "Use the post-pick color mapping to select the corresponding fixed chassis/M5/M6 pose");

constexpr bool initialSearchReference()
{
    RawMaterialPositioning::Positions poses;
    constexpr RawMaterialPositioning::Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    poses.lock(Site::Anchor, {100, 300}, limits, false, 20);
    const auto target = poses.target(Site::Next, RawMaterialPositionConfig::Next::SETTINGS, limits);
    return target.chassisApproachMm == 20 && poses.get(Site::Anchor).chassisApproachMm == 20;
}
static_assert(initialSearchReference(), "If the first material is found after no-color search, anchor and rough neighbor targets keep that actual chassis reference");

constexpr bool noColorSearch()
{
    NoColorSearch search; search.reset(100);
    if (search.observe(Site::Next, false, 0, 100 + Config::NO_COLOR_WAIT_MS - 1, 0)) return false;
    if (!search.observe(Site::Next, false, 0, 100 + Config::NO_COLOR_WAIT_MS, 0) || search.nextDistance(0) != 20) return false;
    search.reset(1000); // Movement and settle completed; do not count their time as another blank period.
    if (search.observe(Site::Next, false, 2, 1100, 20) || search.observe(Site::Next, false, 6, 1200, 20)) return false;
    if (search.observe(Site::Next, false, 0, 1200 + Config::NO_COLOR_WAIT_MS - 1, 20)) return false;
    if (!search.observe(Site::Next, false, 0, 1200 + Config::NO_COLOR_WAIT_MS, 20) || search.nextDistance(20) != 40) return false;
    if (search.nextDistance(Config::MAX_APPROACH_MM - 5) != Config::MAX_APPROACH_MM) return false;
    if (search.observe(Site::Next, false, 0, 5000, Config::MAX_APPROACH_MM) ||
        search.observe(Site::Next, false, 0, 5000, 0, false)) return false;
    search.reset(UINT32_MAX - 100);
    return search.observe(Site::Next, false, 0, Config::NO_COLOR_WAIT_MS - 101, 0);
}
static_assert(noColorSearch(), "No color for the independent interval approaches 20mm, any color resets it, repeat search and rollover respect the total limit");

constexpr bool repeatAndNeighborTransitions()
{
    using namespace RawMaterialPositioning;
    Positions poses;
    constexpr Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    poses.lock(Site::Anchor, {100, 300}, limits);
    poses.lock(Site::Next, {-100, limits.m6Max}, limits, true, 60);
    PickupHistory history;
    // Last real grasp differs from the permanent calibration due to temporary correction.
    history.record(Site::Next, {-110, limits.m6Max - 50}, limits, 80);
    const auto repeat = history.reuse(Site::Next, poses.get(Site::Next));
    if (!history.sameSite(Site::Next) || !repeat.locked || repeat.pose.m5 != -110 ||
        repeat.pose.m6 != limits.m6Max - 50 || repeat.chassisApproachMm != 80) return false;
    NoColorSearch search; search.reset(0);
    if (search.observe(Site::Next, true, 0, 10000, 80) ||
        search.observe(Site::Previous, true, 0, 20000, 80) ||
        search.observe(Site::Anchor, false, 0, 30000, 0)) return false;
    if (!history.betweenNeighbors(Site::Previous) || history.sameSite(Site::Previous)) return false;
    RawMaterialPositionConfig::Profile settings = RawMaterialPositionConfig::Previous::SETTINGS;
    settings.m6PreextendToMax = false;
    settings.m5OffsetTenthDeg = 200; settings.m6OffsetTenthMm = 850;
    const auto unknownPrevious = poses.targetAtChassis(Site::Previous, settings, limits, 80);
    if (unknownPrevious.locked || unknownPrevious.chassisApproachMm != 80 || unknownPrevious.pose.m5 != 300 ||
        unknownPrevious.pose.m6 != 1150 - 800 * RawMaterialChassisAssistConfig::NEIGHBOR_M6_TRANSLATION_GAIN) return false;
    // A previously saved destination still uses its complete coordinate, without going through zero.
    const auto knownNext = poses.targetAtChassis(Site::Next, settings, limits, 80);
    if (knownNext.chassisApproachMm != 60 || knownNext.pose.m6 != limits.m6Max) return false;
    history.record(Site::Anchor, {100, 290}, limits, 0);
    if (!history.sameSite(Site::Anchor) || history.betweenNeighbors(Site::Next)) return false;
    history.reset();
    return !history.sameSite(Site::Anchor) && !history.sameSite(Site::Next);
}
static_assert(repeatAndNeighborTransitions(), "Same-site pickup restores the last actual pose and forbids blank search; unknown neighbor retains the current chassis and seeds M6, known neighbor uses its saved coordinate");

constexpr bool anchorPreapproachAndCachedTransitions()
{
    using RawMaterialPositioning::Positions;
    using RawMaterialPositioning::Limits;
    using RawMaterialPositioning::PickupHistory;
    Positions poses;
    constexpr Limits limits{-1800, 3450, -60, RawMaterialPositionConfig::M6_MAX_POSITION_TENTH_MM};
    poses.lock(Site::Anchor, {100, 300}, limits, false, 20);
    auto previous = RawMaterialPositionConfig::Previous::SETTINGS;
    auto next = RawMaterialPositionConfig::Next::SETTINGS;
    previous.m6PreextendToMax = false; next.m6PreextendToMax = false;
    previous.m5OffsetTenthDeg = 200; previous.m6OffsetTenthMm = 850;
    next.m5OffsetTenthDeg = -200; next.m6OffsetTenthMm = 850;
    const float approach = Config::ENABLED ? Config::ANCHOR_TO_NEIGHBOR_APPROACH_MM : 0;
    const float expectedDistance = Config::ENABLED ? std::min(25 + approach, Config::MAX_APPROACH_MM) : 20;
    const auto p = poses.transitionTarget(Site::Anchor, Site::Previous, previous, limits, 25);
    const auto n = poses.transitionTarget(Site::Anchor, Site::Next, next, limits, 25);
    const float expectedM6 = std::clamp(1150 - (expectedDistance - 20) * 10 * Config::NEIGHBOR_M6_TRANSLATION_GAIN,
                                       limits.m6Min, limits.m6Max);
    if (p.locked || n.locked || p.chassisApproachMm != expectedDistance || n.chassisApproachMm != expectedDistance ||
        p.pose.m5 != 300 || n.pose.m5 != -100 || p.pose.m6 != expectedM6 || n.pose.m6 != expectedM6) return false;
    // Neighbor-to-neighbor and unknown-source movement never add the anchor-only pre-approach.
    const auto across = poses.transitionTarget(Site::Next, Site::Previous, previous, limits, 80);
    const auto unknownSource = poses.transitionTarget(Site::Unknown, Site::Previous, previous, limits, 80);
    if (across.chassisApproachMm != 80 || unknownSource.chassisApproachMm != 20) return false;
    const auto nearLimit = poses.transitionTarget(Site::Anchor, Site::Previous, previous, limits, Config::MAX_APPROACH_MM - 5);
    if (nearLimit.chassisApproachMm > Config::MAX_APPROACH_MM || nearLimit.pose.m6 < limits.m6Min ||
        nearLimit.pose.m6 > limits.m6Max) return false;
    // Once a destination is fixed, its entire pose wins over any newly requested pre-approach.
    poses.lock(Site::Next, {-110, 1100}, limits, false, 60);
    const auto saved = poses.transitionTarget(Site::Anchor, Site::Next, next, limits, 95);
    if (!saved.locked || saved.chassisApproachMm != 60 || saved.pose.m5 != -110 || saved.pose.m6 != 1100) return false;
    PickupHistory history;
    history.record(Site::Next, {-120, 1000}, limits, 80);
    const auto repeat = history.reuse(Site::Next, poses.transitionTarget(Site::Next, Site::Next, next, limits, 80));
    return repeat.locked && repeat.chassisApproachMm == 80 && repeat.pose.m6 == 1000 &&
        poses.get(Site::Anchor).chassisApproachMm == 20 && poses.get(Site::Anchor).pose.m6 == 300;
}
static_assert(anchorPreapproachAndCachedTransitions(), "Only anchor-to-unlocked-neighbor adds the pre-approach with M6 translation compensation; clamp total reach and preserve saved/repeated poses");

constexpr bool inwardAfterApproach()
{
    InwardCorrection inward;
    if (inward.observe(3, 3, -40, 0, 1400, -60, 100) != Decision::None) return false;
    if (inward.observe(2, 3, -40, 20, 1400, -60, 110) != Decision::None) return false;
    if (inward.observe(3, 3, 40, 20, 1400, -60, 120) != Decision::None) return false;
    if (inward.observe(3, 3, -10, 20, 1400, -60, 130) != Decision::None) return false;
    if (inward.observe(3, 3, -40, 20, 1400, -60, 200) != Decision::Confirming) return false;
    if (inward.observe(3, 3, -40, 20, 1400, -60, 200) != Decision::Confirming) return false;
    if (inward.observe(3, 3, -40, 20, 1400, -60, 240) != Decision::Confirming) return false;
    if (inward.observe(3, 3, -40, 20, 1400, -60, 300) != Decision::Move) return false;
    // Exercise the configured per-step and total budgets without assuming the previous 5/20mm tuning.
    const float initial = (Config::M6_INWARD_MAX_TOTAL_MM + Config::M6_INWARD_MAX_STEP_MM + 10) * 10;
    const float maximumStep = std::min(Config::M6_INWARD_MAX_STEP_MM, Config::M6_INWARD_MAX_TOTAL_MM);
    const float gain = RawMaterialPositionConfig::Next::SETTINGS.vision.m6.gain;
    const float scale = maximumStep / (25.0f * gain);
    if (!closeTo(inward.target(initial, -60, -40, scale, gain), initial - maximumStep * 10) ||
        inward.target(initial, -60, -10, scale, gain) != initial ||
        inward.target(-50, -60, -40, scale, gain) != -60) return false;
    const float belowMinimumScale = Config::M6_INWARD_MIN_STEP_MM * 0.5f / (25.0f * gain);
    if (!closeTo(inward.target(initial, -60, -40, belowMinimumScale, gain), initial - Config::M6_INWARD_MIN_STEP_MM * 10))
        return false;
    float position = initial;
    const int steps = static_cast<int>(Config::M6_INWARD_MAX_TOTAL_MM / maximumStep) + 2;
    for (int step = 0; step < steps; ++step)
    {
        const float next = inward.target(position, -60, -40, scale, gain);
        inward.applied(position, next);
        position = next;
    }
    if (!closeTo(position, initial - Config::M6_INWARD_MAX_TOTAL_MM * 10) ||
        inward.target(position, -60, -40, scale, gain) != position) return false;
    inward.observe(3, 3, -40, 20, position, -60, 400);
    inward.observe(3, 3, -40, 20, position, -60, 440);
    return inward.observe(3, 3, -40, 20, position, -60, 500) == Decision::Exhausted;
}
static_assert(inwardAfterApproach(), "After chassis approach, confirm inward target error then retract M6 in small bounded steps, preserving mechanical and per-pose limits");

constexpr bool inwardFrameGaps()
{
    InwardCorrection inward;
    inward.observe(3, 3, -40, 20, 1400, -60, 100);
    inward.observe(3, 3, -40, 20, 1400, -60, 140);
    if (inward.observe(3, 3, -40, 20, 1400, -60, 400) != Decision::Confirming) return false;
    if (inward.observe(2, 3, -40, 20, 1400, -60, 410) != Decision::None) return false;
    inward.observe(3, 3, -40, 20, 1400, -60, UINT32_MAX - 60);
    inward.observe(3, 3, -40, 20, 1400, -60, UINT32_MAX - 20);
    return inward.observe(3, 3, -40, 20, 1400, -60, 40) == Decision::Move;
}
static_assert(inwardFrameGaps(), "Inward correction restarts on missing/wrong frames and handles clock rollover");

constexpr auto facingLeft = fieldToLocal({0, 1}, -1, 0);
constexpr auto facingUp = fieldToLocal({0, 1}, 0, 1);
static_assert(facingLeft.x == 0 && facingLeft.y == -1 && facingUp.x == 1 && facingUp.y == 0,
              "Toward raw field +Y is rightward at raw work heading, forward when facing +Y");
constexpr bool clockWrap()
{
    Assist assist;
    assist.observe(Site::Next, true, 3, 3, -40, -1, UINT32_MAX - 60);
    assist.observe(Site::Next, true, 3, 3, -40, -1, UINT32_MAX - 20);
    return assist.observe(Site::Next, true, 3, 3, -40, -1, 40) == Decision::Move;
}
static_assert(clockWrap(), "Assistance confirmation tolerates millis rollover");
