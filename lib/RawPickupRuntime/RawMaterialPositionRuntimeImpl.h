// 在RawPickupRuntimeImpl.h匿名命名空间内包含，只有开启邻位功能才执行新动作。
enum class RawNeighborResult : uint8_t { NotSelected, Ready, Retarget, Failed };
enum class RawNoColorResult : uint8_t { None, Moved, Failed };

RawMaterialChassisAssist::Assist rawChassisAssist;
RawMaterialChassisAssist::Vector rawAssistLocalPerMm{};
long rawAssistWheelOrigin[4] = {};
float rawAssistOriginX = 0, rawAssistOriginY = 0;

void captureRawChassisReference()
{
    namespace AssistConfig = RawMaterialChassisAssistConfig;
    rawActivePickupSite = RawMaterialMemory::Site::Anchor;
    // 每批只在原停车点建立一次基准，切换邻位时不能重建为另一个原点。
    rawAssistOriginX = Current_X; rawAssistOriginY = Current_Y;
    rawAssistWheelOrigin[0] = stepper1.currentPosition();
    rawAssistWheelOrigin[1] = stepper2.currentPosition();
    rawAssistWheelOrigin[2] = stepper3.currentPosition();
    rawAssistWheelOrigin[3] = stepper4.currentPosition();
#ifdef ROBOT_GRID_CHASSIS
    namespace PositionConfig = GridChassisTest::PositionConfig;
    rawAssistLocalPerMm = RawMaterialChassisAssist::fieldToLocal(
        {AssistConfig::FIELD_DIRECTION_X * PositionConfig::POSITION_SCALE_X,
         AssistConfig::FIELD_DIRECTION_Y * PositionConfig::POSITION_SCALE_Y}, cosf(CurrentRad), sinf(CurrentRad));
#else
    rawAssistLocalPerMm = RawMaterialChassisAssist::fieldToLocal(
        {AssistConfig::FIELD_DIRECTION_X, AssistConfig::FIELD_DIRECTION_Y}, cosf(CurrentRad), sinf(CurrentRad));
    rawAssistLocalPerMm.x *= MotionConfig::POSITION_SCALE;
    rawAssistLocalPerMm.y *= MotionConfig::POSITION_SCALE;
#endif
}

bool moveRawChassisAssistTo(float distanceMm, bool verticalAlreadyReady = false)
{
    namespace AssistConfig = RawMaterialChassisAssistConfig;
    distanceMm = std::clamp(distanceMm, 0.0f, AssistConfig::MAX_APPROACH_MM);
    const float deltaMm = rawChassisAssist.deltaTo(distanceMm);
    if (deltaMm == 0) return true;
    if (!verticalAlreadyReady)
    {
        if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
            moveVertical(Config::VERTICAL_HIGH_POSITION,
                         activeActionMotion->m7LiftVelocity, activeActionMotion->m7LiftAcceleration);
        if (!waitVerticalArrival()) return false;
    }
    // 本函数不发送M6命令；普通补偿保持M6，调用方也可先启动M6以与底盘并行。

    // 以原停车点的轮组步数为基准下发绝对目标，避免多次小步的取整误差累计。
    const long xp = lroundf(rawAssistLocalPerMm.x * distanceMm * PulseNum_mm);
    const long yp = lroundf(rawAssistLocalPerMm.y * distanceMm * PulseNum_mm);
    Motor_Setup(AssistConfig::SPEED_RPM, AssistConfig::ACCELERATION_TIME_S);
    stepper1.moveTo(rawAssistWheelOrigin[0] + motor1_CW * (xp - yp));
    stepper2.moveTo(rawAssistWheelOrigin[1] + motor2_CW * (xp + yp));
    stepper3.moveTo(rawAssistWheelOrigin[2] + motor3_CW * (xp + yp));
    stepper4.moveTo(rawAssistWheelOrigin[3] + motor4_CW * (xp - yp));
    Serial.print("RAW CHASSIS target/delta(mm)="); Serial.print(distanceMm);
    Serial.print('/'); Serial.println(deltaMm);
    while (stepper1.isRunning() || stepper2.isRunning() || stepper3.isRunning() || stepper4.isRunning())
        RunMotors();
    CarState = IDLE;
    Current_X = rawAssistOriginX + AssistConfig::FIELD_DIRECTION_X * distanceMm;
    Current_Y = rawAssistOriginY + AssistConfig::FIELD_DIRECTION_Y * distanceMm;
    rawChassisAssist.reached(distanceMm);
    delay(AssistConfig::SETTLE_MS);
    camera.discard();
    return true;
}

void rememberRawPickupPose()
{
    rawPickupHistory.record(rawActivePickupSite, {baseAxis.position(), horizontalCommandPosition},
                            rawMaterialPositionLimits(), rawChassisAssist.distance());
}

RawNoColorResult searchRawNoColor(RawMaterialChassisAssist::NoColorSearch &search, uint8_t color,
                                 RawMaterialMemory::Site site, bool holdPosition)
{
    if (!search.observe(site, holdPosition, color, millis(), rawChassisAssist.distance())) return RawNoColorResult::None;
    const float target = search.nextDistance(rawChassisAssist.distance());
    Serial.print("RAW NO COLOR: approach step(mm)="); Serial.println(target - rawChassisAssist.distance());
    if (!moveRawChassisAssistTo(target)) return RawNoColorResult::Failed;
    search.reset(millis());
    rawChassisAssist.resetGate();
    return RawNoColorResult::Moved;
}

void focusRawMaterialSite(RawMaterialMemory::Site site)
{
    if (rawMaterialMemory.focusSite(site)) publishRawMaterialMemory();
}

RawMaterialChassisAssist::Decision correctRawM6Inward(RawMaterialChassisAssist::InwardCorrection &correction,
                                                     RawMaterialPositioning::CorrectionInterval &interval,
                                                     const RawMaterialPositionConfig::M6Vision &vision,
                                                     uint8_t color, uint8_t expected, int dy, int8_t m6Sign)
{
    const int signedOutwardPx = dy * m6Sign;
    const uint32_t now = millis();
    const auto decision = correction.observe(color, expected, signedOutwardPx, rawChassisAssist.distance(),
        horizontalCommandPosition, Config::HORIZONTAL_MIN_POSITION, now);
    if (decision == RawMaterialChassisAssist::Decision::Move)
    {
        if (!interval.ready(now, vision.correctionIntervalMs))
            return RawMaterialChassisAssist::Decision::Confirming;
        const float before = horizontalCommandPosition;
        const float target = correction.target(before, Config::HORIZONTAL_MIN_POSITION,
                                                signedOutwardPx, updateVisionScale(0.0f), vision.gain);
        Serial.print("RAW M6 INWARD before/target(0.1mm)="); Serial.print(before);
        Serial.print('/'); Serial.println(target);
        moveHorizontal(target);
        interval.completed(millis());
        correction.applied(before, horizontalCommandPosition);
        rawChassisAssist.resetGate();
        camera.discard();
    }
    return decision;
}

void correctRawNeighbor(int dx, int dy, const RawMaterialPositionConfig::Vision &vision, bool &m6AtMaximum)
{
    const float scale = updateVisionScale(0.0f);
    // 底盘靠近后的反向误差由独立小步回收处理；死区内不再被普通增益反复推拉。
    const bool inwardAfterApproach = RawMaterialChassisAssistConfig::M6_INWARD_ENABLED &&
        rawChassisAssist.distance() > 0 && dy * vision.m6Sign < 0;
    const float rawM6 = horizontalCommandPosition +
        (inwardAfterApproach ? 0.0f : dy * scale * 10.0f * vision.m6.gain * vision.m6Sign);
    m6AtMaximum = rawM6 >= Config::HORIZONTAL_MAX_POSITION;
    const float m6 = m6AtMaximum ? Config::HORIZONTAL_MAX_POSITION :
        std::clamp(rawM6, Config::HORIZONTAL_MIN_POSITION, Config::HORIZONTAL_MAX_POSITION);
    const float tangent = dx * scale * 10.0f * vision.xGain * vision.m5Sign;
    const float radius = std::max(Config::ARM_ZERO_LENGTH + m6, 1.0f);
    const float m5 = baseAxis.position() + atan2f(tangent, radius) * (1800.0f / static_cast<float>(M_PI));
    baseAxis.moveTo(m5);
    if (fabsf(horizontalCommandPosition - m6) > 0.5f) moveHorizontal(m6);
    delay(phaseDelayMs(vision.settleMs));
}

RawNeighborResult recognizeRawNeighbor(uint8_t expectedColor)
{
    using RawMaterialMemory::Site;
    if (!RawMaterialPositionConfig::ENABLED || !RawMaterialMemoryConfig::ENABLED || !pickupReferenceValid)
        return RawNeighborResult::NotSelected;
    const Site site = selectedRawPickupSite(expectedColor);
    const auto *settings = RawMaterialPositioning::profile(site);
    if (!settings || !rawMaterialPositions.get(Site::Anchor).locked) return RawNeighborResult::NotSelected;
    prepareRawTrackingVisit(site, expectedColor);
    const bool fromAnchor = rawActivePickupSite == Site::Anchor;
    const auto target = rawPickupHistory.reuse(site,
        rawMaterialPositions.transitionTarget(rawActivePickupSite, site, *settings,
                                              rawMaterialPositionLimits(), rawChassisAssist.distance()));
    rawActivePickupSite = site;
    // 首件流程也可能在建立参考后选中邻位，必须在任何预伸长/换位前开始暂存。
    rawMaterialMemory.beginPickup();

    Serial.print("RAW SITE select/locked/M5/M6="); Serial.print(static_cast<uint8_t>(site));
    Serial.print('/'); Serial.print(target.locked); Serial.print('/'); Serial.print(target.pose.m5);
    Serial.print('/'); Serial.println(target.pose.m6);
    // M7先高位；现在位转邻位不先收回M6，其他换位仍沿用原顺序。
    bool verticalArrivalChecked = false;
    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        moveVertical(Config::VERTICAL_HIGH_POSITION,
                     activeActionMotion->m7LiftVelocity, activeActionMotion->m7LiftAcceleration);
        if (!waitVerticalArrival()) return RawNeighborResult::Failed;
        verticalArrivalChecked = true;
    }
    if (fromAnchor)
    {
        if (!verticalArrivalChecked && !waitVerticalArrival()) return RawNeighborResult::Failed;
        // M5转向时保留M6伸长；转向后异步下发M6目标，随后底盘立即开始移动。
        baseAxis.moveTo(target.pose.m5);
        const bool moveM6 = fabsf(horizontalCommandPosition - target.pose.m6) > 0.5f;
        if (moveM6) startHorizontalMove(target.pose.m6);
        const uint32_t m6StartedAt = millis();
        const uint32_t m6WaitMs = phaseDelayMs(activeActionMotion->m6SettleMs);
        Serial.println("RAW ANCHOR TO NEIGHBOR: direct M6 motion overlaps chassis approach");
        if (!moveRawChassisAssistTo(target.chassisApproachMm, true)) return RawNeighborResult::Failed;
        // 底盘和M6各自完成等待后才允许后续清帧、识别；不把两段动作等待简单相加。
        while (moveM6 && millis() - m6StartedAt < m6WaitMs) serviceLockedChassis();
        if (moveM6) clearTtlReceiveBuffer();
    }
    else
    {
        // 邻位间仍按保存的底盘坐标切换，M6先收回再转M5并伸到目标。
        if (!moveRawChassisAssistTo(target.chassisApproachMm)) return RawNeighborResult::Failed;
        if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
            moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
        baseAxis.moveTo(target.pose.m5);
        if (fabsf(horizontalCommandPosition - target.pose.m6) > 0.5f) moveHorizontal(target.pose.m6);
    }
    focusRawMaterialSite(site);
    // 仅未锁定邻位的识别定位，额外补偿M6预伸长误差；复用已固定姿态直接跳过。
    if (!target.locked)
        delay(RawMaterialPositionConfig::NeighborRetarget::POST_PREEXTENSION_WAIT_MS);
    // 清帧必须在动作及本次适用的等待之后，丢弃预伸长期间积累的画面。
    camera.discard();
    rawMaterialTracker.preextensionComplete(); // 动作及本次适用的等待均结束，旧帧已清空。

    bool m6AtMaximum = target.m6AtMaximum;
    if (m6AtMaximum) Serial.println("RAW SITE: M6 fixed at maximum; apply configured limit recognition rule");
    RawMaterialPositioning::LockGate lockGate;
    const auto &vision = settings->vision;
    const uint32_t started = millis();
    RawMaterialPositioning::CorrectionInterval m6Correction;
    bool assistLimitLogged = false;
    constexpr uint32_t targetArrivalSettleMs = RawMaterialPositionConfig::NeighborRetarget::TARGET_ARRIVAL_SETTLE_MS;
    uint32_t targetArrivedAt = 0;
    bool settlingAfterArrival = false;
    RawMaterialChassisAssist::NoColorSearch noColorSearch;
    RawMaterialChassisAssist::InwardCorrection inwardCorrection;
    noColorSearch.reset(millis());
    rawChassisAssist.resetGate();
    while (vision.searchTimeoutMs == 0 || millis() - started < vision.searchTimeoutMs)
    {
        serviceLockedChassis();
        VisionFrame frame;
        const bool frameReceived = camera.poll(frame);
        const bool holdingForArrival = rawMaterialTracker.waitingAt(site);
        const auto emptySearch = searchRawNoColor(noColorSearch, frameReceived ? frame.color : 0, site,
                                                  target.locked || holdingForArrival || settlingAfterArrival);
        if (emptySearch == RawNoColorResult::Failed) return RawNeighborResult::Failed;
        if (emptySearch == RawNoColorResult::Moved) { lockGate.reset(); continue; }
        if (!frameReceived) { delay(1); continue; }
        const auto tracking = observeRawTracking(frame, expectedColor);
        if (tracking.action == RawMaterialTracking::Action::Move)
        {
            Serial.print("RAW PHASE: site/seen/target/new site=");
            Serial.print(static_cast<uint8_t>(site)); Serial.print('/'); Serial.print(frame.color);
            Serial.print('/'); Serial.print(expectedColor); Serial.print('/');
            Serial.println(static_cast<uint8_t>(tracking.destination));
            return RawNeighborResult::Retarget; // 立即退出调整，交给独立选位状态。
        }
        if (tracking.action == RawMaterialTracking::Action::Confirming ||
            tracking.action == RawMaterialTracking::Action::WaitHere)
        {
            // 当前颜色即将转走时保持预定位姿态，目标色到达后才允许校正和锁定。
            if (tracking.action == RawMaterialTracking::Action::WaitHere)
            {
                settlingAfterArrival = false;
                if (!holdingForArrival) Serial.println("RAW SITE: hold pose until target color arrives");
            }
            lockGate.reset(); rawChassisAssist.resetGate(); inwardCorrection.resetGate();
            continue;
        }
        if (frame.color != expectedColor)
        {
            // 三色尚未学完整时，继续保留原旁路观察，不阻塞旧抓取逻辑。
            const bool ignoreY = m6AtMaximum && vision.ignoreYAtM6Max;
            observeRawMaterialMemory({frame.dx - vision.centerXOffsetPx,
                                      ignoreY ? 0 : frame.dy - vision.centerYOffsetPx, frame.color});
            lockGate.reset(); rawChassisAssist.resetGate(); inwardCorrection.resetGate();
            continue;
        }
        if (!target.locked && holdingForArrival && tracking.action == RawMaterialTracking::Action::Target &&
            targetArrivalSettleMs > 0)
        {
            targetArrivedAt = millis();
            settlingAfterArrival = true;
            Serial.print("RAW SITE: target color arrived, settle(ms)="); Serial.println(targetArrivalSettleMs);
        }
        if (settlingAfterArrival)
        {
            if (millis() - targetArrivedAt >= targetArrivalSettleMs)
            {
                settlingAfterArrival = false;
                camera.discard();
                noColorSearch.reset(millis());
            }
            continue;
        }
        const int dx = frame.dx - vision.centerXOffsetPx;
        const int dy = frame.dy - vision.centerYOffsetPx;
        const auto inward = target.locked ? RawMaterialChassisAssist::Decision::None :
            correctRawM6Inward(inwardCorrection, m6Correction, vision.m6, frame.color, expectedColor, dy, vision.m6Sign);
        if (inward != RawMaterialChassisAssist::Decision::None)
        {
            lockGate.reset();
            if (inward == RawMaterialChassisAssist::Decision::Move)
            {
                m6AtMaximum = horizontalCommandPosition >= Config::HORIZONTAL_MAX_POSITION;
                noColorSearch.reset(millis());
            }
            continue; // 反向误差未处理完时，不能被双上限直接夹取规则提前放行。
        }
        const bool ignoreY = m6AtMaximum && vision.ignoreYAtM6Max;
        // 记忆与邻位识别使用相同的独立中心补偿及M6限位规则。
        const VisionFrame memoryFrame{dx, ignoreY ? 0 : dy, frame.color};
        observeRawMaterialMemory(memoryFrame);
        // 固定后的底盘距离和M5/M6作为一整组复用；相机只确认目标，不再改动姿态。
        if (target.locked)
        {
            if (rawChassisAssist.shouldGripAtLimit(site,
                    m6AtMaximum && horizontalCommandPosition >= Config::HORIZONTAL_MAX_POSITION,
                    frame.color, expectedColor) ||
                RawMaterialPositioning::centered(dx, dy, vision.pickRadiusPx, ignoreY))
                return RawNeighborResult::Ready;
            continue;
        }
        const auto assistance = rawChassisAssist.observe(site, m6AtMaximum, frame.color, expectedColor,
                                                        dy, vision.m6Sign, millis());
        if (rawChassisAssist.shouldGripAtLimit(site,
                m6AtMaximum && horizontalCommandPosition >= Config::HORIZONTAL_MAX_POSITION,
                frame.color, expectedColor))
        {
            // 两个行程上限均到达：目标色已确认，直接沿原M7流程下降夹取。
            rawMaterialPositions.lock(site, {baseAxis.position(), horizontalCommandPosition},
                rawMaterialPositionLimits(), true, rawChassisAssist.distance());
            Serial.println("RAW SITE: chassis/M6 both at limits, target color confirmed; grip directly");
            return RawNeighborResult::Ready;
        }
        if (assistance != RawMaterialChassisAssist::Decision::None)
        {
            // 先处理真实的行程不足，不能因旧的ignoreY规则提前下降。
            lockGate.reset();
            if (assistance == RawMaterialChassisAssist::Decision::Exhausted)
            {
                if (!assistLimitLogged)
                {
                    Serial.println("RAW SITE: chassis assistance limit reached; hold M6/chassis and keep recognizing");
                    assistLimitLogged = true;
                }
                continue;
            }
            if (assistance == RawMaterialChassisAssist::Decision::Move)
            {
                const float distance = rawChassisAssist.nextDistance(
                    static_cast<float>(dy) * vision.m6Sign, updateVisionScale(0.0f));
                if (!moveRawChassisAssistTo(distance)) return RawNeighborResult::Failed;
                noColorSearch.reset(millis());
                assistLimitLogged = false;
            }
            continue; // 每次移动后必须重新接收目标色，禁止用移动前的帧下降。
        }
        if (lockGate.observe(frame.color, expectedColor, dx, dy, millis(), vision, m6AtMaximum))
        {
            rawMaterialPositions.lock(site, {baseAxis.position(), horizontalCommandPosition},
                                      rawMaterialPositionLimits(), m6AtMaximum, rawChassisAssist.distance());
            Serial.print("RAW SITE LOCKED site/M5/M6="); Serial.print(static_cast<uint8_t>(site));
            Serial.print('/'); Serial.print(baseAxis.position()); Serial.print('/'); Serial.println(horizontalCommandPosition);
            return RawNeighborResult::Ready;
        }
        if (!RawMaterialPositioning::centered(dx, dy, vision.lockRadiusPx, ignoreY) &&
            m6Correction.ready(millis(), vision.m6.correctionIntervalMs))
        {
            correctRawNeighbor(dx, dy, vision, m6AtMaximum);
            m6Correction.completed(millis());
            lockGate.reset(); camera.discard();
            noColorSearch.reset(millis());
        }
    }
    Serial.println("RAW SITE ERROR: expected color not confirmed; keep M7 high");
    return RawNeighborResult::Failed;
}
