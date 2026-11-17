// 在RawPickupRuntimeImpl.h匿名命名空间内包含，只有开启邻位功能才执行新动作。
enum class RawNeighborResult : uint8_t { NotSelected, Ready, Failed };

void focusRawMaterialSite(RawMaterialMemory::Site site)
{
    if (rawMaterialMemory.focusSite(site)) publishRawMaterialMemory();
}

void correctRawNeighbor(int dx, int dy, const RawMaterialPositionConfig::Vision &vision, bool &m6AtMaximum)
{
    const float scale = updateVisionScale(0.0f);
    const float rawM6 = horizontalCommandPosition + dy * scale * 10.0f * vision.yGain * vision.m6Sign;
    m6AtMaximum = m6AtMaximum || rawM6 >= Config::HORIZONTAL_MAX_POSITION;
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
    const Site site = rawMaterialMemory.siteForColor(expectedColor);
    const auto *settings = RawMaterialPositioning::profile(site);
    if (!settings || !rawMaterialPositions.get(Site::Anchor).locked) return RawNeighborResult::NotSelected;
    const auto target = rawMaterialPositions.target(site, *settings, rawMaterialPositionLimits());

    Serial.print("RAW SITE select/locked/M5/M6="); Serial.print(static_cast<uint8_t>(site));
    Serial.print('/'); Serial.print(target.locked); Serial.print('/'); Serial.print(target.pose.m5);
    Serial.print('/'); Serial.println(target.pose.m6);
    // 保持原防干涉顺序：M7先高位、M6先收回，再转M5并伸到邻位。
    if (fabsf(verticalCommandPosition - Config::VERTICAL_HIGH_POSITION) > 0.5f)
    {
        moveVertical(Config::VERTICAL_HIGH_POSITION,
                     activeActionMotion->m7LiftVelocity, activeActionMotion->m7LiftAcceleration);
        if (!waitVerticalArrival()) return RawNeighborResult::Failed;
    }
    if (fabsf(horizontalCommandPosition - Config::HORIZONTAL_RESET_POSITION) > 0.5f)
        moveHorizontal(Config::HORIZONTAL_RESET_POSITION);
    baseAxis.moveTo(target.pose.m5);
    if (fabsf(horizontalCommandPosition - target.pose.m6) > 0.5f) moveHorizontal(target.pose.m6);
    focusRawMaterialSite(site);
    camera.discard();

    bool m6AtMaximum = target.m6AtMaximum;
    if (m6AtMaximum) Serial.println("RAW SITE: M6 fixed at maximum; apply configured limit recognition rule");
    RawMaterialPositioning::LockGate lockGate;
    const auto &vision = settings->vision;
    const uint32_t started = millis();
    uint32_t lastCorrection = 0;
    bool corrected = false;
    while (millis() - started < vision.searchTimeoutMs)
    {
        serviceLockedChassis();
        VisionFrame frame;
        if (!camera.poll(frame)) { delay(1); continue; }
        const int dx = frame.dx - vision.centerXOffsetPx;
        const int dy = frame.dy - vision.centerYOffsetPx;
        const bool ignoreY = m6AtMaximum && vision.ignoreYAtM6Max;
        // 记忆与邻位识别使用相同的独立中心补偿及M6限位规则。
        const VisionFrame memoryFrame{dx, ignoreY ? 0 : dy, frame.color};
        observeRawMaterialMemory(memoryFrame);
        if (frame.color != expectedColor) { lockGate.reset(); continue; }
        if (target.locked)
        {
            // 一旦锁定，本批只识别，不再修改M5/M6；到位后立即沿原M7流程夹取。
            if (RawMaterialPositioning::centered(dx, dy, vision.pickRadiusPx, ignoreY))
                return RawNeighborResult::Ready;
            continue;
        }
        if (lockGate.observe(frame.color, expectedColor, dx, dy, millis(), vision, m6AtMaximum))
        {
            rawMaterialPositions.lock(site, {baseAxis.position(), horizontalCommandPosition},
                                      rawMaterialPositionLimits(), m6AtMaximum);
            Serial.print("RAW SITE LOCKED site/M5/M6="); Serial.print(static_cast<uint8_t>(site));
            Serial.print('/'); Serial.print(baseAxis.position()); Serial.print('/'); Serial.println(horizontalCommandPosition);
            return RawNeighborResult::Ready;
        }
        if (!RawMaterialPositioning::centered(dx, dy, vision.lockRadiusPx, ignoreY) &&
            (!corrected || millis() - lastCorrection >= vision.correctionIntervalMs))
        {
            correctRawNeighbor(dx, dy, vision, m6AtMaximum);
            lastCorrection = millis(); corrected = true;
            lockGate.reset(); camera.discard();
        }
    }
    Serial.println("RAW SITE ERROR: expected color not confirmed; keep M7 high");
    return RawNeighborResult::Failed;
}
