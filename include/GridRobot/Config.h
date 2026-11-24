#pragma once

#include <cstdint>

namespace GridRobot
{
constexpr int QR_APPROACH_LATERAL_TRIM_MM = 20; // 在开阔车道留给二维码进场直行的横移量，0表示优先同列。
constexpr int QR_SEARCH_DISTANCE_MM = 180;
constexpr uint32_t QR_SCAN_SETTLE_MS = 500;
constexpr float QR_DEPARTURE_FINE_ADJUST_MAX_DEG = 5.0f; // 无完整转向净空时，按此角度检查扫码停点的微调净空。
constexpr int RAW_APPROACH_LIMIT_MM = 50;
constexpr int RAW_APPROACH_DIRECTION_X = 0;
constexpr int RAW_APPROACH_DIRECTION_Y = 1; // 原料盘在场地 +Y 边。

static_assert(QR_SEARCH_DISTANCE_MM > 0 && RAW_APPROACH_LIMIT_MM >= 0, "Invalid near-station movement");
static_assert(QR_DEPARTURE_FINE_ADJUST_MAX_DEG > 0 && QR_DEPARTURE_FINE_ADJUST_MAX_DEG <= 90,
              "Invalid QR departure fine adjustment angle");
}
