#pragma once

#include <stdint.h>

namespace cfg {
constexpr uint8_t canCs = 9, motor = 0x01, host = 0x00;
constexpr uint8_t clamp = 3, permit = 4, part = 5, highRange = 6;

// Common timing for both ranges. Edit in milliseconds and rebuild.
constexpr uint16_t holdMs = 300;          // Starts when the working limit is confirmed
constexpr uint16_t preTimeoutMs = 1500;   // Normal pre-tightening deadline
constexpr uint16_t seatGraceMs = 100;     // At most one extra window for late contact
constexpr uint16_t rampMs = 150;

struct Profile {
  float workA;       // Positive magnitude of the position-mode current limit.
  uint16_t holdMs;   // Elapsed time with the selected current limit.
};
constexpr float maxCommandA = 12.0f; // Shared ceiling for all position-mode commands
constexpr float maxFeedbackA = 23.0f; // CyberGear iqf (0x701A) feedback range
constexpr Profile low  = {5.2f, holdMs};
constexpr Profile high = {8.2f, holdMs};

constexpr float startRad = -0.15f, endRad = -3.0f;
constexpr float endMarginRad = 0.08f;     // Travel limit cannot qualify as seating.
constexpr float endToleranceRad = 0.01f;  // Accept a settled position near the target.
constexpr float preA = 1.5f, preSpeed = 4.0f;   // A, rad/s
constexpr float preCurrentTripA = 4.0f;         // Measured current, PRE only
// Independent consecutive samples for small current and pre-speed excursions.
constexpr uint8_t limitConfirmSamples = 3;
constexpr float minImmediateTripA = 3.0f, immediateMarginA = 0.50f;
constexpr float preSpeedMargin = 0.5f, immediateSpeedMargin = 1.0f;
constexpr float finishSpeed = 7.0f;             // rad/s during ramp and hold
constexpr float stillSpeed = 0.18f;             // rad/s
constexpr float seatFraction = 0.80f;
constexpr uint16_t ignoreStartMs = 50, seatMs = 100;
constexpr uint16_t sampleMs = 10, maxSampleGapMs = 40, replyMs = 8;
// Count both ends of the 100 ms window (11 samples spaced 10 ms apart).
constexpr uint8_t seatWindowSamples = 1 + (seatMs + sampleMs - 1) / sampleMs;
constexpr uint8_t seatRequired = 8;
constexpr float seatToleranceRad = 0.02f;

// Early confirmation for a steady cap. Otherwise keep the 8/11 decision.
constexpr uint16_t fastSeatMs = 70;
constexpr uint8_t fastSeatSamples = 1 + (fastSeatMs + sampleMs - 1) / sampleMs;
constexpr uint8_t fastSeatRequired = 6;
constexpr float fastSeatSpanRad = 0.010f;
constexpr float fastMinLoadA = 0.75f, fastMaxSpeed = 0.36f;

constexpr float homeA = 1.0f, homeSpeed = 1.0f, homeTravelRad = 6.2f;
constexpr float homeStillSpeed = 0.2f;
constexpr uint16_t homeStartMs = 100, homeStillMs = 500;
constexpr float startSpeed = 7.0f;
constexpr float returnA = 4.0f, returnSpeed = 5.0f;
constexpr uint16_t startTimeoutMs = 2000, returnMs = 600, clampMs = 150;
constexpr uint16_t stopSettleMs = 100;
constexpr uint16_t triggerMs = 250, rearmMs = 400;
constexpr uint16_t recoveryPollMs = 250;

// Temporary CyberGear RAM settings, applied before the first home motion.
// Set false and re-upload to use the values saved by the CyberGear debugger.
constexpr bool applyCurrentLoopOnBoot = true;
constexpr float curKp = 0.125f, curKi = 0.0158f, curFiltGain = 0.25f;

static_assert(curKp > 0 && curKp <= 200 && curKi > 0 && curKi <= 200 &&
              curFiltGain >= 0 && curFiltGain <= 1, "Check current loop settings");
static_assert(endRad + endMarginRad < startRad && startRad <= 0, "Check travel direction");
static_assert(endToleranceRad > 0 && endToleranceRad < endMarginRad &&
              preTimeoutMs > ignoreStartMs + seatMs, "Check end position and pre-timeout");
static_assert(seatWindowSamples >= 4 && seatWindowSamples <= 32 &&
              seatRequired > seatWindowSamples / 2 && seatRequired <= seatWindowSamples &&
              seatToleranceRad > 0 && seatGraceMs <= seatMs, "Check seating window");
static_assert(fastSeatMs < seatMs && fastSeatSamples <= seatWindowSamples &&
              fastSeatRequired > fastSeatSamples / 2 && fastSeatRequired <= fastSeatSamples &&
              fastSeatSpanRad > 0 && fastSeatSpanRad <= seatToleranceRad &&
              fastMinLoadA > 0 && fastMinLoadA <= preA * seatFraction &&
              fastMaxSpeed >= stillSpeed && fastMaxSpeed < preSpeed, "Check fast seating");
static_assert(preA > 0 && preA < low.workA && low.workA <= high.workA,
              "Expected 0 < preA < low.workA <= high.workA");
static_assert(high.workA <= maxCommandA, "high.workA exceeds maxCommandA");
static_assert(preCurrentTripA > preA && preCurrentTripA + immediateMarginA <= maxFeedbackA,
              "Check PRE current trip against preA and iqf range");
static_assert(homeA > 0 && homeA <= maxCommandA && returnA > 0 && returnA <= maxCommandA,
              "Check homeA and returnA against maxCommandA");
static_assert(limitConfirmSamples > 0 && immediateMarginA > 0 &&
              immediateSpeedMargin > preSpeedMargin && preSpeedMargin > 0 &&
              recoveryPollMs > 0, "Check fault protection");
static_assert(low.holdMs && high.holdMs && rampMs >= sampleMs && sampleMs > 0,
              "Check ramp and hold timing");
static_assert(seatFraction > 0 && seatFraction <= 1 &&
              preSpeed <= 7.0f && stillSpeed < finishSpeed && finishSpeed <= 7.0f,
              "Check thresholds");
}
