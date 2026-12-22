// Standalone cap tightener: Arduino Uno R3, Seeed CAN-BUS Shield V2, CyberGear.
#include <SPI.h>
#include <mcp2515_can.h>
#include "CyberGear.h"

CyberGear motor;
bool inLock = false, homeComplete = false;
uint32_t switchTimer = 0, offTimer = 0, lastStopAttempt = 0;
struct Sampler;  // Used by Arduino's generated function prototypes.

// All elapsed times use unsigned subtraction, including across millis() rollover.
uint32_t elapsed(uint32_t since) { return uint32_t(millis() - since); }

bool watchFor(uint16_t ms) {
  const uint32_t start = millis();
  while (elapsed(start) < ms) {
    if (!motor.permitted()) return false;
    delay(1);
  }
  return motor.permitted();
}

// The active motion needs just the latest feedback and protection counters.
struct Sampler {
  Sample sample;
  uint32_t started, received;
  uint8_t highCurrent, highSpeed;

  uint32_t begin() {
    highCurrent = highSpeed = 0;
    started = received = millis();
    return started;
  }

  bool next(uint16_t remainingMs = cfg::sampleMs) {
    // Count CAN time in each period and shorten the final interval at a deadline.
    const uint16_t period = remainingMs < cfg::sampleMs ? remainingMs : cfg::sampleMs;
    const uint32_t age = elapsed(started);
    if (age < period && !watchFor(uint16_t(period - age))) return false;
    started = millis();
    if (!motor.sample(sample)) return false;
    const uint32_t now = millis();
    if (uint32_t(now - received) > cfg::maxSampleGapMs) return motor.fail(CyberGear::SampleGap);
    received = now;
    return true;
  }

  // Called once per fresh sample. Each valid in-range reading clears only
  // its own counter. The counters expire with this tightening operation.
  bool checkMotion(float limitA, bool pre = false) {
    const float amps = fabsf(sample.iq);
    if (sample.pos > cfg::startRad + 0.07f) return motor.fail(CyberGear::Reverse);

    // PRE has its own threshold. RAMP/HOLD use the active limit and leave
    // room for the immediate trip within the motor's iqf feedback range.
    const float threshold = pre ? cfg::preCurrentTripA :
        fminf(limitA * 2.0f, cfg::maxFeedbackA - cfg::immediateMarginA);
    const float immediate = fmaxf(cfg::minImmediateTripA, threshold + cfg::immediateMarginA);
    if (amps > threshold) {
      if (amps >= immediate || ++highCurrent >= cfg::limitConfirmSamples)
        return motor.fail(CyberGear::CurrentHigh);
    } else {
      highCurrent = 0;
    }

    const float speed = fabsf(sample.vel);
    if (pre && speed > cfg::preSpeed + cfg::preSpeedMargin) {
      if (speed >= cfg::preSpeed + cfg::immediateSpeedMargin ||
          ++highSpeed >= cfg::limitConfirmSamples) return motor.fail(CyberGear::PreSpeed);
    } else {
      highSpeed = 0;
    }
    return true;
  }

  bool atEnd() const {
    return sample.pos <= cfg::endRad ||
           (sample.pos <= cfg::endRad + cfg::endToleranceRad &&
            fabsf(sample.vel) <= cfg::stillSpeed);
  }
};

// This rolling window exists only during pre-tightening.
struct SeatWindow {
  struct Reading {
    float pos;
    uint16_t ms;
    bool loadedAndSlow, steady;
  } readings[cfg::seatWindowSamples];
  uint8_t next = 0, count = 0, misses = 0, recent = 0;
  uint32_t since = 0;

  bool update(const Sample &sample, uint32_t ms, bool currentInRange) {
    recent = 0;
    if (ms < cfg::ignoreStartMs || sample.pos <= cfg::endRad + cfg::endMarginRad) {
      count = misses = 0;
      return false;
    }
    // Both conditions must hold on the same fresh reading. Opposite-sign
    // braking current and an unconfirmed overcurrent do not qualify.
    const bool loaded = currentInRange && -sample.iq >= cfg::preA * cfg::seatFraction;
    const bool slow = fabsf(sample.vel) <= cfg::stillSpeed;
    const bool hit = loaded && slow;
    if (!hit && !count) return false;
    if (hit) misses = 0;
    else if (++misses > cfg::seatWindowSamples - cfg::seatRequired) {
      count = misses = 0;
      return false;
    }
    if (!count) since = ms;
    const bool steady = -sample.iq >= cfg::fastMinLoadA && fabsf(sample.vel) <= cfg::fastMaxSpeed;
    readings[next] = {sample.pos, uint16_t(ms), hit, steady};
    next = (next + 1) % cfg::seatWindowSamples;
    if (count < cfg::seatWindowSamples) ++count;

    // Re-evaluate past readings against the present angle. An isolated
    // position jump cannot wipe out the other samples or trigger a ramp.
    uint8_t hits = 0, fastHits = 0;
    float lowest = sample.pos, highest = sample.pos;
    bool fast = hit && count >= cfg::fastSeatSamples;
    uint8_t index = next;
    for (uint8_t age = 0; age < count; ++age) {
      index = index ? index - 1 : cfg::seatWindowSamples - 1;
      const Reading &r = readings[index];
      // Even the two non-voting samples must show continued load, low speed
      // and little movement. A brief pause in free travel must not qualify.
      if (fast && age < cfg::fastSeatSamples) {
        if (!r.steady) fast = false;
        if (r.pos < lowest) lowest = r.pos;
        if (r.pos > highest) highest = r.pos;
        if (r.loadedAndSlow) ++fastHits;
        if (age == cfg::fastSeatSamples - 1 && ms - r.ms < cfg::fastSeatMs)
          fast = false;
      }
      if (!r.loadedAndSlow) continue;
      if (age < 4) ++recent;
      if (fabsf(r.pos - sample.pos) <= cfg::seatToleranceRad) ++hits;
    }
    if (fast && fastHits >= cfg::fastSeatRequired && highest - lowest <= cfg::fastSeatSpanRad)
      return true;
    return hit && count == cfg::seatWindowSamples && hits >= cfg::seatRequired &&
           ms - since >= cfg::seatMs;
  }
};

bool calibrate(bool powerOn) {
  float pos, vel;
  if (!motor.beginHome(pos, powerOn)) return false;
  if (cfg::applyCurrentLoopOnBoot) {
    if (!motor.configureCurrentLoop(pos)) return false;
  }
  // Keep the original speed-only homing criterion.
  if (!motor.startPosition(pos + cfg::homeTravelRad, cfg::homeSpeed, cfg::homeA))
    return false;
  if (!watchFor(cfg::homeStartMs) || !motor.velocity(vel)) return false;
  uint32_t stillSince = millis();
  while (elapsed(stillSince) < cfg::homeStillMs) {
    if (!motor.velocity(vel)) return false;
    if (fabsf(vel) > cfg::homeStillSpeed) stillSince = millis();
  }
  homeComplete = motor.endHome();
  return homeComplete;
}

bool moveToStart(float amps) {
  float pos;
  motor.requirePart = true;
  if (!watchFor(10) || !motor.startPosition(cfg::startRad, cfg::startSpeed, amps))
    return false;
  const uint32_t start = millis();
  while (elapsed(start) < cfg::startTimeoutMs) {
    if (!motor.position(pos)) return false;
    if (fabsf(pos - cfg::startRad) <= 0.05f) return true;
    if (!watchFor(10)) return false;
  }
  return motor.fail(CyberGear::StartTimeout);
}

bool closeClamp() {
  if (!motor.setCurrent(cfg::preA) || !motor.setSpeed(cfg::preSpeed) ||
      !motor.permitted()) return false;
  digitalWrite(cfg::clamp, HIGH);
  return watchFor(cfg::clampMs);
}

// An endpoint or timeout skips the ramp but still takes the normal stop path.
bool preTighten(Sampler &poll, bool &seated) {
  seated = false;
  if (!motor.setTarget(cfg::endRad)) return false;
  const uint32_t start = poll.begin();
  SeatWindow window;
  bool extended = false;
  while (poll.next()) {
    if (!poll.checkMotion(cfg::preA, true)) return false;
    if (poll.atEnd()) return true;
    const uint32_t ms = poll.received - start;
    if (ms >= uint32_t(cfg::preTimeoutMs) + cfg::seatGraceMs) return true;
    if (window.update(poll.sample, ms, !poll.highCurrent)) {
      seated = true;
      return true;
    }
    if (!extended && ms >= cfg::preTimeoutMs) {
      if (window.recent < 3) return true;
      extended = true;
    }
  }
  return false;
}

// Hold starts after the final current-limit readback. No change of target
// or speed is sent as the motor approaches the endpoint.
bool holdAtLimit(const cfg::Profile &profile, Sampler &poll) {
  const uint32_t start = millis();
  uint32_t held = 0;
  while (held < profile.holdMs) {
    if (!poll.next(uint16_t(profile.holdMs - held)) || !poll.checkMotion(profile.workA))
      return false;
    if (poll.atEnd()) return true;
    held = poll.received - start;
  }
  return true;
}

bool finishTighten(const cfg::Profile &profile, Sampler &poll) {
  const uint32_t rampStart = poll.begin();
  if (!motor.setSpeed(cfg::finishSpeed)) return false;
  float limit = cfg::preA;
  for (;;) {
    const uint32_t age = elapsed(rampStart);
    const uint16_t remaining = age < cfg::rampMs ? uint16_t(cfg::rampMs - age) : 0;
    if (!poll.next(poll.highCurrent ? cfg::sampleMs : remaining) || !poll.checkMotion(limit))
      return false;
    if (poll.atEnd()) return true;
    // Freeze the limit while confirming an excursion against the same threshold.
    if (poll.highCurrent) continue;
    const uint32_t rampMs = poll.received - rampStart;
    const bool finalStep = remaining <= cfg::sampleMs || rampMs >= cfg::rampMs;
    limit = finalStep ? profile.workA :
            cfg::preA + (profile.workA - cfg::preA) * (float(rampMs) / cfg::rampMs);
    if (!motor.setCurrent(limit)) return false;
    if (finalStep) return holdAtLimit(profile, poll);
  }
}

bool cycle(const cfg::Profile &profile) {
  if (!homeComplete && !calibrate(false)) return false;
  if (!moveToStart(profile.workA) || !closeClamp()) return false;
  Sampler poll;
  bool seated;
  if (!preTighten(poll, seated)) return false;
  if (seated && !finishTighten(profile, poll)) return false;
  // Stop at the travel or time limit. Only the unpowered settling delay remains.
  if (!motor.stop() || !watchFor(cfg::stopSettleMs)) return false;
  digitalWrite(cfg::clamp, LOW);
  motor.requirePart = false;
  delay(cfg::clampMs);
  // The original machine returns from the end of travel only after unclamping.
  if (fabsf(poll.sample.pos - cfg::endRad) < 0.1f && digitalRead(cfg::permit) == LOW) {
    if (!motor.startPosition(cfg::startRad, cfg::returnSpeed, cfg::returnA) ||
        !watchFor(cfg::returnMs) || !motor.stop()) return false;
  }
  return true;
}

void abortCycle() {
  motor.stop();
  digitalWrite(cfg::clamp, LOW);
  inLock = true;
  offTimer = switchTimer = lastStopAttempt = millis();
}

void serviceFault() {
  // Never repeat a failed part. Neither a timeout nor CAN reconnection alone
  // is a start command. The operator must release D5 and present a new part.
  const bool empty = digitalRead(cfg::part) == HIGH;
  if (!empty) offTimer = millis();
  if (elapsed(lastStopAttempt) < cfg::recoveryPollMs) return;
  if (!empty || elapsed(offTimer) <= cfg::rearmMs || digitalRead(cfg::permit) != LOW) {
    if (!motor.stopConfirmed) {
      motor.retryStop();
      lastStopAttempt = millis();
    }
    return;
  }
  lastStopAttempt = millis();
  if (!motor.recoverIdle()) return;
  switchTimer = millis();
  inLock = false;
}

void setup() {
  digitalWrite(cfg::clamp, LOW);
  pinMode(cfg::clamp, OUTPUT);
  pinMode(cfg::part, INPUT_PULLUP);
  pinMode(cfg::permit, INPUT_PULLUP);
  pinMode(cfg::highRange, INPUT_PULLUP);
  // Home automatically at power-up, as in the original machine.
  if (!calibrate(true)) abortCycle();
}

void loop() {
  if (motor.error) {
    serviceFault();
    return;
  }
  const bool part = digitalRead(cfg::part) == LOW;
  const bool permit = digitalRead(cfg::permit) == LOW;
  if (permit && part) {
    if (!inLock && elapsed(switchTimer) > cfg::triggerMs) {
      const cfg::Profile &profile = digitalRead(cfg::highRange) == LOW ? cfg::high : cfg::low;
      if (!cycle(profile)) { abortCycle(); return; }
      inLock = true;
      offTimer = millis();
    }
  } else {
    switchTimer = millis();
  }
  if (inLock && part) offTimer = millis();
  if (inLock && elapsed(offTimer) > cfg::rearmMs) inLock = false;
}
