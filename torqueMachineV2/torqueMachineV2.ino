// Arduino Uno R3, Seeed CAN-BUS Shield V2, Xiaomi CyberGear.
// Tune Settings.h against a torque tester before using this trial sketch.
#include <SPI.h>
#include <mcp2515_can.h>
#include "CyberGear.h"
#include "PhotoLog.h"

CyberGear motor;
Sample sample;
const __FlashStringHelper *phase;

Report report;
PhotoLog photo;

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

// A deadline or a stale sample never counts as evidence of contact.
struct Sampler {
  uint32_t started = millis(), received = started;
  uint8_t highCurrent = 0, highSpeed = 0;
  bool next(uint16_t remainingMs = cfg::sampleMs) {
    // Count CAN time in each period and shorten the final interval at a deadline.
    const uint16_t period = remainingMs < cfg::sampleMs ? remainingMs : cfg::sampleMs;
    const uint32_t age = elapsed(started);
    if (age < period && !watchFor(uint16_t(period - age))) return false;
    started = millis();
    if (!motor.sample(sample)) return false;
    if (elapsed(received) > cfg::maxSampleGapMs) return motor.fail(F("SAMPLE_GAP"));
    received = millis();
    return true;
  }

  // Called once per fresh sample. Each valid in-range reading clears only
  // its own counter. The counters expire with this tightening operation.
  bool checkMotion(float limitA, bool pre = false) {
    const float amps = fabsf(sample.iq);
    if (amps > report.peakA) report.peakA = amps;
    if (sample.pos > cfg::startRad + 0.07f) return motor.fail(F("REVERSE"));

    // PRE has its own threshold. RAMP/HOLD use the active limit and leave
    // room for the immediate trip within the motor's iqf feedback range.
    const float threshold = pre ? cfg::preCurrentTripA :
        fminf(limitA * 2.0f, cfg::maxFeedbackA - cfg::immediateMarginA);
    const float immediate = fmaxf(cfg::minImmediateTripA, threshold + cfg::immediateMarginA);
    if (amps > threshold) {
      if (amps >= immediate || ++highCurrent >= cfg::limitConfirmSamples)
        return motor.fail(F("CURRENT_HIGH"));
    } else {
      highCurrent = 0;
    }

    const float speed = fabsf(sample.vel);
    if (pre && speed > cfg::preSpeed + cfg::preSpeedMargin) {
      if (speed >= cfg::preSpeed + cfg::immediateSpeedMargin ||
          ++highSpeed >= cfg::limitConfirmSamples) return motor.fail(F("PRE_SPEED"));
    } else {
      highSpeed = 0;
    }
    return true;
  }

  bool recordMotion(char stage, uint32_t ms, float limitA) {
    const bool ok = checkMotion(limitA, stage == 'P');
    char note = '.';
    if (!ok) note = '!';
    else if (highCurrent) note = 'C';
    else if (highSpeed) note = 'S';
    else if (stage == 'P') {
      if (ms < cfg::ignoreStartMs) note = 'T';
      else if (sample.pos <= cfg::endRad + cfg::endMarginRad) note = 'E';
      else if (fabsf(sample.vel) > cfg::stillSpeed) note = 'V';
      else if (-sample.iq < cfg::preA * cfg::seatFraction) note = 'L';
      else note = '+';
    }
    // Include the sample causing a trip, never a partial CAN read.
    photo.add(stage, ms, sample, limitA, note);
    return ok;
  }
};

struct SeatWindow {
  struct Reading {
    float pos;
    uint16_t ms;
    bool loadedAndSlow, steady;
  } readings[cfg::seatWindowSamples];
  uint8_t next = 0, count = 0, misses = 0, recent = 0;
  uint32_t since = 0;

  bool update(bool currentInRange) {
    recent = 0;
    if (report.preMs < cfg::ignoreStartMs || sample.pos <= cfg::endRad + cfg::endMarginRad) {
      count = misses = 0;
      return false;
    }
    // Both conditions must hold on the same fresh reading. Opposite-sign
    // braking current and an unconfirmed overcurrent do not qualify.
    const bool loaded = currentInRange && -sample.iq >= cfg::preA * cfg::seatFraction;
    const bool slow = fabsf(sample.vel) <= cfg::stillSpeed;
    ++report.eligibleSamples;
    if (loaded) ++report.loadedSamples;
    if (slow) ++report.slowSamples;
    const bool hit = loaded && slow;
    if (hit && !report.firstHitMs) report.firstHitMs = uint16_t(report.preMs);
    if (!hit && !count) return false;
    if (hit) misses = 0;
    else if (++misses > cfg::seatWindowSamples - cfg::seatRequired) {
      count = misses = 0;
      return false;
    }
    if (!count) since = report.preMs;
    const bool steady = -sample.iq >= cfg::fastMinLoadA && fabsf(sample.vel) <= cfg::fastMaxSpeed;
    readings[next] = {sample.pos, uint16_t(report.preMs), hit, steady};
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
        if (age == cfg::fastSeatSamples - 1 && report.preMs - r.ms < cfg::fastSeatMs)
          fast = false;
      }
      if (!r.loadedAndSlow) continue;
      if (age < 4) ++recent;
      if (fabsf(r.pos - sample.pos) <= cfg::seatToleranceRad) ++hits;
    }
    if (hits > report.seatBest) report.seatBest = hits;
    if (fast && fastHits >= cfg::fastSeatRequired && highest - lowest <= cfg::fastSeatSpanRad) {
      report.fastHits = fastHits;
      return true;
    }
    return hit && count == cfg::seatWindowSamples && hits >= cfg::seatRequired &&
           report.preMs - since >= cfg::seatMs;
  }
};

bool calibrate(bool powerOn) {
  phase = F("HOME");
  if (!motor.beginHome(sample.pos, powerOn)) return false;
  // A failed startup is retried under the same interlocks as an interrupted home.
  if (cfg::applyCurrentLoopOnBoot) {
    phase = F("PID");
    if (!motor.configureCurrentLoop(sample.pos)) return false;
    phase = F("HOME");
  } else Serial.println(F("PID OFF"));
  // Keep the original speed-only homing criterion.
  if (!motor.startPosition(sample.pos + cfg::homeTravelRad, cfg::homeSpeed, cfg::homeA))
    return false;
  if (!watchFor(cfg::homeStartMs) || !motor.velocity(sample.vel)) return false;
  uint32_t stillSince = millis();
  while (elapsed(stillSince) < cfg::homeStillMs) {
    if (!motor.velocity(sample.vel)) return false;
    if (fabsf(sample.vel) > cfg::homeStillSpeed) stillSince = millis();
  }
  homeComplete = motor.endHome();
  return homeComplete;
}

bool moveToStart(float amps) {
  phase = F("START");
  motor.requirePart = true;
  if (!watchFor(10) || !motor.startPosition(cfg::startRad, cfg::startSpeed, amps))
    return false;
  const uint32_t start = millis();
  while (elapsed(start) < cfg::startTimeoutMs) {
    if (!motor.position(sample.pos)) return false;
    if (fabsf(sample.pos - cfg::startRad) <= 0.05f) return true;
    if (!watchFor(10)) return false;
  }
  return motor.fail(F("START_TIMEOUT"));
}

bool closeClamp() {
  phase = F("CLAMP");
  if (!motor.setCurrent(cfg::preA) || !motor.setSpeed(cfg::preSpeed) ||
      !motor.permitted()) return false;
  photo.beforeClamp(sample.pos);
  digitalWrite(cfg::clamp, HIGH);
  return watchFor(cfg::clampMs);
}

bool atEnd() {
  return sample.pos <= cfg::endRad ||
         (sample.pos <= cfg::endRad + cfg::endToleranceRad &&
          fabsf(sample.vel) <= cfg::stillSpeed);
}

// A process limit ends this part only. Keep driver errors reserved for faults.
bool endPart(const __FlashStringHelper *reason) {
  report.endedBy = reason;
  return true;
}

// Keep the seating history off the stack while printing and waiting for a part.
#if defined(__AVR__)
__attribute__((noinline))
#endif
bool preTighten() {
  phase = F("PRE");
  if (!motor.setTarget(cfg::endRad)) return false;
  const uint32_t start = millis();
  Sampler poll;
  SeatWindow seated;
  while (poll.next()) {
    report.preMs = elapsed(start);
    if (!poll.recordMotion('P', report.preMs, cfg::preA)) return false;
    if (atEnd()) return endPart(F("ANGLE"));
    const bool confirmed = seated.update(!poll.highCurrent);
    if (report.preMs >= uint32_t(cfg::preTimeoutMs) + cfg::seatGraceMs)
      return endPart(F("PRE_TIME"));
    if (!confirmed && !report.extended && report.preMs >= cfg::preTimeoutMs) {
      // Only a recent load at low speed can earn extra observation time.
      // The same full position and load test is still required to ramp.
      if (seated.recent < 3) return endPart(F("PRE_TIME"));
      report.extended = true;
    }
    if (confirmed) {
      report.seatRad = sample.pos;
      return true;
    }
  }
  return false;
}

// Keep the endRad reference from preTighten() and the verified workA limit.
// Cap movement and load changes do not restart the timer or change commands.
bool holdAtLimit(const cfg::Profile &profile, Sampler &poll) {
  phase = F("HOLD");
  const uint32_t start = millis();
  bool first = true;
  while (report.holdMs < profile.holdMs) {
    if (!poll.next(uint16_t(profile.holdMs - report.holdMs))) return false;
    report.holdMs = elapsed(start);
    if (!poll.recordMotion('H', report.holdMs, profile.workA)) return false;
    const float load = -sample.iq;
    if (first || load < report.holdMinA) report.holdMinA = load;
    if (first || load > report.holdMaxA) report.holdMaxA = load;
    first = false;
    if (atEnd()) return endPart(F("ANGLE"));
  }
  return true;
}

bool finishTighten(const cfg::Profile &profile) {
  phase = F("RAMP");
  const uint32_t rampStart = millis();
  Sampler poll;
  if (!motor.setSpeed(cfg::finishSpeed)) return false;
  float limit = cfg::preA;
  for (;;) {
    const uint32_t age = elapsed(rampStart);
    const uint16_t remaining = age < cfg::rampMs ? uint16_t(cfg::rampMs - age) : 0;
    if (!poll.next(poll.highCurrent ? cfg::sampleMs : remaining)) return false;
    report.rampMs = elapsed(rampStart);
    if (!poll.recordMotion('R', report.rampMs, limit)) return false;
    if (atEnd()) return endPart(F("ANGLE"));
    // Keep the limit fixed while confirming an overshoot. Otherwise a rising
    // threshold could mask the next high reading. Always sample at normal cadence.
    if (poll.highCurrent) continue;

    // The final write and readback belong to the ramp, not the hold.
    const bool finalStep = remaining <= cfg::sampleMs || report.rampMs >= cfg::rampMs;
    limit = finalStep ? profile.workA :
            cfg::preA + (profile.workA - cfg::preA) * (float(report.rampMs) / cfg::rampMs);
    if (!motor.setCurrent(limit)) return false;
    report.rampMs = elapsed(rampStart);
    if (finalStep) return holdAtLimit(profile, poll);
  }
}

bool cycle(const cfg::Profile &profile) {
  const uint32_t cycleStart = millis();
  photo.begin();
  report = Report{};
  report.workA = profile.workA;
  if (!homeComplete && !calibrate(false)) return false;
  if (!moveToStart(profile.workA) || !closeClamp() || !preTighten()) return false;
  if (!report.endedBy && !finishTighten(profile)) return false;
  phase = F("STOP");
  // Stop at the travel or time limit. Only the unpowered settling delay remains.
  if (!motor.stop() || !watchFor(cfg::stopSettleMs)) return false;
  digitalWrite(cfg::clamp, LOW);
  motor.requirePart = false;
  delay(cfg::clampMs);
  // The original machine returns from the end of travel only after unclamping.
  if (fabsf(sample.pos - cfg::endRad) < 0.1f && digitalRead(cfg::permit) == LOW) {
    phase = F("RETURN");
    if (!motor.startPosition(cfg::startRad, cfg::returnSpeed, cfg::returnA) ||
        !watchFor(cfg::returnMs) || !motor.stop()) return false;
  }
  report.cycleMs = elapsed(cycleStart);
  return true;
}

void printReport() {
  Serial.print(F("\n work_A=")); Serial.print(report.workA, 2);
  Serial.print(F(" pre_ms=")); Serial.print(report.preMs);
  Serial.print(F(" seat_rad=")); Serial.print(report.seatRad, 3);
  Serial.print(F("\n seat_best=")); Serial.print(uint16_t(report.seatBest));
  Serial.print('/'); Serial.print(uint16_t(cfg::seatWindowSamples));
  if (report.fastHits) {
    Serial.print(F(" fast=")); Serial.print(uint16_t(report.fastHits));
    Serial.print('/'); Serial.print(uint16_t(cfg::fastSeatSamples));
  }
  Serial.print(F(" grace=")); Serial.print(uint16_t(report.extended));
  if (report.eligibleSamples) {
    Serial.print(F("\n pre_n=")); Serial.print(report.eligibleSamples);
    Serial.print(F(" load_n=")); Serial.print(report.loadedSamples);
    Serial.print(F(" slow_n=")); Serial.print(report.slowSamples);
  }
  Serial.print(F("\n ramp_ms=")); Serial.print(report.rampMs);
  Serial.print(F(" hold_ms=")); Serial.print(report.holdMs);
  Serial.print(F(" hold_A=")); Serial.print(report.holdMinA, 2);
  Serial.print('-'); Serial.print(report.holdMaxA, 2);
  Serial.print(F("\n peak_A=")); Serial.print(report.peakA, 2);
  Serial.print(F("\n pos=")); Serial.print(sample.pos, 3);
  Serial.print(F(" vel=")); Serial.print(sample.vel, 3);
  Serial.print(F(" iq=")); Serial.println(sample.iq, 2);
}

void abortCycle() {
  motor.stop();
  digitalWrite(cfg::clamp, LOW);
  inLock = true;
  offTimer = switchTimer = lastStopAttempt = millis();
  photo.finish(phase, motor.error);
  Serial.print(F("FAULT ")); Serial.print(phase);
  Serial.print(' '); Serial.print(motor.error);
  Serial.print(F(" index=0x")); Serial.print(motor.lastIndex, HEX);
  if (!motor.stopConfirmed) {
    Serial.println(F("\n STOP_UNCONFIRMED"));
    return;  // Postpone the photo page while STOP retries are needed.
  }
  printReport();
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
  Serial.println(F("READY after fault, waiting for new part"));
}

void setup() {
  digitalWrite(cfg::clamp, LOW);
  pinMode(cfg::clamp, OUTPUT);
  pinMode(cfg::part, INPUT_PULLUP);
  pinMode(cfg::permit, INPUT_PULLUP);
  pinMode(cfg::highRange, INPUT_PULLUP);
  Serial.begin(115200);
  // The original machine homes automatically on power-up, before loop().
  if (!calibrate(true)) { abortCycle(); return; }
  Serial.println(F("READY PHOTO-7  115200  0:all 1-6:page W:3 N:2"));
}

void loop() {
  if (motor.error) {
    serviceFault();
    if (motor.stopConfirmed) photo.service(report);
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
      photo.finish(phase, nullptr);
      if (report.endedBy) {
        Serial.print(F("CYCLE_END "));
        Serial.print(report.endedBy);
      } else {
        Serial.print(F("CYCLE_DONE"));
      }
      printReport();
    }
  } else {
    switchTimer = millis();
  }
  if (inLock && part) offTimer = millis();
  if (inLock && elapsed(offTimer) > cfg::rearmMs) inLock = false;
  if (motor.stopConfirmed) photo.service(report);
}
