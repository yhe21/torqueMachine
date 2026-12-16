// Arduino Uno R3, Seeed CAN-BUS Shield V2, Xiaomi CyberGear.
// Tune Settings.h against a torque tester before using this trial sketch.
#include <SPI.h>
#include <mcp2515_can.h>
#include "CyberGear.h"

CyberGear motor;
Sample sample;
const __FlashStringHelper *phase;

struct Report {
  float workA, seatRad, peakA, holdMinA, holdMaxA;
  uint32_t preMs, rampMs, holdMs;
  const __FlashStringHelper *endedBy;  // A non-latching end before the timed hold completes.
};
Report report;

bool homed = false, armed = false;
uint32_t inputSince, lastStopAttempt;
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
};

struct Stable {
  bool active = false;
  uint32_t since = 0;
  float origin = 0;
  bool check(bool condition, uint16_t duration) {
    if (!condition) { active = false; return false; }
    if (!active || fabsf(sample.pos - origin) > 0.02f) {
      active = true;
      since = millis();
      origin = sample.pos;
    }
    return elapsed(since) >= duration;
  }
};

bool calibrate() {
  phase = F("HOME");
  motor.expectPart = false;
  if (!motor.stop() || !motor.sample(sample)) return false;
  const float here = sample.pos;
  const float target = here + cfg::homeTravelRad;
  if (fabsf(target) > 12.5f) return motor.fail(F("HOME_RANGE"));
  if (!motor.startPosition(here, cfg::homeSpeed, cfg::homeA) ||
      !motor.setTarget(target)) return false;

  const uint32_t start = millis();
  Sampler poll;
  Stable atStop;
  while (poll.next()) {
    if (elapsed(start) >= cfg::homeTimeoutMs) return motor.fail(F("HOME_TIMEOUT"));
    // The end of the search move itself is not a mechanical datum.
    if (sample.pos >= target - cfg::endMarginRad || sample.pos < here - 0.1f)
      return motor.fail(F("HOME_TRAVEL"));
    if (fabsf(sample.iq) > cfg::homeA + 0.5f) return motor.fail(F("HOME_CURRENT"));
    if (atStop.check(sample.iq >= 0.7f * cfg::homeA &&
                     fabsf(sample.vel) <= cfg::stillSpeed, cfg::homeStillMs)) {
      if (!motor.stop() || !watchFor(20) || !motor.zero() ||
          !watchFor(20) || !motor.position(sample.pos)) return false;
      return fabsf(sample.pos) <= 0.05f || motor.fail(F("ZERO_VERIFY"));
    }
  }
  return false;
}

bool moveToStart() {
  phase = F("START");
  motor.expectPart = true;
  if (!motor.stop() || !motor.sample(sample)) return false;
  if (sample.pos < cfg::endRad - 0.1f || sample.pos > 0.15f)
    return motor.fail(F("START_RANGE"));
  if (!motor.startPosition(sample.pos, cfg::returnSpeed, cfg::returnA) ||
      !motor.setTarget(cfg::startRad)) return false;
  const uint32_t start = millis();
  Sampler poll;
  Stable settled;
  while (poll.next()) {
    if (elapsed(start) >= cfg::returnTimeoutMs) return motor.fail(F("START_TIMEOUT"));
    if (settled.check(fabsf(sample.pos - cfg::startRad) < 0.05f &&
                      fabsf(sample.vel) <= cfg::stillSpeed, 60)) return true;
  }
  return false;
}

bool closeClamp() {
  phase = F("CLAMP");
  if (!motor.setCurrent(cfg::preA) || !motor.setSpeed(cfg::preSpeed) ||
      !motor.sample(sample)) return false;
  if (fabsf(sample.pos - cfg::startRad) > 0.05f || fabsf(sample.vel) > cfg::stillSpeed)
    return motor.fail(F("START_MOVED"));
  digitalWrite(cfg::clamp, HIGH);
  const uint32_t start = millis();
  Sampler poll;
  while (elapsed(start) < cfg::clampMs) {
    if (!poll.next()) return false;
    if (fabsf(sample.pos - cfg::startRad) > 0.05f) return motor.fail(F("CLAMP_MOVED"));
  }
  return true;
}

bool checkMotion(float limitA) {
  const float amps = fabsf(sample.iq);
  if (amps > report.peakA) report.peakA = amps;
  if (sample.pos > cfg::startRad + 0.07f) return motor.fail(F("REVERSE"));
  if (amps > limitA * 1.10f + 0.25f) return motor.fail(F("CURRENT_HIGH"));
  return true;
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

bool preTighten() {
  phase = F("PRE");
  if (!motor.setTarget(cfg::endRad)) return false;
  const uint32_t start = millis();
  Sampler poll;
  Stable seated;
  while (poll.next()) {
    if (!checkMotion(cfg::preA)) return false;
    if (fabsf(sample.vel) > cfg::preSpeed + 0.5f) return motor.fail(F("PRE_SPEED"));
    report.preMs = elapsed(start);
    if (atEnd()) return endPart(F("ANGLE"));
    if (report.preMs >= cfg::preTimeoutMs) return endPart(F("PRE_TIME"));
    // Closing travel is negative. Braking current of the opposite sign cannot qualify.
    const bool loaded = -sample.iq >= cfg::preA * cfg::seatFraction;
    if (seated.check(sample.pos > cfg::endRad + cfg::endMarginRad &&
                     report.preMs >= cfg::ignoreStartMs && loaded &&
                     fabsf(sample.vel) <= cfg::stillSpeed, cfg::seatMs)) {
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
    if (!poll.next(uint16_t(profile.holdMs - report.holdMs)) ||
        !checkMotion(profile.workA)) return false;
    const float load = -sample.iq;
    if (first || load < report.holdMinA) report.holdMinA = load;
    if (first || load > report.holdMaxA) report.holdMaxA = load;
    first = false;
    report.holdMs = elapsed(start);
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
    if (!poll.next(remaining) || !checkMotion(limit)) return false;
    report.rampMs = elapsed(rampStart);
    if (atEnd()) return endPart(F("ANGLE"));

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
  report = Report{};
  report.workA = profile.workA;
  if (!moveToStart() || !closeClamp() || !preTighten()) return false;
  if (!report.endedBy && !finishTighten(profile)) return false;
  phase = F("STOP");
  // Stop at the travel or time limit. Only the unpowered settling delay remains.
  if (!motor.stop() || !watchFor(cfg::stopSettleMs)) return false;
  digitalWrite(cfg::clamp, LOW);
  return true;
}

void printReport() {
  Serial.print(F(" work_A=")); Serial.print(report.workA, 2);
  Serial.print(F(" pre_ms=")); Serial.print(report.preMs);
  Serial.print(F(" seat_rad=")); Serial.print(report.seatRad, 3);
  Serial.print(F(" ramp_ms=")); Serial.print(report.rampMs);
  Serial.print(F(" hold_ms=")); Serial.print(report.holdMs);
  Serial.print(F(" hold_A=")); Serial.print(report.holdMinA, 2);
  Serial.print('-'); Serial.print(report.holdMaxA, 2);
  Serial.print(F(" peak_A=")); Serial.print(report.peakA, 2);
  Serial.print(F(" pos=")); Serial.print(sample.pos, 3);
  Serial.print(F(" vel=")); Serial.print(sample.vel, 3);
  Serial.print(F(" iq=")); Serial.println(sample.iq, 2);
}

void latchFault() {
  motor.stop();
  digitalWrite(cfg::clamp, LOW);
  lastStopAttempt = millis();
  Serial.print(F("FAULT ")); Serial.print(phase);
  Serial.print(' '); Serial.print(motor.error);
  Serial.print(F(" index=0x")); Serial.print(motor.lastIndex, HEX);
  if (!motor.stopConfirmed) Serial.print(F(" STOP_UNCONFIRMED"));
  printReport();
}

void setup() {
  digitalWrite(cfg::clamp, LOW);
  pinMode(cfg::clamp, OUTPUT);
  pinMode(cfg::part, INPUT_PULLUP);
  pinMode(cfg::permit, INPUT_PULLUP);
  pinMode(cfg::highRange, INPUT_PULLUP);
  Serial.begin(115200);
  phase = F("BOOT");
  if (!motor.begin() || !motor.stop()) { latchFault(); return; }
  Serial.println(F("V2 WAIT: permit LOW, part HIGH for homing"));
  inputSince = millis();
}

void loop() {
  if (motor.error) {
    // A recovered CAN bus may finally accept STOP. Never retry a tightening cycle.
    if (!motor.stopConfirmed && elapsed(lastStopAttempt) >= 250) {
      motor.stop();
      lastStopAttempt = millis();
      if (motor.stopConfirmed) Serial.println(F("STOP_CONFIRMED, fault latched"));
    }
    return;
  }
  const bool part = digitalRead(cfg::part) == LOW;
  if (digitalRead(cfg::permit) != LOW) {
    armed = false;
    inputSince = millis();
    return;
  }
  if (!armed) {
    if (part) { inputSince = millis(); return; }
    if (elapsed(inputSince) < cfg::rearmMs) return;
    if (!homed) {
      if (!calibrate()) { latchFault(); return; }
      homed = true;
    }
    armed = true;
    inputSince = millis();
    Serial.println(F("READY"));
    return;
  }
  if (!part) { inputSince = millis(); return; }
  if (elapsed(inputSince) < cfg::triggerMs) return;
  armed = false;
  const cfg::Profile &profile = digitalRead(cfg::highRange) == LOW ? cfg::high : cfg::low;
  if (!cycle(profile)) { latchFault(); return; }
  if (report.endedBy) {
    Serial.print(F("CYCLE_END "));
    Serial.print(report.endedBy);
  } else {
    Serial.print(F("CYCLE_DONE"));
  }
  printReport();
  inputSince = millis();
}
