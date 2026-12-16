// Compile with the fake Arduino/CAN headers first in the include path.
// This exercises the real sketch. The plant supplies synthetic feedback only.
#include <cassert>
#include <algorithm>
#include <limits>
#include <vector>
#include "../torqueMachineV2/torqueMachineV2.ino"

SerialLog Serial;
enum Scenario {
  Normal, NoHomeStop, NoHomeLoad, StartStuck, NoCap, SpinOnly, Braking,
  Slip, NeverBuild, LostHold, Drift, CanDown, WrongIndex, WrongMotor, ShortFrame,
  InvalidCurrent, MotorFault, BadLimit, DropPermit, DropPart, MissingStop, TxError,
  DelayedLoad, MovingSpike, HighCurrent, HomeNoCan, SlowCan, SpeedFault,
  ResetInCycle, FaultPacket, LoadLost, SampleGap, RampToEnd, MovingRamp,
  PermitDuringRamp, CanDuringRamp, EndStopLost, NearEnd, NearEndMoving,
  HoldToEnd, HoldOvercurrent, CanDuringHold, LongDrift,
  CanInitLate, MotorLate, NoStartupEcho, HomeNoIq, HomeSlowDrift, HomeSpeedPulse
};

struct Plant {
  Scenario test = Normal;
  uint32_t now = 0, started = 0, full = 0, rampStart = 0, firstRamp = 0, stopped = 0;
  int permit = HIGH, part = HIGH, range = HIGH, clamp = LOW;
  int closeCount = 0, zeroCount = 0, starts = 0, stops = 0, enables = 0;
  int initAttempts = 0, returns = 0, homeCurrentReads = 0;
  uint32_t homeCommand = 0, homeStop = 0, lastFast = 0, motorOnlineAt = 0;
  float stoppedPos = 0;
  std::vector<int> homeCommands;
  bool enabled = false, running = false, atFull = false;
  float pos = -0.45f, vel = 0, iq = 0, target = 0, limit = 0, speed = 0;
  float seat = -1.0f, work = 4.0f;
  uint8_t mode = 0;
  std::vector<float> ramp;
  unsigned long id = 0;
  uint8_t data[8] = {}, len = 8;
  bool pending = false;

  void step() {
    ++now;
    vel = iq = 0;
    if (!enabled) return;
    if (running) {
      if (test == DropPermit && now - started > 180) permit = HIGH;
      if (test == DropPart && atFull && now - full > 70) part = HIGH;
      if (test == PermitDuringRamp && limit > 2.2f) permit = HIGH;
      if (test == MovingSpike && now - started > 200 && now - started < 250) {
        iq = -limit;
        return;
      }
      if (test == SpinOnly) { iq = -0.2f; return; }
      const bool empty = test == NoCap || test == EndStopLost || test == NearEndMoving;
      if (pos > seat || empty) {
        vel = test == SpeedFault ? -5.0f : -speed;
        pos = std::max(empty ? target : seat, pos - speed * 0.001f);
        if (test == NearEndMoving && pos < -2.96f) {
          if (pos > -2.99f) pos = -2.995f;
          vel = -0.5f;
        }
        iq = -0.3f;
        return;
      }
      iq = test == Braking ? limit : -limit;
      if (test == HighCurrent) iq = -8.0f;
      if (test == LoadLost && limit > 2.2f) iq = 0;
      if (test == Slip && limit > 2.2f) pos = seat - 0.40f;
      if ((test == RampToEnd || test == MovingRamp) && speed == cfg::finishSpeed && !atFull) {
        vel = -speed;
        pos = std::max(target, pos + vel * 0.001f);
      }
      if (atFull) {
        const uint32_t t = now - full;
        assert(target == cfg::endRad && limit == work && speed == cfg::finishSpeed);
        if (test == NeverBuild || (test == DelayedLoad && t < 160)) iq = -0.72f * work;
        if (test == LostHold && t > 120) iq = -0.75f * work;
        if (test == HoldOvercurrent && t > 100) iq = -8.0f;
        if ((test == Drift && t > 100 && t <= 200) ||
            ((test == HoldToEnd || test == LongDrift) && t > 50)) {
          vel = test == Drift ? -0.5f : -0.8f;
          pos = std::max(target, pos + vel * 0.001f);
        }
      }
      return;
    }
    if (test == StartStuck && target == cfg::startRad) return;
    if (target > 1.0f && pos >= 0 && test != NoHomeStop) {
      if (test == HomeSlowDrift) { vel = 0.19f; pos += vel * 0.001f; }
      if (test == HomeSpeedPulse && now - homeCommand >= 700 && now - homeCommand < 750) {
        vel = 0.21f;
        lastFast = now;
      }
      iq = test == NoHomeLoad ? 0.0f : limit;
      return;
    }
    const float dx = std::max(-speed * .001f, std::min(speed * .001f, target - pos));
    pos += dx;
    vel = dx * 1000;
    if (vel > 0) iq = 0.25f;
    if (vel < 0) iq = -0.25f;
  }
} p;

void pinMode(int, int) {}
int digitalRead(int pin) {
  if (pin == 4) return p.permit;
  if (pin == 5) return p.part;
  assert(pin == 6);
  return p.range;
}
void digitalWrite(int pin, int value) {
  assert(pin == 3);
  if (value == HIGH) {
    assert(p.part == LOW && p.permit == LOW && p.enabled);
    assert(p.limit == cfg::preA && p.speed == cfg::preSpeed);
    assert(fabsf(p.pos - cfg::startRad) < 0.05f);
    ++p.closeCount;
  }
  p.clamp = value;
}
uint32_t millis() { return p.now; }
void delay(uint32_t ms) { while (ms--) p.step(); }
void delayMicroseconds(uint16_t) { p.step(); } // accelerate timeout polling
int mcp2515_can::begin(int speed) {
  assert(speed == CAN_1000KBPS);
  ++p.initAttempts;
  return p.test == CanInitLate && p.initAttempts < 3 ? 1 : CAN_OK;
}
int mcp2515_can::checkReceive() { return p.pending ? CAN_MSGAVAIL : 0; }
int mcp2515_can::readMsgBufID(unsigned long *id, uint8_t *len, uint8_t *data) {
  assert(p.pending);
  *id = p.id; *len = p.len;
  memcpy(data, p.data, 8);
  p.pending = false;
  return CAN_OK;
}
int mcp2515_can::sendMsgBuf(unsigned long id, uint8_t ext, uint8_t rtr, uint8_t len,
                            const uint8_t *data) {
  assert(ext && !rtr && len == 8 && (id & 0xFFFFFFu) == 1);
  const uint32_t issued = p.now;
  if (p.test == SlowCan) delay(1);
  const int type = id >> 24;
  const int idx = data[0] | (int(data[1]) << 8);
  float value;
  memcpy(&value, data + 4, 4);
  p.pending = true;
  p.len = 8;
  memset(p.data, 0, 8);
  if (!p.zeroCount) {
    if (type == 17 && idx == 0x701A) ++p.homeCurrentReads;
    if (p.now < p.motorOnlineAt) {
      assert(type == 17 && idx == 0x7019 && !p.enabled);
      p.pending = false;
      return CAN_OK;
    }
    if (!(type == 17 && idx == 0x701B))
      p.homeCommands.push_back(type == 18 ? idx : type == 17 ? -idx : type);
  }
  if (type == 4) {
    ++p.stops;
    assert(data[0] == 0);
    if ((p.test == MissingStop || p.test == EndStopLost) && p.running) {
      p.pending = false;
      return CAN_OK;
    }
    if (!p.zeroCount) p.homeStop = p.now;
    if (p.running) { p.stopped = p.now; p.stoppedPos = p.pos; }
    p.enabled = p.running = false;
  } else if (type == 6) {
    assert(!p.enabled && data[0] == 1);
    ++p.zeroCount; p.pos = p.target = 0;
  } else if (type == 3) {
    assert(p.mode == 1 && p.clamp == LOW);
    if (!p.zeroCount) assert(p.limit == 1.0f);
    else assert(p.permit == LOW);
    ++p.enables; p.enabled = true;
  } else if (type == 18) {
    switch (idx) {
      case 0x7005: p.mode = data[4]; break;
      case 0x7017:
        if (p.running) {
          assert(value == cfg::finishSpeed && p.speed == cfg::preSpeed);
          p.rampStart = issued;
        }
        p.speed = value;
        break;
      case 0x7016:
        p.target = value;
        if (!p.zeroCount) {
          assert(p.enabled && p.speed == 1.0f && fabsf(value - 5.75f) < 0.0001f);
          p.homeCommand = p.now;
        } else if (value == cfg::startRad && p.speed == cfg::returnSpeed) {
          assert(p.clamp == LOW && p.limit == cfg::returnA);
          ++p.returns;
        } else if (value == cfg::startRad) {
          assert(p.clamp == LOW && p.limit == p.work && p.speed == 7.0f);
        }
        if (value == cfg::endRad && p.enabled) {
          assert(p.clamp == HIGH && p.speed == cfg::preSpeed && p.limit == cfg::preA);
          ++p.starts; p.started = p.now; p.running = true;
          p.atFull = false; p.ramp.clear();
        }
        break;
      case 0x7018:
        if (p.running) {
          // From the pre-tightening command until STOP no downward step is allowed.
          assert(p.target == cfg::endRad && p.speed == cfg::finishSpeed);
          assert(p.pos > cfg::endRad && !p.atFull && value > p.limit && value <= p.work);
          if (p.ramp.empty()) p.firstRamp = p.now;
          p.ramp.push_back(value);
          if (value == p.work) { p.full = p.now; p.atFull = true; }
        }
        p.limit = value;
        break;
      default: assert(false);
    }
  } else assert(type == 17);
  p.id = p.enabled ? 0x02800100UL : 0x02000100UL;
  if (p.test == NoStartupEcho && !p.zeroCount &&
      !(type == 17 && (idx == 0x7019 || idx == 0x701B))) p.pending = false;
  if (p.test == ResetInCycle && p.running && type == 18) p.id = 0x02000100UL;
  if (type != 17) return CAN_OK;
  p.id = 0x11000100UL;
  memcpy(p.data, data, 2);
  switch (idx) {
    case 0x7005: p.data[4] = p.mode; break;
    case 0x7016: value = p.target; break;
    case 0x7017: value = p.speed; break;
    case 0x7018: value = (p.test == BadLimit && p.running) ? 0.0f : p.limit; break;
    case 0x7019: value = p.pos; break;
    case 0x701A: value = p.iq; break;
    case 0x701B: value = p.vel; break;
    default: assert(false);
  }
  if (p.test == HomeNoCan && !p.zeroCount && idx == 0x701B) p.pending = false;
  if (p.test == HomeNoIq && !p.zeroCount && idx == 0x701A) p.pending = false;
  if (p.running && idx == 0x701A) {
    if (p.test == CanDown || (p.test == CanDuringRamp && p.limit > 2.2f)) p.pending = false;
    if (p.test == CanDuringHold && p.atFull && p.now - p.full > 50) p.pending = false;
    if (p.test == WrongIndex) p.data[0] = 0x1B;
    if (p.test == WrongMotor) p.id = 0x11000900UL;
    if (p.test == ShortFrame) p.len = 4;
    if (p.test == InvalidCurrent) value = std::numeric_limits<float>::quiet_NaN();
    if (p.test == MotorFault) p.id = 0x02840100UL;
    if (p.test == FaultPacket) p.id = 0x15000001UL;
    if (p.test == SampleGap) delay(50);
    if (p.test == TxError) { p.pending = false; return 7; }
  }
  if (idx != 0x7005) memcpy(p.data + 4, &value, 4);
  return CAN_OK;
}

void poll(uint32_t ms) {
  const auto t = p.now;
  while (p.now - t < ms) { loop(); delay(1); }
}

void powerUp(Scenario scenario, int permit, int part, bool high = false, uint32_t online = 0) {
  p = Plant{};
  p.test = scenario;
  p.permit = permit;
  p.part = part;
  p.motorOnlineAt = online;
  p.range = high ? LOW : HIGH;
  p.work = high ? cfg::high.workA : cfg::low.workA;
  motor = CyberGear{};
  inLock = false;
  switchTimer = offTimer = lastStopAttempt = 0;
  sample = Sample{};
  report = Report{};
  Serial.text.clear();
  setup();
}

void boot(Scenario scenario, bool high = false) {
  powerUp(scenario, HIGH, HIGH, high);
  if (motor.error) return;
  assert(p.enables == 1 && p.zeroCount == 1 && !p.enabled && p.clamp == LOW);
  poll(550);
  assert(!p.closeCount);
  p.permit = LOW;
  poll(10);
}

void trigger() {
  assert(!motor.error && !inLock && p.zeroCount == 1 && !p.enabled);
  p.part = LOW;
  poll(300);
}

void normal(float seat, bool high, Scenario scenario = Normal, bool wrap = false) {
  boot(scenario, high);
  p.seat = seat;
  if (wrap) { p.now = UINT32_MAX - 950; loop(); }
  trigger();
  if (motor.error) printf("%s\n", Serial.text.c_str());
  assert(!motor.error && motor.stopConfirmed && p.clamp == LOW);
  assert(!report.endedBy && p.atFull);
  const auto hold = high ? cfg::high.holdMs : cfg::low.holdMs;
  assert(p.ramp.size() > 5 && p.ramp.back() == p.work);
  assert(p.firstRamp - p.started >= cfg::ignoreStartMs + cfg::seatMs);
  assert(fabsf(report.seatRad - seat) < 0.001f);
  const uint32_t frameMs = scenario == SlowCan ? 1 : 0;
  // The pre-timer starts after reading back the target.
  assert(p.rampStart - p.started == report.preMs + frameMs);
  assert(p.full - p.rampStart <= cfg::rampMs && report.rampMs == cfg::rampMs);
  assert(report.holdMs >= hold && report.holdMs < uint32_t(hold + cfg::sampleMs));
  assert(p.stopped - p.rampStart == report.rampMs + report.holdMs + frameMs);
  float minimum = p.work, maximum = p.work;
  if (scenario == LostHold) minimum = 0.75f * p.work;
  if (scenario == DelayedLoad) minimum = 0.72f * p.work;
  if (scenario == NeverBuild) minimum = maximum = 0.72f * p.work;
  if (scenario == LoadLost) minimum = maximum = 0;
  assert(report.holdMinA == minimum && report.holdMaxA == maximum);
  if (scenario == Slip) assert(report.seatRad - p.stoppedPos > 0.35f);
  if (scenario == MovingRamp) assert(p.stoppedPos < cfg::endRad + cfg::endMarginRad);
  if (scenario == Drift) assert(fabsf(p.stoppedPos - (seat - 0.05f)) < 0.001f);
  assert(p.returns == int(fabsf(p.stoppedPos - cfg::endRad) < 0.1f));
  assert(Serial.text.find("CYCLE_DONE") != std::string::npos);
  poll(8000);
  assert(p.closeCount == 1 && p.starts == 1);
  printf("PASS seat=%.2f A=%.1f pre=%u ramp=%u hold=%u min=%.2f%s\n",
         seat, p.work, report.preMs, report.rampMs, report.holdMs, report.holdMinA,
         wrap ? " clock wrap" : "");
}

void longHoldWithMotion() {
  boot(LongDrift, true);
  p.part = LOW;
  const cfg::Profile profile{p.work, 600};
  assert(cycle(profile));
  assert(!motor.error && motor.stopConfirmed && !report.endedBy);
  assert(report.seatRad - p.pos > 0.35f);
  assert(report.holdMs == profile.holdMs && p.stopped - p.full == profile.holdMs);
  printf("PASS moving hold travel=%.3f hold=%u\n", report.seatRad - p.pos, report.holdMs);
}

// Run an incomplete part, keep its switch pressed, then remove and replace it.
// The second cap must run normally without reset or another homing move.
void recoverable(Scenario scenario, const char *ending, bool high = false, bool wrap = false) {
  boot(scenario, high);
  if (scenario == NearEnd) p.seat = -2.995f;
  if (scenario == RampToEnd) p.seat = -2.9f;
  if (scenario == HoldToEnd) p.seat = -2.85f;
  if (wrap) { p.now = UINT32_MAX - 1300; loop(); }
  trigger();
  if (motor.error || !report.endedBy || strcmp(report.endedBy, ending) != 0)
    printf("%s\n", Serial.text.c_str());
  assert(!motor.error && motor.stopConfirmed && !p.enabled);
  assert(report.endedBy && strcmp(report.endedBy, ending) == 0);
  assert(p.clamp == LOW && p.closeCount == 1 && p.starts == 1);
  assert(Serial.text.find("FAULT") == std::string::npos);
  assert(Serial.text.find("CYCLE_DONE") == std::string::npos);
  assert(Serial.text.find(std::string("CYCLE_END ") + ending) != std::string::npos);
  if (strcmp(ending, "ANGLE") == 0) {
    assert(p.stoppedPos <= cfg::endRad + cfg::endToleranceRad);
    if (scenario != NearEnd) assert(p.stoppedPos == cfg::endRad);
    assert(p.returns == 1 && fabsf(p.pos - cfg::startRad) <= 0.05f);
  }
  if (strcmp(ending, "PRE_TIME") == 0) {
    assert(report.preMs >= cfg::preTimeoutMs && report.preMs < cfg::preTimeoutMs + cfg::sampleMs);
    assert(p.stopped - p.started == report.preMs);
  }
  assert(p.stopped - p.started == report.preMs + report.rampMs + report.holdMs);
  if (scenario == HoldToEnd) {
    assert(report.holdMs > 0 && report.holdMs < cfg::holdMs);
  } else if (scenario == RampToEnd) {
    assert(!p.ramp.empty() && p.ramp.back() < p.work);
    assert(report.rampMs < cfg::rampMs && report.holdMs == 0);
  } else {
    assert(p.ramp.empty() && report.holdMs == 0);
  }
  printf("PASS %s pos=%.3f pre=%u ramp=%u hold=%u then next cap\n",
         ending, p.stoppedPos, report.preMs, report.rampMs, report.holdMs);
  poll(5000);
  assert(p.closeCount == 1 && inLock);
  p.part = HIGH; poll(200);
  p.part = LOW; poll(500);
  assert(inLock && p.closeCount == 1);
  p.part = HIGH; poll(cfg::rearmMs + 20);
  p.test = Normal;
  p.seat = -1.3f;
  trigger();
  assert(p.closeCount == 2 && p.starts == 2 && p.zeroCount == 1);
  assert(!motor.error && !report.endedBy && motor.stopConfirmed && !p.enabled);
  assert(p.clamp == LOW && report.holdMs == cfg::holdMs);
  assert(Serial.text.find("CYCLE_DONE") != std::string::npos);
}

void rejected(Scenario scenario, const char *why, bool home = false) {
  boot(scenario);
  if (!home) trigger();
  if (!motor.error || strcmp(why, motor.error) != 0) printf("%s\n", Serial.text.c_str());
  assert(motor.error && strcmp(why, motor.error) == 0);
  assert(p.clamp == LOW && Serial.text.find("CYCLE_DONE") == std::string::npos);
  if (home || scenario == StartStuck) assert(!p.closeCount && !p.starts);
  if (home) assert(!p.zeroCount);
  const int closes = p.closeCount;
  const int attempts = p.stops;
  p.test = Normal;
  p.part = HIGH; poll(800);
  p.part = LOW; poll(1000);
  if (scenario == MissingStop || scenario == EndStopLost) assert(p.stops > attempts);
  assert(p.closeCount == closes && motor.error && motor.stopConfirmed && !p.enabled);
  printf("PASS rejected %s\n", why);
}

void legacyStartup() {
  // Command order in 21e542f: no STOP before homing, speed reads only after
  // commanding the target. Positive indexes are writes, negative ones reads.
  const std::vector<int> sequence = {-0x7019, 0x7018, -0x7018, 0x7005, 3, 0x7017, 0x7016, 4, 6};
  for (int d4 : {HIGH, LOW}) for (int d5 : {HIGH, LOW}) {
    powerUp(Normal, d4, d5);
    assert(!motor.error && p.homeCommands == sequence && p.homeCurrentReads == 0);
    assert(p.zeroCount == 1 && p.closeCount == 0 && p.homeStop - p.homeCommand >= 600);
    poll(1);
    const int expected = d4 == LOW && d5 == LOW;
    assert(p.closeCount == expected);
    poll(1200);
    assert(p.closeCount == expected);
    printf("PASS startup D4=%d D5=%d home=%d cycles=%d\n",d4,d5,p.zeroCount,p.closeCount);
  }
  powerUp(Normal, HIGH, LOW);
  poll(500);
  p.permit = LOW;
  poll(250);
  assert(!p.closeCount);
  poll(2);
  assert(p.closeCount == 1 && inLock);
  // As in V1, releasing the part also unlocks while the permit is off.
  p.permit = HIGH; p.part = HIGH;
  poll(400);
  assert(inLock);
  poll(2);
  assert(!inLock);
  p.part = LOW; p.permit = LOW;
  poll(260);
  assert(p.closeCount == 2 && p.zeroCount == 1);
  puts("PASS enable with part present, release while disabled");
  for (Scenario s : {NoHomeStop, NoHomeLoad, HomeNoIq, NoStartupEcho,
                     CanInitLate, HomeSlowDrift, HomeSpeedPulse}) {
    powerUp(s, HIGH, LOW);
    assert(!motor.error && p.homeCommands == sequence && p.zeroCount == 1);
    if (s == CanInitLate) assert(p.initAttempts == 3 && p.homeCommand >= 200);
    if (s == HomeSlowDrift) assert(p.homeStop - p.homeCommand < 1100);
    if (s == HomeSpeedPulse) assert(p.lastFast && p.homeStop - p.lastFast >= 498);
    printf("PASS speed-only homing case=%d elapsed=%u ms\n", int(s), p.homeStop-p.homeCommand);
  }
  for (uint32_t wait : {30u, 100u, 1000u}) {
    powerUp(MotorLate, LOW, HIGH, false, wait);
    assert(!motor.error && p.homeCommands == sequence && p.homeCommand >= wait);
    poll(2);
    trigger();
    assert(p.closeCount == 1 && p.zeroCount == 1 && !motor.error);
    printf("PASS delayed motor +%u ms, home and cycle\n",wait);
  }
}

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  legacyStartup();
  for (bool high : {false, true}) {
    for (float seat : {-0.15f, -0.75f, -1.75f, -2.8f}) normal(seat, high);
  }
  normal(-1.7f, true, MovingSpike);
  normal(-1.0f, false, DelayedLoad);
  normal(-1.2f, true, Normal, true);
  normal(-2.3f, false, SlowCan);
  normal(-1.0f, false, Drift);
  normal(-2.9f, true, Drift);
  normal(-1.0f, true, LostHold);
  normal(-1.0f, true, Slip);
  normal(-1.0f, false, LoadLost, true);
  normal(-1.0f, true, NeverBuild);
  normal(-2.8f, false, MovingRamp);
  longHoldWithMotion();

  boot(Normal);
  p.part = LOW; poll(200); p.part = HIGH; poll(700);
  assert(!p.closeCount);
  trigger();
  p.part = HIGH; poll(200); p.part = LOW; poll(600);
  assert(p.closeCount == 1);
  p.part = HIGH; poll(500); p.range = LOW; p.work = cfg::high.workA;
  trigger();
  assert(!motor.error && p.closeCount == 2 && report.workA == cfg::high.workA);
  puts("PASS debounce, lockout, rearm and range change");

  rejected(HomeNoCan, "CAN_TIMEOUT", true);
  rejected(StartStuck, "START_TIMEOUT");
  recoverable(NoCap, "ANGLE");
  recoverable(NearEnd, "ANGLE");
  recoverable(NearEndMoving, "ANGLE");
  recoverable(SpinOnly, "PRE_TIME", false, true);
  recoverable(Braking, "PRE_TIME");
  recoverable(RampToEnd, "ANGLE", true);
  recoverable(HoldToEnd, "ANGLE", true);
  rejected(CanDown, "CAN_TIMEOUT");
  rejected(WrongIndex, "CAN_TIMEOUT");
  rejected(WrongMotor, "CAN_TIMEOUT");
  rejected(ShortFrame, "CAN_TIMEOUT");
  rejected(InvalidCurrent, "BAD_FLOAT");
  rejected(MotorFault, "MOTOR_STATUS");
  rejected(BadLimit, "READBACK");
  rejected(DropPermit, "PERMIT_LOST");
  rejected(DropPart, "PART_CHANGED");
  rejected(MissingStop, "STOP_UNCONFIRMED");
  rejected(TxError, "CAN_TX");
  rejected(HighCurrent, "CURRENT_HIGH");
  rejected(HoldOvercurrent, "CURRENT_HIGH");
  rejected(CanDuringHold, "CAN_TIMEOUT");
  rejected(SpeedFault, "PRE_SPEED");
  rejected(ResetInCycle, "NOT_RUNNING");
  rejected(FaultPacket, "MOTOR_FAULT");
  rejected(CanDuringRamp, "CAN_TIMEOUT");
  rejected(PermitDuringRamp, "PERMIT_LOST");
  rejected(EndStopLost, "STOP_UNCONFIRMED");
  rejected(SampleGap, "CAN_TIMEOUT");
}
