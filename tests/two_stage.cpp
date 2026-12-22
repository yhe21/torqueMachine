// Compile with the fake Arduino/CAN headers first in the include path.
// This exercises the real sketch. The plant supplies synthetic feedback only.
#include <cassert>
#include <algorithm>
#include <limits>
#include <vector>
#include <cstdio>
#include <cstring>
#include "../torqueMachineV2/torqueMachineV2.ino"

// No Serial definition. Linking fails if the sketch calls the UART.
enum Scenario {
  Normal, NoHomeStop, NoHomeLoad, StartStuck, NoCap, SpinOnly, Braking,
  Slip, NeverBuild, LostHold, Drift, CanDown, WrongIndex, WrongMotor, ShortFrame,
  InvalidCurrent, MotorFault, BadLimit, DropPermit, DropPart, MissingStop, TxError,
  DelayedLoad, MovingSpike, HighCurrent, HomeNoCan, SlowCan, SpeedFault,
  ResetInCycle, FaultPacket, LoadLost, SampleGap, RampToEnd, MovingRamp,
  PermitDuringRamp, CanDuringRamp, EndStopLost, NearEnd, NearEndMoving,
  HoldToEnd, HoldOvercurrent, CanDuringHold, LongDrift,
  CanInitLate, MotorLate, NoStartupEcho, HomeNoIq, HomeSlowDrift, HomeSpeedPulse,
  StartupSpike, SeparateSpikes, SustainedSpike, LargeSpike, LateSpike, RampOvercurrent,
  StopFault, IdleNoReply, IdleMoving, IdleLoaded, IdleNaN, IdleWarning, ReturnPermitLost,
  BusOff, BusOffline, RxFailure, FeedbackRange, ReverseTravel, GapBetweenSamples, RetryHomePermit,
  AlternatingLimits, SustainedSpeed, LateCurrent, RampNoise, RampExcess, FinalRampNoise,
  FinalRampExcess, HoldNoise, HoldExcess, HoldEndNoise, SeatNoise,
  SeatCurrentDip, SeatSpeedNoise, SeatAngleNoise, SeatMixedNoise, LateSeat,
  LostLateSeat, TooFewHits, MovingUnderLoad, WeakSeat, EndDuringGrace,
  AtDeadline, LateAngleNoise,
  PidMissing, PidReserved, PidUnstable, PidInvalid, PidRange, PidStopLost,
  PidMoving, PidWriteLost, PidWriteFault, PidWriteActive, PidWrongKi,
  PidChanged, PidLostPosition, PidSpeedNoise, DriveOvercurrent, HoldOvershoot
};

struct Plant {
  Scenario test = Normal;
  uint32_t now = 0, started = 0, full = 0, rampStart = 0, firstRamp = 0, stopped = 0;
  uint32_t canFrames = 0;
  int permit = HIGH, part = HIGH, range = HIGH, clamp = LOW;
  int closeCount = 0, zeroCount = 0, starts = 0, stops = 0, enables = 0;
  int initAttempts = 0, returns = 0, homeCurrentReads = 0;
  uint32_t homeCommand = 0, homeStop = 0, lastFast = 0, motorOnlineAt = 0;
  float stoppedPos = 0, homeOrigin = 0, seatAtRamp = 0;
  uint32_t released = 0;
  std::vector<float> holdIq;
  std::vector<int> homeCommands;
  float gains[3] = {0.125f, 0.0158f, 0.25f};
  int gainReads[3] = {}, gainWrites = 0, idleSpeeds = 0;
  bool enabled = false, running = false, atFull = false;
  bool busOff = false;
  float pos = -0.45f, vel = 0, iq = 0, target = 0, limit = 0, speed = 0;
  float seat = -1.0f, work = cfg::low.workA;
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
      if (test == ReverseTravel) { pos = 0.0f; return; }
      const uint32_t pre = now - started;
      if (test == EndDuringGrace && pre >= 1520) {
        pos = target;
        return;
      }
      if ((test == StartupSpike && pre <= 12) ||
          (test == SeparateSpikes && (pre == 10 || pre == 30)) ||
          test == SustainedSpike || (test == LateCurrent && pre >= 110) ||
          (test == LargeSpike && pre <= 12) ||
          (test == LateSpike && pre == 110)) {
        iq = test == LargeSpike ? 4.5f : -4.05f;
        return;
      }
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
        if (test == SustainedSpeed) vel = -4.6f;
        if (test == AlternatingLimits && pre >= 110 && pre < 190) {
          // Two bad samples of one signal, then two of the other.
          if ((pre - 110) % 40 < 20) iq = -4.05f;
          else vel = -4.6f;
        }
        return;
      }
      iq = test == Braking ? limit : -limit;
      if (test == SeatNoise && speed == cfg::preSpeed && pre % 60 == 20) iq = -4.05f;
      if (test == HighCurrent) iq = -8.0f;
      if (test == RampOvercurrent && limit > cfg::preA && !atFull) iq = -8.0f;
      if (speed == cfg::finishSpeed && !atFull) {
        const uint32_t t = now - rampStart;
        if ((test == RampNoise && t >= 50 && t < 70) ||
            (test == RampExcess && t >= 50) ||
            (test == FinalRampNoise && t == cfg::rampMs) ||
            (test == FinalRampExcess && t >= cfg::rampMs)) {
          iq = -(limit * 2.0f + 0.10f);
        }
      }
      if (test == LoadLost && limit > 2.2f) iq = 0;
      if (test == Slip && limit > 2.2f) pos = seat - 0.40f;
      if ((test == RampToEnd || test == MovingRamp) && speed == cfg::finishSpeed && !atFull) {
        vel = -speed;
        pos = std::max(target, pos + vel * 0.001f);
      }
      if (atFull) {
        const uint32_t t = now - full;
        if (test == HoldOvershoot) {
          // Replay the last two positions from the slipping cap, at 10 ms intervals.
          if (t >= 380) { pos = -3.022f; vel = -3.679f; iq = 0.02f; }
          else if (t >= 370) { pos = -2.985f; vel = -5.039f; iq = 0.48f; }
          return;
        }
        assert(target == cfg::endRad && limit == work && speed == cfg::finishSpeed);
        if (test == NeverBuild || (test == DelayedLoad && t < 160)) iq = -0.72f * work;
        if (test == LostHold && t > 120) iq = -0.75f * work;
        if (test == HoldOvercurrent && t > 100) iq = -11.3f;
        if ((test == HoldNoise && t >= 60 && t < 80) ||
            (test == HoldExcess && t >= 60) ||
            (test == HoldEndNoise && t == cfg::holdMs))
          iq = -(work * 2.0f + 0.10f);
        if ((test == Drift && t > 100 && t <= 200) ||
            ((test == HoldToEnd || test == LongDrift) && t > 50)) {
          vel = test == Drift ? -0.5f : -0.8f;
          pos = std::max(target, pos + vel * 0.001f);
        }
      }
      return;
    }
    if ((test == ReturnPermitLost && returns) || (test == RetryHomePermit && enables > 1))
      permit = HIGH;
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
  if (value == LOW && p.clamp == HIGH) p.released = p.now;
  p.clamp = value;
}
uint32_t millis() { return p.now; }
void delay(uint32_t ms) { while (ms--) p.step(); }
void delayMicroseconds(uint16_t) { p.step(); } // accelerate timeout polling
int mcp2515_can::begin(int speed) {
  assert(speed == CAN_1000KBPS);
  ++p.initAttempts;
  if (p.test == BusOffline) return 1;
  p.busOff = false;
  return p.test == CanInitLate && p.initAttempts < 3 ? 1 : CAN_OK;
}
int mcp2515_can::checkError() {
  if (p.test == BusOffline || (p.test == BusOff && p.running && p.initAttempts == 1))
    p.busOff = true;
  return p.busOff ? 1 : CAN_OK;
}
int mcp2515_can::checkReceive() { return p.pending ? CAN_MSGAVAIL : 0; }
int mcp2515_can::readMsgBufID(unsigned long *id, uint8_t *len, uint8_t *data) {
  assert(p.pending);
  *id = p.id; *len = p.len;
  memcpy(data, p.data, 8);
  p.pending = false;
  if (p.test == RxFailure && p.running && (*id >> 24) == 17) return 1;
  if (p.test == GapBetweenSamples && p.running && (*id >> 24) == 17 && data[0] == 0x1A)
    delay(45);
  return CAN_OK;
}

// The three tuning registers are independent of the simulated motion profile.
void tuningFrame(int type, int row, const uint8_t *data, float value) {
  const float targets[] = {0.125f, 0.0158f, 0.25f};
  assert(cfg::applyCurrentLoopOnBoot && !p.enabled && !p.zeroCount && !p.clamp);
  assert(!data[2] && !data[3] && (type == 17 || type == 18));
  if (type == 18) {
    assert(p.stops && p.idleSpeeds >= 3 && motor.stopConfirmed);
    if (p.test == PidSpeedNoise) assert(p.idleSpeeds == 5);
    assert(value == targets[row] && p.gains[row] != value);
    for (int n : p.gainReads) assert(n >= 3);
    ++p.gainWrites;
    p.idleSpeeds = 0;
    p.gains[row] = value;
    p.id = 0x02000100UL;
    if (p.test == PidWriteLost && row == 1) p.pending = false;
    if (p.test == PidWriteFault) p.id |= 1UL << 17;
    if (p.test == PidWriteActive) p.id |= 2UL << 22;
    if (p.test == PidWrongKi && row == 1) p.gains[row] += 0.0001f;
    if (p.test == PidChanged && row == 2) p.gains[0] = 1.0f;
    return;
  }
  assert(value == 0);
  p.id = 0x11000100UL;
  memcpy(p.data, data, 2);
  value = p.gains[row];
  const int n = ++p.gainReads[row];
  if (row == 2) {
    if (p.test == PidMissing) p.pending = false;
    if (p.test == PidReserved) p.data[3] = 1;
    if (p.test == PidUnstable && n == 2) value += 0.001f;
    if (p.test == PidInvalid) value = std::numeric_limits<float>::quiet_NaN();
    if (p.test == PidRange) value = 1.01f;
  }
  memcpy(p.data + 4, &value, 4);
}

int mcp2515_can::sendMsgBuf(unsigned long id, uint8_t ext, uint8_t rtr, uint8_t len,
                            const uint8_t *data) {
  ++p.canFrames;
  assert(ext && !rtr && len == 8 && (id & 0xFFFFFFu) == 1);
  const uint32_t issued = p.now;
  if (p.busOff) return 7;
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
  if (idx == 0x7010 || idx == 0x7011 || idx == 0x7014) {
    tuningFrame(type, idx == 0x7010 ? 0 : idx == 0x7011 ? 1 : 2, data, value);
    return CAN_OK;
  }
  if (type == 4) {
    ++p.stops;
    for (int i = 0; i < 8; ++i) assert(!data[i]);
    if (((p.test == MissingStop || p.test == EndStopLost) && p.running) ||
        p.test == PidStopLost) {
      p.pending = false;
      return CAN_OK;
    }
    if (!p.enables && p.stops == 1) p.pos -= 0.01f; // settles before the home target
    if (!p.zeroCount) p.homeStop = p.now;
    if (p.running) { p.stopped = p.now; p.stoppedPos = p.pos; }
    p.enabled = p.running = false;
  } else if (type == 6) {
    assert(!p.enabled && data[0] == 1);
    ++p.zeroCount; p.pos = p.target = 0;
  } else if (type == 3) {
    assert(p.mode == 1 && p.clamp == LOW);
    if (cfg::applyCurrentLoopOnBoot)
      assert(p.gains[0] == 0.125f && p.gains[1] == 0.0158f && p.gains[2] == 0.25f);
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
          p.seatAtRamp = p.pos;
        }
        p.speed = value;
        break;
      case 0x7016:
        p.target = value;
        if (!p.zeroCount) {
          assert(p.enabled && p.speed == 1.0f && fabsf(value - (p.homeOrigin + 6.2f)) < 0.0001f);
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
          p.atFull = false; p.ramp.clear(); p.holdIq.clear();
        }
        break;
      case 0x7018:
        assert(value > 0 && value <= cfg::maxCommandA);
        if (p.running) {
          // From the pre-tightening command until STOP no downward step is allowed.
          assert(p.target == cfg::endRad && p.speed == cfg::finishSpeed);
          assert(p.pos > cfg::endRad && !p.atFull && value > p.limit && value <= p.work);
          // A pending excursion cannot be hidden by raising the current limit.
          assert(fabsf(p.iq) <= p.limit * 2.0f);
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
  if (p.test == StopFault && type == 4) p.id = 0x02020100UL;
  if (p.test == IdleWarning && type == 4) { p.id = 0x15000001UL; p.data[4] = 1; }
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
  // Perturb individual feedback channels after contact, not the plant itself.
  if (p.running && p.speed == cfg::preSpeed && p.pos <= p.seat) {
    const uint32_t t = p.now - p.started;
    if (p.test == SeatCurrentDip && idx == 0x701A && t % 60 == 0) value = -1.12f;
    if (p.test == SeatSpeedNoise && idx == 0x701B && t % 60 == 0) value = 0.26f;
    if (p.test == SeatAngleNoise && idx == 0x7019 && t % 60 == 0) value -= 0.028f;
    if (p.test == SeatMixedNoise) {
      if (idx == 0x701A && t % 120 == 0) value = -1.10f;
      if (idx == 0x701B && t % 120 == 40) value = -0.32f;
      if (idx == 0x7019 && t % 120 == 80) value += 0.03f;
    }
    if (p.test == MovingUnderLoad && idx == 0x7019) value -= 0.0004f * float(t);
    if (idx == 0x701A) {
      if ((p.test == LateSeat || p.test == LostLateSeat || p.test == EndDuringGrace ||
           p.test == LateAngleNoise) &&
          t < 1470) value = -0.3f;
      if (p.test == AtDeadline && t < uint32_t(cfg::preTimeoutMs - cfg::fastSeatMs)) value = -0.3f;
      if (p.test == LostLateSeat && t > 1500) value = -0.3f;
      if (p.test == TooFewHits && t % 110 < 40) value = -0.5f;
      if (p.test == WeakSeat) value = -1.0f;
    }
    if (p.test == LateAngleNoise && t == 1500 && idx == 0x7019) value += 0.04f;
  }
  if (!p.zeroCount && idx == 0x7019) {
    p.homeOrigin = p.pos;
    if (p.test == PidLostPosition && p.gainWrites == 3) p.pending = false;
  }
  if (!p.enabled) {
    if (idx == 0x701B) {
      ++p.idleSpeeds;
      if (p.test == PidMoving) value = -0.5f;
      if (p.test == PidSpeedNoise && p.idleSpeeds == 2) value = 0.22f;
    }
    if (p.test == IdleNoReply) p.pending = false;
    if (p.test == IdleMoving && idx == 0x701B) value = 0.8f;
    if (p.test == IdleLoaded && idx == 0x701A) value = 2.1f;
    if (p.test == IdleNaN && idx == 0x7019) value = std::numeric_limits<float>::quiet_NaN();
  }
  if (p.running && idx == 0x701A) {
    if (p.atFull) p.holdIq.push_back(value);
    if (p.test == CanDown || (p.test == CanDuringRamp && p.limit > 2.2f)) p.pending = false;
    if (p.test == CanDuringHold && p.atFull && p.now - p.full > 50) p.pending = false;
    if (p.test == WrongIndex) p.data[0] = 0x1B;
    if (p.test == WrongMotor) p.id = 0x11000900UL;
    if (p.test == ShortFrame) p.len = 4;
    if (p.test == InvalidCurrent) value = std::numeric_limits<float>::quiet_NaN();
    if (p.test == FeedbackRange) value = 24.0f;
    if (p.test == MotorFault) p.id = 0x02840100UL;
    if (p.test == DriveOvercurrent) p.id = 0x02820100UL;  // feedback bit 17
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

void powerUp(Scenario scenario, int permit, int part, bool high = false, uint32_t online = 0,
             unsigned originalMask = 0) {
  p = Plant{};
  if (originalMask & 1) p.gains[0] = 1.0f;
  if (originalMask & 2) p.gains[1] = 0.15f;
  if (originalMask & 4) p.gains[2] = 0.1f;
  p.test = scenario;
  p.permit = permit;
  p.part = part;
  p.motorOnlineAt = online;
  p.range = high ? LOW : HIGH;
  p.work = high ? cfg::high.workA : cfg::low.workA;
  motor = CyberGear{};
  inLock = homeComplete = false;
  switchTimer = offTimer = lastStopAttempt = 0;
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

// Derive phase durations from the fake CAN bus, without a firmware report.
void normal(float seat, bool high, Scenario scenario = Normal, bool wrap = false) {
  boot(scenario, high);
  p.seat = seat;
  if (wrap) { p.now = UINT32_MAX - 950; loop(); }
  trigger();
  assert(!motor.error && motor.stopConfirmed && p.clamp == LOW && p.atFull);
  assert(p.ramp.size() > 5 && p.ramp.back() == p.work);
  const uint32_t frameMs = scenario == SlowCan ? 1 : 0;
  const uint32_t pre = p.rampStart - p.started - frameMs;
  const uint32_t ramp = p.full + frameMs - p.rampStart;
  const uint32_t hold = p.stopped - p.full - 2 * frameMs;
  const uint32_t requested = high ? cfg::high.holdMs : cfg::low.holdMs;
  assert(pre >= cfg::ignoreStartMs + cfg::fastSeatMs);
  assert(p.firstRamp - p.started >= cfg::ignoreStartMs + cfg::fastSeatMs);
  assert(fabsf(p.seatAtRamp - seat) < 0.001f);
  assert(ramp == uint32_t(cfg::rampMs + (scenario == FinalRampNoise ? cfg::sampleMs : 0)));
  assert(hold >= requested && hold < requested + cfg::sampleMs);
  assert(p.released - p.stopped == cfg::stopSettleMs);
  assert(!p.holdIq.empty());
  float minimum = p.work, maximum = p.work;
  if (scenario == LostHold) minimum = 0.75f * p.work;
  if (scenario == DelayedLoad) minimum = 0.72f * p.work;
  if (scenario == NeverBuild) minimum = maximum = 0.72f * p.work;
  if (scenario == LoadLost) minimum = maximum = 0;
  if (scenario == HoldNoise || scenario == HoldEndNoise) maximum = p.work * 2.0f + 0.10f;
  assert(-*std::max_element(p.holdIq.begin(), p.holdIq.end()) == minimum);
  assert(-*std::min_element(p.holdIq.begin(), p.holdIq.end()) == maximum);
  if (scenario == StartupSpike || scenario == SeparateSpikes) assert(pre >= 200);
  if (scenario == MovingSpike) assert(pre >= 250 + cfg::fastSeatMs);
  if (scenario == LateSeat || scenario == LateAngleNoise) {
    assert(pre > cfg::preTimeoutMs);
    assert(pre == uint32_t(1470 + (scenario == LateSeat ? cfg::fastSeatMs : cfg::seatMs)));
  } else if (scenario == AtDeadline) {
    assert(pre == cfg::preTimeoutMs);
  } else {
    assert(pre < cfg::preTimeoutMs);
  }
  if (scenario == SeatCurrentDip || scenario == SeatSpeedNoise || scenario == SeatNoise ||
      scenario == SeatMixedNoise) assert(pre == uint32_t(220 + cfg::fastSeatMs));
  if (scenario == SeatAngleNoise) assert(pre == 320);
  if (scenario == Slip) assert(p.seatAtRamp - p.stoppedPos > 0.35f);
  if (scenario == MovingRamp) assert(p.stoppedPos < cfg::endRad + cfg::endMarginRad);
  if (scenario == Drift) assert(fabsf(p.stoppedPos - (seat - 0.05f)) < 0.001f);
  assert(p.returns == int(fabsf(p.stoppedPos - cfg::endRad) < 0.1f));
  poll(8000);
  assert(p.closeCount == 1 && p.starts == 1);
  printf("PASS seat=%.3f A=%.1f pre=%u ramp=%u hold=%u%s\n",
         seat, p.work, pre, ramp, hold, wrap ? " clock wrap" : "");
}

void longHoldWithMotion() {
  boot(LongDrift, true);
  p.part = LOW;
  const cfg::Profile profile{p.work, 600};
  assert(cycle(profile));
  assert(!motor.error && motor.stopConfirmed);
  assert(p.seatAtRamp - p.pos > 0.35f);
  assert(p.stopped - p.full == profile.holdMs && p.holdIq.size() == 60);
  puts("PASS continuous movement through a 600 ms hold");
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
  assert(!motor.error && motor.stopConfirmed && !p.enabled);
  assert(p.clamp == LOW && p.closeCount == 1 && p.starts == 1);
  assert(p.released - p.stopped == cfg::stopSettleMs);
  if (strcmp(ending, "ANGLE") == 0) {
    assert(p.stoppedPos <= cfg::endRad + cfg::endToleranceRad);
    if (scenario == HoldOvershoot) assert(p.stoppedPos == -3.022f);
    else if (scenario != NearEnd) assert(p.stoppedPos == cfg::endRad);
    assert(p.returns == 1 && fabsf(p.pos - cfg::startRad) <= 0.05f);
  } else {
    const bool grace = scenario == LostLateSeat || scenario == TooFewHits ||
                       scenario == MovingUnderLoad;
    assert(p.stopped - p.started == uint32_t(cfg::preTimeoutMs + (grace ? cfg::seatGraceMs : 0)));
  }
  if (scenario == EndDuringGrace) assert(p.stopped - p.started == 1520);
  if (scenario == HoldToEnd || scenario == HoldOvershoot) {
    assert(p.atFull && p.stopped - p.full < cfg::holdMs);
    if (scenario == HoldOvershoot) assert(p.stopped - p.full == 380);
  } else if (scenario == RampToEnd) {
    assert(!p.ramp.empty() && p.ramp.back() < p.work && !p.atFull);
    assert(p.stopped - p.rampStart < cfg::rampMs);
  } else {
    assert(p.ramp.empty() && !p.atFull);
  }
  printf("PASS %s pos=%.3f then next cap\n", ending, p.stoppedPos);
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
  assert(!motor.error && motor.stopConfirmed && !p.enabled);
  assert(p.clamp == LOW && p.atFull && p.stopped - p.full == cfg::holdMs);
}

void faultThenNext(Scenario scenario, CyberGear::Error why, bool home = false) {
  boot(scenario);
  if (scenario == ReturnPermitLost) p.seat = -2.95f;
  if (!home) trigger();
  assert(motor.error == why);
  assert(p.clamp == LOW);
  if (home || scenario == StartStuck) assert(!p.closeCount && !p.starts);
  assert(inLock && homeComplete == !home);
  if (home) assert(!p.zeroCount);
  const uint32_t confirmMs = (cfg::limitConfirmSamples - 1u) * cfg::sampleMs;
  if (scenario == SustainedSpike || scenario == SustainedSpeed)
    assert(p.stopped - p.started == 10 + confirmMs);
  if (scenario == LargeSpike) assert(p.stopped - p.started == 10);
  if (scenario == DriveOvercurrent) assert(p.stopped - p.started == 10);
  if (scenario == SpeedFault) assert(p.stopped - p.started == 10);
  if (scenario == LateCurrent) assert(p.stopped - p.started == 110 + confirmMs);
  if (scenario == RampExcess) assert(p.stopped - p.rampStart == 50 + confirmMs && p.ramp.size() == 4);
  if (scenario == FinalRampExcess) assert(p.stopped - p.rampStart == cfg::rampMs + confirmMs && !p.atFull);
  if (scenario == HoldExcess) assert(p.stopped - p.full == 60 + confirmMs);
  if (scenario == HoldOvercurrent) assert(p.stopped - p.full == 110);
  const int closes = p.closeCount;
  const int starts = p.starts;
  const int enables = p.enables;
  const int attempts = p.stops;
  if (scenario == BusOff) {
    assert(!motor.stopConfirmed && p.enabled && p.busOff);
    poll(cfg::recoveryPollMs + 20);
    assert(motor.stopConfirmed && !p.enabled && !p.busOff && p.initAttempts == 2);
    assert(motor.error && inLock && p.enables == enables);
  }
  if (scenario == MissingStop || scenario == EndStopLost) {
    p.part = HIGH; poll(900);
    assert(p.stops > attempts && motor.error && !motor.stopConfirmed && p.enables == enables);
  }
  // The old part, a bounced switch and a restored permit cannot trigger a retry.
  p.test = Normal;
  p.part = LOW; p.permit = LOW; poll(1000);
  p.part = HIGH; poll(200);
  p.part = LOW; poll(1000);
  assert(p.closeCount == closes && motor.error && motor.stopConfirmed && !p.enabled && inLock);
  p.part = HIGH; poll(cfg::rearmMs);
  assert(motor.error && inLock);
  poll(30);
  assert(!motor.error && !inLock && motor.stopConfirmed && !p.enabled);
  assert(p.enables == enables && p.closeCount == closes && p.clamp == LOW);
  p.seat = -1.3f;
  p.part = LOW; poll(240);
  assert(p.enables == enables);
  poll(60);
  assert(!motor.error && p.zeroCount == 1 && homeComplete);
  assert(p.closeCount == closes + 1 && p.starts == starts + 1);
  assert(p.stopped - p.full == cfg::holdMs && motor.stopConfirmed && !p.enabled && p.clamp == LOW);
  poll(2000);
  assert(p.closeCount == closes + 1);
  printf("PASS fault case=%d, fresh trigger completed\n", int(scenario));
}

void blockedRecovery(Scenario blocking) {
  boot(SustainedSpike);
  trigger();
  assert(motor.error && motor.stopConfirmed && !p.enabled);
  const int enables = p.enables;
  p.test = blocking;
  p.part = HIGH;
  poll(1200);
  assert(motor.error && inLock && !p.enabled && p.clamp == LOW && p.enables == enables);
  // Reconnecting under an occupied switch must not start this part.
  p.part = LOW; p.test = Normal; poll(1400);
  assert(motor.error && p.enables == enables && p.closeCount == 1);
  p.permit = HIGH; p.part = HIGH; poll(900);
  assert(motor.error && p.enables == enables);
  p.permit = LOW; poll(500);
  assert(!motor.error && !inLock && p.enables == enables);
  trigger();
  assert(p.closeCount == 2 && p.starts == 2 && !motor.error && p.zeroCount == 1);
  printf("PASS persistent reason %d blocks motion until clear\n",int(blocking));
}

void consecutiveFaults() {
  boot(SustainedSpike);
  for (int i = 1; i <= 2; ++i) {
    trigger();
    assert(motor.error && inLock && !p.enabled && p.closeCount == i);
    if (i == 1) {
      p.now = UINT32_MAX - 150;
      loop();  // still pressed, reset the release timer just before wraparound
    }
    p.part = HIGH;
    poll(cfg::rearmMs + 20);
    assert(!motor.error && !inLock && !p.enabled && p.closeCount == i);
  }
  p.test = Normal;
  p.range = LOW;
  p.work = cfg::high.workA;
  trigger();
  assert(!motor.error && p.closeCount == 3 && p.zeroCount == 1 && p.atFull && p.ramp.back() == p.work);
  assert(p.stopped - p.full == cfg::holdMs && motor.stopConfirmed);
  puts("PASS two faults, timer wrap and new range on third part");
}

void guardedHomeRecovery() {
  boot(HomeNoCan);
  assert(!homeComplete && motor.error && !p.zeroCount);
  p.test = RetryHomePermit;
  p.permit = LOW; p.part = HIGH;
  poll(1000);
  assert(!motor.error && !p.enabled && p.enables == 1);
  p.part = LOW; poll(300);
  assert(motor.error == CyberGear::PermitLost);
  assert(!homeComplete && !p.enabled && !p.zeroCount && !p.closeCount);
  p.test = Normal; p.permit = LOW; p.part = HIGH;
  poll(600); p.part = LOW; poll(300);
  assert(!motor.error && homeComplete && p.zeroCount == 1 && p.closeCount == 1);
  puts("PASS re-homing waits for a fresh trigger and respects permit");
}

void legacyStartup() {
  // Already configured: no extra STOP or writes before the original home.
  // Positive indexes are writes, negative ones reads.
  std::vector<int> sequence = {-0x7019};
  if (cfg::applyCurrentLoopOnBoot)
    for (int idx : {0x7010, 0x7011, 0x7014}) sequence.insert(sequence.end(), 3, -idx);
  sequence.insert(sequence.end(), {0x7018, -0x7018, 0x7005, 3, 0x7017, 0x7016, 4, 6});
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

void startupTuning() {
  if (!cfg::applyCurrentLoopOnBoot) {
    powerUp(Normal, HIGH, HIGH, false, 0, 7);
    assert(!motor.error && p.zeroCount == 1 && p.gainWrites == 0 &&
           p.gains[0] == 1.0f && p.gains[1] == 0.15f && p.gains[2] == 0.1f);
    for (int n : p.gainReads) assert(!n);
    puts("PASS debugger settings untouched with startup tuning disabled");
    return;
  }

  for (unsigned mask = 0; mask < 8; ++mask) {
    powerUp(Normal, LOW, HIGH, false, mask == 7 ? 1000 : 0, mask);
    const int changes = int(mask & 1) + int((mask >> 1) & 1) + int(mask >> 2);
    assert(!motor.error && homeComplete && p.zeroCount == 1 && p.enables == 1);
    assert(p.gainWrites == changes && p.stops == 1 + (changes != 0));
    if (changes) assert(fabsf(p.homeOrigin + 0.46f) < 0.0001f);
    for (unsigned row = 0; row < 3; ++row)
      assert(p.gainReads[row] == 3 + (changes ? 3 : 0) + ((mask >> row) & 1 ? 3 : 0));
    trigger();
    p.part = HIGH; poll(550);
    trigger();
    assert(!motor.error && p.starts == 2 && p.gainWrites == changes);
    assert(p.zeroCount == 1 && p.stopped - p.full == 400 && p.full - p.rampStart == 150);
    printf("PASS boot mask=%u writes=%d, two cycles without reconfiguring\n", mask, changes);
  }

  powerUp(PidSpeedNoise, HIGH, LOW, false, 0, 7);
  assert(homeComplete && !motor.error && p.gainWrites == 3 && !p.closeCount);
  puts("PASS one noisy speed reading resets idle confirmation without blocking boot");

  struct Failure { Scenario problem; CyberGear::Error reason; int writes; };
  const Failure failures[] = {
    {PidMissing, CyberGear::CanTimeout, 0}, {PidReserved, CyberGear::CanTimeout, 0},
    {PidUnstable, CyberGear::PidUnstable, 0}, {PidInvalid, CyberGear::BadFloat, 0},
    {PidRange, CyberGear::PidRange, 0}, {PidStopLost, CyberGear::StopUnconfirmed, 0},
    {PidMoving, CyberGear::PidMoving, 0}, {PidWriteLost, CyberGear::CanTimeout, 2},
    {PidWriteFault, CyberGear::MotorStatus, 1}, {PidWriteActive, CyberGear::NotReset, 1},
    {PidWrongKi, CyberGear::PidReadback, 2}, {PidChanged, CyberGear::PidReadback, 3},
    {PidLostPosition, CyberGear::CanTimeout, 3}
  };
  for (const Failure &f : failures) {
    powerUp(f.problem, LOW, LOW, false, 0, 7);
    assert(motor.error == f.reason && p.gainWrites == f.writes);
    assert(!homeComplete && !p.zeroCount && !p.enables && !p.closeCount);
    p.test = Normal;
    poll(800);  // never restart on an occupied switch
    assert(motor.error && !p.enables && !p.closeCount);
    p.part = HIGH; poll(800);
    assert(!motor.error && !homeComplete && !p.enables);
    p.part = LOW; poll(300);
    assert(!motor.error && homeComplete && p.zeroCount == 1 && p.starts == 1);
    assert(p.closeCount == 1 && p.stopped - p.full == cfg::holdMs);
    if (f.problem == PidWriteLost) assert(p.gainWrites == 3);
    printf("PASS boot case=%d after %d writes, fresh trigger verified all settings\n",
           int(f.problem), f.writes);
  }
}

void currentCommandChecks() {
  assert(cfg::low.workA == 5.4f && cfg::high.workA == 7.6f && cfg::maxCommandA == 12.0f);
  for (bool high : {false, true}) {
    boot(Normal, high);
    trigger();
    const float expected = high ? 7.6f : 5.4f;
    assert(!motor.error && p.ramp.back() == expected);
    assert(p.full - p.rampStart == 150 && p.stopped - p.full == 400);
    assert(p.holdIq.size() == 40 && p.stopped - p.full == 400);
    for (float iq : p.holdIq) assert(iq == -expected);
  }
  // Exercise both current command paths above the former cap without changing defaults.
  for (float work : {8.21f, 12.0f}) {
    boot(Normal);
    p.work = work;
    p.part = LOW;
    assert(cycle(cfg::Profile{work, cfg::holdMs}));
    assert(p.ramp.back() == work && p.holdIq.back() == -work && p.stopped - p.full == 400);
    assert(!p.enabled && !p.clamp && motor.stopConfirmed);
  }
  puts("PASS accepting custom work limits through 12 A at start, ramp and hold");
  for (float bad : {0.0f, 12.01f, std::numeric_limits<float>::quiet_NaN()}) {
    boot(Normal);
    const uint32_t beforeMove = p.canFrames;
    assert(!motor.startPosition(cfg::startRad, cfg::startSpeed, bad));
    assert(motor.error == CyberGear::MoveRange && p.canFrames == beforeMove);
    boot(Normal);
    const uint32_t beforeCurrent = p.canFrames;
    assert(!motor.setCurrent(bad));
    assert(motor.error == CyberGear::CurrentRange && p.canFrames == beforeCurrent);
  }
  puts("PASS both work limits reach HOLD, out-of-range commands blocked before CAN");
}

void currentTripChecks() {
  assert(cfg::preSpeed == 4.0f && cfg::finishSpeed == 7.0f);
  assert(cfg::preA == 2.0f && cfg::preCurrentTripA == 4.0f);
  boot(Normal);
  Sampler trace;
  trace.begin();
  trace.sample = Sample{-0.17f, 0, 0};
  // The earlier 42/52/62 ms trip and the two PHOTO-4 excursions.
  for (float iq : {-1.91f, -2.47f, -1.99f, -1.97f, -2.04f, -1.85f}) {
    trace.sample.iq = iq;
    assert(trace.checkMotion(cfg::preA, true) && !trace.highCurrent);
  }
  puts("PASS prior photo readings stay below the new pre-tightening trip");

  // These former PRE fault readings remain below the current trip setting.
  for (float iq : {-3.001f, -3.35f, -3.17f}) {
    trace.sample.iq = iq;
    assert(trace.checkMotion(cfg::preA, true) && !trace.highCurrent);
  }
  puts("PASS PRE 3.00/3.35/3.17 A readings at 2.00 A command");

  struct Limits { bool pre; float set, threshold, immediate; };
  for (const auto &a : {Limits{true, cfg::preA, 4.0f, 4.5f},
                        Limits{false, cfg::preA, 4.0f, 4.5f}, // first RAMP sample
                        Limits{false, 2.75f, 5.5f, 6.0f},
                        Limits{false, cfg::low.workA, 10.8f, 11.3f},
                        Limits{false, cfg::high.workA, 15.2f, 15.7f},
                        Limits{false, 11.25f, 22.5f, 23.0f},
                        Limits{false, 12.0f, 22.5f, 23.0f}}) {
    boot(Normal);
    Sampler poller;
    poller.begin();
    const bool pre = a.pre;
    poller.sample = Sample{-0.25f, 0, -(a.threshold + 0.01f)};
    assert(poller.checkMotion(a.set, pre) && poller.highCurrent == 1);
    assert(poller.checkMotion(a.set, pre) && poller.highCurrent == 2);
    poller.sample.iq = -a.threshold;
    assert(poller.checkMotion(a.set, pre) && !poller.highCurrent);
    poller.sample.iq = a.immediate - 0.01f;
    assert(poller.checkMotion(a.set, pre) && poller.checkMotion(a.set, pre));
    assert(!poller.checkMotion(a.set, pre) && motor.error == CyberGear::CurrentHigh);

    boot(Normal);
    Sampler spike;
    spike.begin();
    spike.sample = Sample{-0.25f, 0, -a.immediate};
    assert(!spike.checkMotion(a.set, pre) && motor.error == CyberGear::CurrentHigh);
    printf("PASS %s current set=%.2f threshold=%.2f immediate=%.2f\n",
           pre ? "PRE" : "RAMP/HOLD", a.set, a.threshold, a.immediate);
  }
}

void fastSeatChecks() {
  SeatWindow threshold;
  Sample sample{-1.0f, 0, -1.59f};
  assert(!threshold.update(sample, cfg::ignoreStartMs, true) && !threshold.count);
  sample.iq = -1.60f;
  assert(!threshold.update(sample, cfg::ignoreStartMs + cfg::sampleMs, true));
  assert(threshold.count == 1 && threshold.recent == 1);
  puts("PASS seating threshold at 1.60 A for 2.00 A pre-tightening");

  for (const float stop : {-0.191f, -1.155f}) {
    boot(Normal);
    p.seat = stop;
    trigger();
    assert(!motor.error && p.atFull);
    const uint32_t expected = stop > -1.0f ? 120 : 330;
    assert(p.rampStart - p.started == expected);
    assert(p.full - p.rampStart == 150 && p.stopped - p.full == 400);
    printf("PASS simulated contact %.3f pre=%u ms\n", stop, expected);
  }

  // Feed one window directly so these edge cases don't rely on plant timing.
  // Each case changes only the readings named in the test.
  for (int test = 0; test < 9; ++test) {
    SeatWindow w;
    sample = Sample{-1.0f, 0, -cfg::preA};
    for (uint16_t t = 10; t < 50; t += 10) {
      assert(!w.update(sample, t, true));
    }
    assert(!w.count);
    for (int i = 0; i < 8; ++i) {
      uint32_t ms = 50 + 10 * i;
      sample = Sample{-1.0f, 0, -cfg::preA};
      if (test == 0 && (i == 1 || i == 5)) sample.iq = -1.05f;
      if (test == 1 && i == 3) sample.iq = -0.3f;        // lost contact
      if (test == 2 && i == 3) sample.vel = -0.40f;      // still moving
      if (test == 3 && i == 3) sample.pos -= 0.011f;     // excessive span
      if (test == 4 && i == 7) sample.iq = -1.10f;       // latest not qualified
      if (test == 5 && i == 7) ms = 119;       // only 69 ms
      if (test == 6 && i == 3) sample.iq = cfg::preA;    // reversed current
      if (test == 7 && i == 7) sample.pos = -2.95f;      // end margin
      const bool valid = w.update(sample, ms, !(test == 8 && i == 7)); // pending overcurrent
      assert(valid == (test == 0 && i == 7));
    }
    printf("PASS fast-seat boundary case %d\n", test);
  }
}

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  startupTuning();
  legacyStartup();
  currentCommandChecks();
  currentTripChecks();
  fastSeatChecks();
  for (bool high : {false, true}) {
    for (float seat : {-0.15f, -0.75f, -1.75f, -2.8f}) normal(seat, high);
  }
  normal(-1.7f, true, MovingSpike);
  normal(-1.0f, false, StartupSpike);
  normal(-1.0f, true, SeparateSpikes);
  normal(-1.0f, false, LateSpike);
  // Align first contact with the same 220 ms sample in the noise patterns.
  normal(-1.0f, false, SeatNoise);
  normal(-1.0f, false, SeatCurrentDip);
  normal(-1.0f, true, SeatSpeedNoise);
  normal(-1.0f, false, SeatAngleNoise);
  normal(-1.0f, true, SeatMixedNoise);
  normal(-1.0f, false, LateSeat, true);
  normal(-1.0f, true, AtDeadline);
  normal(-1.0f, true, LateAngleNoise);
  normal(-1.0f, true, AlternatingLimits);
  normal(-1.0f, false, RampNoise);
  normal(-1.0f, true, FinalRampNoise);
  normal(-1.0f, false, HoldNoise);
  normal(-1.0f, true, HoldNoise);
  normal(-1.0f, true, HoldEndNoise);
  normal(-1.0f, false, DelayedLoad);
  normal(-1.2f, true, Normal, true);
  normal(-2.3f, false, SlowCan);
  normal(-1.0f, false, Drift);
  normal(-2.9f, true, Drift);
  normal(-1.0f, true, LostHold);
  normal(-1.0f, true, Slip);
  normal(-1.0f, false, LoadLost, true);
  normal(-1.0f, true, NeverBuild);
  normal(-1.9f, false, MovingRamp);  // 7 rad/s for 150 ms, just short of the endpoint
  longHoldWithMotion();

  boot(Normal);
  p.part = LOW; poll(200); p.part = HIGH; poll(700);
  assert(!p.closeCount);
  trigger();
  p.part = HIGH; poll(200); p.part = LOW; poll(600);
  assert(p.closeCount == 1);
  p.part = HIGH; poll(500); p.range = LOW; p.work = cfg::high.workA;
  trigger();
  assert(!motor.error && p.closeCount == 2 && p.atFull && p.ramp.back() == cfg::high.workA);
  puts("PASS debounce, lockout, rearm and range change");

  faultThenNext(HomeNoCan, CyberGear::CanTimeout, true);
  faultThenNext(StartStuck, CyberGear::StartTimeout);
  recoverable(NoCap, "ANGLE");
  recoverable(NearEnd, "ANGLE");
  recoverable(NearEndMoving, "ANGLE");
  recoverable(SpinOnly, "PRE_TIME", false, true);
  recoverable(Braking, "PRE_TIME");
  recoverable(WeakSeat, "PRE_TIME", true);
  recoverable(LostLateSeat, "PRE_TIME");
  recoverable(TooFewHits, "PRE_TIME");
  recoverable(MovingUnderLoad, "PRE_TIME");
  recoverable(EndDuringGrace, "ANGLE");
  recoverable(RampToEnd, "ANGLE", true);
  recoverable(HoldToEnd, "ANGLE", true);
  recoverable(HoldOvershoot, "ANGLE", true);
  faultThenNext(CanDown, CyberGear::CanTimeout);
  faultThenNext(WrongIndex, CyberGear::CanTimeout);
  faultThenNext(WrongMotor, CyberGear::CanTimeout);
  faultThenNext(ShortFrame, CyberGear::CanTimeout);
  faultThenNext(InvalidCurrent, CyberGear::BadFloat);
  faultThenNext(MotorFault, CyberGear::MotorStatus);
  faultThenNext(DriveOvercurrent, CyberGear::MotorStatus);
  faultThenNext(BadLimit, CyberGear::Readback);
  faultThenNext(DropPermit, CyberGear::PermitLost);
  faultThenNext(DropPart, CyberGear::PartChanged);
  faultThenNext(MissingStop, CyberGear::StopUnconfirmed);
  faultThenNext(TxError, CyberGear::CanTx);
  faultThenNext(HighCurrent, CyberGear::CurrentHigh);
  faultThenNext(SustainedSpike, CyberGear::CurrentHigh);
  faultThenNext(LargeSpike, CyberGear::CurrentHigh);
  faultThenNext(LateCurrent, CyberGear::CurrentHigh);
  faultThenNext(SustainedSpeed, CyberGear::PreSpeed);
  faultThenNext(RampExcess, CyberGear::CurrentHigh);
  faultThenNext(FinalRampExcess, CyberGear::CurrentHigh);
  faultThenNext(HoldExcess, CyberGear::CurrentHigh);
  faultThenNext(RampOvercurrent, CyberGear::CurrentHigh);
  faultThenNext(ReturnPermitLost, CyberGear::PermitLost);
  faultThenNext(HoldOvercurrent, CyberGear::CurrentHigh);
  faultThenNext(CanDuringHold, CyberGear::CanTimeout);
  faultThenNext(SpeedFault, CyberGear::PreSpeed);
  faultThenNext(ResetInCycle, CyberGear::NotRunning);
  faultThenNext(FaultPacket, CyberGear::MotorFault);
  faultThenNext(CanDuringRamp, CyberGear::CanTimeout);
  faultThenNext(PermitDuringRamp, CyberGear::PermitLost);
  faultThenNext(EndStopLost, CyberGear::StopUnconfirmed);
  faultThenNext(SampleGap, CyberGear::CanTimeout);
  faultThenNext(GapBetweenSamples, CyberGear::SampleGap);
  faultThenNext(FeedbackRange, CyberGear::SampleRange);
  faultThenNext(RxFailure, CyberGear::CanRx);
  faultThenNext(ReverseTravel, CyberGear::Reverse);
  faultThenNext(BusOff, CyberGear::CanBus);
  for (Scenario block : {StopFault, IdleWarning, IdleNoReply, IdleMoving, IdleLoaded, IdleNaN, BusOffline})
    blockedRecovery(block);
  consecutiveFaults();
  guardedHomeRecovery();
}
