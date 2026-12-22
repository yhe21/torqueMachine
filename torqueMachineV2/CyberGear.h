#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <mcp2515_can.h>
#include "Settings.h"

struct Sample {
  float pos, vel, iq;   // rad, rad/s, filtered signed Iq in A
};

// CyberGear manual 4.1.3-4.1.11. Only one CAN request is outstanding at a time.
class CyberGear {
 public:
  const __FlashStringHelper *error = nullptr;
  uint16_t lastIndex = 0;
  bool requirePart = true;
  bool stopConfirmed = false;

  // Only a cold boot bypasses the input switches. After an interrupted home,
  // retry only on a new part trigger, with the normal interlocks active.
  bool beginHome(float &positionRad, bool powerOn) {
    homing = true;
    requirePart = !powerOn;
    if (!powerOn) return position(positionRad);
    for (;;) {
      ready = bus.begin(CAN_1000KBPS) == CAN_OK;
      if (ready) {
        delay(6);  // Allow the two initial receive slots used by the old sketch.
        if (position(positionRad)) return true;
        if (error) return false;  // A reported drive fault is not a late power-up.
      }
      Serial.println(F("CAN init or position unavailable, retry..."));
      delay(100);
    }
  }

  bool fail(const __FlashStringHelper *reason) {
    if (!error) error = reason;
    return false;
  }

  bool permitted() {
    if (error) return false;
    if (homing && !requirePart) return true;
    if (digitalRead(cfg::permit) != LOW) return fail(F("PERMIT_LOST"));
    if (requirePart && digitalRead(cfg::part) != LOW) return fail(F("PART_CHANGED"));
    return true;
  }

  // Stop never depends on a switch, the previous error, or the last command.
  bool stop() {
    running = false;
    stopConfirmed = false;
    if (!ready) return false;
    for (uint8_t attempt = 0; attempt < 3; ++attempt) {
      uint8_t data[8] = {};
      if (exchange(Stop, data) && status == 0) {
        stopConfirmed = true;
        return !error;
      }
      delay(1);
    }
    return fail(F("STOP_UNCONFIRMED"));
  }

  // Reinitialize a failed CAN controller even if the part is still present.
  // Never send an enable or a hardware clear-fault command during recovery.
  bool retryStop() {
    if (!ready || bus.checkError() != CAN_OK) {
      ready = bus.begin(CAN_1000KBPS) == CAN_OK;
      if (!ready) return false;
    }
    return stop();
  }

  // Preserve the original failure until fresh, fault-free feedback proves idle.
  bool recoverIdle() {
    homing = false;
    requirePart = false;
    const __FlashStringHelper *original = error;
    error = nullptr;
    Sample idle;
    if (retryStop() && sample(idle) && fabsf(idle.vel) <= cfg::stillSpeed &&
        fabsf(idle.iq) <= cfg::preA && digitalRead(cfg::part) == HIGH &&
        digitalRead(cfg::permit) == LOW) {
      requirePart = true;
      return true;
    }
    error = original;
    return false;
  }

  bool endHome() {
    uint8_t data[8] = {};
    if (!legacyCommand(Stop, data)) return false;
    data[0] = 1;
    if (!legacyCommand(Zero, data)) return false;
    homing = false;
    return true;
  }

  bool position(float &pos) { return readFloat(MechPos, pos); }
  bool velocity(float &vel) { return readFloat(MechVel, vel); }

  // Only called between initial position acquisition and homing. Type 18
  // sets RAM values, so an Uno restart with the motor still powered can skip writes.
  bool configureCurrentLoop(float &homePosition) {
    float kp, ki, filter;
    if (!readSetting(CurKp, kp) || !readSetting(CurKi, ki) ||
        !readSetting(CurFiltGain, filter)) return false;
    uint8_t writes = 0;
    if (!applySetting(CurKp, kp, cfg::curKp, writes) ||
        !applySetting(CurKi, ki, cfg::curKi, writes) ||
        !applySetting(CurFiltGain, filter, cfg::curFiltGain, writes)) return false;
    if (writes) {
      // Detect a reset or a change to an earlier field during the sequence.
      if (!confirmSetting(CurKp, cfg::curKp, kp) || !confirmSetting(CurKi, cfg::curKi, ki) ||
          !confirmSetting(CurFiltGain, cfg::curFiltGain, filter)) return false;
      // The shaft may have settled since the initial probe. A missing reply
      // here must be a fault, even though the power-on probe allows retries.
      if (!position(homePosition)) return fail(F("CAN_TIMEOUT"));
    }
    Serial.print(F("PID OK writes=")); Serial.print(uint16_t(writes));
    Serial.print(F(" cur_kp=")); Serial.print(kp, 6);
    Serial.print(F(" cur_ki=")); Serial.print(ki, 6);
    Serial.print(F(" cur_filt_gain=")); Serial.println(filter, 6);
    return true;
  }

  bool sample(Sample &s) {
    if (!position(s.pos) || !readFloat(MechVel, s.vel) || !readFloat(Iqf, s.iq))
      return false;
    if (fabsf(s.vel) > 30.0f || fabsf(s.iq) > cfg::maxFeedbackA) return fail(F("SAMPLE_RANGE"));
    return permitted();
  }

  // Same setup sequence as torqueMachine.ino. In particular, write the speed
  // and position only AFTER enabling. No disabled-state LocRef readback.
  bool startPosition(float target, float speed, float amps) {
    if (!isfinite(target) || !(speed > 0 && speed <= 7.0f) ||
        !(amps > 0 && amps <= cfg::maxCommandA)) return fail(F("MOVE_RANGE"));
    uint8_t readLimit[8] = {uint8_t(LimitCur & 255), uint8_t(LimitCur >> 8)};
    uint8_t mode[8] = {uint8_t(RunMode & 255), uint8_t(RunMode >> 8), 0, 0, 1};
    uint8_t data[8] = {};
    if (!legacyFloat(LimitCur, amps) || !legacyCommand(Read, readLimit) ||
        !legacyCommand(Write, mode)) return false;
    stopConfirmed = false;
    if (!legacyCommand(Enable, data) || !legacyFloat(LimitSpd, speed) ||
        !legacyFloat(LocRef, target)) return false;
    running = !homing;
    return true;
  }

  bool setSpeed(float value) {
    if (!(value > 0 && value <= 7.0f)) return fail(F("SPEED_RANGE"));
    return writeChecked(LimitSpd, value);
  }

  bool setCurrent(float value) {
    if (!(value > 0 && value <= cfg::maxCommandA)) return fail(F("CURRENT_RANGE"));
    return writeChecked(LimitCur, value);
  }

  bool setTarget(float value) {
    if (!isfinite(value) || fabsf(value) > 12.5f) return fail(F("TARGET_RANGE"));
    return writeChecked(LocRef, value);
  }

 private:
  enum Command : uint8_t { Feedback = 2, Enable = 3, Stop = 4, Zero = 6,
                           Read = 17, Write = 18, Fault = 21 };
  enum Index : uint16_t { RunMode = 0x7005, CurKp = 0x7010, CurKi = 0x7011,
                          CurFiltGain = 0x7014, LocRef = 0x7016, LimitSpd = 0x7017,
                          LimitCur = 0x7018, MechPos = 0x7019, Iqf = 0x701A,
                          MechVel = 0x701B };
  mcp2515_can bus{cfg::canCs};
  bool ready = false;
  bool homing = false;
  bool running = false;
  uint8_t status = 0;

  static uint16_t indexOf(const uint8_t *p) {
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
  }

  static uint32_t commandId(Command cmd) {
    return (uint32_t(cmd) << 24) | (uint32_t(cfg::host) << 8) | cfg::motor;
  }

  // Legacy writes were spaced by 3 ms. Consume a reply if present, but do
  // not gate the next command on a mode/status echo. Keep explicit faults.
  bool legacyCommand(Command cmd, const uint8_t *data) {
    if (!permitted()) return false;
    lastIndex = (cmd == Read || cmd == Write) ? indexOf(data) : 0;
    if (bus.sendMsgBuf(commandId(cmd), 1, 0, 8, data) != CAN_OK) return fail(F("CAN_TX"));
    delay(3);
    uint8_t rx[8];
    if (bus.checkReceive() == CAN_MSGAVAIL) receive(rx);
    return !error;
  }

  bool legacyFloat(uint16_t index, float value) {
    uint8_t data[8] = {uint8_t(index & 255), uint8_t(index >> 8)};
    memcpy(data + 4, &value, 4);
    return legacyCommand(Write, data);
  }

  // Return 0 for unrelated traffic. Even queued frames must be checked for faults.
  uint8_t receive(uint8_t *data) {
    unsigned long id = 0;
    uint8_t len = 0;
    if (bus.readMsgBufID(&id, &len, data) != CAN_OK) {
      fail(F("CAN_RX"));
      return 0;
    }
    if (len != 8 || !bus.isExtendedFrame() || bus.isRemoteRequest()) return 0;
    const uint8_t type = (id >> 24) & 0x1F;
    const uint8_t src = uint8_t(id >> 8), dest = uint8_t(id);
    const bool motorReply = src == cfg::motor && dest == cfg::host;
    if (type == Fault && (motorReply || (src == cfg::host && dest == cfg::motor))) {
      if (data[0] || data[1] || data[2] || data[3] || data[4]) fail(F("MOTOR_FAULT"));
      return 0;
    }
    if (!motorReply) return 0;
    if (cfg::applyCurrentLoopOnBoot) {
      if (type == Read && (uint8_t(id >> 16) || data[2] || data[3])) {
        const uint16_t idx = indexOf(data);
        if (idx == CurKp || idx == CurKi || idx == CurFiltGain) return 0;
      }
    }
    if (type == Feedback) {
      status = (id >> 22) & 3;
      if ((id >> 16) & 0x3F) fail(F("MOTOR_STATUS"));
      if (running && status != 2) fail(F("NOT_RUNNING"));
      if (cfg::applyCurrentLoopOnBoot) {
        if (homing && stopConfirmed && status != 0) fail(F("NOT_RESET"));
      }
    }
    return type;
  }

  bool exchange(Command cmd, uint8_t *data) {
    const bool stopping = cmd == Stop;
    const uint16_t index = (cmd == Read || cmd == Write) ? indexOf(data) : 0;
    const bool probing = homing && !requirePart && cmd == Read && index == MechPos;
    if (!stopping) lastIndex = index;
    uint8_t rx[8];
    // Discard pre-existing responses, never matching them to a new request.
    for (uint8_t i = 0; i < 4 && bus.checkReceive() == CAN_MSGAVAIL; ++i)
      receive(rx);
    if (!stopping) {
      if (!permitted()) return false;
      if (bus.checkError() != CAN_OK || bus.checkReceive() == CAN_MSGAVAIL)
        return probing ? false : fail(F("CAN_BUS"));
    }
    const uint32_t sent = millis();
    if (bus.sendMsgBuf(commandId(cmd), 1, 0, 8, data) != CAN_OK)
      return (stopping || probing) ? false : fail(F("CAN_TX"));
    if (homing && cmd == Read) delay(3);
    while (uint32_t(millis() - sent) < cfg::replyMs) {
      if (!stopping && !permitted()) return false;
      if (bus.checkReceive() != CAN_MSGAVAIL) {
        delayMicroseconds(50);
        continue;
      }
      const uint8_t type = receive(rx);
      if (!stopping && error) return false;
      if (cmd == Read) {
        if (type != Read || indexOf(rx) != index) continue;
        memcpy(data, rx, 8);
        return true;
      }
      if (type == Feedback) return true;
    }
    return (stopping || probing) ? false : fail(F("CAN_TIMEOUT"));
  }

  bool read(uint16_t index, uint8_t *data) {
    memset(data, 0, 8);
    data[0] = index & 255;
    data[1] = index >> 8;
    return exchange(Read, data);
  }

  bool readFloat(uint16_t index, float &value) {
    uint8_t data[8];
    if (!read(index, data)) return false;
    memcpy(&value, data + 4, 4);  // Uno and CyberGear both use little-endian float32.
    return isfinite(value) || fail(F("BAD_FLOAT"));
  }

  bool verify(uint16_t index, float expected) {
    float actual;
    if (!readFloat(index, actual)) return false;
    return fabsf(actual - expected) <= 0.01f || fail(F("READBACK"));
  }

  bool writeFloat(uint16_t index, float value) {
    uint8_t data[8] = {uint8_t(index & 255), uint8_t(index >> 8)};
    memcpy(data + 4, &value, 4);
    return exchange(Write, data);
  }

  bool writeChecked(uint16_t index, float value) {
    return writeFloat(index, value) && verify(index, value);
  }

  // The ordinary motion tolerance of 0.01 is too coarse for Ki = 0.0158.
  static bool sameSetting(float a, float b) { return fabsf(a - b) <= 0.000001f; }

  bool readSetting(Index idx, float &value) {
    if (!readFloat(idx, value)) return false;
    if (idx == CurFiltGain ? (value < 0 || value > 1) : (value <= 0 || value > 200))
      return fail(F("PID_RANGE"));
    for (uint8_t i = 1; i < 3; ++i) {
      float next;
      if (!readFloat(idx, next)) return false;
      if (!sameSetting(next, value)) return fail(F("PID_UNSTABLE"));
    }
    return true;
  }

  bool confirmSetting(Index idx, float target, float &actual) {
    if (!readSetting(idx, actual)) return false;
    return sameSetting(actual, target) || fail(F("PID_READBACK"));
  }

  bool applySetting(Index idx, float actual, float target, uint8_t &writes) {
    if (sameSetting(actual, target)) return true;
    // Only require a fresh, fault-free Reset acknowledgement if writing.
    if (!writes) {
      lastIndex = 0;
      if (!stop()) return false;
    }
    // A single noisy speed sample restarts confirmation, not the whole boot.
    const uint32_t start = millis();
    uint8_t still = 0;
    while (still < 3) {
      float speed;
      if (!velocity(speed)) return false;
      if (fabsf(speed) > 30.0f) return fail(F("SAMPLE_RANGE"));
      if (fabsf(speed) <= cfg::stillSpeed) ++still;
      else still = 0;
      if (uint32_t(millis() - start) >= cfg::stopSettleMs) return fail(F("PID_MOVING"));
    }
    if (!writeFloat(idx, target)) return false;
    delay(3);
    if (!confirmSetting(idx, target, actual)) return false;
    ++writes;
    return true;
  }
};
