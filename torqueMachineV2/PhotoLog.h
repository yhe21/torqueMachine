#pragma once

#include <Arduino.h>
#include "CyberGear.h"

struct Report {
  float workA, seatRad, peakA, holdMinA, holdMaxA;
  uint32_t preMs, rampMs, holdMs, cycleMs;
  uint16_t firstHitMs;
  uint16_t eligibleSamples, loadedSamples, slowSamples;
  uint8_t seatBest, fastHits;
  bool extended;
  const __FlashStringHelper *endedBy;
};

// Only complete samples already read by the control loop are logged. Keep
// fixed-size buffers in SRAM. No CAN transactions, I/O or allocation in add().
class PhotoLog {
  struct Row {
    uint16_t ms;                  // elapsed within this phase
    int16_t pos, vel, iq, limit;  // mrad, mrad/s, 0.01 A, 0.01 A
    char note;
  };

  template<uint8_t N> struct History {
    Row rows[N];
    uint8_t head = 0, count = 0;
    bool wrapped = false;
    void clear() { head = count = 0; wrapped = false; }
    void push(const Row &row) {
      rows[head] = row;
      head = (head + 1) % N;
      if (count < N) ++count;
      else wrapped = true;
    }
    Row &at(uint8_t i) { return rows[(head + N - count + i) % N]; }
  };

  History<12> pre;     // last 12, including a sample that causes a trip
  History<16> peaks;   // largest absolute measured Iq in each 100 ms of PRE
  History<18> ramp;
  History<32> hold;
  uint16_t id = 0, bucket = 0;
  uint16_t holdCount = 0, nearLimit = 0;
  int32_t sumIq = 0;
  int16_t startPos = 0;
  bool haveStart = false, pending = false, finished = false;
  const __FlashStringHelper *failedStage = nullptr, *failure = nullptr;

  static int16_t scaled(float v, float scale) {
    const float n = v * scale;
    if (n > 32767) return 32767;
    if (n < -32767) return -32767;
    return int16_t(n < 0 ? n - 0.5f : n + 0.5f);
  }

  // Right-align signed fixed-point fields so a phone photo can be read by column.
  static void number(int32_t value, uint8_t decimals, uint8_t width) {
    char buf[15];
    uint8_t i = sizeof(buf) - 1;
    buf[i] = 0;
    uint32_t magnitude = value < 0 ? -value : value;
    uint8_t digits = 0;
    do {
      if (decimals && digits == decimals) buf[--i] = '.';
      buf[--i] = char('0' + magnitude % 10);
      magnitude /= 10;
      ++digits;
    } while (magnitude || digits <= decimals);
    if (value < 0) buf[--i] = '-';
    while (i && sizeof(buf) - 1 - i < width) buf[--i] = ' ';
    Serial.print(buf + i);
  }

  static void line(char stage, const Row &r) {
    Serial.print(stage);
    number(r.ms, 0, 5);
    number(r.pos, 3, 8);
    number(r.vel, 3, 8);
    number(r.iq, 2, 7);
    number(r.limit, 2, 6);
    Serial.print(' '); Serial.print(r.note); Serial.println();
  }

  template<uint8_t N>
  static void display(char stage, History<N> &data, uint8_t wanted) {
    const uint8_t n = data.count < wanted ? data.count : wanted;
    // Evenly select real measurements including both ends, never interpolate.
    for (uint8_t i = 0; i < n; ++i) {
      const uint8_t index = n == 1 ? 0 : i * (data.count - 1) / (n - 1);
      line(stage, data.at(index));
    }
  }

  void printPage(char key, const Report &r) {
    Serial.print(F("=== #")); Serial.print(id); Serial.print(' ');
    if (failure) {
      Serial.print(failedStage); Serial.print(' '); Serial.print(failure);
    } else if (r.endedBy) {
      Serial.print(F("END ")); Serial.print(r.endedBy);
    } else {
      Serial.print(F("TIMED"));
    }
    Serial.print(F("  set=")); number(scaled(r.workA, 100), 2, 0);
    Serial.print(F("A  page=")); Serial.print(key); Serial.println();
    Serial.print(F("P/R/H ms ")); Serial.print(r.preMs); Serial.print('/');
    Serial.print(r.rampMs); Serial.print('/'); Serial.print(r.holdMs);
    Serial.print(r.fastHits ? F("  seat F") : F("  seat N"));
    Serial.print(uint16_t(r.fastHits ? r.fastHits : r.seatBest));
    Serial.print('/'); Serial.print(uint16_t(r.fastHits ? cfg::fastSeatSamples : cfg::seatWindowSamples));
    Serial.print(F("  peak ")); number(scaled(r.peakA, 100), 2, 0); Serial.println();
    if (r.cycleMs) {
      Serial.print(F("cycle_ms=")); Serial.print(r.cycleMs);
      Serial.print(F(" first_hit_ms=")); Serial.print(r.firstHitMs); Serial.println();
    }
    Serial.print(F("start "));
    if (haveStart) number(startPos, 3, 0); else Serial.print('-');
    Serial.print(F("  seat "));
    if (ramp.count || r.seatRad != 0) number(scaled(r.seatRad, 1000), 3, 0);
    else Serial.print('-');
    if (hold.count) {
      Serial.print(F("  H Iq "));
      number(scaled(-r.holdMaxA, 100), 2, 0); Serial.print('/');
      number(scaled(-r.holdMinA, 100), 2, 0);
    }
    Serial.println();
    if (holdCount) {
      Serial.print(F("H avg ")); number(sumIq / holdCount, 2, 0);
      Serial.print(F("  >=90% ")); Serial.print(nearLimit); Serial.print('/'); Serial.print(holdCount);
      Serial.print(F("  dRad "));
      number(int32_t(hold.at(hold.count - 1).pos) - scaled(r.seatRad, 1000), 3, 0);
      Serial.println();
    } else if (r.eligibleSamples) {
      Serial.print(F("P n=")); Serial.print(r.eligibleSamples);
      Serial.print(F(" load=")); Serial.print(r.loadedSamples);
      Serial.print(F(" slow=")); Serial.print(r.slowSamples);
      Serial.print(F(" grace=")); Serial.print(uint16_t(r.extended)); Serial.println();
    }
    Serial.println(F("S   ms     rad   rad/s    IqA  LimA Q"));
    if (key == '1') display('P', pre, 12);
    else if (key == '2') display('R', ramp, 18);
    else if (key == '3') display('H', hold, 12);
    else if (key == '4') display('P', peaks, 16);
    else if (key == '5') display('H', hold, 32);
    else if (failure && hold.count) {
      for (uint8_t i = hold.count > 12 ? hold.count - 12 : 0; i < hold.count; ++i)
        line('H', hold.at(i));
    } else if (failure && ramp.count) display('R', ramp, 18);
    else if (!ramp.count) display('P', pre, 12);
    else {
      display('P', pre, 3);
      display('R', ramp, 4);
      display('H', hold, 5);
    }
    if ((key == '1' && !pre.count) || (key == '2' && !ramp.count) ||
        ((key == '3' || key == '5') && !hold.count) || (key == '4' && !peaks.count) ||
        (key == '0' && !pre.count)) Serial.println(F("(no valid samples)"));
    if (ramp.wrapped || hold.wrapped || peaks.wrapped)
      Serial.println(F("Buffer full: newest rows retained"));
    Serial.print(F("=== #")); Serial.print(id);
    Serial.println(F(" 0:auto 1:P 2:R 3:H 4:Ppk 5:H-all"));
  }

 public:
  void begin() {
    ++id;
    pre.clear(); peaks.clear(); ramp.clear(); hold.clear();
    holdCount = nearLimit = 0;
    sumIq = 0;
    haveStart = pending = finished = false;
    failure = failedStage = nullptr;
  }

  void beforeClamp(float pos) {
    startPos = scaled(pos, 1000);
    haveStart = true;
  }

  void add(char stage, uint32_t ms, const Sample &s, float limit, char note) {
    const Row row = {uint16_t(ms > 65535 ? 65535 : ms),
                     scaled(s.pos, 1000), scaled(s.vel, 1000),
                     scaled(s.iq, 100), scaled(limit, 100), note};
    if (stage == 'P') {
      pre.push(row);
      const uint16_t bin = row.ms ? (row.ms - 1) / 100 : 0;
      if (!peaks.count || bin != bucket) {
        bucket = bin;
        peaks.push(row);
      } else {
        Row &peak = peaks.at(peaks.count - 1);
        if (abs(row.iq) > abs(peak.iq)) peak = row;
      }
    } else if (stage == 'R') ramp.push(row);
    else {
      hold.push(row);
      ++holdCount;
      sumIq += row.iq;
      // Diagnostic only: reaching 90% is not a torque or pass criterion.
      if (-s.iq >= 0.90f * limit) ++nearLimit;
    }
  }

  void finish(const __FlashStringHelper *phase, const __FlashStringHelper *error) {
    failedStage = phase;
    failure = error;  // survives automatic fault recovery
    finished = pending = true;
  }

  // The caller runs this only outside cycle() and only with STOP confirmed.
  // All serial commands are read-only and replay the most recent cycle.
  void service(const Report &r) {
    if (pending) {
      pending = false;
      printPage('0', r);
    } else if (Serial.available() > 0) {
      const int c = Serial.read();
      if (c >= '0' && c <= '5') {
        if (finished) printPage(char(c), r);
        else Serial.println(F("No completed cycle"));
      }
    }
  }
};
