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

// The Uno stores a cycle in SRAM and prints it only after STOP confirmation.
// Values use the same fixed-point resolution as the PHOTO-2 serial display.
class PhotoLog {
  struct Row {
    uint16_t ms;
    int16_t pos, vel, iq, limit;  // mrad, mrad/s, 0.01 A, 0.01 A
    char note;
  };

  // Normal rows take 4 or 5 bytes, plus two bytes for the changing ramp
  // limit. Default budget: 160 pre, 18 ramp and 32 hold, with room to spare.
  static constexpr uint16_t capacity = 1104;
  static constexpr uint8_t linesPerPage = 24;
  uint8_t data[capacity];
  uint16_t used = 0, stored = 0, total = 0;
  uint16_t preCount = 0, rampCount = 0, holdCount = 0;
  uint16_t id = 0, nearLimit = 0;
  int32_t sumIq = 0;
  int16_t startPos = 0, lastHoldPos = 0;
  bool haveStart = false, pending = false, finished = false;
  const __FlashStringHelper *failedStage = nullptr, *failure = nullptr;

  struct Cursor {
    uint16_t offset = 0, ms = 0;
    int16_t pos = 0;
    char stage = 0;
  };
  Cursor writer, reader;
  uint8_t columns = 3;
  uint16_t index = 0, stopAt = 0;
  bool printing = false;

  static int16_t scaled(float v, float scale) {
    const float n = v * scale;
    if (n > 32767) return 32767;
    if (n < -32767) return -32767;
    return int16_t(n < 0 ? n - 0.5f : n + 0.5f);
  }

  // P has eight possible flags. R/H use '.' in place of 'T'.
  static char mark(uint8_t i) { return "TEVL+CS!"[i]; }
  static uint8_t code(char note) {
    // A switch over sparse ASCII codes creates a large SRAM lookup table on AVR.
    for (uint8_t i = 1; i < 8; ++i) if (mark(i) == note) return i;
    return 0;
  }

  void put16(uint16_t v) {
    data[used++] = uint8_t(v);
    data[used++] = uint8_t(v >> 8);
  }
  uint16_t get16() {
    const uint16_t lo = data[reader.offset++];
    return lo | (uint16_t(data[reader.offset++]) << 8);
  }

  // Header: 3 bits for the flag, 5 for the time delta and encoding.
  // 0..4: dt 8..12 ms, short velocity and Iq. 5..30: dt 0..25 ms,
  // 14-bit velocity + 10-bit Iq in P, 13 + 11 in R/H. 31: full-width escape.
  // Never wrap around or discard an older sample silently.
  void store(char stage, const Row &r) {
    ++total;
    if (stored + 1 != total) return;  // after overflow retain a contiguous prefix
    const uint16_t dt = writer.stage == stage ? uint16_t(r.ms - writer.ms) : r.ms;
    const int32_t dx = int32_t(r.pos) - writer.pos;
    const bool delta = dx >= -128 && dx <= 127;
    const bool small = delta && dt >= 8 && dt <= 12 &&
                       r.vel >= -128 && r.vel <= 127 && r.iq >= -255 && r.iq <= 0;
    const bool regular = delta && dt <= 25 && (stage == 'P'
        ? (r.vel >= -8192 && r.vel < 8192 && r.iq >= -512 && r.iq < 512)
        : (r.vel >= -5120 && r.vel < 3072 && r.iq >= -1024 && r.iq < 1024));
    const uint8_t bytes = (small ? 4 : regular ? 5 : 9) + (stage == 'R' ? 2 : 0);
    if (used + bytes > capacity) return;
    const uint8_t token = uint8_t(small ? dt - 8 : regular ? dt + 5 : 31);
    data[used++] = uint8_t((token << 3) | code(r.note));
    if (small || regular) {
      data[used++] = uint8_t(dx + 128);
      if (small) {
        data[used++] = uint8_t(r.vel + 128);
        data[used++] = uint8_t(-r.iq);
      } else {
        const uint32_t pair = stage == 'P'
            ? (uint32_t(r.vel + 8192) << 10) | uint16_t(r.iq + 512)
            : (uint32_t(r.vel + 5120) << 11) | uint16_t(r.iq + 1024);
        put16(uint16_t(pair));
        data[used++] = uint8_t(pair >> 16);
      }
    } else {
      put16(r.ms); put16(uint16_t(r.pos)); put16(uint16_t(r.vel)); put16(uint16_t(r.iq));
    }
    if (stage == 'R') put16(uint16_t(r.limit));
    writer.stage = stage;
    writer.ms = r.ms;
    writer.pos = r.pos;
    ++stored;
  }

  char readRow(Row &r, const Report &report) {
    const char stage = index < preCount ? 'P' : index < preCount + rampCount ? 'R' : 'H';
    const uint8_t header = data[reader.offset++];
    const uint8_t token = header >> 3;
    r.note = mark(header & 7);
    if (stage != 'P' && r.note == 'T') r.note = '.';
    if (reader.stage != stage) reader.ms = 0;
    if (token == 31) {
      r.ms = get16(); r.pos = int16_t(get16()); r.vel = int16_t(get16()); r.iq = int16_t(get16());
    } else {
      r.pos = int16_t(reader.pos + (int16_t(data[reader.offset++]) - 128));
      if (token < 5) {
        r.ms = reader.ms + token + 8;
        r.vel = int16_t(data[reader.offset++]) - 128;
        r.iq = -int16_t(data[reader.offset++]);
      } else {
        r.ms = reader.ms + token - 5;
        uint32_t pair = get16();
        pair |= uint32_t(data[reader.offset++]) << 16;
        r.vel = stage == 'P' ? int16_t(pair >> 10) - 8192 : int16_t(pair >> 11) - 5120;
        r.iq = stage == 'P' ? int16_t(pair & 1023) - 512 : int16_t(pair & 2047) - 1024;
      }
    }
    r.limit = stage == 'R' ? int16_t(get16()) :
              scaled(stage == 'P' ? cfg::preA : report.workA, 100);
    reader.stage = stage;
    reader.pos = r.pos;
    reader.ms = r.ms;
    ++index;
    return stage;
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

  static void cell(char stage, const Row &r) {
    Serial.print(stage);
    number(r.ms, 0, 4);
    Serial.print(' '); number(r.pos, 3, 6);
    Serial.print(' '); number(r.vel, 3, 6);
    Serial.print(' '); number(r.iq, 2, 5);
    Serial.print(' '); number(r.limit, 2, 4);
    Serial.print(' '); Serial.print(r.note);
  }

  uint16_t perPage() const { return uint16_t(columns * linesPerPage); }
  uint16_t pages() const { return stored ? uint16_t((stored + perPage() - 1) / perPage()) : 1; }

  void header(const Report &r) const {
    Serial.print(F("=== #")); Serial.print(id); Serial.print(' ');
    if (failure) {
      Serial.print(failedStage); Serial.print(' '); Serial.print(failure);
    } else if (r.endedBy) {
      Serial.print(F("END ")); Serial.print(r.endedBy);
    } else {
      Serial.print(F("TIMED"));
    }
    Serial.print(F(" set=")); number(scaled(r.workA, 100), 2, 0);
    Serial.print(F("A page=")); Serial.print(uint16_t(index / perPage() + 1));
    Serial.print('/'); Serial.print(pages());
    Serial.print(F(" samples=")); Serial.print(uint16_t(stored ? index + 1 : 0));
    Serial.print('-');
    const uint16_t last = index + perPage();
    Serial.print(last < stored ? last : stored); Serial.print('/'); Serial.print(total);
    if (stored != total) Serial.print(F(" INCOMPLETE"));
    Serial.println();
    Serial.print(F("P/R/H ms ")); Serial.print(r.preMs); Serial.print('/');
    Serial.print(r.rampMs); Serial.print('/'); Serial.print(r.holdMs);
    Serial.print(r.fastHits ? F("  seat F") : F("  seat N"));
    Serial.print(uint16_t(r.fastHits ? r.fastHits : r.seatBest));
    Serial.print('/'); Serial.print(uint16_t(r.fastHits ? cfg::fastSeatSamples : cfg::seatWindowSamples));
    Serial.print(F("  peak ")); number(scaled(r.peakA, 100), 2, 0);
    if (r.cycleMs) {
      if (columns == 2) Serial.println();
      Serial.print(F("  cycle_ms=")); Serial.print(r.cycleMs);
      Serial.print(F(" first_hit_ms=")); Serial.print(r.firstHitMs);
    }
    Serial.println();
    Serial.print(F("start "));
    if (haveStart) number(startPos, 3, 0); else Serial.print('-');
    Serial.print(F("  seat "));
    if (rampCount || r.seatRad != 0) number(scaled(r.seatRad, 1000), 3, 0);
    else Serial.print('-');
    if (holdCount) {
      Serial.print(F("  H Iq ")); number(scaled(-r.holdMaxA, 100), 2, 0);
      Serial.print('/'); number(scaled(-r.holdMinA, 100), 2, 0);
      if (columns == 2) Serial.println();
      Serial.print(F("  H avg ")); number(sumIq / holdCount, 2, 0);
      Serial.print(F("  >=90% ")); Serial.print(nearLimit); Serial.print('/'); Serial.print(holdCount);
      Serial.print(F("  dRad ")); number(int32_t(lastHoldPos) - scaled(r.seatRad, 1000), 3, 0);
    } else if (r.eligibleSamples) {
      Serial.print(F("  P n=")); Serial.print(r.eligibleSamples);
      Serial.print(F(" load=")); Serial.print(r.loadedSamples);
      Serial.print(F(" slow=")); Serial.print(r.slowSamples);
      Serial.print(F(" grace=")); Serial.print(uint16_t(r.extended));
    }
    Serial.println();
    for (uint8_t i = 0; i < columns; ++i) {
      if (i) Serial.print(F(" | "));
      Serial.print(F("S  ms    rad  rad/s   IqA LimA Q"));
    }
    Serial.println();
  }

  void startPrint(uint8_t page, const Report &r) {
    if (page > pages()) { Serial.println(F("No such page")); return; }
    reader = Cursor{};
    reader.pos = startPos;
    index = 0;
    const uint16_t skip = page ? uint16_t((page - 1) * perPage()) : 0;
    Row unused;
    while (index < skip) readRow(unused, r);
    stopAt = page && skip + perPage() < stored ? uint16_t(skip + perPage()) : stored;
    printing = true;
  }

  // Each burst is a header or a complete line, so switches and fault recovery
  // can be polled between lines instead of blocking for an entire long trace.
  void printNext(const Report &r) {
    if (index % perPage() == 0) header(r);
    if (!stored) Serial.println(F("(no valid samples)"));
    for (uint8_t i = 0; i < columns && index < stopAt; ++i) {
      if (i) Serial.print(F(" | "));
      Row row;
      const char stage = readRow(row, r);
      cell(stage, row);
    }
    if (stored) Serial.println();
    if (index == stopAt || index % perPage() == 0) {
      Serial.print(F("=== #")); Serial.print(id);
      Serial.print(F(" P/R/H n=")); Serial.print(preCount); Serial.print('/');
      Serial.print(rampCount); Serial.print('/'); Serial.print(holdCount);
      Serial.print(stored == total ? F(" 0:all 1-6:page W:3 N:2") : F(" INCOMPLETE saved="));
      if (stored != total) Serial.print(stored);
      Serial.println();
    }
    if (index == stopAt) printing = false;
  }

 public:
  void begin() {
    ++id;
    used = stored = total = preCount = rampCount = holdCount = nearLimit = 0;
    sumIq = 0;
    startPos = lastHoldPos = 0;
    writer = Cursor{};
    haveStart = pending = finished = printing = false;
    failure = failedStage = nullptr;
  }

  void beforeClamp(float pos) {
    startPos = writer.pos = scaled(pos, 1000);
    haveStart = true;
  }

  void add(char stage, uint32_t ms, const Sample &s, float limit, char note) {
    const Row row = {uint16_t(ms > 65535 ? 65535 : ms),
                     scaled(s.pos, 1000), scaled(s.vel, 1000),
                     scaled(s.iq, 100), scaled(limit, 100), note};
    store(stage, row);
    if (stage == 'P') ++preCount;
    else if (stage == 'R') ++rampCount;
    else {
      ++holdCount;
      lastHoldPos = row.pos;
      sumIq += row.iq;
      if (-s.iq >= 0.90f * limit) ++nearLimit;
    }
  }

  void finish(const __FlashStringHelper *phase, const __FlashStringHelper *error) {
    failedStage = phase;
    failure = error;
    finished = pending = true;
  }

  // No commands start motion. Zero replays every page; 1..6 replay one page.
  void service(const Report &r) {
    if (pending) {
      pending = false;
      startPrint(0, r);
    } else if (!printing && Serial.available() > 0) {
      const int key = Serial.read();
      if (!finished) return;
      if (key >= '0' && key <= '6') startPrint(uint8_t(key - '0'), r);
      else if (key == 'n' || key == 'N' || key == 'w' || key == 'W') {
        columns = (key == 'n' || key == 'N') ? 2 : 3;
        startPrint(0, r);
      }
    }
    while (printing && Serial.availableForWrite() >= 40) printNext(r);
  }
};
