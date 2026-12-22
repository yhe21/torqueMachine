// CyberGear L91, Arduino Uno R3, Seeed CAN-BUS Shield V2.
// Read-only diagnostic. No homing, enable, stop, zero, fault clear or writes.
#include <Arduino.h>
#include <SPI.h>
#include <mcp2515_can.h>
#include <math.h>
#include <string.h>

namespace audit {
constexpr uint8_t chipSelect = 9, clampPin = 3;
constexpr uint8_t motorId = 1, hostId = 0;
constexpr uint8_t wanted = 3, attempts = 5;
constexpr uint16_t timeoutMs = 20;
constexpr float tolerance = 0.000001f;
constexpr uint32_t readId = (17UL << 24) | (uint32_t(hostId) << 8) | motorId;
constexpr uint32_t replyId = (17UL << 24) | (uint32_t(motorId) << 8) | hostId;
static_assert(sizeof(float) == 4, "CyberGear requires 32-bit floats");

struct Entry {
  const char *name;
  uint16_t index;       // Type 17 index, not the 0x20xx debugger table code
  float reference;      // Photo's current-value column, not manual defaults
  float maxValue;       // Reject implausible data, never clamp a reading
};

// The first five rows are the control gains. No D terms appear in the photo.
const Entry fields[] = {
  {"cur_kp",        0x7010,  0.125000f, 200},
  {"cur_ki",        0x7011,  0.015800f, 200},
  {"spd_kp",        0x701F,  1.000000f, 200},
  {"spd_ki",        0x7020,  0.002000f, 200},
  {"loc_kp",        0x701E, 30.000000f, 200},
  {"cur_filt_gain", 0x7014,  0.250000f,   1},
  {"limit_spd",     0x7017,  5.000000f,  30},
  {"limit_cur",     0x7018,  4.000000f,  27}
};
constexpr uint8_t count = sizeof(fields) / sizeof(fields[0]);
constexpr uint8_t gains = 5;

enum Result : uint8_t {
  OK, DIFFERENT, NO_REPLY, CAN_INIT, CAN_BUS, CAN_TX, CAN_RX, BAD_REPLY,
  BAD_FLOAT, OUT_OF_RANGE, UNSTABLE, TOO_FEW, ZERO_CHECK
};
struct Reading {
  Result result;
  float value;
  uint8_t valid;
};

class Checker {
  mcp2515_can bus{chipSelect};
  Reading last[count] = {};
  uint16_t sequence = 0;

  Result request(const Entry &field, float &value) {
    // Do not attribute a queued response to this request.
    uint8_t rx[8], len = 0;
    unsigned long id = 0;
    for (uint8_t n = 0; n < 4 && bus.checkReceive() == CAN_MSGAVAIL; ++n)
      if (bus.readMsgBufID(&id, &len, rx) != CAN_OK) return CAN_RX;
    if (bus.checkError() != CAN_OK || bus.checkReceive() == CAN_MSGAVAIL) return CAN_BUS;

    // The only transmit site: allow-listed parameter read, eight bytes, no RTR.
    const uint8_t tx[8] = {uint8_t(field.index), uint8_t(field.index >> 8)};
    if (bus.sendMsgBuf(readId, 1, 0, 8, tx) != CAN_OK) return CAN_TX;
    const uint32_t start = millis();
    Result missing = NO_REPLY;
    while (uint32_t(millis() - start) < timeoutMs) {
      if (bus.checkReceive() != CAN_MSGAVAIL) {
        delayMicroseconds(100);
        continue;
      }
      if (bus.readMsgBufID(&id, &len, rx) != CAN_OK) return CAN_RX;
      if (!bus.isExtendedFrame() || bus.isRemoteRequest()) continue;
      if (id != replyId) continue;
      if (len != 8 || rx[0] != tx[0] || rx[1] != tx[1] || rx[2] || rx[3]) {
        missing = BAD_REPLY;
        continue;
      }
      memcpy(&value, rx + 4, sizeof(value));  // Uno and CyberGear: little endian
      if (!isfinite(value)) return BAD_FLOAT;
      if (value < 0 || value > field.maxValue) return OUT_OF_RANGE;
      return OK;
    }
    return missing;
  }

  Reading measure(const Entry &field) {
    Reading r = {NO_REPLY, 0, 0};
    for (uint8_t i = 0; i < attempts && r.valid < wanted; ++i) {
      float value;
      const Result result = request(field, value);
      delay(5);
      if (result == BAD_FLOAT || result == OUT_OF_RANGE) {
        r.result = result;
        return r;
      }
      if (result != OK) {
        r.result = result;
        continue;
      }
      if (r.valid && fabsf(value - r.value) > tolerance) {
        r.result = UNSTABLE;
        return r;
      }
      r.value = value;
      ++r.valid;
    }
    if (r.valid == wanted) {
      // Some firmware revisions do not expose the last three gains. Do not
      // recommend writing on the strength of an all-zero reply.
      if (r.value <= tolerance) r.result = ZERO_CHECK;
      else r.result = fabsf(r.value - field.reference) <= tolerance ? OK : DIFFERENT;
    } else if (r.valid) r.result = TOO_FEW;
    return r;
  }

  static void printResult(Result result) {
    switch (result) {
      case OK:           Serial.print(F("MATCH")); break;
      case DIFFERENT:    Serial.print(F("DIFF")); break;
      case NO_REPLY:     Serial.print(F("NO_REPLY")); break;
      case CAN_INIT:     Serial.print(F("CAN_INIT")); break;
      case CAN_BUS:      Serial.print(F("CAN_BUS")); break;
      case CAN_TX:       Serial.print(F("CAN_TX")); break;
      case CAN_RX:       Serial.print(F("CAN_RX")); break;
      case BAD_REPLY:    Serial.print(F("BAD_REPLY")); break;
      case BAD_FLOAT:    Serial.print(F("BAD_FLOAT")); break;
      case OUT_OF_RANGE: Serial.print(F("RANGE?")); break;
      case UNSTABLE:     Serial.print(F("UNSTABLE")); break;
      case TOO_FEW:      Serial.print(F("TOO_FEW")); break;
      case ZERO_CHECK:   Serial.print(F("ZERO?")); break;
    }
  }

  static void number(float value) {
    if (value >= 0) Serial.print(' ');
    const float magnitude = fabsf(value);
    if (magnitude < 100) Serial.print(' ');
    if (magnitude < 10) Serial.print(' ');
    Serial.print(value, 6);
  }

  void totals(uint8_t first, uint8_t end) const {
    uint8_t same = 0, diff = 0;
    for (uint8_t i = first; i < end; ++i) {
      same += last[i].result == OK;
      diff += last[i].result == DIFFERENT;
    }
    Serial.print(F(" match=")); Serial.print(uint16_t(same));
    Serial.print(F(" diff=")); Serial.print(uint16_t(diff));
    Serial.print(F(" check=")); Serial.print(uint16_t(end - first - same - diff));
  }

 public:
  void scan() {
    ++sequence;
    const bool ready = bus.begin(CAN_1000KBPS) == CAN_OK;
    for (uint8_t i = 0; i < count; ++i) {
      if (ready) last[i] = measure(fields[i]);
      else last[i] = Reading{CAN_INIT, 0, 0};
    }
    print();
  }

  void print() const {
    Serial.print(F("=== CG-CHECK #")); Serial.print(sequence);
    Serial.print(F(" READ ONLY   motor=")); Serial.print(uint16_t(motorId));
    Serial.println(F("   1Mbps   3 reads"));
    Serial.println(F("Name           CAN          Photo        Motor       M-Photo  Result"));
    for (uint8_t i = 0; i < count; ++i) {
      const Entry &e = fields[i];
      const Reading &r = last[i];
      Serial.print(e.name);
      for (size_t pad = strlen(e.name); pad < 15; ++pad) Serial.print(' ');
      Serial.print(F("0x")); Serial.print(e.index, HEX);
      Serial.print(' '); number(e.reference);
      if (r.valid == wanted) {
        Serial.print(F("  ")); number(r.value);
        if (r.result == ZERO_CHECK) Serial.print(F("            -"));
        else {
          Serial.print(F("  "));
          number(r.result == OK ? 0.0f : r.value - e.reference);
        }
      } else Serial.print(F("            -            -"));
      Serial.print(F("  ")); printResult(r.result); Serial.println();
    }
    Serial.print(F("PID (5):")); totals(0, gains); Serial.println();
    Serial.print(F("ALL (8):")); totals(0, count); Serial.println();
    Serial.println(F("GUI only (photo): spd_filt_gain=0.100000   GearRatio=7.750000"));
    Serial.println(F("GUI only (photo): Tq_caliType=1            overTempTime=20000"));
    Serial.println(F("R = read motor again    P = print last scan    No writes"));
  }
};
}  // namespace audit

audit::Checker checker;

void setup() {
  // D3 is active high on the cap machine. Do not energize the solenoid.
  digitalWrite(audit::clampPin, LOW);
  pinMode(audit::clampPin, OUTPUT);
  Serial.begin(115200);
  delay(1200);
  checker.scan();
}

void loop() {
  if (!Serial.available()) return;
  const int key = Serial.read();
  if (key == 'r' || key == 'R') checker.scan();
  else if (key == 'p' || key == 'P') checker.print();
}
