// Host simulation of the standalone diagnostic. Never opens a physical port.
#include <cassert>
#include <limits>
#include <cstdio>
#include "../CyberGearParamCheck/CyberGearParamCheck.ino"

SerialLog Serial;
namespace {
enum Mode {
  Photo, OtherGains, WrongId, WrongHost, WrongType, WrongIndex, Reserved,
  Short, DropOne, Partial, Missing, BadNumber, TooLarge, AllZero, Flapping,
  InitError, BusError, SendError, RxError, EchoThenReply, OldFirmware
};
Mode mode;
uint32_t ticks;
unsigned transmissions, calls[8], outputWrites;
int queued;
unsigned long frameId;
uint8_t reply[8];
const uint16_t indices[] = {0x7010,0x7011,0x701F,0x7020,0x701E,0x7014,0x7017,0x7018};
const float photo[] = {0.125f,0.0158f,1.0f,0.002f,30.0f,0.25f,5.0f,4.0f};
}

uint32_t millis() { return ticks; }
void delay(uint32_t ms) { ticks += ms; }
void delayMicroseconds(uint16_t) { ++ticks; }
void pinMode(int pin,int value) { assert(pin==3 && value==OUTPUT); }
void digitalWrite(int pin,int value) { assert(pin==3 && value==LOW); ++outputWrites; }
int digitalRead(int) { assert(false); return HIGH; }

int mcp2515_can::begin(int speed) {
  assert(speed==CAN_1000KBPS);
  return mode==InitError ? 1 : CAN_OK;
}
int mcp2515_can::checkReceive() { return queued ? CAN_MSGAVAIL : 0; }
int mcp2515_can::checkError() { return mode==BusError ? 1 : CAN_OK; }
int mcp2515_can::sendMsgBuf(unsigned long id,uint8_t ext,uint8_t rtr,uint8_t len,
                           const uint8_t *data) {
  // A single unexpected command (including STOP/enable/write) fails the test.
  assert(id==0x11000001UL && ext==1 && !rtr && len==8);
  for (int i=2; i<8; ++i) assert(data[i]==0);
  unsigned row=0;
  while (row<8 && indices[row] != (data[0] | (data[1]<<8))) ++row;
  assert(row<8 && !queued);
  ++transmissions;
  const unsigned n=++calls[row];
  if (mode==SendError) return 7;
  if (mode==Missing || (mode==DropOne && n==1) || (mode==Partial && n>2) ||
      (mode==OldFirmware && row>=2 && row<=4)) return CAN_OK;
  frameId=0x11000100UL;
  memcpy(reply,data,8);
  float value=photo[row];
  switch(mode) {
    case OtherGains:
      if (row==2) value=2.0f;
      if (row==5) value=0.1f;
      if (row==6) value=1.0f;
      break;
    case WrongId: frameId=0x11000200UL; break;
    case WrongHost: frameId=0x11000102UL; break;
    case WrongType: frameId=0x02000100UL; break;
    case WrongIndex: reply[0]=0x19; break;
    case Reserved: reply[3]=1; break;
    case BadNumber: value=std::numeric_limits<float>::quiet_NaN(); break;
    case TooLarge: value=400.0f; break;
    case AllZero: value=0; break;
    case Flapping: if (n==2) value += 0.0003f; break;
    default: break;
  }
  memcpy(reply+4,&value,4);
  queued=mode==EchoThenReply ? 2 : 1;
  return CAN_OK;
}
int mcp2515_can::readMsgBufID(unsigned long *id,uint8_t *len,uint8_t *buf) {
  assert(queued);
  *id=queued--==2 ? 0x11000001UL : frameId;
  *len=mode==Short ? 4 : 8;
  memcpy(buf,reply,8);
  return mode==RxError ? 1 : CAN_OK;
}

static void run(Mode test, const char *expected, const char *totals) {
  mode=test;
  memset(calls,0,sizeof(calls));
  transmissions=0;
  queued=0;
  Serial.text.clear();
  Serial.input="R\r\n";
  while(Serial.available()) loop();
  assert(Serial.text.find(expected)!=std::string::npos);
  assert(Serial.text.find(totals)!=std::string::npos);
  assert(transmissions<=40 && queued==0 && outputWrites==1);
  printf("PASS %-12s %s\n",expected,totals);
}

int main() {
  mode=Photo;
  setup();
  assert(transmissions==24 && outputWrites==1);
  for (unsigned i=0;i<8;++i) assert(calls[i]==3);
  assert(Serial.text.find("PID (5): match=5 diff=0 check=0")!=std::string::npos);
  assert(Serial.text.find("ALL (8): match=8 diff=0 check=0")!=std::string::npos);
  assert(Serial.text.find("spd_filt_gain=0.100000")!=std::string::npos);
  assert(Serial.text.find("0x701F")!=std::string::npos);
  const auto first=Serial.text;
  Serial.text.clear();
  Serial.input="p\n!?";
  while(Serial.available()) loop();
  assert(Serial.text==first && transmissions==24);
  puts("PASS automatic read and local reprint");
  run(OtherGains,"PID (5): match=4 diff=1 check=0","ALL (8): match=5 diff=3 check=0");
  puts(Serial.text.c_str());
  run(OldFirmware,"NO_REPLY","ALL (8): match=5 diff=0 check=3");
  run(DropOne,"MATCH","ALL (8): match=8 diff=0 check=0");
  assert(transmissions==32);
  run(EchoThenReply,"MATCH","ALL (8): match=8 diff=0 check=0");
  const char *unknown="ALL (8): match=0 diff=0 check=8";
  run(WrongId,"NO_REPLY",unknown);
  run(WrongHost,"NO_REPLY",unknown);
  run(WrongType,"NO_REPLY",unknown);
  run(WrongIndex,"BAD_REPLY",unknown);
  run(Short,"BAD_REPLY",unknown);
  run(Reserved,"BAD_REPLY",unknown);
  run(Partial,"TOO_FEW",unknown);
  run(AllZero,"ZERO?",unknown);
  run(BadNumber,"BAD_FLOAT",unknown);
  run(TooLarge,"RANGE?",unknown);
  run(Flapping,"UNSTABLE",unknown);
  run(InitError,"CAN_INIT",unknown);
  run(BusError,"CAN_BUS",unknown);
  run(SendError,"CAN_TX",unknown);
  run(RxError,"CAN_RX",unknown);
  ticks=UINT32_MAX - 10;
  run(Missing,"NO_REPLY",unknown);
  run(Photo,"MATCH","ALL (8): match=8 diff=0 check=0");
}
