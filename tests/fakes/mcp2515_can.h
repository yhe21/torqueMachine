#pragma once
#include <stdint.h>
enum { CAN_OK = 0, CAN_MSGAVAIL = 3, CAN_1000KBPS = 1000 };
struct mcp2515_can {
  explicit mcp2515_can(uint8_t) {}
  int begin(int speed) { return speed == CAN_1000KBPS ? CAN_OK : 1; }
  int checkError() { return CAN_OK; }
  int checkReceive();
  int readMsgBufID(unsigned long *id, uint8_t *len, uint8_t *data);
  int sendMsgBuf(unsigned long id, uint8_t ext, uint8_t rtr, uint8_t len, const uint8_t *data);
  bool isExtendedFrame() { return true; }
  bool isRemoteRequest() { return false; }
};
