#pragma once
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <string>

enum { LOW, HIGH, INPUT_PULLUP, OUTPUT, HEX = 16 };
using __FlashStringHelper = char;
#define F(text) text

struct SerialLog {
  std::string text;
  void begin(int) {}
  void print(const char *s) { text += s; }
  void print(char c) { text += c; }
  void print(uint16_t v, int = 10) { text += std::to_string(v); }
  void print(uint32_t v) { text += std::to_string(v); }
  void print(float v, int) { text += std::to_string(v); }
  void println(const char *s) { print(s); print('\n'); }
  void println(float v, int digits) { print(v, digits); print('\n'); }
};
extern SerialLog Serial;
void pinMode(int, int);
int digitalRead(int pin);
void digitalWrite(int pin, int value);
uint32_t millis();
void delay(uint32_t ms);
void delayMicroseconds(uint16_t us);
