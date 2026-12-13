#pragma once
#include <stddef.h>
#include <stdint.h>

#define F(value) value
constexpr int HEX = 16;
constexpr int INPUT_PULLUP = 2;
constexpr int OUTPUT = 1;
constexpr int LOW = 0;
constexpr int HIGH = 1;

class Print {
public:
  template<class... Args> void print(Args...) {}
  template<class... Args> void println(Args...) {}
};
uint32_t millis();
uint32_t micros();
void delay(uint32_t ms);
inline void delayMicroseconds(uint32_t) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline int digitalRead(int) { return HIGH; }
