// Minimal Arduino API on Linux so the real gripper_driver.ino runs against a
// pseudo-terminal (the bridge opens it like /dev/ttyACM0).
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <unistd.h>
#include <chrono>
#include <sys/stat.h>
#define OUTPUT 1
class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper *>(s))
extern int g_fd;
unsigned long millis();
void pinMode(int, int);
void analogWrite(int pin, int v);
struct SerialPort {
  int peeked = -1;
  void begin(long) {}
  int available() {
    if (peeked >= 0) return 1;
    unsigned char c;
    if (::read(g_fd, &c, 1) == 1) { peeked = c; return 1; }
    return 0;
  }
  int read() { if (!available()) return -1; int c = peeked; peeked = -1; return c; }
  void w(const std::string & s) { if (::write(g_fd, s.data(), s.size()) < 0) {} }
  void print(const __FlashStringHelper * s) { w(reinterpret_cast<const char *>(s)); }
  void print(const char * s) { w(s); }
  void print(int v) { w(std::to_string(v)); }
  void println(const __FlashStringHelper * s) { print(s); w("\r\n"); }
  void println(const char * s) { print(s); w("\r\n"); }
  void println(int v) { print(v); w("\r\n"); }
  void println(uint8_t v) { print((int)v); w("\r\n"); }
  void print(uint8_t v) { print((int)v); }
};
extern SerialPort Serial;
