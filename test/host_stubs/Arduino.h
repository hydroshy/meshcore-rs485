#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <strings.h>
#include <stddef.h>
#include <math.h>

#define SPIFFS fs_stub
struct FileStub {
  operator bool() const { return false; }
  size_t size() { return 0; }
  size_t read(uint8_t*, size_t) { return 0; }
  bool seek(size_t) { return true; }
  size_t write(const uint8_t*, size_t) { return 0; }
  void close() {}
  bool exists(const char*) { return false; }
  FileStub open(const char*, const char*) { return FileStub(); }
};
using File = FileStub;
extern FileStub fs_stub;

struct HardwareSerial {
  void begin(uint32_t, int, int8_t, int8_t) {}
  void end() {}
  void flush() {}
  int available() { return 0; }
  int read() { return -1; }
  size_t write(const uint8_t*, size_t n) { return n; }
};
typedef int gpio_num_t;
#define OUTPUT 1
#define INPUT_PULLDOWN 2
#define LOW 0
#define HIGH 1
#define SERIAL_8N1 0
inline void gpio_hold_dis(gpio_num_t) {}
inline void gpio_hold_en(gpio_num_t) {}
inline void gpio_reset_pin(gpio_num_t) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void delay(uint32_t) {}
inline void delayMicroseconds(uint32_t) {}
inline uint32_t millis() { return 0; }

namespace mesh {
struct Utils {
  static bool isHexChar(char) { return false; }
  static void fromHex(uint8_t*, int, const char*) {}
  static void sha256(uint8_t*, int, const uint8_t*, int) {}
  static void sha256(uint8_t*, int, const char*, size_t) {}
};
}
