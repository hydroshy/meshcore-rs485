#pragma once
#include <stdint.h>
#include <string.h>
#include "Arduino.h"

// Mirrors the RS485Modbus API used by ModbusCommandHandler::processScheduler().
struct RS485Modbus {
  int8_t _pwr_pin = -1;
  int calls = 0;
  uint16_t value = 0x1234;
  void setPwrPin(int8_t p) { _pwr_pin = p; }
  void powerOn() {}
  void powerOff() {}
  void begin(uint32_t = 9600) {}
  void end() {}
  static uint16_t calcCRC(const uint8_t*, int) { return 0; }
  int readRegisters(uint8_t, uint8_t, uint16_t, uint16_t, uint16_t* dest, char*, size_t, uint32_t = 350) {
    calls++;
    dest[0] = value;
    return 1;
  }
  bool writeSingleRegister(uint8_t, uint16_t, uint16_t, char*, size_t) { return true; }
};
