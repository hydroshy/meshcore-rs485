// Native host test: compiles the real ModbusCommandHandler.h with stubbed
// Arduino/SPIFFS/RS485Modbus and exercises Class A power-save logic.
#include "ModbusCommandHandlerHost.h"
#include <assert.h>
#include <stdio.h>

FileStub fs_stub;

static ModbusCommandHandler* mgr_new(uint32_t cycle, uint32_t cycle_dg, int cmd_count) {
  auto* m = new ModbusCommandHandler();
  memset(&m->cfg, 0, sizeof(m->cfg));
  m->cfg.cycle_sec = cycle;
  m->cfg.cycle_dg_sec = cycle_dg;
  for (int i = 0; i < cmd_count; i++) {
    m->cfg.cmds[i].enabled = 1;
    m->cfg.cmds[i].slave_id = i + 1;
    m->cfg.cmds[i].func = 3;
    m->cfg.cmds[i].reg_addr = i;
    m->cfg.cmds[i].reg_length = 1;
    m->cfg.cmds[i].data_type = MB_TYPE_U16;
  }
  return m;
}

struct FakeModbus : RS485Modbus {
  FakeModbus(HardwareSerial&, int8_t, int8_t, int8_t = -1, int8_t = -1) {}
  int calls = 0;
  int readRegisters(uint8_t, uint8_t, uint16_t, uint16_t, uint16_t* dest, char*, size_t, uint32_t = 350) {
    calls++;
    dest[0] = 0x1234;
    return 1;
  }
};

// Mirrors firmware helpers (comments in main.cpp / ESP32Board.h).
static uint32_t fw_sleep_seconds(uint32_t interval_ms, uint32_t rx_sec) {
  uint32_t sleep_sec = interval_ms / 1000UL;
  if (rx_sec >= sleep_sec) sleep_sec = 1;
  else sleep_sec -= rx_sec;
  if (sleep_sec == 0) sleep_sec = 1;
  return sleep_sec;
}
static uint32_t fw_rtc_after_tick(uint32_t rtc_sec, uint32_t millis_before, uint32_t millis_after) {
  return rtc_sec + (millis_after - millis_before) / 1000UL;
}
static bool fw_tx_complete(uint32_t sent_before, uint32_t sent_after, uint32_t elapsed_ms) {
  return sent_after > sent_before && elapsed_ms < 15000UL;
}

#define TEST(name) static void name()
#define RUN(name) do { name(); printf("PASS %s\n", #name); } while (0)

static void dump(const char* label, uint32_t got, uint32_t want) { printf("%s got=%u want=%u\n", label, got, want); }

TEST(one_datagram_per_wake) {
  auto* m = mgr_new(120, 20, 3);
  HardwareSerial serial;
  FakeModbus mb(serial, 20, 21);
  char out[80];
  uint32_t r = m->processScheduler(1000, mb, out, sizeof(out));
  assert(r == 120);
  assert(strncmp(out, "#0:", 3) == 0);
  assert(m->processScheduler(1000, mb, out, sizeof(out)) == 0);
  delete m;
}

TEST(cycle_dg_spacing) {
  auto* m = mgr_new(120, 20, 3);
  HardwareSerial serial;
  FakeModbus mb(serial, 20, 21);
  char out[80];
  m->processScheduler(1000, mb, out, sizeof(out));
  assert(m->processScheduler(21000, mb, out, sizeof(out)) == 0);
  assert(m->processScheduler(120000, mb, out, sizeof(out)) == 0);
  assert(m->processScheduler(121000, mb, out, sizeof(out)) == 120);
  delete m;
}

TEST(cycle_counted_from_last_datagram) {
  auto* m = mgr_new(60, 20, 2);
  HardwareSerial serial;
  FakeModbus mb(serial, 20, 21);
  char out[80];
  assert(m->processScheduler(0, mb, out, sizeof(out)) == 60);
  assert(strncmp(out, "#0:", 3) == 0);
  assert(m->processScheduler(60000, mb, out, sizeof(out)) == 60);
  assert(strncmp(out, "#1:", 3) == 0);
  assert(m->processScheduler(119999, mb, out, sizeof(out)) == 0);
  assert(m->processScheduler(120000, mb, out, sizeof(out)) == 60);
  delete m;
}

TEST(cmd_rotation_wraps) {
  auto* m = mgr_new(30, 5, 2);
  HardwareSerial serial;
  FakeModbus mb(serial, 20, 21);
  char out[80];
  const char* expected[] = {"#0:", "#1:", "#0:", "#1:"};
  for (int w = 0; w < 4; w++) {
    assert(m->processScheduler(w * 30000, mb, out, sizeof(out)) == 30);
    assert(strncmp(out, expected[w], 3) == 0);
  }
  delete m;
}

TEST(sleep_subtracts_only_rx_window) {
  assert(fw_sleep_seconds(120000, 5) == 115);
  assert(fw_sleep_seconds(60000, 0) == 60);
  assert(fw_sleep_seconds(20000, 20) == 1);
  assert(fw_sleep_seconds(20000, 60) == 1);
}

TEST(tx_completion_gate) {
  assert(!fw_tx_complete(0, 0, 100));
  assert(fw_tx_complete(0, 1, 100));
  assert(!fw_tx_complete(0, 1, 15000));
}

TEST(rtc_ticks_with_millis) {
  // ESP32 system time advances with real elapsed time; tick() only re-syncs backup.
  assert(fw_rtc_after_tick(1000, 100, 2100) == 1002);
  assert(fw_rtc_after_tick(1000, 100, 900) == 1000);
}

int main() {
  RUN(one_datagram_per_wake);
  RUN(cycle_dg_spacing);
  RUN(cycle_counted_from_last_datagram);
  RUN(cmd_rotation_wraps);
  RUN(sleep_subtracts_only_rx_window);
  RUN(tx_completion_gate);
  RUN(rtc_ticks_with_millis);
  printf("ALL TESTS PASSED\n");
  return 0;
}
