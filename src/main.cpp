#include <Arduino.h>
#include <SensorMesh.h>
#include <FS.h>
#include <SPIFFS.h>
#include <esp_wifi.h>
#include <esp_bt.h>
#include "RS485Modbus.h"
#include "ModbusCommandHandler.h"

#ifndef RS485_TX_PIN
  #define RS485_TX_PIN 21 // D6 / GPIO21 trên Seeed Xiao ESP32-C3
#endif
#ifndef RS485_RX_PIN
  #define RS485_RX_PIN 20 // D7 / GPIO20 trên Seeed Xiao ESP32-C3
#endif
#ifndef RS485_BAUD
  #define RS485_BAUD 9600
#endif

RS485Modbus modbus(Serial1, RS485_RX_PIN, RS485_TX_PIN, -1);
ModbusCommandHandler mb_mgr;

// Quản lý trạng thái nguồn và cửa sổ thức (Awake Window)
static uint32_t active_until_ms = 0;
static bool is_wake_from_deepsleep = false;
static bool cycle_done = false;
static bool pending_powersave = false;
static uint32_t powersave_at_ms = 0;

void extendAwakeWindow(uint32_t extra_ms = 30000) {
  uint32_t new_target = millis() + extra_ms;
  if (new_target > active_until_ms) {
    active_until_ms = new_target;
  }
}

class ModbusSensorNode : public SensorMesh {
private:
  bool _inScheduledSend = false;

public:
  ModbusSensorNode(mesh::MainBoard& b, mesh::Radio& r, mesh::MillisecondClock& ms,
                   mesh::RNG& rng, mesh::RTCClock& rtc, mesh::MeshTables& t)
    : SensorMesh(b, r, ms, rng, rtc, t) {}

  // Gửi tin nhắn Text tối ưu vào Group Channel (Public hoặc Private)
  bool sendGroupTextMessage(const char* text) {
    if (!mb_mgr.hasValidChannel()) {
      Serial.println("[TX Skipped] No Private Channel set! Configure with 'mb chan <name> <key>'.");
      return false;
    }
    uint32_t before = getNumSentFlood() + getNumSentDirect();

    mesh::GroupChannel grp;
    grp.hash[0] = mb_mgr.cfg.channel_hash[0];
    memcpy(grp.secret, mb_mgr.cfg.channel_secret, 32);

    uint8_t temp[5 + MAX_TEXT_LEN + 32];
    uint32_t timestamp = getRTCClock()->getCurrentTime();
    memcpy(temp, &timestamp, 4);
    temp[4] = 0; // TXT_TYPE_PLAIN

    int len = snprintf((char*)&temp[5], sizeof(temp) - 5, "%s: %s", getNodeName(), text);
    if (len < 0) return false;

    auto pkt = createGroupDatagram(PAYLOAD_TYPE_GRP_TXT, grp, temp, 5 + len);
    if (pkt) sendFlood(pkt); else return false;
    // Block until radio reports the datagram transmitted (or send timeout in Dispatcher).
    // Dispatcher::loop() starts queued TX and clears it on isSendComplete().
    uint32_t deadline = millis() + 15000UL;
    while ((getNumSentFlood() + getNumSentDirect()) == before && (int32_t)(millis() - deadline) < 0) {
      loop();
      delay(5);
    }
    return (getNumSentFlood() + getNumSentDirect()) > before;

  }

  // Thực hiện quét toàn bộ lệnh Modbus kích hoạt và gửi tin ngay (Class A Uplink)
  void executeAllActiveCommands() {
    int active = mb_mgr.getActiveCmdCount();
    if (active == 0) return;

    modbus.begin(RS485_BAUD);

    for (int i = 0; i < MAX_MB_CMDS; i++) {
      if (!mb_mgr.cfg.cmds[i].enabled) continue;

      const auto& cmd = mb_mgr.cfg.cmds[i];
      uint16_t raw_words[16];
      char err_buf[40];
      int n = modbus.readRegisters(cmd.slave_id, cmd.func, cmd.reg_addr, cmd.reg_length, raw_words, err_buf, sizeof(err_buf));

      char val_str[36];
      char datagram_msg[80];
      if (n > 0) {
        mb_mgr.formatValueString(cmd, raw_words, n, val_str, sizeof(val_str));
        snprintf(datagram_msg, sizeof(datagram_msg), "#%d: %s", i, val_str);
      } else {
        snprintf(datagram_msg, sizeof(datagram_msg), "#%d: Err", i);
      }

      sendGroupTextMessage(datagram_msg);
      Serial.printf("[TX -> %s] %s\n", mb_mgr.cfg.channel_name, datagram_msg);

      // Chờ nhỏ giữa các gói tin để radio truyền xong
      uint32_t wait_end = millis() + 600;
      while (millis() < wait_end) {
        loop();
        delay(10);
      }
    }

    // Tắt nguồn RS485 và giải phóng pin UART để triệt tiêu dòng rò rỉ khi ngủ
    modbus.end();
  }

  void enterClassASleep(uint32_t interval_sec) {
    uint32_t sleep_sec = interval_sec;
    if (mb_mgr.cfg.rx_window_sec >= sleep_sec) sleep_sec = 1;
    else sleep_sec -= mb_mgr.cfg.rx_window_sec;
    if (sleep_sec == 0) sleep_sec = 1;

    // RX window after TX; commands received here count toward next cycle (RTC timestamped).
    active_until_ms = millis() + (mb_mgr.cfg.rx_window_sec * 1000UL);
    while (millis() < active_until_ms) {
      loop();
      if (pending_powersave && millis() >= powersave_at_ms) { pending_powersave = false; break; }
      delay(10);
    }

    Serial.printf("[Power] Deep sleep %us after TX (cycle=%us dg=%us rx=%us)...\n",
                  sleep_sec, mb_mgr.cfg.cycle_sec, mb_mgr.cfg.cycle_dg_sec, mb_mgr.cfg.rx_window_sec);
    Serial.flush();
    modbus.end();
    board.enterDeepSleep(sleep_sec);
  }

  void checkAndPerformAutoSend() {
    if (_inScheduledSend) return;  // Re-entrant call from sendGroupTextMessage()'s TX wait loop
    _inScheduledSend = true;

    char datagram_msg[80];
    // ESP32 deep sleep resets UART pins; bring RS485/TPS power up before reading.
    modbus.begin(RS485_BAUD);
    mesh::RTCClock* rtc = getRTCClock();
    uint32_t t_before = rtc->getCurrentTime();
    uint32_t interval_sec = mb_mgr.processScheduler(millis(), modbus, datagram_msg, sizeof(datagram_msg));
    if (interval_sec && sendGroupTextMessage(datagram_msg)) {
      Serial.printf("[TX -> %s] %s\n", mb_mgr.cfg.channel_name, datagram_msg);
      // Clock must be running for datagram timestamps; tick() copies elapsed millis into RTC.
      if (rtc->getCurrentTime() == t_before) rtc->tick();
      // cycle is measured from the last datagram TX, not from wake start.
      enterClassASleep(interval_sec);
    } else {
      modbus.end();
    }

    _inScheduledSend = false;
  }

protected:
  void onSensorDataRead() override {
    // Nạp dữ liệu các thanh ghi Modbus vào CayenneLPP Telemetry để App hiển thị
    int ch = 2; // Channel 1 dành riêng cho pin / nhiệt độ board
    for (int i = 0; i < MAX_MB_CMDS; i++) {
      if (!mb_mgr.cfg.cmds[i].enabled) continue;
      const auto& cmd = mb_mgr.cfg.cmds[i];
      uint16_t raw_words[16];
      char err_buf[32];
      int n = modbus.readRegisters(cmd.slave_id, cmd.func, cmd.reg_addr, cmd.reg_length, raw_words, err_buf, sizeof(err_buf));
      if (n > 0) {
        if (cmd.data_type == MB_TYPE_FLOAT && n >= 2) {
          uint32_t raw = ModbusCommandHandler::reorder32(raw_words[0], raw_words[1], cmd.endian);
          float val = 0;
          memcpy(&val, &raw, 4);
          telemetry.addAnalogInput(ch++, val);
        } else if (cmd.data_type == MB_TYPE_S16) {
          telemetry.addAnalogInput(ch++, (float)((int16_t)raw_words[0]));
        } else if (cmd.data_type == MB_TYPE_S32 && n >= 2) {
          int32_t val = (int32_t)ModbusCommandHandler::reorder32(raw_words[0], raw_words[1], cmd.endian);
          telemetry.addAnalogInput(ch++, (float)val);
        } else {
          telemetry.addAnalogInput(ch++, (float)raw_words[0]);
        }
      }
    }
  }

  int querySeriesData(uint32_t start_secs_ago, uint32_t end_secs_ago, MinMaxAvg dest[], int max_num) override {
    return 0;
  }

  // CLI Handler ủy quyền cho ModbusCommandHandler xử lý
  bool handleCustomCommand(uint32_t sender_timestamp, char* command, char* reply) override {
    if (mb_mgr.handleCLI(command, reply, 160, modbus)) {
      if ((strcasecmp(command, "powersave") == 0 || strcasecmp(command, "mb powersave") == 0) && mb_mgr.hasValidChannel()) {
        pending_powersave = true;
        powersave_at_ms = millis() + 2500UL; // Chờ 2.5s để radio gửi reply về App trước khi Deep Sleep
        active_until_ms = powersave_at_ms;
      } else {
        extendAwakeWindow(30000UL); // Có lệnh gửi từ xa -> gia hạn cửa sổ thức thêm 30s
      }
      return true;
    }
    extendAwakeWindow(30000UL);
    return false;
  }
};

StdRNG fast_rng;
SimpleMeshTables tables;
ModbusSensorNode the_mesh(board, radio_driver, *new ArduinoMillis(), fast_rng, rtc_clock, tables);

void halt() { while (1); }
static char command[160];

void setup() {
  // Giảm xung nhịp CPU ESP32-C3 xuống 40MHz ngay từ đầu
  setCpuFrequencyMhz(40);

  // 1. Tối ưu năng lượng: Tắt hoàn toàn radio WiFi và Bluetooth BLE của ESP32-C3
  esp_wifi_stop();
  esp_wifi_deinit();
  #if defined(CONFIG_BT_ENABLED)
    btStop();
    esp_bt_controller_disable();
    esp_bt_controller_deinit();
  #endif

  is_wake_from_deepsleep = (esp_reset_reason() == ESP_RST_DEEPSLEEP);

  Serial.begin(115200);
  if (!is_wake_from_deepsleep) {
    delay(800);
  }

  board.begin();
  if (!radio_init()) halt();
  fast_rng.begin(radio_driver.getRngSeed());

  // Mount SPIFFS trước khi đọc/ghi file
  if (!SPIFFS.begin(true)) {
    Serial.println("SPIFFS Mount Failed");
  }

  IdentityStore store(SPIFFS, "/identity");
  if (!store.load("_main", the_mesh.self_id)) {
    the_mesh.self_id = radio_new_identity();
    store.save("_main", the_mesh.self_id);
  }

  // Khởi tạo và nạp cấu hình lệnh Modbus từ Flash (đồng bộ chân pwr_pin nếu có)
  mb_mgr.loadConfig(&modbus);

  the_mesh.begin(&SPIFFS);

#if ENABLE_ADVERT_ON_BOOT == 1
  // Khi thức dậy từ Deep Sleep định kỳ, bỏ qua quảng bá để tiết kiệm pin & airtime
  if (!is_wake_from_deepsleep) {
    the_mesh.sendSelfAdvertisement(16000, false);
  }
#endif

  if (is_wake_from_deepsleep && mb_mgr.cfg.sleep_mode == 1) {
    if (!mb_mgr.hasValidChannel()) {
      Serial.println("\n[Power] Wake from Deep Sleep but NO Private Channel configured! Entering config mode.");
      active_until_ms = 0xFFFFFFFFUL;
    } else {
      Serial.println("\n[Power] Wake from Deep Sleep (Class A cycle).");
      // Class A: exactly one datagram per wake, TX completion checked in sendGroupTextMessage().
      the_mesh.checkAndPerformAutoSend();
    }
  } else {
    // Cold boot (cắm cáp USB hoặc bấm nút Reset cứng):
    // Luôn giữ ở chế độ thức và mở LoRa RX liên tục để cấu hình CLI thoải mái.
    modbus.begin(RS485_BAUD);
    Serial.println("\n========================================================");
    Serial.println("[MeshCore] Xiao ESP32-C3 Sensor - CONFIG & DEBUG MODE");
    Serial.println("========================================================");
    const char* sm_tag = (mb_mgr.cfg.sleep_mode == 1) ? "DeepSleep (1)" :
                         (mb_mgr.cfg.sleep_mode == 2) ? "LightSleep (2)" : "AlwaysOn (0)";
    Serial.printf("Configured: SleepMode=%s | Cycle=%us | RxWin=%us | RS485 PwrPin=%d\n",
                  sm_tag, mb_mgr.cfg.cycle_sec, mb_mgr.cfg.rx_window_sec, mb_mgr.cfg.rs485_pwr_pin);

    if (mb_mgr.hasValidChannel()) {
      Serial.printf("Private Channel: '%s' (hash: 0x%02X)\n", mb_mgr.cfg.channel_name, mb_mgr.cfg.channel_hash[0]);
    } else {
      Serial.println("\n*** ACTION REQUIRED: NO PRIVATE CHANNEL SET ***");
      Serial.println("Public broadcasting is DISABLED for security & privacy.");
      Serial.println("Configure Private Channel with:");
      Serial.println("  mb chan <channel_name> <hex_key_or_password>");
      Serial.println("Example: mb chan farm_net mySecretPassword123\n");
    }

    Serial.println("Node is currently AWAKE with full RX & CLI terminal active.");
    Serial.println("Type 'powersave' (or 'mb powersave') to start Deep Sleep cycle.");
    Serial.println("Type 'mb help' or 'mb list' for command list.\n");

    // Khi khởi động lần đầu / cắm USB, giữ thức vĩnh viễn cho đến khi gõ 'powersave'
    active_until_ms = 0xFFFFFFFFUL;
  }
}

void loop() {
  // 1. Nhận và xử lý CLI từ cổng USB Serial
  int len = strlen(command);
  while (Serial.available() && len < (int)sizeof(command) - 1) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (len > 0) {
        Serial.println(); // Xuống dòng phản hồi trên Serial Monitor
        // Trim khoảng trắng ở đuôi
        while (len > 0 && (command[len - 1] == ' ' || command[len - 1] == '\r' || command[len - 1] == '\t')) {
          command[--len] = 0;
        }

        // Kiểm tra trực tiếp lệnh powersave từ cổng USB hoặc Mesh
        if (strcasecmp(command, "powersave") == 0 || strcasecmp(command, "mb powersave") == 0) {
          if (!mb_mgr.hasValidChannel()) {
            Serial.println("[Error] Cannot start powersave! Please set Private Channel first:");
            Serial.println("  mb chan <channel_name> <hex_key_or_password>");
            command[0] = 0;
            break;
          }

          Serial.println("[Power] 'powersave' received! Reading sensors, sending & sleeping immediately...");
          mb_mgr.cfg.sleep_mode = 1;
          mb_mgr.saveConfig();
          the_mesh.executeAllActiveCommands();
          command[0] = 0;

          // Đi ngủ Deep Sleep ngay lập tức (không chờ thêm)
          uint32_t sleep_sec = (mb_mgr.cfg.cycle_sec > mb_mgr.cfg.rx_window_sec) ?
                               (mb_mgr.cfg.cycle_sec - mb_mgr.cfg.rx_window_sec) : mb_mgr.cfg.cycle_sec;
          if (sleep_sec < 5) sleep_sec = 5;

          Serial.printf("[Power] Entering Deep Sleep for %u seconds...\n", sleep_sec);
          Serial.flush();
          modbus.end();
          board.enterDeepSleep(sleep_sec);
          break;
        }

        char reply[160] = {0};
        the_mesh.handleCommand(NULL, 0, command, reply);
        if (reply[0]) {
          Serial.print("  -> "); Serial.println(reply);
        }
        command[0] = 0;
        // Chỉ gia hạn thức nếu không ở chế độ Deep Sleep
        if (mb_mgr.cfg.sleep_mode != 1 && active_until_ms != 0xFFFFFFFFUL) {
          extendAwakeWindow(30000UL);
        }
      }
      len = 0;
    } else {
      command[len++] = c;
      command[len] = 0;
      Serial.print(c);
      if (mb_mgr.cfg.sleep_mode != 1) {
        extendAwakeWindow(30000UL); // Gia hạn thời gian thức khi người dùng tương tác
      }
    }
  }

  // 2. Mesh runtime: xử lý các gói tin LoRa Mesh nhận được
  the_mesh.loop();

  // Xử lý lệnh powersave gửi từ xa qua App MeshCore (sau khi đã chờ gửi reply xong)
  if (pending_powersave && millis() >= powersave_at_ms) {
    pending_powersave = false;
    Serial.println("\n[Power] Remote 'powersave' triggered! Reading sensors, sending & sleeping...");
    the_mesh.executeAllActiveCommands();

    uint32_t sleep_sec = (mb_mgr.cfg.cycle_sec > mb_mgr.cfg.rx_window_sec) ?
                         (mb_mgr.cfg.cycle_sec - mb_mgr.cfg.rx_window_sec) : mb_mgr.cfg.cycle_sec;
    if (sleep_sec < 5) sleep_sec = 5;

    Serial.printf("[Power] Entering Deep Sleep for %u seconds...\n", sleep_sec);
    Serial.flush();
    modbus.end();
    board.enterDeepSleep(sleep_sec);
  }

  // 3. Quản lý năng lượng theo sleep_mode
  if (mb_mgr.cfg.sleep_mode == 2) {
    // MODE 2: Light Sleep (CPU ngủ nhẹ, đánh thức ngay khi có gói tin LoRa trên DIO1)
    the_mesh.checkAndPerformAutoSend();
    if (!Serial.available()) {
      board.sleep(1);
    }
  } else {
    // MODE 0 / Cold boot: chạy auto send nếu được cấu hình
    the_mesh.checkAndPerformAutoSend();
  }
}
