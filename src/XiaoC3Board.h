#pragma once

#include <helpers/ESP32Board.h>
#include <Arduino.h>

#include <driver/uart.h>

class XiaoC3Board : public ESP32Board {
public:
  void begin() {
    ESP32Board::begin();

    esp_reset_reason_t reason = esp_reset_reason();
    if (reason == ESP_RST_DEEPSLEEP) {
      gpio_deep_sleep_hold_dis();
#if defined(LED_BUILTIN)
      gpio_hold_dis((gpio_num_t)LED_BUILTIN);
#endif
#if defined(P_LORA_NSS)
      gpio_hold_dis((gpio_num_t)P_LORA_NSS);
#endif
#if defined(SX126X_RXEN)
      if (SX126X_RXEN >= 0) gpio_hold_dis((gpio_num_t)SX126X_RXEN);
#endif
#if defined(P_LORA_RESET)
      if (P_LORA_RESET >= 0) gpio_hold_dis((gpio_num_t)P_LORA_RESET);
#endif
#if defined(RS485_RX_PIN)
      gpio_hold_dis((gpio_num_t)RS485_RX_PIN);
#endif
#if defined(RS485_TX_PIN)
      gpio_hold_dis((gpio_num_t)RS485_TX_PIN);
#endif
#if defined(RS485_PWR_PIN)
      if (RS485_PWR_PIN >= 0) gpio_hold_dis((gpio_num_t)RS485_PWR_PIN);
#endif
      long wakeup_source = esp_sleep_get_gpio_wakeup_status();
      if (wakeup_source & (1 << P_LORA_DIO_1)) {  // received a LoRa packet (while in deep sleep)
        startup_reason = BD_STARTUP_RX_PACKET;
      }

  #if defined(LORA_TX_BOOST_PIN)
      gpio_hold_dis((gpio_num_t) LORA_TX_BOOST_PIN);
  #endif
    }

  #ifdef PIN_VBAT_READ
    // battery read support
    pinMode(PIN_VBAT_READ, INPUT);
  #endif

  #ifdef LORA_TX_BOOST_PIN
    pinMode(LORA_TX_BOOST_PIN, OUTPUT);
    digitalWrite(LORA_TX_BOOST_PIN, HIGH);
  #endif

  #ifdef P_LORA_TX_LED
    pinMode(P_LORA_TX_LED, OUTPUT);
    digitalWrite(P_LORA_TX_LED, LOW);
  #endif

  #ifdef LED_BUILTIN
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH); // Tắt LED vàng mặc định trên Xiao ESP32-C3
  #endif
  }

#if defined(LORA_TX_BOOST_PIN) || defined(P_LORA_TX_LED)
  void onBeforeTransmit() override {
  #if defined(P_LORA_TX_LED)
    digitalWrite(P_LORA_TX_LED, HIGH);   // turn TX LED on
  #endif
  #if defined(LORA_TX_BOOST_PIN)
    digitalWrite(LORA_TX_BOOST_PIN, LOW);
    delay(5);
  #endif
  }
  void onAfterTransmit() override {
  #if defined(LORA_TX_BOOST_PIN)
    digitalWrite(LORA_TX_BOOST_PIN, HIGH);
  #endif
  #if defined(P_LORA_TX_LED)
    digitalWrite(P_LORA_TX_LED, LOW);   // turn TX LED off
  #endif
  }
#endif

  uint16_t getBattMilliVolts() override {
  #ifdef PIN_VBAT_READ
    analogReadResolution(10);
    uint32_t raw = 0;
    for (int i = 0; i < 8; i++) {
      raw += analogRead(PIN_VBAT_READ);
    }
    raw = raw / 8;

    return ((5.78 * raw) / 1024.0) * 1000;
  #else
    return 0;  // not supported
  #endif
  }

  const char* getManufacturerName() const override {
    return "Xiao C3";
  }
};