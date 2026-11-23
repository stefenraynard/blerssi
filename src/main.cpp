/**
 * @file main.cpp
 * @brief BLE-RSSI Asset Tracking - PlatformIO Root Source Stub
 *
 * This multi-device repository contains dedicated firmwares located in:
 *
 * 1. ESP32-C3 Main Anchor (Gateway + Aggregator + MQTT):
 *    -> esp32c3/main_anchor/src/main.cpp
 *    Target env: [env:main_anchor]
 *
 * 2. ESP32-C3 Secondary Anchors (BLE Scanner + ESP-NOW Relay):
 *    -> esp32c3/secondary_anchor/src/main.cpp
 *    Target env: [env:secondary_anchor_2] and [env:secondary_anchor_3]
 *
 * 3. nRF52840 Production Tag Firmware (2Hz Beacon + DC-DC + Buzzer/LED Alert):
 *    -> nrf52840/tag_firmware/src/main.cpp
 *    Target env: [env:nrf52840_tag_feather] / [env:nrf52840_tag_xiao] / [env:nrf52840_tag_dk]
 *
 * 4. nRF52840 Standalone Bare-Module Test Bench (Safe LDO, No Peripherals):
 *    -> nrf52840/standalone_test/src/main.cpp
 *    Target env: [env:nrf52840_standalone_test]
 *
 * Select the desired environment in your PlatformIO project menu or build directly:
 *    pio run -e main_anchor
 *    pio run -e secondary_anchor_2
 *    pio run -e nrf52840_standalone_test
 */

#include <Arduino.h>

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println(F("BLE-RSSI Asset Tracking System"));
    Serial.println(F("Please select a specific environment in platformio.ini:"));
    Serial.println(F("  - main_anchor"));
    Serial.println(F("  - secondary_anchor_2 / secondary_anchor_3"));
    Serial.println(F("  - nrf52840_standalone_test"));
    Serial.println(F("  - nrf52840_tag_feather / nrf52840_tag_xiao"));
}

void loop() {
    delay(1000);
}
