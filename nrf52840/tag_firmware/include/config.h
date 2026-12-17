/**
 * @file config.h
 * @brief Configuration settings for nRF52840 BLE Asset Tracking Tag Firmware.
 *
 * Configures advertising parameters, beacon IDs, GPIO pin mappings,
 * and alert timing thresholds.
 */

#pragma once

#include <Arduino.h>

// ============================================================================
// 1. BLE ADVERTISING CONFIGURATION
// ============================================================================

/**
 * Advertising interval: 3000ms (0.33 Hz / every 3 seconds)
 * In BLE specification, interval is measured in units of 0.625 ms.
 * 3000 ms / 0.625 ms = 4800 units.
 */
#define BLE_ADV_INTERVAL_MS           3000
#define BLE_ADV_INTERVAL_UNITS        4800  // 4800 * 0.625ms = 3000ms (every 3 seconds)

/**
 * Radio Transmit Power (dBm)
 * nRF52840 supports: -40, -20, -16, -12, -8, -4, 0, +2, +3, +4, +5, +6, +7, +8 dBm
 * The production tag uses +4 dBm.
 */
#define BLE_TX_POWER_DBM              4

/**
 * Primary Advertising Channels (Standard BLE Channels 37, 38, 39)
 * Channel 37 = 2402 MHz, Channel 38 = 2426 MHz, Channel 39 = 2480 MHz
 * SoftDevice enables all three by default (BLE_GAP_ADV_CH_ALL = 0x07).
 */
#define BLE_ADV_CHANNELS_MASK         0x07  // Ch 37, 38, 39 enabled

// ============================================================================
// 2. BEACON PAYLOAD CONFIGURATION (Apple iBeacon & Telemetry)
// ============================================================================

#define BEACON_MANUFACTURER_APPLE     0x004C  // Apple Inc. (Standard iBeacon)
#define BEACON_TYPE_IBEACON           0x0215  // iBeacon Subtype (0x02) & Length (0x15 = 21 bytes)

// 16-Byte Proximity UUID (Asset Tracking Namespace)
// Format: FDA50693-A4E2-4FB1-AFCF-C6EB07647825
#define BEACON_UUID { \
    0xFD, 0xA5, 0x06, 0x93, 0xA4, 0xE2, 0x4F, 0xB1, \
    0xAF, 0xCF, 0xC6, 0xEB, 0x07, 0x64, 0x78, 0x25  \
}

// Major: Asset Site / Zone ID (0x0001 = Zone 1)
#ifndef BEACON_MAJOR
#define BEACON_MAJOR                  0x0001
#endif

// Minor: Unique tag number within the site. The default build is tag 42.
#ifndef BEACON_MINOR
#define BEACON_MINOR                  0x002A
#endif

// Nominal iBeacon RSSI reference at 1 meter. Update only from a new measurement.
#define BEACON_TX_POWER_1M            -59

// Use the same tag number in the device name and iBeacon minor.
#define DEVICE_NAME_PREFIX            "nRF52-TAG-"
#define FIRMWARE_VERSION              "v1.2.0"

// ============================================================================
// 3. HARDWARE GPIO PIN MAPPINGS
// ============================================================================

/**
 * LED Pin:
 * Bare module: P0.20 (Arduino pin 28 in the Feather variant).
 * Development-board targets set their Arduino pin number in platformio.ini.
 * Feather Express: PIN_LED1 is the onboard red LED (P1.15 / Arduino pin 3).
 */
#ifndef PIN_ALERT_LED
  #ifdef PIN_LED1
    #define PIN_ALERT_LED             PIN_LED1
  #else
    #define PIN_ALERT_LED             13
  #endif
#endif

/**
 * Active Buzzer Pin:
 * Connect to designated digital GPIO through a switching NPN transistor/MOSFET.
 * Bare module: P0.17 (Arduino pin 29 in the Feather variant).
 * Development-board targets set their Arduino pin number in platformio.ini.
 */
#ifndef PIN_ALERT_BUZZER
  #ifdef D2
    #define PIN_ALERT_BUZZER          D2
  #else
    #define PIN_ALERT_BUZZER          10    // Arduino pin 10
  #endif
#endif

// Alert polarity. Active high is the default for a low-side transistor driver.
#define LED_ACTIVE_LEVEL              HIGH
#define LED_INACTIVE_LEVEL            LOW
#ifdef BUZZER_ACTIVE_LOW
  #define BUZZER_ACTIVE_LEVEL         LOW
  #define BUZZER_INACTIVE_LEVEL       HIGH
#else
  #define BUZZER_ACTIVE_LEVEL         HIGH
  #define BUZZER_INACTIVE_LEVEL       LOW
#endif

// ============================================================================
// 4. ALERT STATE MACHINE TIMINGS
// ============================================================================

// Default alert duration when triggered via IAS (e.g., 5 seconds)
#define DEFAULT_ALERT_DURATION_MS     5000

// Default alert toggle frequency: 2 Hz (250ms ON, 250ms OFF synchronous blink/buzz)
#define DEFAULT_ALERT_FREQ_HZ         2
#define DEFAULT_ALERT_TOGGLE_MS       (1000 / (DEFAULT_ALERT_FREQ_HZ * 2)) // 250 ms

// Maximum alert duration safety limit (15 seconds) to prevent battery exhaustion
#define MAX_ALERT_DURATION_MS         15000

// Connection inactivity watchdog: auto-disconnect if client remains idle
#define BLE_CONN_TIMEOUT_MS           6000

// ============================================================================
// 5. SERIAL UART CONFIGURATION
// ============================================================================

#define SERIAL_BAUD_RATE              115200
#define SERIAL_DEBUG_ENABLED          1

#if SERIAL_DEBUG_ENABLED
  #define LOG_PRINT(x)                Serial.print(x)
  #define LOG_PRINTLN(x)              Serial.println(x)
  #define LOG_PRINTF(...)             Serial.printf(__VA_ARGS__)
#else
  #define LOG_PRINT(x)
  #define LOG_PRINTLN(x)
  #define LOG_PRINTF(...)
#endif
