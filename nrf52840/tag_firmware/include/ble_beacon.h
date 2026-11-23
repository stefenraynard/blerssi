/**
 * @file ble_beacon.h
 * @brief BLE Beacon & GATT Downlink Alert Service interface for nRF52840.
 */

#pragma once

#include <Arduino.h>
#include <bluefruit.h>
#include "config.h"
#include "buzzer_led.h"

/**
 * @brief Initialize BLE stack, configure DC-DC converter, setup GATT IAS,
 * and begin 2Hz connectable beacon advertising.
 */
void ble_beacon_init(void);

/**
 * @brief Update scan response packet with live telemetry (battery mV, %, TX count).
 */
void ble_beacon_update_telemetry(uint16_t battery_mv, uint8_t battery_pct);

/**
 * @brief Periodic background check for connection timeouts / power management.
 */
void ble_beacon_process(void);

/**
 * @brief Get total number of transmitted advertising bursts (estimated).
 */
uint32_t ble_beacon_get_tx_count(void);

/**
 * @brief Check if a central device is currently connected.
 */
bool ble_beacon_is_connected(void);
