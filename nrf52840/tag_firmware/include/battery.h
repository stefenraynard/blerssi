/**
 * @file battery.h
 * @brief Battery voltage monitoring using nRF52840 internal SAADC (VDD) or divider.
 */

#pragma once

#include <Arduino.h>
#include "config.h"

/**
 * @brief Initialize the battery measurement system.
 */
void battery_init(void);

/**
 * @brief Read battery voltage in millivolts (e.g. 3000 mV for fresh CR2032 or 3700-4200 mV for LiPo).
 * Uses internal nRF52840 SAADC input VDD for bare chip, or board divider if available.
 * 
 * @return uint16_t Battery voltage in millivolts.
 */
uint16_t battery_read_mv(void);

/**
 * @brief Convert millivolts to estimated battery percentage (0-100%).
 * Optimized for 3.0V CR2032 Lithium coin cells.
 * 
 * @param mv Battery voltage in millivolts.
 * @return uint8_t Estimated state of charge (0 to 100).
 */
uint8_t battery_mv_to_percent(uint16_t mv);
