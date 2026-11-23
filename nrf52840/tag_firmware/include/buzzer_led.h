/**
 * @file buzzer_led.h
 * @brief Non-blocking Buzzer and LED synchronous alert system for nRF52840.
 */

#pragma once

#include <Arduino.h>
#include "config.h"

enum AlertLevel {
    ALERT_LEVEL_NONE = 0,   // No alert
    ALERT_LEVEL_MILD = 1,   // LED blink only
    ALERT_LEVEL_HIGH = 2    // Synchronous Buzzer + LED alert
};

/**
 * @brief Initialize Buzzer and LED GPIO pins to safe inactive states.
 */
void buzzer_led_init(void);

/**
 * @brief Trigger a synchronous alert.
 * 
 * @param duration_ms Total alert duration in milliseconds (e.g. 5000, 10000).
 * @param freq_hz Blink/buzz frequency in Hz (e.g. 2 Hz = 250ms ON / 250ms OFF).
 * @param level Alert level (ALERT_LEVEL_MILD or ALERT_LEVEL_HIGH).
 */
void buzzer_led_trigger(uint32_t duration_ms, uint16_t freq_hz, AlertLevel level);

/**
 * @brief Immediately cancel any active alert and silence the buzzer.
 */
void buzzer_led_stop(void);

/**
 * @brief Non-blocking state machine update. Must be polled in loop().
 * Zero delay() calls to protect SoftDevice BLE timing.
 */
void buzzer_led_update(void);

/**
 * @brief Check if an alert is currently running.
 * @return true if buzzing/blinking.
 */
bool buzzer_led_is_active(void);

/**
 * @brief Short hardware self-test chirp (100ms) on boot.
 */
void buzzer_led_self_test(void);
