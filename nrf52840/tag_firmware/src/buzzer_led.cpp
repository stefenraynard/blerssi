/**
 * @file buzzer_led.cpp
 * @brief Implementation of non-blocking Buzzer and LED synchronous alert driver.
 */

#include "buzzer_led.h"

// Alert State Machine Context
struct AlertContext {
    bool active;
    uint32_t startTimeMs;
    uint32_t durationMs;
    uint32_t toggleIntervalMs;
    uint32_t lastToggleMs;
    bool outputState;
    AlertLevel level;
};

static AlertContext s_alert = {
    .active = false,
    .startTimeMs = 0,
    .durationMs = 0,
    .toggleIntervalMs = DEFAULT_ALERT_TOGGLE_MS,
    .lastToggleMs = 0,
    .outputState = false,
    .level = ALERT_LEVEL_NONE
};

static void set_hardware_outputs(bool state, AlertLevel level) {
    // LED Output
    if (state && (level == ALERT_LEVEL_MILD || level == ALERT_LEVEL_HIGH)) {
        digitalWrite(PIN_ALERT_LED, LED_ACTIVE_LEVEL);
    } else {
        digitalWrite(PIN_ALERT_LED, LED_INACTIVE_LEVEL);
    }

    // Active Buzzer Output (Only on HIGH alert level)
    if (state && (level == ALERT_LEVEL_HIGH)) {
        digitalWrite(PIN_ALERT_BUZZER, BUZZER_ACTIVE_LEVEL);
    } else {
        digitalWrite(PIN_ALERT_BUZZER, BUZZER_INACTIVE_LEVEL);
    }
}

void buzzer_led_init(void) {
    // Set the output latches before enabling the drivers to avoid a startup pulse.
    set_hardware_outputs(false, ALERT_LEVEL_NONE);
    pinMode(PIN_ALERT_LED, OUTPUT);
    pinMode(PIN_ALERT_BUZZER, OUTPUT);

    LOG_PRINTF("[ALERT] GPIO Initialized: LED Pin=%d, Buzzer Pin=%d\r\n", 
               PIN_ALERT_LED, PIN_ALERT_BUZZER);
}

void buzzer_led_trigger(uint32_t duration_ms, uint16_t freq_hz, AlertLevel level) {
    if (level == ALERT_LEVEL_NONE || duration_ms == 0) {
        buzzer_led_stop();
        return;
    }

    // Safety clamp to avoid draining battery indefinitely
    if (duration_ms > MAX_ALERT_DURATION_MS) {
        duration_ms = MAX_ALERT_DURATION_MS;
    }

    if (freq_hz == 0) freq_hz = DEFAULT_ALERT_FREQ_HZ;
    uint32_t toggle_ms = 1000 / (freq_hz * 2);
    if (toggle_ms < 20) toggle_ms = 20; // Bound to min 20ms

    uint32_t now = millis();
    s_alert.active = true;
    s_alert.startTimeMs = now;
    s_alert.durationMs = duration_ms;
    s_alert.toggleIntervalMs = toggle_ms;
    s_alert.lastToggleMs = now;
    s_alert.outputState = true;
    s_alert.level = level;

    // Immediately assert outputs
    set_hardware_outputs(true, level);

    LOG_PRINTF("[ALERT] TRIGGERED: Level=%d (%s), Duration=%lums, Freq=%uHz (Toggle=%lums)\r\n",
               (int)level,
               (level == ALERT_LEVEL_HIGH) ? "BUZZER+LED" : "LED-ONLY",
               duration_ms, freq_hz, toggle_ms);
}

void buzzer_led_stop(void) {
    if (s_alert.active) {
        LOG_PRINTLN("[ALERT] Alert cancelled/stopped manually.");
    }
    s_alert.active = false;
    s_alert.outputState = false;
    s_alert.level = ALERT_LEVEL_NONE;
    set_hardware_outputs(false, ALERT_LEVEL_NONE);
}

void buzzer_led_update(void) {
    if (!s_alert.active) return;

    uint32_t now = millis();

    // Check if total alert duration has expired
    if ((now - s_alert.startTimeMs) >= s_alert.durationMs) {
        s_alert.active = false;
        s_alert.outputState = false;
        s_alert.level = ALERT_LEVEL_NONE;
        set_hardware_outputs(false, ALERT_LEVEL_NONE);
        LOG_PRINTLN("[ALERT] Alert duration completed. Hardware returned to low-power idle.");
        return;
    }

    // Non-blocking synchronous toggle
    if ((now - s_alert.lastToggleMs) >= s_alert.toggleIntervalMs) {
        s_alert.lastToggleMs = now;
        s_alert.outputState = !s_alert.outputState;
        set_hardware_outputs(s_alert.outputState, s_alert.level);
    }
}

bool buzzer_led_is_active(void) {
    return s_alert.active;
}

void buzzer_led_self_test(void) {
    LOG_PRINTLN("[ALERT] Performing LED boot self-test (100 ms)...");
    set_hardware_outputs(true, ALERT_LEVEL_MILD);
    delay(100); // Startup only before BLE stack begins
    set_hardware_outputs(false, ALERT_LEVEL_NONE);
    LOG_PRINTLN("[ALERT] Boot self-test complete.");
}
