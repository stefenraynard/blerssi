/**
 * @file battery.cpp
 * @brief Battery voltage monitoring implementation for nRF52840.
 */

#include "battery.h"
#include <nrf.h>

void battery_init(void) {
#if defined(PIN_VBAT)
    pinMode(PIN_VBAT, INPUT);
    #if defined(PIN_VBAT_ENABLE)
        pinMode(PIN_VBAT_ENABLE, OUTPUT);
        digitalWrite(PIN_VBAT_ENABLE, LOW); // Active LOW on Xiao BLE
    #endif
#endif
    analogReadResolution(12); // 12-bit ADC (0..4095)
    LOG_PRINTLN("[BATTERY] ADC Initialized for Power Monitoring.");
}

uint16_t battery_read_mv(void) {
#if defined(PIN_VBAT)
    // Board-specific voltage divider (Feather nRF52840 / Xiao BLE Sense)
    analogReference(AR_DEFAULT); // Standard 0.6V internal reference with 1/6 gain (0 to 3.6V range)
    delayMicroseconds(50);
    int raw = analogRead(PIN_VBAT);
    
    // Most boards use 1:2 divider (e.g. Feather: 2x 100k resistors)
    // V = (raw / 4095.0) * 3600mV * 2 (divider ratio)
    uint32_t mv = (uint32_t)raw * 7200 / 4095;
    return (uint16_t)mv;
#else
    // Direct nRF52840 SAADC VDD measurement (Zero external components!)
    // Direct register configuration for reading internal supply VDD:
    // Gain: 1/6, Reference: Internal 0.6V, Range: 0..3.6V, Resolution: 10-bit
    NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_10bit;
    NRF_SAADC->ENABLE = (SAADC_ENABLE_ENABLE_Enabled << SAADC_ENABLE_ENABLE_Pos);
    NRF_SAADC->CH[0].CONFIG = (SAADC_CH_CONFIG_RESP_Bypass << SAADC_CH_CONFIG_RESP_Pos)
                            | (SAADC_CH_CONFIG_RESN_Bypass << SAADC_CH_CONFIG_RESN_Pos)
                            | (SAADC_CH_CONFIG_GAIN_Gain1_6 << SAADC_CH_CONFIG_GAIN_Pos)
                            | (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos)
                            | (SAADC_CH_CONFIG_TACQ_10us << SAADC_CH_CONFIG_TACQ_Pos)
                            | (SAADC_CH_CONFIG_MODE_SE << SAADC_CH_CONFIG_MODE_Pos);
    NRF_SAADC->CH[0].PSELP = SAADC_CH_PSELP_PSELP_VDD << SAADC_CH_PSELP_PSELP_Pos;
    NRF_SAADC->CH[0].PSELN = SAADC_CH_PSELN_PSELN_NC << SAADC_CH_PSELN_PSELN_Pos;

    volatile int16_t saadc_val = 0;
    NRF_SAADC->RESULT.PTR = (uint32_t)&saadc_val;
    NRF_SAADC->RESULT.MAXCNT = 1;

    NRF_SAADC->TASKS_START = 1;
    while (!NRF_SAADC->EVENTS_STARTED);
    NRF_SAADC->EVENTS_STARTED = 0;

    NRF_SAADC->TASKS_SAMPLE = 1;
    while (!NRF_SAADC->EVENTS_END);
    NRF_SAADC->EVENTS_END = 0;

    NRF_SAADC->TASKS_STOP = 1;
    while (!NRF_SAADC->EVENTS_STOPPED);
    NRF_SAADC->EVENTS_STOPPED = 0;

    NRF_SAADC->ENABLE = (SAADC_ENABLE_ENABLE_Disabled << SAADC_ENABLE_ENABLE_Pos);

    if (saadc_val < 0) saadc_val = 0;
    // Calculation: VDD = (saadc_val / 1024) * 0.6V * 6 = (saadc_val * 3600) / 1024 mV
    uint32_t vdd_mv = ((uint32_t)saadc_val * 3600) / 1024;
    return (uint16_t)vdd_mv;
#endif
}

uint8_t battery_mv_to_percent(uint16_t mv) {
    // Curve for standard 3.0V CR2032 Coin Cell:
    // 3000mV -> 100%
    // 2800mV -> 75%
    // 2600mV -> 40%
    // 2400mV -> 10%
    // < 2200mV -> 0% (MCU Brownout limit is ~1.7V - 2.0V)
    if (mv >= 3000) return 100;
    if (mv <= 2200) return 0;

    if (mv > 2800) {
        return 75 + ((mv - 2800) * 25) / (3000 - 2800);
    } else if (mv > 2600) {
        return 40 + ((mv - 2600) * 35) / (2800 - 2600);
    } else if (mv > 2400) {
        return 10 + ((mv - 2400) * 30) / (2600 - 2400);
    } else {
        return ((mv - 2200) * 10) / (2400 - 2200);
    }
}
