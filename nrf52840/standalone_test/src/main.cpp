/**
 * @file main.cpp
 * @brief Standalone Test Program for Bare nRF52840 Modules (Zero External Hardware).
 *
 * Designed for immediate bench verification over USB/Serial without requiring:
 *   - NO external DC-DC inductors/capacitors (runs on internal LDO)
 *   - NO buzzer
 *   - NO LED
 *   - NO external voltage divider (uses internal SAADC VDD channel)
 *
 * Verifies:
 *   1. Nordic SoftDevice S140 & BLE Stack functionality
 *   2. BLE advertising every 3 seconds at +4 dBm on channels 37, 38, 39
 *   3. Raw advertising payload assembly (Apple iBeacon format)
 *   4. Internal supply voltage (VDD) measurement via SAADC
 *   5. USB-CDC / UART Serial communication and interactive diagnostic commands
 */

#include <Arduino.h>
#include <bluefruit.h>
#include <nrf.h>

// ============================================================================
// BENCH CONFIGURATION
// ============================================================================
#define STANDALONE_ADV_INTERVAL_MS    3000
#define STANDALONE_ADV_INTERVAL_UNITS 4800    // 4800 * 0.625ms = 3000ms (every 3 seconds)
#define STANDALONE_TX_POWER_DBM       4
#define STANDALONE_DEVICE_NAME        "nRF52-STANDALONE-TEST"

// iBeacon Parameters
const uint8_t TEST_BEACON_UUID[16] = {
    0xFD, 0xA5, 0x06, 0x93, 0xA4, 0xE2, 0x4F, 0xB1,
    0xAF, 0xCF, 0xC6, 0xEB, 0x07, 0x64, 0x78, 0x25
};
#define TEST_BEACON_MAJOR             0x0001
#define TEST_BEACON_MINOR             0x0099
#define TEST_BEACON_RSSI_1M           -59

// Internal Beacon Instance
static BLEBeacon s_test_beacon(TEST_BEACON_UUID, TEST_BEACON_MAJOR, TEST_BEACON_MINOR, TEST_BEACON_RSSI_1M);

// Diagnostic Counters
static uint32_t s_tx_heartbeat_count = 0;
static uint32_t s_last_log_ms = 0;

// ============================================================================
// INTERNAL VDD MEASUREMENT (Direct SAADC Register Access - 0 External Parts)
// ============================================================================

static uint16_t read_internal_vdd_mv(void) {
    // Configure SAADC Channel 0 to sample internal VDD supply
    // Reference: Internal 0.6V, Gain: 1/6, Input Range: 0 to 3.6V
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

    volatile int16_t sample_buffer = 0;
    NRF_SAADC->RESULT.PTR = (uint32_t)&sample_buffer;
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

    if (sample_buffer < 0) sample_buffer = 0;
    // Formula: VDD (mV) = (raw_sample * 3600) / 1024
    uint32_t vdd = ((uint32_t)sample_buffer * 3600) / 1024;
    return (uint16_t)vdd;
}

// ============================================================================
// DIAGNOSTIC PRINTERS
// ============================================================================

static void print_banner(void) {
    Serial.println("\r\n+-----------------------------------------------------------+");
    Serial.println("|      nRF52840 BARE-MODULE STANDALONE TEST BENCH          |");
    Serial.println("|         (Zero Peripheral Hardware Verification)           |");
    Serial.println("+-----------------------------------------------------------+");
    Serial.printf(" Device Name        : %s\r\n", STANDALONE_DEVICE_NAME);
    Serial.printf(" CPU Architecture   : ARM Cortex-M4F @ 64.0 MHz with FPU\r\n");
    Serial.printf(" Power Supply Mode  : Internal LDO (DC-DC Explicitly Disabled)\r\n");
    Serial.printf(" Peripheral Profile : NO Buzzer, NO External LEDs Attached\r\n");
    Serial.println("+-----------------------------------------------------------+");
}

static void print_silicon_info(void) {
    ble_gap_addr_t mac;
    sd_ble_gap_addr_get(&mac);

    uint32_t chip_id_high = NRF_FICR->DEVICEID[1];
    uint32_t chip_id_low  = NRF_FICR->DEVICEID[0];
    uint32_t flash_kb     = NRF_FICR->CODESIZE; // Flash size in 4KB pages
#if defined(FICR_INFO_RAM_RAM_Msk) || defined(NRF_FICR_INFO)
    uint32_t ram_kb       = NRF_FICR->INFO.RAM;
#else
    uint32_t ram_kb       = 256; // Standard nRF52840 256KB SRAM
#endif

    Serial.println("\r\n--- [1] SILICON & HARDWARE INFORMATION ---");
    Serial.printf(" Bluetooth MAC Addr : %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                  mac.addr[5], mac.addr[4], mac.addr[3],
                  mac.addr[2], mac.addr[1], mac.addr[0]);
    Serial.printf(" Unique Device ID   : 0x%08lX%08lX\r\n", chip_id_high, chip_id_low);
    Serial.printf(" Flash Memory Size  : %lu KB (%lu pages)\r\n", flash_kb * 4, flash_kb);
    Serial.printf(" SRAM Memory Size   : %lu KB\r\n", ram_kb);
    Serial.printf(" SoftDevice Stack   : Nordic S140 BLE 5.0\r\n");
}

static void print_power_and_channels(void) {
    uint16_t vdd = read_internal_vdd_mv();
    uint32_t dcdc_reg = NRF_POWER->DCDCEN;

    Serial.println("\r\n--- [2] POWER & REGULATOR STATUS ---");
    Serial.printf(" Internal VDD (ADC) : %u mV (Ideal: 3000-3300 mV)\r\n", vdd);
    Serial.printf(" NRF_POWER->DCDCEN  : 0x%08lX (%s)\r\n", 
                  (unsigned long)dcdc_reg,
                  (dcdc_reg == 0) ? "DISABLED -> Safe LDO Mode Active" : "ENABLED");
    Serial.println(" Hardware Note      : Safe to run on boards WITHOUT external LC filters.");

    Serial.println("\r\n--- [3] RF CHANNELS & TIMING ---");
    Serial.println(" Active Channels    : 37, 38, 39 (Standard Primary Advert Channels)");
    Serial.println(" Channel Frequencies: Ch 37 = 2402 MHz | Ch 38 = 2426 MHz | Ch 39 = 2480 MHz");
    Serial.printf(" Advert Interval    : %u ms (%u units)\r\n",
                  STANDALONE_ADV_INTERVAL_MS, STANDALONE_ADV_INTERVAL_UNITS);
    Serial.printf(" Radio TX Power     : %+d dBm\r\n", Bluefruit.getTxPower());
}

static void print_packet_breakdown(void) {
    Serial.println("\r\n--- [4] ADVERTISING PACKET DECODE ---");
    Serial.println(" [Byte 00-02] Flags AD Structure:");
    Serial.println("   Length: 0x02 | Type: 0x01 (Flags) | Value: 0x06 (LE General Disc, No BR/EDR)");
    Serial.println(" [Byte 03-29] Apple iBeacon Structure:");
    Serial.println("   Length: 0x1A (26 bytes) | Type: 0xFF (Manufacturer Specific)");
    Serial.println("   Company ID : 0x004C (Apple Inc.)");
    Serial.println("   Beacon Type: 0x02 | Subtype Length: 0x15 (21 bytes)");
    Serial.print(  "   Proximity  : ");
    for (int i = 0; i < 16; i++) {
        Serial.printf("%02X", TEST_BEACON_UUID[i]);
        if (i == 3 || i == 5 || i == 7 || i == 9) Serial.print("-");
    }
    Serial.println();
    Serial.printf("   Major ID   : 0x%04X (%u)\r\n", TEST_BEACON_MAJOR, TEST_BEACON_MAJOR);
    Serial.printf("   Minor ID   : 0x%04X (%u)\r\n", TEST_BEACON_MINOR, TEST_BEACON_MINOR);
    Serial.printf("   1m Cal. RSSI: %d dBm (0x%02X)\r\n", TEST_BEACON_RSSI_1M, (uint8_t)TEST_BEACON_RSSI_1M);
    Serial.println("------------------------------------------------------------\r\n");
}

static void handle_interactive_terminal(void) {
    if (!Serial.available()) return;

    char cmd = Serial.read();
    switch (cmd) {
        case 'b':
        case 'B': {
            uint16_t vdd = read_internal_vdd_mv();
            Serial.printf("[TEST-CMD] Instant VDD Read: %u mV\r\n", vdd);
            break;
        }

        case 'p':
        case 'P':
            print_packet_breakdown();
            break;

        case 'c':
        case 'C':
            print_power_and_channels();
            break;

        case 'i':
        case 'I':
            print_silicon_info();
            break;

        case 'h':
        case 'H':
        case '?':
            Serial.println("\r\n=== Interactive Diagnostic Commands ===");
            Serial.println("  'b' : Read internal VDD voltage via SAADC");
            Serial.println("  'p' : Print raw iBeacon payload breakdown");
            Serial.println("  'c' : Print RF channel mask and power status");
            Serial.println("  'i' : Print MCU silicon, MAC, and memory info");
            Serial.println("  'h' : Show this help menu\r\n");
            break;

        default:
            break;
    }
}

// ============================================================================
// ARDUINO SETUP & LOOP
// ============================================================================

void setup() {
    Serial.begin(115200);

    // Allow USB CDC enumeration if plugged into PC
    uint32_t t_end = millis() + 2500;
    while (!Serial && millis() < t_end) {
        yield();
    }

    print_banner();

    // Initialize BLE Stack
    Bluefruit.begin(1, 0);

    // Keep both stages in LDO mode on modules without external buck inductors.
    const uint32_t reg1 = sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE);
    if (reg1 != NRF_SUCCESS) {
        Serial.printf("[POWER] Could not disable REG1 DC-DC: %lu\r\n", (unsigned long)reg1);
    }
#if defined(POWER_DCDCEN0_DCDCEN_Msk)
    const uint32_t reg0 = sd_power_dcdc0_mode_set(NRF_POWER_DCDC_DISABLE);
    if (reg0 != NRF_SUCCESS) {
        Serial.printf("[POWER] Could not disable REG0 DC-DC: %lu\r\n", (unsigned long)reg0);
    }
#endif

    Bluefruit.setTxPower(STANDALONE_TX_POWER_DBM);
    Bluefruit.setName(STANDALONE_DEVICE_NAME);

    // Setup Beacon Advertising
    Bluefruit.Advertising.stop();
    Bluefruit.Advertising.clearData();
    Bluefruit.ScanResponse.clearData();

    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
    Bluefruit.Advertising.setBeacon(s_test_beacon);

    Bluefruit.ScanResponse.addName();

    Bluefruit.Advertising.setInterval(STANDALONE_ADV_INTERVAL_UNITS, STANDALONE_ADV_INTERVAL_UNITS);
    Bluefruit.Advertising.setFastTimeout(0);
    Bluefruit.Advertising.start(0);

    print_silicon_info();
    print_power_and_channels();
    print_packet_breakdown();

    Serial.printf("[READY] Standalone beacon advertising every %u ms.\r\n", STANDALONE_ADV_INTERVAL_MS);
    Serial.println("Type 'h' for interactive test commands.\r\n");
}

void loop() {
    uint32_t now = millis();

    // Check for interactive user commands via Serial
    handle_interactive_terminal();

    // Report once per configured advertising interval.
    if ((now - s_last_log_ms) >= STANDALONE_ADV_INTERVAL_MS) {
        s_tx_heartbeat_count += (now - s_last_log_ms) / STANDALONE_ADV_INTERVAL_MS;
        s_last_log_ms = now;

        uint16_t vdd = read_internal_vdd_mv();
        Serial.printf("[BENCH-MONITOR] Uptime: %06lus | VDD: %umV | Approx Bursts: %-6lu\r\n",
                      now / 1000, vdd, s_tx_heartbeat_count);
    }

    // Yield to FreeRTOS low-power sleep
    yield();
}
