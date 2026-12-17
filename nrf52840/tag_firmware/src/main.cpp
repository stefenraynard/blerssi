/**
 * @file main.cpp
 * @brief Main Application Firmware for nRF52840 Asset Tracking Tag.
 *
 * Implements:
 *   - Connectable BLE beaconing on channels 37, 38, 39 at the configured interval
 *   - Internal LDO mode with both DC-DC stages disabled
 *   - Connectable GATT Immediate Alert Service (IAS 0x1802) for downlink buzzer/LED trigger
 *   - Non-blocking synchronous Buzzer and LED state machine (0% delay blocking)
 *   - Internal SAADC VDD battery monitoring
 *   - Interactive Serial UART logging & bench debugging commands
 */

#include <Arduino.h>
#include <bluefruit.h>
#include <nrf_gpio.h>
#include "config.h"
#include "buzzer_led.h"
#include "battery.h"
#include "ble_beacon.h"

static constexpr uint32_t TELEMETRY_INTERVAL_MS = 5000;
static constexpr uint32_t ALERT_UPDATE_INTERVAL_MS = 5;
static constexpr uint32_t INTERACTIVE_UPDATE_INTERVAL_MS = 20;

static uint32_t s_last_telemetry_ms = 0;

// Print a clean, formatted ASCII Boot Banner
static void print_boot_banner(void) {
    LOG_PRINTLN("\r\n=======================================================");
    LOG_PRINTLN("    nRF52840 ULTRA-LOW-POWER ASSET TRACKING TAG        ");
    LOG_PRINTLN("              FIRMWARE VERSION: " FIRMWARE_VERSION);
    LOG_PRINTLN("=======================================================");
    LOG_PRINTF(" Device Name      : " DEVICE_NAME_PREFIX "%u\r\n", (unsigned)BEACON_MINOR);
    LOG_PRINTF(" Target Platform  : Nordic nRF52840 (ARM Cortex-M4F @ 64MHz)\r\n");
    LOG_PRINTF(" BLE Advertising  : %u ms interval\r\n", BLE_ADV_INTERVAL_MS);
    LOG_PRINTF(" Primary Channels : 37, 38, 39 (Standard BLE Advert Channels)\r\n");
    LOG_PRINTF(" Radio TX Power   : %+d dBm\r\n", BLE_TX_POWER_DBM);
    LOG_PRINTF(" Beacon Format    : Apple iBeacon (0x004C)\r\n");
    LOG_PRINTF(" Proximity UUID   : FDA50693-A4E2-4FB1-AFCF-C6EB07647825\r\n");
    LOG_PRINTF(" Major / Minor    : 0x%04X (%u) / 0x%04X (%u)\r\n", 
               BEACON_MAJOR, BEACON_MAJOR, BEACON_MINOR, BEACON_MINOR);
    LOG_PRINTF(" Calibrated RSSI  : %d dBm at 1m\r\n", BEACON_TX_POWER_1M);
    LOG_PRINTF(" Downlink Support : BLE IAS (UUID 0x1802) & Custom (0xFD20)\r\n");
    LOG_PRINTF(" Alert Hardware   : LED Pin=%d, Active Buzzer Pin=%d\r\n", 
               PIN_ALERT_LED, PIN_ALERT_BUZZER);
    LOG_PRINTLN("=======================================================\r\n");
}

// Print device unique MAC Address and chip details
static void print_device_identity(void) {
    ble_gap_addr_t mac;
    sd_ble_gap_addr_get(&mac);

    LOG_PRINTF("[SYS] BLE MAC Address: %02X:%02X:%02X:%02X:%02X:%02X (%s)\r\n",
               mac.addr[5], mac.addr[4], mac.addr[3], 
               mac.addr[2], mac.addr[1], mac.addr[0],
               (mac.addr_type == BLE_GAP_ADDR_TYPE_RANDOM_STATIC) ? "Random Static" : "Public");

    uint32_t dev_id_high = NRF_FICR->DEVICEID[1];
    uint32_t dev_id_low  = NRF_FICR->DEVICEID[0];
    LOG_PRINTF("[SYS] Hardware Chip ID: 0x%08lX%08lX\r\n", dev_id_high, dev_id_low);
}

// Handle interactive Serial debugging commands from developer
static void handle_serial_commands(void) {
    if (!Serial.available()) return;

    char cmd = Serial.read();
    switch (cmd) {
        case 't':
        case 'T':
            LOG_PRINTLN("\r\n[SERIAL-CMD] Manual High Alert Test (5s @ 2Hz Buzzer + LED)...");
            buzzer_led_trigger(5000, 2, ALERT_LEVEL_HIGH);
            break;

        case 'm':
        case 'M':
            LOG_PRINTLN("\r\n[SERIAL-CMD] Manual Mild Alert Test (5s @ 2Hz LED Only)...");
            buzzer_led_trigger(5000, 2, ALERT_LEVEL_MILD);
            break;

        case 's':
        case 'S':
            LOG_PRINTLN("\r\n[SERIAL-CMD] Manual Alert Stop Requested.");
            buzzer_led_stop();
            break;

        case 'b':
        case 'B': {
            uint16_t mv = battery_read_mv();
            uint8_t pct = battery_mv_to_percent(mv);
            LOG_PRINTF("\r\n[SERIAL-CMD] Battery Status: %u mV (%u%%)\r\n", mv, pct);
            break;
        }

        case 'd':
        case 'D': {
            bool dcdc_en = (NRF_POWER->DCDCEN & POWER_DCDCEN_DCDCEN_Msk) != 0;
            LOG_PRINTLN("\r\n[SERIAL-CMD] Register Dump:");
            LOG_PRINTF(" - NRF_POWER->DCDCEN  : 0x%08lX (DC-DC Enabled = %s)\r\n", 
                       (unsigned long)NRF_POWER->DCDCEN, dcdc_en ? "YES" : "NO");
#if defined(POWER_DCDCEN0_DCDCEN_Msk)
            const bool dcdc0_en = (NRF_POWER->DCDCEN0 & POWER_DCDCEN0_DCDCEN_Msk) != 0;
            LOG_PRINTF(" - NRF_POWER->DCDCEN0 : 0x%08lX (DC-DC Enabled = %s)\r\n",
                       (unsigned long)NRF_POWER->DCDCEN0, dcdc0_en ? "YES" : "NO");
#endif
            LOG_PRINTF(" - Alert State Active : %s\r\n", buzzer_led_is_active() ? "YES" : "NO");
            const uint32_t buzzer_pin = g_ADigitalPinMap[PIN_ALERT_BUZZER];
            uint32_t pin_index = buzzer_pin;
            NRF_GPIO_Type* const gpio_port = nrf_gpio_pin_port_decode(&pin_index);
            const uint32_t pin_config = gpio_port->PIN_CNF[pin_index];
            // Connect the input buffer briefly to sample the pad without changing its drive.
            gpio_port->PIN_CNF[pin_index] = pin_config & ~GPIO_PIN_CNF_INPUT_Msk;
            delayMicroseconds(2);
            const bool pad_high = nrf_gpio_pin_read(buzzer_pin);
            gpio_port->PIN_CNF[pin_index] = pin_config;
            LOG_PRINTF(" - Buzzer P%lu.%02lu    : mode=%s, output latch=%s, pad=%s, active=%s\r\n",
                       (unsigned long)(buzzer_pin / 32), (unsigned long)(buzzer_pin % 32),
                       (pin_config & GPIO_PIN_CNF_DIR_Msk) ? "OUTPUT" : "INPUT",
                       nrf_gpio_pin_out_read(buzzer_pin) ? "HIGH" : "LOW",
                       pad_high ? "HIGH" : "LOW",
                       BUZZER_ACTIVE_LEVEL == HIGH ? "HIGH" : "LOW");
            LOG_PRINTF(" - BLE Connected      : %s\r\n", ble_beacon_is_connected() ? "YES" : "NO");
            LOG_PRINTF(" - Estimated TX Bursts: %lu\r\n", ble_beacon_get_tx_count());
            break;
        }

        case 'h':
        case 'H':
        case '?':
            LOG_PRINTLN("\r\n--- Interactive Commands ---");
            LOG_PRINTLN("  't' : Trigger 5-sec High Alert (Buzzer + LED)");
            LOG_PRINTLN("  'm' : Trigger 5-sec Mild Alert (LED only)");
            LOG_PRINTLN("  's' : Stop active alert");
            LOG_PRINTLN("  'b' : Read battery voltage");
            LOG_PRINTLN("  'd' : Dump power registers & BLE status");
            LOG_PRINTLN("  'h' : Display this help menu\r\n");
            break;

        default:
            break;
    }
}

void setup() {
    Serial.begin(SERIAL_BAUD_RATE);
    // Set both alert outputs inactive before waiting for USB serial.
    buzzer_led_init();
    // Allow USB serial time to enumerate when a cable is powering VBUS.
    const uint32_t serial_start_ms = millis();
    while ((NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) &&
           !Serial && millis() - serial_start_ms < 2000) {
        delay(10);
    }

    // 2. Display startup banner
    print_boot_banner();

    // 3. Check the LED while keeping the buzzer idle.
    buzzer_led_self_test();

    // 4. Initialize Battery Monitoring
    battery_init();
    uint16_t initial_batt_mv = battery_read_mv();
    uint8_t initial_batt_pct = battery_mv_to_percent(initial_batt_mv);
    LOG_PRINTF("[SYS] Initial Battery: %u mV (~%u%%)\r\n", initial_batt_mv, initial_batt_pct);

    // 5. Initialize BLE, select LDO mode, and register the alert services.
    ble_beacon_init();
    print_device_identity();

    // Push initial telemetry to advertising scan response
    ble_beacon_update_telemetry(initial_batt_mv, initial_batt_pct);
    s_last_telemetry_ms = millis();

    LOG_PRINTLN("[SYS] System Initialization Complete. Entering ultra-low-power beacon loop.\r\n");
}

void loop() {
    uint32_t now = millis();

    // 1. Non-blocking Buzzer and LED State Machine update
    buzzer_led_update();

    // 2. BLE Connection Guard & Watchdog processing
    ble_beacon_process();

    // 3. Handle interactive Serial UART debugging commands
    handle_serial_commands();

    // 4. Periodic Telemetry Refresh and Heartbeat Log
    if ((now - s_last_telemetry_ms) >= TELEMETRY_INTERVAL_MS) {
        s_last_telemetry_ms = now;

        uint16_t batt_mv = battery_read_mv();
        uint8_t batt_pct = battery_mv_to_percent(batt_mv);
        ble_beacon_update_telemetry(batt_mv, batt_pct);

        LOG_PRINTF("[HEARTBEAT] Time=%lums | Battery=%umV (%u%%) | Alerts=%s | Conn=%s | TXs=%lu\r\n",
                   now, batt_mv, batt_pct,
                   buzzer_led_is_active() ? "ACTIVE" : "IDLE",
                   ble_beacon_is_connected() ? "CONNECTED" : "BEACONING",
                   ble_beacon_get_tx_count());
    }

    // Block the loop so FreeRTOS can enter tickless idle while SoftDevice advertises.
    const uint32_t telemetry_elapsed_ms = millis() - s_last_telemetry_ms;
    if (telemetry_elapsed_ms >= TELEMETRY_INTERVAL_MS) {
        return;
    }
    uint32_t wait_ms = TELEMETRY_INTERVAL_MS - telemetry_elapsed_ms;
    if (buzzer_led_is_active()) {
        wait_ms = min(wait_ms, ALERT_UPDATE_INTERVAL_MS);
    } else if (ble_beacon_is_connected() || Serial) {
        wait_ms = min(wait_ms, INTERACTIVE_UPDATE_INTERVAL_MS);
    }
    ble_beacon_wait_for_activity(wait_ms);
}
