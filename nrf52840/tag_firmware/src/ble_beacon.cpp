/**
 * @file ble_beacon.cpp
 * @brief Implementation of BLE Beacon and GATT Immediate Alert Downlink service.
 */

#include "ble_beacon.h"
#include "battery.h"

// ============================================================================
// BLE GATT Services & Characteristics
// ============================================================================

// 1. Standard BLE SIG Immediate Alert Service (IAS) - UUID 0x1802
static BLEService s_ias_service(UUID16_SVC_IMMEDIATE_ALERT);
static BLECharacteristic s_alert_level_char(UUID16_CHR_ALERT_LEVEL);

// 2. Asset Tracking Control Service. Match the gateway's Bluetooth-base UUIDs.
static BLEService s_custom_svc(uint16_t{0xFD20});
static BLECharacteristic s_custom_alert_char(uint16_t{0xFD21});

// Beacon instance
static uint8_t s_beacon_uuid[16] = BEACON_UUID;
static BLEBeacon s_beacon(s_beacon_uuid, BEACON_MAJOR, BEACON_MINOR, BEACON_TX_POWER_1M);

// Connection and State Tracking
static uint16_t s_conn_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t s_conn_start_ms = 0;
static uint32_t s_tx_counter = 0;
static TaskHandle_t s_tag_loop_task = nullptr;

// Telemetry Payload structure for Manufacturer Data / Scan Response
#pragma pack(push, 1)
struct TagTelemetryData {
    uint16_t company_id;   // 0x0059 (Nordic Semiconductor)
    uint16_t battery_mv;   // e.g. 3012 mV
    uint8_t  battery_pct;  // 0 - 100%
    uint8_t  alert_active; // 0 = idle, 1 = alert running
    uint32_t tx_count;     // advertising sequence count
};
#pragma pack(pop)

static TagTelemetryData s_telemetry = {
    .company_id = 0x0059,
    .battery_mv = 3000,
    .battery_pct = 100,
    .alert_active = 0,
    .tx_count = 0
};

// ============================================================================
// Internal Power Management: LDO Mode
// ============================================================================

static void disable_dc_dc(void) {
    // Use the SoftDevice API once Bluefruit has initialized S140.
    const uint32_t reg1 = sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE);
    if (reg1 != NRF_SUCCESS) {
        LOG_PRINTF("[POWER] Could not disable REG1 DC-DC: %lu\r\n", (unsigned long)reg1);
    }
#if defined(POWER_DCDCEN0_DCDCEN_Msk)
    const uint32_t reg0 = sd_power_dcdc0_mode_set(NRF_POWER_DCDC_DISABLE);
    if (reg0 != NRF_SUCCESS) {
        LOG_PRINTF("[POWER] Could not disable REG0 DC-DC: %lu\r\n", (unsigned long)reg0);
    }
#endif
}

// ============================================================================
// GATT Characteristic Write Callbacks
// ============================================================================

/**
 * @brief Callback for standard BLE Immediate Alert Service (IAS 0x1802 -> 0x2A06)
 * Payload is 1 byte:
 *   0x00: No Alert
 *   0x01: Mild Alert (LED only)
 *   0x02: High Alert (Buzzer + LED synchronous)
 */
static void on_ias_alert_level_write(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
    if (len < 1) return;
    uint8_t level_raw = data[0];
    LOG_PRINTF("[GATT] IAS Alert Level Write: 0x%02X from ConnHandle=%d\r\n", level_raw, conn_hdl);

    if (level_raw == 0) {
        buzzer_led_stop();
    } else if (level_raw == 1) {
        // Mild Alert: LED only for DEFAULT_ALERT_DURATION_MS at 2 Hz
        buzzer_led_trigger(DEFAULT_ALERT_DURATION_MS, DEFAULT_ALERT_FREQ_HZ, ALERT_LEVEL_MILD);
    } else {
        // High Alert: Synchronous Buzzer + LED for DEFAULT_ALERT_DURATION_MS at 2 Hz
        buzzer_led_trigger(DEFAULT_ALERT_DURATION_MS, DEFAULT_ALERT_FREQ_HZ, ALERT_LEVEL_HIGH);
    }
    xTaskNotifyGive(s_tag_loop_task);

    // ARCHITECTURAL OPTIMIZATION:
    // Promptly request disconnection to immediately return to ultra-low-power advertising mode!
    LOG_PRINTLN("[GATT] Command executed. Disconnecting client to resume ultra-low-power beaconing...");
    Bluefruit.disconnect(conn_hdl);
}

/**
 * @brief Callback for Custom Alert Control Characteristic (UUID 0xFD21)
 * Payload format (3 bytes):
 *   Byte 0: Alert Level (1 = Mild, 2 = High)
 *   Byte 1: Duration in seconds (e.g. 5, 10)
 *   Byte 2: Frequency in Hz (e.g. 2, 4)
 */
static void on_custom_alert_write(uint16_t conn_hdl, BLECharacteristic* chr, uint8_t* data, uint16_t len) {
    if (len < 1) return;
    uint8_t level = data[0];
    uint32_t duration_ms = (len >= 2) ? ((uint32_t)data[1] * 1000) : DEFAULT_ALERT_DURATION_MS;
    uint16_t freq_hz = (len >= 3) ? data[2] : DEFAULT_ALERT_FREQ_HZ;

    LOG_PRINTF("[GATT] Custom Alert Write: Level=%u, Duration=%lus, Freq=%uHz\r\n", 
               level, duration_ms / 1000, freq_hz);

    if (level == 0) {
        buzzer_led_stop();
    } else {
        buzzer_led_trigger(duration_ms, freq_hz, (level == 1) ? ALERT_LEVEL_MILD : ALERT_LEVEL_HIGH);
    }
    xTaskNotifyGive(s_tag_loop_task);

    // Immediately disconnect to preserve battery
    LOG_PRINTLN("[GATT] Custom command executed. Triggering fast disconnect.");
    Bluefruit.disconnect(conn_hdl);
}

// ============================================================================
// BLE Connection Callbacks
// ============================================================================

static void connect_callback(uint16_t conn_hdl) {
    s_conn_handle = conn_hdl;
    s_conn_start_ms = millis();
    xTaskNotifyGive(s_tag_loop_task);

    BLEConnection* conn = Bluefruit.Connection(conn_hdl);
    char peer_addr_str[18] = { 0 };
    if (conn) {
        ble_gap_addr_t peer_mac = conn->getPeerAddr();
        snprintf(peer_addr_str, sizeof(peer_addr_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 peer_mac.addr[5], peer_mac.addr[4], peer_mac.addr[3],
                 peer_mac.addr[2], peer_mac.addr[1], peer_mac.addr[0]);
    }

    LOG_PRINTF("[BLE] Central CONNECTED! ConnHandle=%d, Peer MAC='%s'\r\n", conn_hdl, peer_addr_str);
    LOG_PRINTLN("[BLE] Downlink IAS GATT Channel Open. Waiting for Alert Command...");
}

static void disconnect_callback(uint16_t conn_hdl, uint8_t reason) {
    LOG_PRINTF("[BLE] Central DISCONNECTED! ConnHandle=%d, Reason=0x%02X\r\n", conn_hdl, reason);
    s_conn_handle = BLE_CONN_HANDLE_INVALID;
    s_conn_start_ms = 0;
    xTaskNotifyGive(s_tag_loop_task);

    LOG_PRINTF("[BLE] Resuming beacon advertising at a %u ms interval.\r\n", BLE_ADV_INTERVAL_MS);
}

// ============================================================================
// Advertising Packet Configuration
// ============================================================================

static void setup_advertising_packet(void) {
    Bluefruit.Advertising.stop();
    Bluefruit.Advertising.clearData();
    Bluefruit.ScanResponse.clearData();

    // 1. Primary Advertising Flags: LE General Discoverable Mode, BR/EDR Not Supported
    Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);

    // 2. Set Transmit Power in Advertising Packet
    Bluefruit.Advertising.addTxPower();

    // 3. Apple iBeacon Payload Configuration (0x004C Apple Company ID is built-in)
    Bluefruit.Advertising.setBeacon(s_beacon);

    // 4. Scan Response Packet: Carries Device Name and Telemetry
    Bluefruit.ScanResponse.addName();
    Bluefruit.ScanResponse.addService(s_ias_service);
    
    // Add custom manufacturer telemetry to Scan Response (Battery mV, %, Alert state)
    Bluefruit.ScanResponse.addData(BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA, 
                                   &s_telemetry, sizeof(s_telemetry));

    // 5. Use the same configured interval in fast and slow mode.
    Bluefruit.Advertising.setInterval(BLE_ADV_INTERVAL_UNITS, BLE_ADV_INTERVAL_UNITS);
    Bluefruit.Advertising.setFastTimeout(0);

    // 6. Start continuous connectable advertising.
    Bluefruit.Advertising.start(0);

    LOG_PRINTF("[BLE] Advertising Started: Interval=%d ms, TX Power=%+d dBm\r\n",
               BLE_ADV_INTERVAL_MS, Bluefruit.getTxPower());
    LOG_PRINTLN("[BLE] Primary Channels: 37 (2402 MHz), 38 (2426 MHz), 39 (2480 MHz)");
}

// ============================================================================
// Public API Implementation
// ============================================================================

void ble_beacon_init(void) {
    LOG_PRINTLN("[BLE] Initializing Adafruit Bluefruit S140 SoftDevice Stack...");
    s_tag_loop_task = xTaskGetCurrentTaskHandle();

    // Initialize Bluefruit with 1 Peripheral connection max, 0 Central connections
    Bluefruit.begin(1, 0);
    disable_dc_dc();
    const uint32_t power_mode = sd_power_mode_set(NRF_POWER_MODE_LOWPWR);
    if (power_mode != NRF_SUCCESS) {
        LOG_PRINTF("[POWER] Could not select System ON low-power mode: %lu\r\n", (unsigned long)power_mode);
    }
    if (!Bluefruit.setTxPower(BLE_TX_POWER_DBM)) {
        LOG_PRINTF("[BLE] TX power setting rejected: %+d dBm\r\n", BLE_TX_POWER_DBM);
    }
    char device_name[sizeof(DEVICE_NAME_PREFIX) + 5]; // Decimal uint16_t is at most 5 digits.
    snprintf(device_name, sizeof(device_name), DEVICE_NAME_PREFIX "%u", (unsigned)BEACON_MINOR);
    Bluefruit.setName(device_name);

    // Set connection event callbacks
    Bluefruit.Periph.setConnectCallback(connect_callback);
    Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

    // 1. Setup Standard Immediate Alert Service (UUID 0x1802)
    LOG_PRINTLN("[GATT] Setting up Immediate Alert Service (UUID 0x1802)...");
    s_ias_service.begin();

    s_alert_level_char.setProperties(CHR_PROPS_WRITE_WO_RESP | CHR_PROPS_WRITE);
    s_alert_level_char.setPermission(SECMODE_OPEN, SECMODE_OPEN);
    s_alert_level_char.setFixedLen(1);
    s_alert_level_char.setWriteCallback(on_ias_alert_level_write);
    s_alert_level_char.begin();

    // 2. Setup Custom Alert Control Service (UUID 0xFD20)
    LOG_PRINTLN("[GATT] Setting up Custom Alert Control Service (UUID 0xFD20)...");
    const err_t service_status = s_custom_svc.begin();
    if (service_status == NRF_SUCCESS) {
        s_custom_alert_char.setProperties(CHR_PROPS_WRITE_WO_RESP | CHR_PROPS_WRITE);
        s_custom_alert_char.setPermission(SECMODE_OPEN, SECMODE_OPEN);
        s_custom_alert_char.setFixedLen(3); // [Level, Duration_sec, Freq_Hz]
        s_custom_alert_char.setWriteCallback(on_custom_alert_write);
        const err_t characteristic_status = s_custom_alert_char.begin();
        if (characteristic_status != NRF_SUCCESS) {
            LOG_PRINTF("[GATT] Could not register alert characteristic FD21: %lu\r\n",
                       (unsigned long)characteristic_status);
        }
    } else {
        LOG_PRINTF("[GATT] Could not register alert service FD20: %lu\r\n", (unsigned long)service_status);
    }

    // 3. Configure and start connectable beacon advertising.
    setup_advertising_packet();

    LOG_PRINTLN("[BLE] BLE Beacon & Downlink IAS Service Ready.");
}

void ble_beacon_update_telemetry(uint16_t battery_mv, uint8_t battery_pct) {
    s_tx_counter++;
    s_telemetry.battery_mv = battery_mv;
    s_telemetry.battery_pct = battery_pct;
    s_telemetry.alert_active = buzzer_led_is_active() ? 1 : 0;
    s_telemetry.tx_count = s_tx_counter;

    // Refresh Scan Response with latest live telemetry
    Bluefruit.ScanResponse.clearData();
    Bluefruit.ScanResponse.addName();
    Bluefruit.ScanResponse.addService(s_ias_service);
    Bluefruit.ScanResponse.addData(BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA,
                                   &s_telemetry, sizeof(s_telemetry));
}

void ble_beacon_process(void) {
    // Inactivity Watchdog: If a Central connects and holds the link open without
    // sending commands, automatically terminate connection after timeout to guard battery.
    if (s_conn_handle != BLE_CONN_HANDLE_INVALID) {
        if ((millis() - s_conn_start_ms) > BLE_CONN_TIMEOUT_MS) {
            LOG_PRINTLN("[BLE-GUARD] Connection inactivity watchdog expired. Auto-disconnecting!");
            Bluefruit.disconnect(s_conn_handle);
        }
    }
}

uint32_t ble_beacon_get_tx_count(void) {
    return s_tx_counter;
}

void ble_beacon_wait_for_activity(uint32_t timeout_ms) {
    const TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    ulTaskNotifyTake(pdTRUE, max(TickType_t{1}, ticks));
}

bool ble_beacon_is_connected(void) {
    return (s_conn_handle != BLE_CONN_HANDLE_INVALID);
}
