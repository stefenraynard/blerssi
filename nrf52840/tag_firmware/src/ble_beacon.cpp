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

// 2. Custom Asset Tracking Control Service - 128-bit UUID
// 0000FD20-0000-1000-8000-00805F9B34FB
const uint8_t CUSTOM_ALERT_SVC_UUID[16] = {
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x20, 0xFD, 0x00, 0x00, 0x00, 0x00
};
// Characteristic UUID 0xFD21: Alert Duration & Frequency Control
const uint8_t CUSTOM_ALERT_CHAR_UUID[16] = {
    0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x21, 0xFD, 0x00, 0x00, 0x00, 0x00
};

static BLEService s_custom_svc(CUSTOM_ALERT_SVC_UUID);
static BLECharacteristic s_custom_alert_char(CUSTOM_ALERT_CHAR_UUID);

// Beacon instance
static uint8_t s_beacon_uuid[16] = BEACON_UUID;
static BLEBeacon s_beacon(s_beacon_uuid, BEACON_MAJOR, BEACON_MINOR, BEACON_TX_POWER_1M);

// Connection and State Tracking
static uint16_t s_conn_handle = BLE_CONN_HANDLE_INVALID;
static uint32_t s_conn_start_ms = 0;
static uint32_t s_tx_counter = 0;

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
// Internal Power Management: DC-DC Configuration
// ============================================================================

static void configure_internal_power(void) {
#ifdef TAG_BARE_MODULE
    // Keep the bare-module target in LDO mode; it may lack buck inductors.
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
#else
    LOG_PRINTLN("[POWER] Configuring Internal DC-DC Buck Regulators...");

    // 1. Enable REG1 DC-DC (Core / Radio supply from VDD)
    // When SoftDevice is active, use official SoftDevice API sd_power_dcdc_mode_set
    uint32_t err = sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);
    if (err == NRF_SUCCESS) {
        LOG_PRINTLN("[POWER] REG1 DC-DC Enabled successfully via SoftDevice API.");
    } else {
        // Fallback directly to hardware register if SoftDevice call not accepted
        NRF_POWER->DCDCEN = (POWER_DCDCEN_DCDCEN_Enabled << POWER_DCDCEN_DCDCEN_Pos);
        LOG_PRINTLN("[POWER] REG1 DC-DC enabled via direct NRF_POWER->DCDCEN register.");
    }

    // 2. Enable REG0 DC-DC (High Voltage Mode when supplied from VDDH, e.g., USB / LiPo)
#if defined(POWER_DCDCEN0_DCDCEN_Msk)
    uint32_t err0 = sd_power_dcdc0_mode_set(NRF_POWER_DCDC_ENABLE);
    if (err0 == NRF_SUCCESS) {
        LOG_PRINTLN("[POWER] REG0 DC-DC (VDDH) Enabled successfully.");
    } else {
        NRF_POWER->DCDCEN0 = (POWER_DCDCEN0_DCDCEN_Enabled << POWER_DCDCEN0_DCDCEN_Pos);
        LOG_PRINTLN("[POWER] REG0 DC-DC enabled via direct NRF_POWER->DCDCEN0 register.");
    }
#endif

    // Verify Register Configuration
    bool reg1_on = (NRF_POWER->DCDCEN & POWER_DCDCEN_DCDCEN_Msk) == 
                   (POWER_DCDCEN_DCDCEN_Enabled << POWER_DCDCEN_DCDCEN_Pos);
    LOG_PRINTF("[POWER] DCDCEN Register Status: 0x%08lX (REG1 DC-DC Active = %s)\r\n", 
               (unsigned long)NRF_POWER->DCDCEN, reg1_on ? "YES" : "NO");
    LOG_PRINTLN("[POWER] Active radio peak current reduced from ~14.8mA (LDO) to ~4.8mA (DC-DC)!");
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

    // Fast return to ultra-low-power 2Hz advertising mode
    LOG_PRINTLN("[BLE] Resuming 2Hz (500ms) ultra-low-power beacon advertising.");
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

    /**
     * 5. Timing Parameters:
     * Fast Interval = 800 (500ms), Slow Interval = 800 (500ms)
     * Fast Timeout = 0 (Continuous advertising, never times out)
     */
    Bluefruit.Advertising.setInterval(BLE_ADV_INTERVAL_UNITS, BLE_ADV_INTERVAL_UNITS);
    Bluefruit.Advertising.setFastTimeout(0);

    // 6. Connectable Advertising Mode:
    // Starts 2.0 Hz connectable advertising. Radio listens for 150us after each burst.
    // Start advertising continuously
    Bluefruit.Advertising.start(0);

    LOG_PRINTF("[BLE] Advertising Started: Interval=%dms (2.0 Hz), TX Power=%d dBm\r\n",
               BLE_ADV_INTERVAL_MS, BLE_TX_POWER_DBM);
    LOG_PRINTLN("[BLE] Primary Channels: 37 (2402 MHz), 38 (2426 MHz), 39 (2480 MHz)");
}

// ============================================================================
// Public API Implementation
// ============================================================================

void ble_beacon_init(void) {
    LOG_PRINTLN("[BLE] Initializing Adafruit Bluefruit S140 SoftDevice Stack...");

    // Initialize Bluefruit with 1 Peripheral connection max, 0 Central connections
    Bluefruit.begin(1, 0);
    Bluefruit.setTxPower(BLE_TX_POWER_DBM);
    Bluefruit.setName(DEVICE_NAME);

    // Set connection event callbacks
    Bluefruit.Periph.setConnectCallback(connect_callback);
    Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

    // Enable hardware DC-DC buck converter to drastically reduce radio RX/TX current
    configure_internal_power();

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
    s_custom_svc.begin();

    s_custom_alert_char.setProperties(CHR_PROPS_WRITE_WO_RESP | CHR_PROPS_WRITE);
    s_custom_alert_char.setPermission(SECMODE_OPEN, SECMODE_OPEN);
    s_custom_alert_char.setFixedLen(3); // [Level, Duration_sec, Freq_Hz]
    s_custom_alert_char.setWriteCallback(on_custom_alert_write);
    s_custom_alert_char.begin();

    // 3. Configure and start 2Hz connectable beacon advertising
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

bool ble_beacon_is_connected(void) {
    return (s_conn_handle != BLE_CONN_HANDLE_INVALID);
}
