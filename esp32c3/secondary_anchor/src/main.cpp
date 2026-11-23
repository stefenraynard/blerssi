/**
 * @file main.cpp
 * @brief Secondary Anchor Firmware for ESP32-C3 BLE-RSSI Asset Tracking System
 *
 * Scans for the target nRF52840 BLE tag, extracts RSSI and transmission data,
 * and relays measurements to the Main Anchor via ultra-fast ESP-NOW packets.
 * Includes hardware task watchdog, BLE scan stall detection and recovery,
 * thread-safe FreeRTOS queueing, and clean serial telemetry.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <NimBLEDevice.h>
#include "AnchorProtocol.h"

// =============================================================================
// FIRMWARE CONFIGURATION & IDENTIFICATION
// =============================================================================
#ifndef CURRENT_ANCHOR_ID
#define CURRENT_ANCHOR_ID           ANCHOR_ID_SECONDARY_2  // Default: Anchor 2
#endif

#define FIRMWARE_NAME               "ESP32C3-Secondary-Anchor"
#define FIRMWARE_VERSION            "1.0.0"
#define QUEUE_SIZE                  16
#define WATCHDOG_TIMEOUT_SEC        10
#define TELEMETRY_INTERVAL_MS       5000   // Periodic status log

// Target MAC configuration (from protocol header or runtime override)
static const uint8_t TARGET_MAC_RAW[6] = CONFIG_TARGET_TAG_MAC;
static const char*   TARGET_SERVICE_UUID_STR = CONFIG_TARGET_SERVICE_UUID;
static char          TARGET_MAC_STR[18] = "CC:7B:5C:99:0F:A4";
static bool          hasTargetUUID = false;

// Main Anchor MAC address destination for unicast ESP-NOW
static uint8_t main_anchor_mac[6] = CONFIG_MAIN_ANCHOR_MAC;

// =============================================================================
// GLOBAL STATE & OBJECTS
// =============================================================================
static NimBLEScan*          pBLEScan = nullptr;
static NimBLEUUID*          pTargetUUID = nullptr;
static QueueHandle_t        packetQueue = nullptr;
static uint32_t             sequenceNumber = 0;
static volatile uint32_t    totalPacketsSent = 0;
static volatile uint32_t    totalPacketsSuccess = 0;
static volatile uint32_t    totalPacketsFailed = 0;
static volatile uint32_t    lastScanActivityTime = 0;
static uint32_t             lastTelemetryTime = 0;
static bool                 mainAnchorPeerAdded = false;

// =============================================================================
// FORWARD DECLARATIONS
// =============================================================================
void initWatchdog();
void initWiFiEspNow();
void initBLEScan();
void restartBLEScan();
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status);
bool isTargetDevice(NimBLEAdvertisedDevice* advertisedDevice);

// =============================================================================
// BLE ADVERTISED DEVICE CALLBACK
// =============================================================================
class AdvertisedDeviceCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* advertisedDevice) override {
        lastScanActivityTime = millis();

        if (!isTargetDevice(advertisedDevice)) {
            return;
        }

        // Target Tag detected! Extract RSSI and transmission data
        EspNowRssiPacket_t packet;
        memset(&packet, 0, sizeof(packet));

        packet.magic        = ESPNOW_PACKET_MAGIC;
        packet.version      = PROTOCOL_VERSION;
        packet.anchor_id    = CURRENT_ANCHOR_ID;
        packet.rssi         = (int8_t)advertisedDevice->getRSSI();
        packet.tx_power     = advertisedDevice->haveTXPower() ? (int8_t)advertisedDevice->getTXPower() : 0;
        packet.seq          = ++sequenceNumber;
        packet.timestamp_ms = millis();

        // Extract 6-byte raw MAC from address string for binary representation
        std::string addrStr = advertisedDevice->getAddress().toString();
        unsigned int b[6];
        if (sscanf(addrStr.c_str(), "%02x:%02x:%02x:%02x:%02x:%02x",
                   &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
            for (int i = 0; i < 6; i++) {
                packet.tag_mac[i] = (uint8_t)b[i];
            }
        } else {
            memcpy(packet.tag_mac, TARGET_MAC_RAW, 6);
        }

        // Finalize CRC16 checksum
        finalize_packet(&packet);

        // Push to FreeRTOS queue without blocking callback
        if (packetQueue != nullptr) {
            if (xQueueSend(packetQueue, &packet, 0) != pdTRUE) {
                // Queue full: log warning (drop sample rather than stalling scan callback)
                Serial.println(F("[WARN] Packet queue overflow, dropping sample"));
            }
        }
    }
};

// =============================================================================
// DEVICE FILTERING LOGIC
// =============================================================================
bool isTargetDevice(NimBLEAdvertisedDevice* advertisedDevice) {
    TagFilterMode_t mode = CONFIG_TAG_FILTER_MODE;

    bool macMatch = false;
    bool uuidMatch = false;

    // Fast case-insensitive MAC string comparison
    std::string devAddr = advertisedDevice->getAddress().toString();
    if (strcasecmp(devAddr.c_str(), TARGET_MAC_STR) == 0) {
        macMatch = true;
    }

    // Check Service UUID match if advertised
    if (hasTargetUUID && pTargetUUID != nullptr && advertisedDevice->haveServiceUUID()) {
        if (advertisedDevice->isAdvertisingService(*pTargetUUID)) {
            uuidMatch = true;
        }
    }

    // Apple iBeacon match. The nRF52840 tag advertises iBeacon manufacturer
    // data, not a GATT service UUID, so the service-UUID check above can
    // never match it. Layout:
    //   [0..1] company ID 0x004C (little endian), [2] subtype 0x02,
    //   [3] length 0x15, [4..19] 16-byte proximity UUID.
    static const uint8_t targetBeaconUUID[16] = CONFIG_TARGET_IBEACON_UUID;
    bool beaconMatch = false;
    if (advertisedDevice->haveManufacturerData()) {
        std::string mfg = advertisedDevice->getManufacturerData();
        if (mfg.size() >= 20) {
            const uint8_t *p = reinterpret_cast<const uint8_t*>(mfg.data());
            if (p[0] == 0x4C && p[1] == 0x00 && p[2] == 0x02 && p[3] == 0x15 &&
                memcmp(p + 4, targetBeaconUUID, 16) == 0) {
                beaconMatch = true;
            }
        }
    }

    switch (mode) {
        case FILTER_MODE_MAC_ONLY:
            return macMatch;
        case FILTER_MODE_UUID_ONLY:
            return (uuidMatch || beaconMatch);
        case FILTER_MODE_MAC_OR_UUID:
            return (macMatch || uuidMatch || beaconMatch);
        case FILTER_MODE_PROMISCUOUS:
            return true;
        default:
            return macMatch;
    }
}

// =============================================================================
// ESP-NOW TRANSMIT CALLBACK
// =============================================================================
void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    totalPacketsSent++;
    if (status == ESP_NOW_SEND_SUCCESS) {
        totalPacketsSuccess++;
    } else {
        totalPacketsFailed++;
    }
}

// =============================================================================
// WATCHDOG INITIALIZATION
// =============================================================================
void initWatchdog() {
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
    esp_task_wdt_config_t twdt_config = {
        .timeout_ms = WATCHDOG_TIMEOUT_SEC * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_err_t err = esp_task_wdt_init(&twdt_config);
    if (err == ESP_ERR_INVALID_STATE) {
        // Arduino core 3.x may have initialized the TWDT already; update it.
        err = esp_task_wdt_reconfigure(&twdt_config);
    }
#else
    esp_err_t err = esp_task_wdt_init(WATCHDOG_TIMEOUT_SEC, true);
#endif
    if (err != ESP_OK) {
        Serial.printf("[WDT] Init failed: %s\n", esp_err_to_name(err));
        return;
    }

    err = esp_task_wdt_add(NULL); // Register main loop task
    if (err == ESP_OK) {
        Serial.printf("[WDT] Task Watchdog Timer initialized (%ds)\n", WATCHDOG_TIMEOUT_SEC);
    } else if (err == ESP_ERR_INVALID_ARG) {
        // Already subscribed by the Arduino core - still a valid watchdog setup.
        Serial.printf("[WDT] Loop task already subscribed (%ds timeout)\n", WATCHDOG_TIMEOUT_SEC);
    } else {
        Serial.printf("[WDT] Failed to subscribe loop task: %s\n", esp_err_to_name(err));
    }
}

// =============================================================================
// WI-FI & ESP-NOW SETUP
// =============================================================================
void initWiFiEspNow() {
    Serial.println(F("[WIFI] Initializing Station Mode for ESP-NOW..."));
    
    // Set Wi-Fi to Station mode without connecting to any AP
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    // Lock Wi-Fi radio to configured channel (critical for ESP-NOW)
    esp_wifi_set_promiscuous(true);
    esp_err_t chanErr = esp_wifi_set_channel(CONFIG_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (chanErr == ESP_OK) {
        Serial.printf("[WIFI] Operating Channel locked to %d\n", CONFIG_WIFI_CHANNEL);
    } else {
        Serial.printf("[WIFI] Failed to set channel: 0x%X\n", chanErr);
    }

    uint8_t baseMac[6];
    WiFi.macAddress(baseMac);
    Serial.printf("[WIFI] Secondary Anchor MAC: %02X:%02X:%02X:%02X:%02X:%02X\n",
                  baseMac[0], baseMac[1], baseMac[2], baseMac[3], baseMac[4], baseMac[5]);

    // Initialize ESP-NOW
    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[ERROR] ESP-NOW initialization failed! Rebooting..."));
        delay(2000);
        ESP.restart();
    }
    Serial.println(F("[ESP-NOW] Initialized successfully"));

    // Register TX callback
    esp_now_register_send_cb(onDataSent);

    // Register Main Anchor as ESP-NOW peer
    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, main_anchor_mac, 6);
    peerInfo.channel = CONFIG_WIFI_CHANNEL;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) == ESP_OK) {
        mainAnchorPeerAdded = true;
        char macStr[18];
        mac_to_string(main_anchor_mac, macStr, sizeof(macStr));
        Serial.printf("[ESP-NOW] Main Anchor peer registered: %s (Channel %d)\n", macStr, CONFIG_WIFI_CHANNEL);
    } else {
        Serial.println(F("[WARN] Failed to register Main Anchor peer! Check peer configuration."));
    }
}

// =============================================================================
// BLE SCAN INITIALIZATION
// =============================================================================
void initBLEScan() {
    Serial.println(F("[BLE] Initializing NimBLE Scanner..."));

    char devName[32];
    snprintf(devName, sizeof(devName), "Anchor_%d", CURRENT_ANCHOR_ID);
    NimBLEDevice::init(devName);
    NimBLEDevice::setPower(ESP_PWR_LVL_P9); // Max TX power for sensitivity

    pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new AdvertisedDeviceCallbacks());
    
    // Crucial for continuous RSSI tracking: disable duplicate filtering!
    pBLEScan->setDuplicateFilter(false);
    pBLEScan->setActiveScan(BLE_ACTIVE_SCAN);
    pBLEScan->setInterval(BLE_SCAN_INTERVAL_MS);
    pBLEScan->setWindow(BLE_SCAN_WINDOW_MS);

    Serial.printf("[BLE] Scan parameters: Interval %d ms, Window %d ms (Duty: %d%%)\n",
                  BLE_SCAN_INTERVAL_MS, BLE_SCAN_WINDOW_MS,
                  (BLE_SCAN_WINDOW_MS * 100) / BLE_SCAN_INTERVAL_MS);

    lastScanActivityTime = millis();
    restartBLEScan();
}

void restartBLEScan() {
    if (!pBLEScan) return;
    pBLEScan->stop();
    delay(50);
    // IMPORTANT: use the 3-argument overload. `start(0, false)` selects the
    // blocking overload (start(duration, is_continue)) which waits forever
    // with duration = 0 and trips the task watchdog. Passing nullptr as the
    // completion callback starts a continuous scan without blocking.
    pBLEScan->start(0, nullptr, false);
    if (pBLEScan->isScanning()) {
        Serial.println(F("[BLE] Continuous scan started successfully"));
        lastScanActivityTime = millis();
    } else {
        Serial.println(F("[ERROR] Failed to start BLE scan!"));
    }
}

// =============================================================================
// ARDUINO SETUP
// =============================================================================
void setup() {
    Serial.begin(115200);
    delay(1000);

    Serial.println();
    Serial.println(F("=================================================="));
    Serial.printf("  %s v%s\n", FIRMWARE_NAME, FIRMWARE_VERSION);
    Serial.printf("  Configured as Anchor ID: %d\n", CURRENT_ANCHOR_ID);
    Serial.println(F("=================================================="));

    // Initialize Target Filters
    mac_to_string(TARGET_MAC_RAW, TARGET_MAC_STR, sizeof(TARGET_MAC_STR));
    if (TARGET_SERVICE_UUID_STR != nullptr && strlen(TARGET_SERVICE_UUID_STR) > 0) {
        pTargetUUID = new NimBLEUUID(TARGET_SERVICE_UUID_STR);
        hasTargetUUID = true;
    }
    Serial.printf("[CONFIG] Target Tag MAC: %s\n", TARGET_MAC_STR);
    if (hasTargetUUID) {
        Serial.printf("[CONFIG] Target Service UUID: %s\n", TARGET_SERVICE_UUID_STR);
    }

    // Create FreeRTOS Queue for thread-safe packet passing
    packetQueue = xQueueCreate(QUEUE_SIZE, sizeof(EspNowRssiPacket_t));
    if (packetQueue == nullptr) {
        Serial.println(F("[FATAL] Could not create packet queue! Halting..."));
        while (1) { delay(1000); }
    }

    // Initialize subsystems
    initWatchdog();
    initWiFiEspNow();
    initBLEScan();

    Serial.println(F("[SYSTEM] Secondary Anchor fully operational."));
}

// =============================================================================
// MAIN EXECUTION LOOP
// =============================================================================
void loop() {
    // 1. Reset Watchdog
    esp_task_wdt_reset();

    // 2. Process queued packets and transmit via ESP-NOW
    EspNowRssiPacket_t packet;
    if (xQueueReceive(packetQueue, &packet, pdMS_TO_TICKS(10)) == pdTRUE) {
        esp_err_t result = esp_now_send((uint8_t*)main_anchor_mac, (uint8_t*)&packet, sizeof(packet));
        
        char tagMacStr[18];
        mac_to_string(packet.tag_mac, tagMacStr, sizeof(tagMacStr));

        if (result == ESP_OK) {
            Serial.printf("[ANCHOR %d][TX] Tag: %s | RSSI: %d dBm | Seq: %lu | Status: OK\n",
                          CURRENT_ANCHOR_ID, tagMacStr, packet.rssi, (unsigned long)packet.seq);
        } else {
            Serial.printf("[ANCHOR %d][TX] Tag: %s | RSSI: %d dBm | Seq: %lu | Send Error: 0x%X\n",
                          CURRENT_ANCHOR_ID, tagMacStr, packet.rssi, (unsigned long)packet.seq, result);
        }
    }

    // 3. BLE Scan Stall Detection & Recovery
    uint32_t now = millis();
    if (now - lastScanActivityTime > BLE_SCAN_STALL_TIMEOUT_MS) {
        Serial.println(F("[WARN] BLE scan inactivity detected. Restarting BLE scanner..."));
        restartBLEScan();
    }

    // 4. Periodic Status Telemetry
    if (now - lastTelemetryTime > TELEMETRY_INTERVAL_MS) {
        lastTelemetryTime = now;
        Serial.printf("[STATUS] Anchor %d | Uptime: %lu s | Packets TX: %lu | Success: %lu | Fail: %lu | Heap: %lu B\n",
                      CURRENT_ANCHOR_ID,
                      (unsigned long)(now / 1000),
                      (unsigned long)totalPacketsSent,
                      (unsigned long)totalPacketsSuccess,
                      (unsigned long)totalPacketsFailed,
                      (unsigned long)ESP.getFreeHeap());
    }
}
