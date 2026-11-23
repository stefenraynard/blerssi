/**
 * @file main.cpp
 * @brief Main Anchor Firmware for ESP32-C3 BLE-RSSI Asset Tracking System
 *
 * Concurrently scans for local target BLE tag (Anchor 1), receives ESP-NOW RSSI packets
 * from Secondary Anchors (Anchor 2 and 3), aggregates multi-anchor readings into structured
 * JSON payloads, and publishes to MQTT over Wi-Fi.
 * Features Wi-Fi/ESP-NOW coexistence, non-blocking reconnection, task watchdog,
 * and robust queue-based concurrency.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <esp_task_wdt.h>
#include <esp_idf_version.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include "AnchorProtocol.h"

// =============================================================================
// FIRMWARE & NETWORK CONFIGURATION
// =============================================================================
#define FIRMWARE_NAME               "ESP32C3-Main-Anchor"
#define FIRMWARE_VERSION            "1.0.0"

// Wi-Fi Access Point Credentials
#ifndef CONFIG_WIFI_SSID
#define CONFIG_WIFI_SSID            "WIFI 2"
#endif

#ifndef CONFIG_WIFI_PASSWORD
#define CONFIG_WIFI_PASSWORD        "buatapa.88"
#endif

// MQTT Broker Credentials & Server
// This must be the LAN address of the PC running the Docker stack
// (`docker compose` publishes mosquitto on 0.0.0.0:1883).
// Override at build time without editing this file:
//   pio run -e main_anchor -D CONFIG_MQTT_BROKER='"192.168.18.39"'
#ifndef CONFIG_MQTT_BROKER
#define CONFIG_MQTT_BROKER          "192.168.18.39"
#endif

#ifndef CONFIG_MQTT_PORT
#define CONFIG_MQTT_PORT            1883
#endif

#ifndef CONFIG_MQTT_USER
#define CONFIG_MQTT_USER            "tracker"
#endif

#ifndef CONFIG_MQTT_PASS
#define CONFIG_MQTT_PASS            "tracker123"
#endif

#ifndef CONFIG_MQTT_CLIENT_ID
#define CONFIG_MQTT_CLIENT_ID       "ESP32C3_Main_Anchor_01"
#endif

// Maximum time PubSubClient may block waiting for a TCP/CONNACK response.
// Must stay well below WATCHDOG_TIMEOUT_SEC so a missing broker cannot trip
// the task watchdog.
#ifndef CONFIG_MQTT_SOCKET_TIMEOUT_SEC
#define CONFIG_MQTT_SOCKET_TIMEOUT_SEC  2
#endif

#ifndef CONFIG_MQTT_BASE_TOPIC
#define CONFIG_MQTT_BASE_TOPIC      "tracker/tag"
#endif

// Timing & Aggregation Parameters
#define AGGREGATION_INTERVAL_MS     250     // Flush aggregated report every 250ms (responsive forwarding)
#define STALE_READING_TIMEOUT_MS    8000    // Drop/flag anchor readings older than 8 seconds (allows ~2 missed 3s beacons)
#define WIFI_RETRY_INTERVAL_MS      5000    // Non-blocking Wi-Fi reconnect retry
#define MQTT_RETRY_INTERVAL_MS      3000    // Non-blocking MQTT reconnect retry
#define WATCHDOG_TIMEOUT_SEC        15      // Hardware Task Watchdog timeout
#define QUEUE_CAPACITY              32      // Queue size for incoming RSSI packets

// Target MAC configuration (from protocol header or runtime override)
static const uint8_t TARGET_MAC_RAW[6] = CONFIG_TARGET_TAG_MAC;
static const char*   TARGET_SERVICE_UUID_STR = CONFIG_TARGET_SERVICE_UUID;
static char          TARGET_MAC_STR[18] = "";
static bool          hasTargetUUID = false;

// =============================================================================
// DATA AGGREGATION STRUCTURES
// =============================================================================
struct AnchorReading {
    int8_t   rssi;
    int8_t   tx_power;
    uint32_t seq;
    uint32_t anchor_timestamp_ms;  // Timestamp reported by the anchor
    uint32_t local_received_ms;    // Local millis() when received
    bool     has_data;
    bool     dirty;                // True if updated since last publish
};

struct AggregatorState {
    uint8_t       tag_mac[6];
    char          tag_mac_str[18];
    uint32_t      aggregate_seq;
    AnchorReading anchors[MAX_ANCHORS]; // 1: Main, 2: Sec1, 3: Sec2
    uint32_t      last_flush_ms;
};

// =============================================================================
// GLOBAL OBJECTS & STATE
// =============================================================================
static WiFiClient         wifiClient;
static PubSubClient       mqttClient(wifiClient);
static NimBLEScan*        pBLEScan = nullptr;
static NimBLEUUID*        pTargetUUID = nullptr;
static QueueHandle_t      rssiPacketQueue = nullptr;

static AggregatorState    aggregator;
static uint32_t           localSeqNumber = 0;
static volatile uint32_t  lastScanActivityTime = 0;
static uint32_t           lastWiFiRetryTime = 0;
static uint32_t           lastMqttRetryTime = 0;
static uint32_t           lastStatusTelemetryTime = 0;

static volatile uint32_t  totalEspNowPacketsReceived = 0;
static volatile uint32_t  totalEspNowCrcErrors = 0;
static uint32_t           totalMqttPublishes = 0;

// =============================================================================
// FORWARD DECLARATIONS
// =============================================================================
void initWatchdog();
void initWiFiAndEspNow();
void initMQTT();
void initBLEScan();
void restartBLEScan();
void maintainNetworkConnections();
void processIncomingPackets();
void checkAndFlushAggregatedData();
void publishAggregatedJson();
bool isTargetDevice(NimBLEAdvertisedDevice* advertisedDevice);

#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len);
#else
void onEspNowDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len);
#endif

// =============================================================================
// BLE ADVERTISED DEVICE CALLBACK (ANCHOR 1 LOCAL SCAN)
// =============================================================================
class MainAnchorScanCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* advertisedDevice) override {
        lastScanActivityTime = millis();

        if (!isTargetDevice(advertisedDevice)) {
            return;
        }

        // Target Tag detected locally by Main Anchor (Anchor 1)
        EspNowRssiPacket_t localPacket;
        memset(&localPacket, 0, sizeof(localPacket));

        localPacket.magic        = ESPNOW_PACKET_MAGIC;
        localPacket.version      = PROTOCOL_VERSION;
        localPacket.anchor_id    = ANCHOR_ID_MAIN;
        localPacket.rssi         = (int8_t)advertisedDevice->getRSSI();
        localPacket.tx_power     = advertisedDevice->haveTXPower() ? (int8_t)advertisedDevice->getTXPower() : 0;
        localPacket.seq          = ++localSeqNumber;
        localPacket.timestamp_ms = millis();

        std::string addrStr = advertisedDevice->getAddress().toString();
        unsigned int b[6];
        if (sscanf(addrStr.c_str(), "%02x:%02x:%02x:%02x:%02x:%02x",
                   &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) == 6) {
            for (int i = 0; i < 6; i++) {
                localPacket.tag_mac[i] = (uint8_t)b[i];
            }
        } else {
            memcpy(localPacket.tag_mac, TARGET_MAC_RAW, 6);
        }

        finalize_packet(&localPacket);

        // Enqueue to the unified packet processor
        if (rssiPacketQueue != nullptr) {
            xQueueSend(rssiPacketQueue, &localPacket, 0);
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
// ESP-NOW RECEIVE CALLBACK (ISR CONTEXT)
// =============================================================================
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    const uint8_t *src_mac = recv_info ? recv_info->src_addr : nullptr;
#else
void onEspNowDataRecv(const uint8_t *src_mac, const uint8_t *data, int len) {
#endif
    (void)src_mac;

    if (len != sizeof(EspNowRssiPacket_t)) {
        return;
    }

    const EspNowRssiPacket_t *packet = (const EspNowRssiPacket_t*)data;

    // Verify magic identifier
    if (packet->magic != ESPNOW_PACKET_MAGIC) {
        return;
    }

    // Verify CRC16
    if (!validate_packet_crc(packet)) {
        totalEspNowCrcErrors++;
        return;
    }

    totalEspNowPacketsReceived++;

    // Post to FreeRTOS Queue from ISR context
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (rssiPacketQueue != nullptr) {
        xQueueSendFromISR(rssiPacketQueue, packet, &xHigherPriorityTaskWoken);
        if (xHigherPriorityTaskWoken == pdTRUE) {
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}

// =============================================================================
// WATCHDOG SETUP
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

    err = esp_task_wdt_add(NULL);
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
// WI-FI & ESP-NOW COEXISTENCE SETUP
// =============================================================================
void initWiFiAndEspNow() {
    Serial.println(F("[WIFI] Configuring Wi-Fi Station Mode for AP + ESP-NOW coexistence..."));

    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);

    // Initial non-blocking connect attempt
    WiFi.begin(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);

    uint8_t mac[6];
    WiFi.macAddress(mac);
    char macStr[18];
    mac_to_string(mac, macStr, sizeof(macStr));
    Serial.println(F("--------------------------------------------------"));
    Serial.printf("[WIFI] Main Anchor Physical MAC: %s\n", macStr);
    Serial.println(F("       (Copy this MAC into CONFIG_MAIN_ANCHOR_MAC for Secondary Anchors)"));
    Serial.println(F("--------------------------------------------------"));

    // Lock to default channel before AP associates
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(CONFIG_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    // Initialize ESP-NOW on the same Wi-Fi radio interface
    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[ERROR] ESP-NOW initialization failed!"));
    } else {
        Serial.println(F("[ESP-NOW] Initialized successfully"));
        esp_now_register_recv_cb((esp_now_recv_cb_t)onEspNowDataRecv);
    }
}

// =============================================================================
// MQTT INITIALIZATION
// =============================================================================
void initMQTT() {
    mqttClient.setServer(CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT);
    mqttClient.setBufferSize(512); // Sufficient for aggregated JSON payload
    // Default PubSubClient socket timeout is 15s, which is >= the task
    // watchdog timeout. Bound it so an unreachable broker cannot reset the board.
    mqttClient.setSocketTimeout(CONFIG_MQTT_SOCKET_TIMEOUT_SEC);
    mqttClient.setKeepAlive(10);
    Serial.printf("[MQTT] Configured for broker: %s:%d (socket timeout %ds)\n",
                  CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT, CONFIG_MQTT_SOCKET_TIMEOUT_SEC);
}

// =============================================================================
// BLE SCAN INITIALIZATION
// =============================================================================
void initBLEScan() {
    Serial.println(F("[BLE] Initializing Local NimBLE Scanner for Anchor 1..."));

    NimBLEDevice::init("Anchor_Main");
    NimBLEDevice::setPower(ESP_PWR_LVL_P9);

    pBLEScan = NimBLEDevice::getScan();
    pBLEScan->setAdvertisedDeviceCallbacks(new MainAnchorScanCallbacks());
    pBLEScan->setDuplicateFilter(false); // Capture continuous RSSI updates
    pBLEScan->setActiveScan(BLE_ACTIVE_SCAN);
    pBLEScan->setInterval(BLE_SCAN_INTERVAL_MS);
    pBLEScan->setWindow(BLE_SCAN_WINDOW_MS);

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
        Serial.println(F("[BLE] Continuous scan active"));
        lastScanActivityTime = millis();
    } else {
        Serial.println(F("[ERROR] BLE scan failed to restart!"));
    }
}

// =============================================================================
// NETWORK CONNECTION MANAGER (NON-BLOCKING)
// =============================================================================
void maintainNetworkConnections() {
    uint32_t now = millis();

    // 1. Maintain Wi-Fi Connection
    if (WiFi.status() != WL_CONNECTED) {
        if (now - lastWiFiRetryTime > WIFI_RETRY_INTERVAL_MS) {
            lastWiFiRetryTime = now;
            Serial.println(F("[WIFI] Reconnecting to Wi-Fi AP..."));
            WiFi.disconnect();
            WiFi.begin(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);
        }
    } else {
        // Log channel when first connected or changed
        static int lastKnownChannel = -1;
        int currentChannel = WiFi.channel();
        if (currentChannel != lastKnownChannel) {
            lastKnownChannel = currentChannel;
            Serial.printf("[WIFI] Connected! IP: %s | AP Operating Channel: %d\n",
                          WiFi.localIP().toString().c_str(), currentChannel);
            if (currentChannel != CONFIG_WIFI_CHANNEL) {
                Serial.println(F("****************************************************************"));
                Serial.printf("[CHANNEL NOTICE] Router AP is operating on Wi-Fi Channel %d,\n", currentChannel);
                Serial.printf("                 while CONFIG_WIFI_CHANNEL is set to %d.\n", CONFIG_WIFI_CHANNEL);
                Serial.printf("                 Secondary Anchors MUST be set to Channel %d!\n", currentChannel);
                Serial.println(F("****************************************************************"));
            }
        }

        // 2. Maintain MQTT Connection
        if (!mqttClient.connected()) {
            if (now - lastMqttRetryTime > MQTT_RETRY_INTERVAL_MS) {
                lastMqttRetryTime = now;
                Serial.printf("[MQTT] Connecting to broker %s:%d...\n", CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT);

                bool connected = false;
                if (strlen(CONFIG_MQTT_USER) > 0) {
                    connected = mqttClient.connect(CONFIG_MQTT_CLIENT_ID, CONFIG_MQTT_USER, CONFIG_MQTT_PASS);
                } else {
                    connected = mqttClient.connect(CONFIG_MQTT_CLIENT_ID);
                }

                if (connected) {
                    Serial.println(F("[MQTT] Broker connection established!"));
                } else {
                    Serial.printf("[MQTT] Connection failed, rc=%d. Will retry.\n", mqttClient.state());
                }
            }
        } else {
            mqttClient.loop();
        }
    }
}

// =============================================================================
// INCOMING RSSI PACKET PROCESSING
// =============================================================================
void processIncomingPackets() {
    EspNowRssiPacket_t packet;
    uint32_t now = millis();

    while (xQueueReceive(rssiPacketQueue, &packet, 0) == pdTRUE) {
        uint8_t id = packet.anchor_id;
        if (id < 1 || id >= MAX_ANCHORS) {
            continue; // Invalid anchor ID
        }

        // Update target MAC identity if first time
        if (aggregator.tag_mac_str[0] == '\0') {
            memcpy(aggregator.tag_mac, packet.tag_mac, 6);
            mac_to_string(packet.tag_mac, aggregator.tag_mac_str, sizeof(aggregator.tag_mac_str));
        }

        // Record reading for this anchor
        aggregator.anchors[id].rssi                = packet.rssi;
        aggregator.anchors[id].tx_power            = packet.tx_power;
        aggregator.anchors[id].seq                 = packet.seq;
        aggregator.anchors[id].anchor_timestamp_ms = packet.timestamp_ms;
        aggregator.anchors[id].local_received_ms   = now;
        aggregator.anchors[id].has_data            = true;
        aggregator.anchors[id].dirty               = true;
    }
}

// =============================================================================
// AGGREGATION & MQTT PUBLICATION ENGINE
// =============================================================================
void checkAndFlushAggregatedData() {
    uint32_t now = millis();
    if (now - aggregator.last_flush_ms < AGGREGATION_INTERVAL_MS) {
        return;
    }
    aggregator.last_flush_ms = now;

    // Check if any anchor has fresh data or valid non-stale data
    bool hasAnyFreshData = false;
    for (int id = 1; id < MAX_ANCHORS; id++) {
        if (aggregator.anchors[id].has_data) {
            if (now - aggregator.anchors[id].local_received_ms <= STALE_READING_TIMEOUT_MS) {
                if (aggregator.anchors[id].dirty) {
                    hasAnyFreshData = true;
                }
            } else {
                // Reading has gone stale
                aggregator.anchors[id].has_data = false;
            }
        }
    }

    if (!hasAnyFreshData) {
        return;
    }

    publishAggregatedJson();
}

void publishAggregatedJson() {
    uint32_t now = millis();
    aggregator.aggregate_seq++;

    // Format target MAC string
    char tagStr[18];
    if (aggregator.tag_mac_str[0] != '\0') {
        strncpy(tagStr, aggregator.tag_mac_str, sizeof(tagStr));
    } else {
        mac_to_string(TARGET_MAC_RAW, tagStr, sizeof(tagStr));
    }

    // Build structured JSON payload with ArduinoJson v6 / v7 compatibility
#if ARDUINOJSON_VERSION_MAJOR >= 7
    JsonDocument doc;
    doc["tag_id"]    = tagStr;
    doc["seq"]       = aggregator.aggregate_seq;
    doc["uptime_ms"] = now;
    JsonArray anchorsArray = doc["anchors"].to<JsonArray>();
#else
    StaticJsonDocument<512> doc;
    doc["tag_id"]    = tagStr;
    doc["seq"]       = aggregator.aggregate_seq;
    doc["uptime_ms"] = now;
    JsonArray anchorsArray = doc.createNestedArray("anchors");
#endif

    for (int id = 1; id < MAX_ANCHORS; id++) {
        if (aggregator.anchors[id].has_data) {
            uint32_t age = now - aggregator.anchors[id].local_received_ms;
            if (age <= STALE_READING_TIMEOUT_MS) {
#if ARDUINOJSON_VERSION_MAJOR >= 7
                JsonObject anchorObj = anchorsArray.add<JsonObject>();
#else
                JsonObject anchorObj = anchorsArray.createNestedObject();
#endif
                anchorObj["id"]      = id;
                
                if (id == ANCHOR_ID_MAIN) {
                    anchorObj["name"] = "Anchor_1";
                } else if (id == ANCHOR_ID_SECONDARY_1) {
                    anchorObj["name"] = "Anchor_2";
                } else if (id == ANCHOR_ID_SECONDARY_2) {
                    anchorObj["name"] = "Anchor_3";
                }

                anchorObj["rssi"]   = aggregator.anchors[id].rssi;
                anchorObj["age_ms"] = age;

                // Clear dirty flag after publication
                aggregator.anchors[id].dirty = false;
            }
        }
    }

    char jsonBuffer[512];
    size_t len = serializeJson(doc, jsonBuffer, sizeof(jsonBuffer));

    // Construct MQTT Topic: tracker/tag/<TAG_ID>/rssi
    char topic[64];
    snprintf(topic, sizeof(topic), "%s/%s/rssi", CONFIG_MQTT_BASE_TOPIC, tagStr);

    if (mqttClient.connected()) {
        if (mqttClient.publish(topic, (const uint8_t*)jsonBuffer, len, false)) {
            totalMqttPublishes++;
            Serial.printf("[MQTT PUB][%s] %s\n", topic, jsonBuffer);
        } else {
            Serial.println(F("[WARN] MQTT publish failed!"));
        }
    } else {
        // Output to serial if MQTT not connected yet
        Serial.printf("[OFFLINE PUB][%s] %s\n", topic, jsonBuffer);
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
    Serial.println(F("  Role: Main Anchor (Anchor 1) + Aggregator + Gateway"));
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

    // Initialize Aggregator state
    memset(&aggregator, 0, sizeof(aggregator));

    // Create FreeRTOS Queue for RSSI packets (both local BLE and remote ESP-NOW)
    rssiPacketQueue = xQueueCreate(QUEUE_CAPACITY, sizeof(EspNowRssiPacket_t));
    if (rssiPacketQueue == nullptr) {
        Serial.println(F("[FATAL] Could not create packet queue! Halting..."));
        while (1) { delay(1000); }
    }

    // Initialize subsystems
    initWatchdog();
    initWiFiAndEspNow();
    initMQTT();
    initBLEScan();

    Serial.println(F("[SYSTEM] Main Anchor fully operational."));
}

// =============================================================================
// MAIN EXECUTION LOOP
// =============================================================================
void loop() {
    // 1. Reset Hardware Task Watchdog
    esp_task_wdt_reset();

    // 2. Maintain Non-blocking Wi-Fi & MQTT connections
    maintainNetworkConnections();

    // 3. Process queued RSSI packets (from Anchor 1 local BLE & Anchor 2/3 ESP-NOW)
    processIncomingPackets();

    // 4. Flush aggregated data window to MQTT
    checkAndFlushAggregatedData();

    // 5. BLE Scan Stall Detection & Recovery
    uint32_t now = millis();
    if (now - lastScanActivityTime > BLE_SCAN_STALL_TIMEOUT_MS) {
        Serial.println(F("[WARN] BLE scan inactivity detected. Restarting BLE scanner..."));
        restartBLEScan();
    }

    // 6. Periodic Status Telemetry
    if (now - lastStatusTelemetryTime > 10000) {
        lastStatusTelemetryTime = now;
        Serial.printf("[STATUS] Up: %lu s | ESP-NOW Recv: %lu | CRC Err: %lu | MQTT Pubs: %lu | Heap: %lu B\n",
                      (unsigned long)(now / 1000),
                      (unsigned long)totalEspNowPacketsReceived,
                      (unsigned long)totalEspNowCrcErrors,
                      (unsigned long)totalMqttPublishes,
                      (unsigned long)ESP.getFreeHeap());
    }

    // Small yield to allow FreeRTOS background tasks (Wi-Fi, Bluetooth) to execute
    vTaskDelay(pdMS_TO_TICKS(5));
}
