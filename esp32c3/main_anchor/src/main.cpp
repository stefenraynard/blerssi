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
#include <mutex>
#include "AnchorProtocol.h"

#if __has_include("local_config.h")
#include "local_config.h"
#endif

// =============================================================================
// FIRMWARE & NETWORK CONFIGURATION
// =============================================================================
#define FIRMWARE_NAME               "ESP32C3-Main-Anchor"
#define FIRMWARE_VERSION            "1.0.0"

// Wi-Fi Access Point Credentials
#ifndef CONFIG_WIFI_SSID
#define CONFIG_WIFI_SSID            ""
#endif

#ifndef CONFIG_WIFI_PASSWORD
#define CONFIG_WIFI_PASSWORD        ""
#endif

// MQTT Broker Credentials & Server
// This must be the LAN address of the PC running the Docker stack
// (`docker compose` publishes mosquitto on 0.0.0.0:1883).
// Set the LAN address in the ignored local_config.h.
#ifndef CONFIG_MQTT_BROKER
#define CONFIG_MQTT_BROKER          "192.0.2.1"
#endif

#ifndef CONFIG_MQTT_PORT
#define CONFIG_MQTT_PORT            1883
#endif

#ifndef CONFIG_MQTT_USER
#define CONFIG_MQTT_USER            ""
#endif

#ifndef CONFIG_MQTT_PASS
#define CONFIG_MQTT_PASS            ""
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
#define WIFI_RETRY_INTERVAL_MS      15000   // Allow an association and DHCP attempt to finish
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
    bool     dirty;                // True if updated since last publish
};

struct AggregatorState {
    char          tag_id[18];
    uint32_t      last_seen_ms;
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

static constexpr size_t MAX_TRACKED_TAGS = 16;
static AggregatorState aggregators[MAX_TRACKED_TAGS];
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
void publishAggregatedJson(AggregatorState& aggregator);
bool isTargetDevice(const NimBLEAdvertisedDevice* advertisedDevice, uint8_t* beaconId, bool& beaconMatch);

#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void onEspNowDataRecv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len);
#else
void onEspNowDataRecv(const uint8_t *mac_addr, const uint8_t *data, int len);
#endif

struct LocalTagAddress {
    char id[18];
    NimBLEAddress address;
    uint32_t seen_ms;
};
static LocalTagAddress localAddresses[MAX_TRACKED_TAGS];
static std::mutex localAddressesMutex;

// =============================================================================
// BLE ADVERTISED DEVICE CALLBACK (ANCHOR 1 LOCAL SCAN)
// =============================================================================
class MainAnchorScanCallbacks : public NimBLEScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice* advertisedDevice) override {
        lastScanActivityTime = millis();

        uint8_t beaconId[6];
        bool beaconMatch = false;
        if (!isTargetDevice(advertisedDevice, beaconId, beaconMatch)) {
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

        if (beaconMatch) {
            localPacket.is_ibeacon = 1;
            memcpy(localPacket.tag_mac, beaconId, sizeof(beaconId));
        } else {
            auto address = advertisedDevice->getAddress();
            address.reverseByteOrder();
            memcpy(localPacket.tag_mac, address.getVal(), sizeof(localPacket.tag_mac));
        }

        char tagId[18];
        format_tag_id(localPacket, tagId, sizeof(tagId));
        {
            std::lock_guard<std::mutex> guard(localAddressesMutex);
            auto* entry = &localAddresses[0];
            for (auto& item : localAddresses) {
                if (strcmp(item.id, tagId) == 0) {
                    entry = &item;
                    break;
                }
                if (!item.id[0] || (entry->id[0] &&
                    localPacket.timestamp_ms - item.seen_ms > localPacket.timestamp_ms - entry->seen_ms)) {
                    entry = &item;
                }
            }
            strcpy(entry->id, tagId);
            entry->address = advertisedDevice->getAddress();
            entry->seen_ms = localPacket.timestamp_ms;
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
bool isTargetDevice(const NimBLEAdvertisedDevice* advertisedDevice, uint8_t* beaconId, bool& beaconMatch) {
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
    for (uint8_t index = 0; index < advertisedDevice->getManufacturerDataCount(); ++index) {
        const std::string data = advertisedDevice->getManufacturerData(index);
        if (get_ibeacon_id(reinterpret_cast<const uint8_t*>(data.data()), data.size(), beaconId)) {
            beaconMatch = true;
            break;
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
    if (packet->magic != ESPNOW_PACKET_MAGIC || packet->version != PROTOCOL_VERSION ||
        (packet->anchor_id != ANCHOR_ID_SECONDARY_1 && packet->anchor_id != ANCHOR_ID_SECONDARY_2)) {
        return;
    }

    // Verify CRC16
    if (!validate_packet_crc(packet)) {
        totalEspNowCrcErrors++;
        return;
    }

    totalEspNowPacketsReceived++;

    // ESP-NOW invokes this callback from the Wi-Fi task.
    if (rssiPacketQueue != nullptr) {
        xQueueSend(rssiPacketQueue, packet, 0);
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
    WiFi.setAutoReconnect(false);  // The connection manager schedules retries.

    uint8_t mac[6];
    WiFi.macAddress(mac);
    char macStr[18];
    mac_to_string(mac, macStr, sizeof(macStr));
    Serial.println(F("--------------------------------------------------"));
    Serial.printf("[WIFI] Main Anchor Physical MAC: %s\n", macStr);
    Serial.println(F("       (Copy this MAC into CONFIG_MAIN_ANCHOR_MAC for Secondary Anchors)"));
    Serial.println(F("--------------------------------------------------"));

    // Set the offline ESP-NOW channel before starting Wi-Fi association.
    const esp_err_t channelResult = esp_wifi_set_channel(CONFIG_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (channelResult != ESP_OK) {
        Serial.printf("[WIFI] Could not set initial channel: %s\n", esp_err_to_name(channelResult));
    }

    // Initialize ESP-NOW on the same Wi-Fi radio interface
    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[ERROR] ESP-NOW initialization failed!"));
    } else {
        Serial.println(F("[ESP-NOW] Initialized successfully"));
        esp_now_register_recv_cb((esp_now_recv_cb_t)onEspNowDataRecv);
    }

    lastWiFiRetryTime = millis();
    WiFi.begin(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);
}

// =============================================================================
// MQTT INITIALIZATION
// =============================================================================
struct BuzzRequest {
    char tag[18];
    char id[24];
    uint16_t duration_ms;
};
static BuzzRequest pendingBuzz;
static char lastBuzzId[24];

static void receiveBuzz(char* topic, uint8_t* payload, unsigned int length) {
    if (strcmp(topic, "tracker/command/buzz") != 0 || pendingBuzz.id[0]) return;
    StaticJsonDocument<256> message;
    if (deserializeJson(message, payload, length)) return;
    const char* id = message["request_id"] | "";
    const char* tag = message["tag_id"] | "";
    unsigned int duration = message["duration_ms"] | 0;
    if (!id[0] || strlen(id) >= sizeof(pendingBuzz.id) || !tag[0] ||
        strlen(tag) >= sizeof(pendingBuzz.tag) || strcmp(lastBuzzId, id) == 0 ||
        duration < 1000 || duration > 15000) return;
    strcpy(pendingBuzz.id, id);
    strcpy(pendingBuzz.tag, tag);
    pendingBuzz.duration_ms = duration;
}

static void processBuzz() {
    if (!pendingBuzz.id[0]) return;
    NimBLEAddress address;
    bool found = false;
    {
        std::lock_guard<std::mutex> guard(localAddressesMutex);
        for (const auto& item : localAddresses) {
            if (strcmp(item.id, pendingBuzz.tag) == 0 && millis() - item.seen_ms <= 15000) {
                address = item.address;
                found = true;
                break;
            }
        }
    }

    bool delivered = false;
    if (found) {
        pBLEScan->stop();
        auto* client = NimBLEDevice::createClient();
        if (client) {
            client->setConnectTimeout(5000);
            if (client->connect(address, true, false, false)) {
                auto* service = client->getService(NimBLEUUID(uint16_t(0xFD20)));
                auto* characteristic = service ? service->getCharacteristic(NimBLEUUID(uint16_t(0xFD21))) : nullptr;
                if (characteristic && characteristic->canWrite()) {
                    uint8_t bytes[] = {2, uint8_t((pendingBuzz.duration_ms + 999) / 1000), 4};
                    delivered = characteristic->writeValue(bytes, sizeof(bytes), true);
                }
            }
            NimBLEDevice::deleteClient(client);
        }
        restartBLEScan();
    }

    StaticJsonDocument<192> result;
    result["request_id"] = pendingBuzz.id;
    result["tag_id"] = pendingBuzz.tag;
    result["status"] = delivered ? "delivered" : "failed";
    char output[192];
    serializeJson(result, output, sizeof(output));
    mqttClient.publish("tracker/command/buzz/result", output);
    strcpy(lastBuzzId, pendingBuzz.id);
    pendingBuzz = {};
}

void initMQTT() {
    mqttClient.setCallback(receiveBuzz);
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
    NimBLEDevice::setPower(9);

    pBLEScan = NimBLEDevice::getScan();
    static MainAnchorScanCallbacks scanCallbacks;
    pBLEScan->setScanCallbacks(&scanCallbacks, true);
    pBLEScan->setMaxResults(0);
    pBLEScan->setDuplicateFilter(false); // Capture continuous RSSI updates
    // The iBeacon ID is in the initial advertisement. Passive scanning and a
    // shorter BLE window leave more radio time for incoming ESP-NOW traffic.
    pBLEScan->setActiveScan(false);
    pBLEScan->setInterval(BLE_SCAN_INTERVAL_MS);
    pBLEScan->setWindow(60);

    lastScanActivityTime = millis();
    restartBLEScan();
}

void restartBLEScan() {
    if (!pBLEScan) return;
    pBLEScan->stop();
    delay(50);
    if (pBLEScan->start(0)) {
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
    static int lastKnownChannel = -1;
    if (WiFi.status() != WL_CONNECTED) {
        lastKnownChannel = -1;
        if (now - lastWiFiRetryTime > WIFI_RETRY_INTERVAL_MS) {
            lastWiFiRetryTime = now;
            Serial.println(F("[WIFI] Reconnecting to Wi-Fi AP..."));
            WiFi.begin(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);
        }
    } else {
        // Log channel when first connected or changed
        int currentChannel = WiFi.channel();
        if (currentChannel != lastKnownChannel) {
            lastKnownChannel = currentChannel;
            Serial.printf("[WIFI] Connected! IP: %s | AP Operating Channel: %d\n",
                          WiFi.localIP().toString().c_str(), currentChannel);
            Serial.printf("[WIFI] Gateway: %s | RSSI: %ld dBm\n",
                          WiFi.gatewayIP().toString().c_str(), static_cast<long>(WiFi.RSSI()));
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
                Serial.printf("[MQTT] Connecting to broker %s:%d...\n", CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT);

                bool connected = false;
                if (strlen(CONFIG_MQTT_USER) > 0) {
                    connected = mqttClient.connect(CONFIG_MQTT_CLIENT_ID, CONFIG_MQTT_USER, CONFIG_MQTT_PASS);
                } else {
                    connected = mqttClient.connect(CONFIG_MQTT_CLIENT_ID);
                }
                lastMqttRetryTime = millis();

                if (connected) {
                    mqttClient.subscribe("tracker/command/buzz", 1);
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

        char tagId[18];
        format_tag_id(packet, tagId, sizeof(tagId));
        AggregatorState* selected = nullptr;
        AggregatorState* oldest = &aggregators[0];
        for (auto& entry : aggregators) {
            if (strcmp(entry.tag_id, tagId) == 0) {
                selected = &entry;
                break;
            }
            if (!entry.tag_id[0] || (oldest->tag_id[0] &&
                now - entry.last_seen_ms > now - oldest->last_seen_ms)) {
                oldest = &entry;
            }
        }
        if (!selected) {
            selected = oldest;
            *selected = {};
            strcpy(selected->tag_id, tagId);
        }
        auto& aggregator = *selected;
        auto& reading = aggregator.anchors[id];
        // A secondary retries the exact packet when it misses the radio ACK.
        if (id != ANCHOR_ID_MAIN && reading.seq == packet.seq &&
            reading.anchor_timestamp_ms == packet.timestamp_ms) {
            continue;
        }
        aggregator.last_seen_ms = now;

        // Record reading for this anchor
        reading.rssi                = packet.rssi;
        reading.tx_power            = packet.tx_power;
        reading.seq                 = packet.seq;
        reading.anchor_timestamp_ms = packet.timestamp_ms;
        reading.local_received_ms   = now;
        reading.dirty               = true;
    }
}

// =============================================================================
// AGGREGATION & MQTT PUBLICATION ENGINE
// =============================================================================
void checkAndFlushAggregatedData() {
    uint32_t now = millis();
    for (auto& aggregator : aggregators) {
        if (!aggregator.tag_id[0] || now - aggregator.last_flush_ms < AGGREGATION_INTERVAL_MS) {
            continue;
        }
        aggregator.last_flush_ms = now;
        publishAggregatedJson(aggregator);
    }
}

void publishAggregatedJson(AggregatorState& aggregator) {
    uint32_t now = millis();
    aggregator.aggregate_seq++;

    const char* tagStr = aggregator.tag_id;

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
        if (aggregator.anchors[id].dirty) {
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

            }
            aggregator.anchors[id].dirty = false;
        }
    }

    if (anchorsArray.size() == 0) return;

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
    processBuzz();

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
