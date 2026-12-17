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
#include <esp_system.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <NimBLEDevice.h>
#include <atomic>
#include <mutex>
#include <soc/rtc_cntl_reg.h>   // RTC_CNTL_BROWN_OUT_* (last-resort override)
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
#define CONFIG_MQTT_SOCKET_TIMEOUT_SEC  3
#endif

// MQTT keepalive advertised to the broker. It used to be 10 s, which left the
// broker only 15 s of grace: a single blocked publish (socket timeout 3 s) plus
// a slow Wi-Fi retransmission was enough to be declared dead. The broker then
// logs "has exceeded timeout, disconnecting" even though the link is fine.
#ifndef CONFIG_MQTT_KEEPALIVE_SEC
#define CONFIG_MQTT_KEEPALIVE_SEC   30
#endif

#ifndef CONFIG_MQTT_BASE_TOPIC
#define CONFIG_MQTT_BASE_TOPIC      "tracker/tag"
#endif

// Timing & Aggregation Parameters
#define AGGREGATION_INTERVAL_MS     250     // Flush aggregated report every 250ms (responsive forwarding)
#define STALE_READING_TIMEOUT_MS    8000    // Drop/flag anchor readings older than 8 seconds (allows ~2 missed 3s beacons)
#define WIFI_RETRY_INTERVAL_MS      15000   // Allow an association and DHCP attempt to finish
#define WIFI_RETRY_MAX_MS           60000   // Backoff ceiling while the AP is unreachable
#define MQTT_RETRY_INTERVAL_MS      3000    // Non-blocking MQTT reconnect retry
#define MQTT_RETRY_MAX_MS           30000   // Backoff ceiling while the broker is unreachable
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
static std::atomic<uint32_t> lastScanActivityTime{0};
static uint32_t           lastWiFiRetryTime = 0;
static uint32_t           lastMqttRetryTime = 0;
static uint32_t           lastStatusTelemetryTime = 0;

static volatile uint32_t  totalEspNowPacketsReceived = 0;
static volatile uint32_t  totalEspNowCrcErrors = 0;
static uint32_t           totalMqttPublishes = 0;
static uint32_t           totalMqttDrops = 0;
static uint32_t           totalWifiDrops = 0;

// Reconnect backoff state: doubles on every failure, resets on success.
static uint32_t           wifiRetryIntervalMs = WIFI_RETRY_INTERVAL_MS;
static uint32_t           mqttRetryIntervalMs = MQTT_RETRY_INTERVAL_MS;
static bool               mqttWasConnected = false;

// Wi-Fi TX power. Lowered automatically when the previous boot ended in a
// brownout (see logBootDiagnostics()).
static wifi_power_t       wifiTxPower = WIFI_POWER_19_5dBm;

// CPU clock. Driven down by the brownout ladder: at 240 MHz the digital core
// leaves less of the USB power budget for the RF calibration burst, and that
// burst is what trips the detector.
static uint32_t           cpuMhz = 240;

// Brownout escalation counter. RTC_NOINIT survives software, panic and watchdog
// resets (but not a power cycle), so the board can walk down a mitigation
// ladder on its own when the supply is marginal. A guard value keeps the first
// boot after a reflash from trusting uninitialised RTC RAM.
#define BROWNOUT_GUARD_MAGIC 0xB0B0C0DEu
RTC_NOINIT_ATTR static uint32_t brownoutBootCount;
RTC_NOINIT_ATTR static uint32_t brownoutGuard;

// =============================================================================
// BOOT DIAGNOSTICS
// =============================================================================
static const char* reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:   return "POWERON (cold boot)";
        case ESP_RST_EXT:       return "EXT (external pin)";
        case ESP_RST_SW:        return "SW (esp_restart)";
        case ESP_RST_PANIC:     return "PANIC (exception)";
        case ESP_RST_INT_WDT:   return "INT_WDT (interrupt watchdog)";
        case ESP_RST_TASK_WDT:  return "TASK_WDT (task watchdog)";
        case ESP_RST_WDT:       return "WDT (other watchdog)";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP wake";
        case ESP_RST_BROWNOUT:  return "BROWNOUT (supply collapsed)";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

static const char* mqtt_state_name(int state) {
    switch (state) {
        case -4: return "connection timeout";
        case -3: return "connection lost";
        case -2: return "connect failed";
        case -1: return "disconnected";
        case  0: return "connected";
        case  1: return "bad protocol";
        case  2: return "bad client id";
        case  3: return "broker unavailable";
        case  4: return "bad credentials";
        case  5: return "unauthorized";
        default: return "unknown";
    }
}

/**
 * Report why the chip last restarted, and walk down a mitigation ladder if the
 * supply keeps collapsing.
 *
 * The observed failure is a brownout at WiFi.mode(WIFI_STA): the driver's RF
 * calibration draws its current burst before any TX-power cap can take effect,
 * so lowering TX alone does not help. Each consecutive brownout boot therefore
 * also drops the CPU clock and lengthens the settle delay, which reduces the
 * baseline draw and gives the rail time to recover between spikes.
 *
 * The ladder is a stopgap, not a cure: a board that needs level 3 has a supply
 * fault (cable, port, or regulator) that must be fixed.
 */
static void logBootDiagnostics() {
    const esp_reset_reason_t reason = esp_reset_reason();
    Serial.printf("[BOOT] Reset reason: %s\n", reset_reason_name(reason));

    if (brownoutGuard != BROWNOUT_GUARD_MAGIC) {
        brownoutGuard = BROWNOUT_GUARD_MAGIC;
        brownoutBootCount = 0;
    }

    if (reason != ESP_RST_BROWNOUT) {
        // A cold start (power-on, or the reset button / programmer) means the
        // operator may have changed the supply, so begin at level 0 and let the
        // detector stay armed. Any other reset (software, panic, watchdog) with
        // a known-good level re-applies it directly: the supply has not
        // changed, and four brownout cycles per reset would be a needless
        // outage.
        const bool coldStart = (reason == ESP_RST_POWERON) || (reason == ESP_RST_EXT);
        if (coldStart || brownoutBootCount == 0) {
            brownoutBootCount = 0;
            return;
        }
        Serial.printf("[BOOT] Re-applying mitigation level %lu from the last session.\n",
                      (unsigned long)brownoutBootCount);
    } else if (brownoutBootCount < 255) {
        brownoutBootCount++;
    }

    Serial.println(F("[BOOT] ****************************************************"));
    Serial.printf("[BOOT] BROWNOUT #%lu: the 3V3 rail collapsed, typically on the\n",
                  (unsigned long)brownoutBootCount);
    Serial.println(F("[BOOT] Wi-Fi driver current burst. This is a power delivery"));
    Serial.println(F("[BOOT] fault, not a firmware fault. Check:"));
    Serial.println(F("[BOOT]   - short, thick, data-rated USB cable"));
    Serial.println(F("[BOOT]   - a port on the machine, not a bus-powered hub"));
    Serial.println(F("[BOOT]   - 100-470 uF + 100 nF across 3V3/GND at the module"));

    if (brownoutBootCount >= 4) {
        // Level 4 compromise, selected deliberately: the supply cannot deliver
        // the Wi-Fi PHY init burst even at 2 dBm / 80 MHz, so instead of
        // resetting forever the detector is turned off and the chip is allowed
        // to run below its 2.43 V nominal threshold.
        //
        // This is OUT OF SPEC. An undervolted ESP32 can corrupt NVS (Wi-Fi
        // stores PHY calibration there) or misbehave in ways that look like a
        // firmware bug. It exists only to keep the node alive until the power
        // path is fixed; see the checklist below.
        CLEAR_PERI_REG_MASK(RTC_CNTL_BROWN_OUT_REG,
                            RTC_CNTL_BROWN_OUT_ENA | RTC_CNTL_BROWN_OUT_RST_ENA);
        wifiTxPower = WIFI_POWER_2dBm;
        cpuMhz      = 80;
        Serial.println(F("[BOOT] Mitigation level 4: BROWNOUT DETECTOR DISABLED."));
        Serial.println(F("[BOOT] The chip is now running outside its voltage spec."));
        Serial.println(F("[BOOT] This is a stopgap: fix the cable/port/regulator."));
        delay(8000);
    } else if (brownoutBootCount == 3) {
        wifiTxPower = WIFI_POWER_2dBm;
        cpuMhz      = 80;
        Serial.println(F("[BOOT] Mitigation level 3: 2 dBm, 80 MHz CPU, 5 s settle."));
        Serial.println(F("[BOOT] If this still resets, the supply must be replaced -"));
        Serial.println(F("[BOOT] the firmware has no headroom left to give."));
        delay(5000);
    } else if (brownoutBootCount == 2) {
        wifiTxPower = WIFI_POWER_5dBm;
        cpuMhz      = 80;
        Serial.println(F("[BOOT] Mitigation level 2: 5 dBm, 80 MHz CPU, 3 s settle."));
        delay(3000);
    } else {
        wifiTxPower = WIFI_POWER_8_5dBm;
        cpuMhz      = 80;
        Serial.println(F("[BOOT] Mitigation level 1: 8.5 dBm, 80 MHz CPU, 1.5 s settle."));
        delay(1500);
    }
    Serial.println(F("[BOOT] ****************************************************"));
}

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

    // Channel legality. The ESP-IDF default domain is
    // {.cc="CN", .schan=1, .nchan=13, .policy=AUTO}, which already covers
    // channel 13, so no override is needed. Calling
    // esp_wifi_set_country_code("ID", ...) here is rejected with
    // ESP_ERR_INVALID_ARG on this IDF build and writes the setting to NVS on
    // every boot - undesirable on a supply that may already be sagging.
    // Read the active domain back and warn instead of silently trusting it.
    wifi_country_t domain = {};
    if (esp_wifi_get_country(&domain) == ESP_OK) {
        const int firstChannel = domain.schan;
        const int lastChannel  = domain.schan + domain.nchan - 1;
        Serial.printf("[WIFI] Regulatory domain %c%c, channels %d-%d, policy %d\n",
                      domain.cc[0], domain.cc[1], firstChannel, lastChannel,
                      static_cast<int>(domain.policy));
        if (CONFIG_WIFI_CHANNEL < firstChannel || CONFIG_WIFI_CHANNEL > lastChannel) {
            Serial.printf("[WIFI] WARNING: channel %d is outside the allowed %d-%d range; "
                          "ESP-NOW will not work on it.\n",
                          CONFIG_WIFI_CHANNEL, firstChannel, lastChannel);
        }
    }

    // Cap TX power. Association draws the largest current burst of the session,
    // so a board that browned out boots at 8.5 dBm instead of 19.5 dBm.
    WiFi.setTxPower(wifiTxPower);

    // Let the radio sleep between beacons. Modem sleep lowers the average
    // draw substantially, which leaves the USB budget free for the spikes.
    WiFi.setSleep(true);

    WiFi.setAutoReconnect(false);  // The connection manager schedules retries.

    Serial.printf("[WIFI] Target SSID '%s' | channel %d | TX %d | CPU %lu MHz\n",
                  CONFIG_WIFI_SSID, CONFIG_WIFI_CHANNEL,
                  static_cast<int>(wifiTxPower), (unsigned long)getCpuFrequencyMhz());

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
enum class BuzzStatus { Idle, Running, Delivered, Failed };
static std::atomic<BuzzStatus> buzzStatus{BuzzStatus::Idle};
static TaskHandle_t buzzTask = nullptr;

static void receiveBuzz(char* topic, uint8_t* payload, unsigned int length) {
    if (strcmp(topic, "tracker/command/buzz") != 0 || !buzzTask ||
        buzzStatus.load() != BuzzStatus::Idle) return;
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
    buzzStatus.store(BuzzStatus::Running);
    xTaskNotifyGive(buzzTask);
}

static bool deliverBuzz(const BuzzRequest& request) {
    NimBLEAddress address;
    bool found = false;
    {
        std::lock_guard<std::mutex> guard(localAddressesMutex);
        for (const auto& item : localAddresses) {
            if (strcmp(item.id, request.tag) == 0 && millis() - item.seen_ms <= 15000) {
                address = item.address;
                found = true;
                break;
            }
        }
    }

    bool delivered = false;
    Serial.printf("[BUZZ] %s for %s\n", request.id, request.tag);
    if (found) {
        Serial.printf("[BUZZ] Connecting to %s (address type %u)\n",
                      address.toString().c_str(), address.getType());
        pBLEScan->stop();
        auto* client = NimBLEDevice::createClient();
        if (client) {
            // Each attempt spans a 3-second tag advertisement. Retry only the connection.
            client->setConnectTimeout(4500);
            bool connected = client->connect(address, true, false, false);
            if (!connected) {
                Serial.printf("[BUZZ] Retrying BLE connection after rc=%d\n", client->getLastError());
                connected = client->connect(address, true, false, false);
            }
            if (connected) {
                auto* service = client->getService(NimBLEUUID(uint16_t(0xFD20)));
                auto* characteristic = service ? service->getCharacteristic(NimBLEUUID(uint16_t(0xFD21))) : nullptr;
                if (characteristic && characteristic->canWrite()) {
                    uint8_t bytes[] = {2, uint8_t((request.duration_ms + 999) / 1000), 4};
                    delivered = characteristic->writeValue(bytes, sizeof(bytes), true);
                    Serial.printf("[BUZZ] BLE write %s\n", delivered ? "acknowledged" : "failed");
                } else {
                    Serial.printf("[BUZZ] Alert %s unavailable\n", service ? "characteristic" : "service");
                }
            } else {
                Serial.printf("[BUZZ] BLE connection failed, rc=%d\n", client->getLastError());
            }
            NimBLEDevice::deleteClient(client);
        } else {
            Serial.println(F("[BUZZ] Could not allocate a BLE client"));
        }
        restartBLEScan();
    } else {
        Serial.println(F("[BUZZ] Tag has no recent local advertisement"));
    }
    return delivered;
}

static void runBuzzTask(void*) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const bool delivered = deliverBuzz(pendingBuzz);
        buzzStatus.store(delivered ? BuzzStatus::Delivered : BuzzStatus::Failed);
    }
}

static void publishBuzzResult() {
    const auto status = buzzStatus.load();
    if ((status != BuzzStatus::Delivered && status != BuzzStatus::Failed) ||
        !mqttClient.connected()) return;
    StaticJsonDocument<192> result;
    result["request_id"] = pendingBuzz.id;
    result["tag_id"] = pendingBuzz.tag;
    result["status"] = status == BuzzStatus::Delivered ? "delivered" : "failed";
    char output[192];
    serializeJson(result, output, sizeof(output));
    if (mqttClient.publish("tracker/command/buzz/result", output)) {
        strcpy(lastBuzzId, pendingBuzz.id);
        buzzStatus.store(BuzzStatus::Idle);
    }
}

void initMQTT() {
    mqttClient.setCallback(receiveBuzz);
    mqttClient.setServer(CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT);
    mqttClient.setBufferSize(512); // Sufficient for aggregated JSON payload
    // Default PubSubClient socket timeout is 15s, which is >= the task
    // watchdog timeout. Bound it so an unreachable broker cannot reset the board.
    mqttClient.setSocketTimeout(CONFIG_MQTT_SOCKET_TIMEOUT_SEC);
    mqttClient.setKeepAlive(CONFIG_MQTT_KEEPALIVE_SEC);
    Serial.printf("[MQTT] Broker %s:%d | keepalive %ds | socket timeout %ds\n",
                  CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT,
                  CONFIG_MQTT_KEEPALIVE_SEC, CONFIG_MQTT_SOCKET_TIMEOUT_SEC);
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
    static bool wifiWasConnected = false;

    if (WiFi.status() != WL_CONNECTED) {
        if (wifiWasConnected) {
            // Link dropped after a live association. Close the MQTT socket now
            // so the broker sees a clean disconnect instead of waiting for the
            // keepalive to expire, and so PubSubClient never reuses a dead
            // socket on the next connect().
            wifiWasConnected = false;
            lastKnownChannel = -1;
            totalWifiDrops++;
            if (mqttClient.connected()) mqttClient.disconnect();
            mqttWasConnected = false;
            mqttRetryIntervalMs = MQTT_RETRY_INTERVAL_MS;
            Serial.printf("[WIFI] Link lost (drop #%lu); MQTT socket closed.\n",
                          (unsigned long)totalWifiDrops);
        }

        if (now - lastWiFiRetryTime >= wifiRetryIntervalMs) {
            lastWiFiRetryTime = now;
            Serial.printf("[WIFI] Connecting to '%s' (next retry in %lu ms)...\n",
                          CONFIG_WIFI_SSID, (unsigned long)wifiRetryIntervalMs);
            WiFi.begin(CONFIG_WIFI_SSID, CONFIG_WIFI_PASSWORD);
            // Every attempt re-runs radio calibration and draws a current
            // burst, so back off instead of re-associating every few seconds.
            wifiRetryIntervalMs = (wifiRetryIntervalMs >= WIFI_RETRY_MAX_MS / 2)
                                      ? WIFI_RETRY_MAX_MS
                                      : wifiRetryIntervalMs * 2;
        }
    } else {
        if (!wifiWasConnected) {
            wifiWasConnected = true;
            wifiRetryIntervalMs = WIFI_RETRY_INTERVAL_MS;
        }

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
            if (mqttWasConnected) {
                // PubSubClient has no disconnect callback: an unexpected drop is
                // only visible as connected() going false between loop() calls.
                totalMqttDrops++;
                const int rc = mqttClient.state();
                Serial.printf("[MQTT] Connection lost (rc=%d %s). Drops: %lu\n",
                              rc, mqtt_state_name(rc), (unsigned long)totalMqttDrops);
                mqttWasConnected = false;
            }

            if (now - lastMqttRetryTime >= mqttRetryIntervalMs) {
                Serial.printf("[MQTT] Connecting to broker %s:%d...\n",
                              CONFIG_MQTT_BROKER, CONFIG_MQTT_PORT);

                bool connected = false;
                if (strlen(CONFIG_MQTT_USER) > 0) {
                    connected = mqttClient.connect(CONFIG_MQTT_CLIENT_ID, CONFIG_MQTT_USER, CONFIG_MQTT_PASS);
                } else {
                    connected = mqttClient.connect(CONFIG_MQTT_CLIENT_ID);
                }
                lastMqttRetryTime = millis();

                if (connected) {
                    mqttRetryIntervalMs = MQTT_RETRY_INTERVAL_MS;
                    mqttWasConnected = true;
                    mqttClient.subscribe("tracker/command/buzz", 1);
                    Serial.printf("[MQTT] Connected (client %s, keepalive %ds)\n",
                                  CONFIG_MQTT_CLIENT_ID, CONFIG_MQTT_KEEPALIVE_SEC);
                } else {
                    const int rc = mqttClient.state();
                    Serial.printf("[MQTT] Connect failed rc=%d (%s); retry in %lu ms\n",
                                  rc, mqtt_state_name(rc), (unsigned long)mqttRetryIntervalMs);
                    mqttRetryIntervalMs = (mqttRetryIntervalMs >= MQTT_RETRY_MAX_MS / 2)
                                              ? MQTT_RETRY_MAX_MS
                                              : mqttRetryIntervalMs * 2;
                }
            }
        } else {
            mqttWasConnected = true;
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
        // Service the keepalive and any pending inbound traffic before each
        // publish: at 4 Hz a blocked socket could otherwise starve loop() and
        // make the broker declare the client dead.
        mqttClient.loop();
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

    // Name the previous reset cause before anything else can fail. A brownout
    // presents as an "MQTT timeout" at the broker, so this is the only place
    // the real fault is visible. Also selects the mitigation level.
    logBootDiagnostics();

    // Apply the ladder's CPU clock before any radio starts: the RF calibration
    // burst draws from the same 3V3 budget as the core.
    if (getCpuFrequencyMhz() != cpuMhz) {
        if (setCpuFrequencyMhz(cpuMhz)) {
            Serial.printf("[BOOT] CPU clock set to %lu MHz\n", (unsigned long)cpuMhz);
        } else {
            Serial.printf("[BOOT] Could not set CPU clock to %lu MHz\n",
                          (unsigned long)cpuMhz);
        }
    }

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
    if (xTaskCreate(runBuzzTask, "ble-alert", 4096, nullptr, 1, &buzzTask) != pdPASS) {
        Serial.println(F("[ERROR] Could not start BLE alert task"));
    }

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
    publishBuzzResult();

    // 3. Process queued RSSI packets (from Anchor 1 local BLE & Anchor 2/3 ESP-NOW)
    processIncomingPackets();

    // 4. Flush aggregated data window to MQTT
    checkAndFlushAggregatedData();

    // 5. BLE Scan Stall Detection & Recovery
    const uint32_t lastScan = lastScanActivityTime.load();
    uint32_t now = millis();
    if (buzzStatus.load() != BuzzStatus::Running && now - lastScan > BLE_SCAN_STALL_TIMEOUT_MS) {
        Serial.println(F("[WARN] BLE scan inactivity detected. Restarting BLE scanner..."));
        restartBLEScan();
    }

    // 6. Periodic Status Telemetry
    if (now - lastStatusTelemetryTime > 10000) {
        lastStatusTelemetryTime = now;
        Serial.printf("[STATUS] Up: %lu s | Wi-Fi: %d (%ld dBm) | MQTT: %s | Drops w/m: %lu/%lu | ESP-NOW: %lu/%lu CRC | Pubs: %lu | Heap: %lu B\n",
                      (unsigned long)(now / 1000),
                      static_cast<int>(WiFi.status()),
                      static_cast<long>(WiFi.RSSI()),
                      mqttClient.connected() ? "up" : "DOWN",
                      (unsigned long)totalWifiDrops,
                      (unsigned long)totalMqttDrops,
                      (unsigned long)totalEspNowPacketsReceived,
                      (unsigned long)totalEspNowCrcErrors,
                      (unsigned long)totalMqttPublishes,
                      (unsigned long)ESP.getFreeHeap());
    }

    // Small yield to allow FreeRTOS background tasks (Wi-Fi, Bluetooth) to execute
    vTaskDelay(pdMS_TO_TICKS(5));
}
