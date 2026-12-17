/**
 * @file AnchorProtocol.h
 * @brief Shared Protocol Definitions and Configuration for ESP32-C3 BLE-RSSI Asset Tracking System
 *
 * Defines the ESP-NOW communication packet structure, target BLE tag filtering parameters,
 * Wi-Fi / ESP-NOW channel configurations, and common helper utilities.
 */

#ifndef ANCHOR_PROTOCOL_H
#define ANCHOR_PROTOCOL_H

#include <Arduino.h>

// =============================================================================
// SYSTEM & PROTOCOL IDENTIFIERS
// =============================================================================
#define ESPNOW_PACKET_MAGIC         0xB1E5   // "BLE5" Magic identifier
#define PROTOCOL_VERSION            0x02     // Protocol revision 2.0

// Anchor Identification
#define ANCHOR_ID_MAIN              1        // Main Anchor (Anchor 1) - BLE + ESP-NOW + Wi-Fi/MQTT
#define ANCHOR_ID_SECONDARY_1       2        // Secondary Anchor 1 (Anchor 2) - BLE + ESP-NOW
#define ANCHOR_ID_SECONDARY_2       3        // Secondary Anchor 2 (Anchor 3) - BLE + ESP-NOW
#define MAX_ANCHORS                 4        // Max anchor slots tracked in aggregator

// =============================================================================
// RADIO & NETWORK CONFIGURATION
// =============================================================================
// Wi-Fi channel used by ESP-NOW. MUST match the router's 2.4 GHz channel that
// the Main Anchor associates with; otherwise secondary anchors transmit on a
// channel the main anchor is not listening on and ESP-NOW packets are lost.
// Verify with: netsh wlan show interfaces  ->  "Channel"
#ifndef CONFIG_WIFI_CHANNEL
#define CONFIG_WIFI_CHANNEL         6
#endif

// Regulatory domain.
//
// INFORMATIONAL ONLY - no override is applied at runtime. The ESP-IDF default
// domain is {.cc="CN", .schan=1, .nchan=13, .policy=AUTO}, which already
// permits channel 13. esp_wifi_set_country_code() is rejected with
// ESP_ERR_INVALID_ARG on the installed IDF build and stores the setting in
// NVS on every boot, so it is deliberately not called; the anchors log the
// active domain and warn if CONFIG_WIFI_CHANNEL falls outside it.
#ifndef CONFIG_WIFI_COUNTRY
#define CONFIG_WIFI_COUNTRY         "ID"   // Indonesia: channels 1-13
#endif

#ifndef CONFIG_MAIN_ANCHOR_MAC
#define CONFIG_MAIN_ANCHOR_MAC      {0x20, 0x50, 0x0D, 0x07, 0xB7, 0x44}
#endif

// Broadcast MAC address for ESP-NOW pairing / discovery
static const uint8_t ESP_NOW_BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

// =============================================================================
// TARGET BLE TAG CONFIGURATION (nRF52840 Asset Tag)
// =============================================================================
#ifndef CONFIG_TARGET_TAG_MAC
#define CONFIG_TARGET_TAG_MAC       {0xF4, 0xCE, 0x36, 0x00, 0x01, 0x42}
#endif

#ifndef CONFIG_TARGET_SERVICE_UUID
#define CONFIG_TARGET_SERVICE_UUID  "12345678-1234-5678-1234-56789abcdef0"
#endif

// The nRF52840 tag firmware advertises an Apple iBeacon (manufacturer data),
// not a GATT service UUID. This 16-byte proximity UUID must match
// BEACON_UUID in nrf52840/tag_firmware/include/config.h.
#ifndef CONFIG_TARGET_IBEACON_UUID
#define CONFIG_TARGET_IBEACON_UUID  { \
    0xFD, 0xA5, 0x06, 0x93, 0xA4, 0xE2, 0x4F, 0xB1, \
    0xAF, 0xCF, 0xC6, 0xEB, 0x07, 0x64, 0x78, 0x25  \
}
#endif

typedef enum {
    FILTER_MODE_MAC_ONLY = 0,       // Match only target MAC address
    FILTER_MODE_UUID_ONLY,          // Match only advertised Service UUID
    FILTER_MODE_MAC_OR_UUID,        // Match either MAC or Service UUID
    FILTER_MODE_PROMISCUOUS         // Track all advertising BLE devices (for testing/debugging)
} TagFilterMode_t;

#ifndef CONFIG_TAG_FILTER_MODE
#define CONFIG_TAG_FILTER_MODE      FILTER_MODE_MAC_OR_UUID
#endif

// =============================================================================
// BLE SCANNING PARAMETERS
// =============================================================================
#define BLE_SCAN_INTERVAL_MS        100      // How often to scan (ms)
#define BLE_SCAN_WINDOW_MS          80       // How long to actively listen (80% duty cycle)
#define BLE_SCAN_DURATION_SEC       0        // 0 = Continuous scan
#define BLE_ACTIVE_SCAN             true     // Request scan responses (true) or passive (false)
#define BLE_SCAN_STALL_TIMEOUT_MS   15000    // 15 seconds

// =============================================================================
// ESP-NOW PACKET STRUCTURE (23 Bytes Wire-Packed)
// =============================================================================
#pragma pack(push, 1)

typedef struct {
    uint16_t magic;           // Packet magic header (ESPNOW_PACKET_MAGIC)
    uint8_t  version;         // Protocol version (PROTOCOL_VERSION)
    uint8_t  anchor_id;       // Sending anchor ID (e.g., ANCHOR_ID_SECONDARY_1)
    uint8_t  tag_mac[6];      // BLE address for legacy tags
    uint8_t  is_ibeacon;      // For iBeacon, tag_mac[0..3] holds major/minor in network order
    int8_t   rssi;            // Filtered / raw RSSI value in dBm (e.g., -65)
    int8_t   tx_power;        // Advertised TX power in dBm (0 if not advertised)
    uint32_t seq;             // Monotonically increasing sequence number from anchor
    uint32_t timestamp_ms;    // Local uptime (millis()) of anchor when reading was captured
    uint16_t crc16;           // CRC16-CCITT for packet integrity verification
} EspNowRssiPacket_t;

#pragma pack(pop)

#ifdef __cplusplus
static_assert(sizeof(EspNowRssiPacket_t) == 23, "EspNowRssiPacket_t size must be exactly 23 bytes");
#endif

// =============================================================================
// CRC16 & MAC HELPER UTILITIES
// =============================================================================
static inline uint16_t calculate_crc16(const uint8_t *data, size_t length) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < length; i++) {
        crc ^= ((uint16_t)data[i]) << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc = crc << 1;
            }
        }
    }
    return crc;
}

static inline bool validate_packet_crc(const EspNowRssiPacket_t *packet) {
    if (!packet) return false;
    size_t payload_len = sizeof(EspNowRssiPacket_t) - sizeof(uint16_t);
    uint16_t computed = calculate_crc16((const uint8_t*)packet, payload_len);
    return (computed == packet->crc16);
}

static inline void finalize_packet(EspNowRssiPacket_t *packet) {
    if (!packet) return;
    size_t payload_len = sizeof(EspNowRssiPacket_t) - sizeof(uint16_t);
    packet->crc16 = calculate_crc16((const uint8_t*)packet, payload_len);
}

static inline void mac_to_string(const uint8_t mac[6], char *out_str, size_t max_len) {
    if (!out_str || max_len < 18) return;
    snprintf(out_str, max_len, "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

// The configured proximity UUID namespaces the major/minor pair.
static inline bool get_ibeacon_id(const uint8_t* data, size_t size, uint8_t* id) {
    static const uint8_t uuid[16] = CONFIG_TARGET_IBEACON_UUID;
    if (size < 25 || data[0] != 0x4C || data[1] != 0x00 ||
        data[2] != 0x02 || data[3] != 0x15 || memcmp(data + 4, uuid, sizeof(uuid)) != 0) {
        return false;
    }
    memcpy(id, data + 20, 4);
    memset(id + 4, 0, 2);
    return true;
}

static inline void format_tag_id(const EspNowRssiPacket_t& packet, char* out, size_t size) {
    if (packet.is_ibeacon) {
        snprintf(out, size, "ibeacon-%02X%02X-%02X%02X",
                 packet.tag_mac[0], packet.tag_mac[1], packet.tag_mac[2], packet.tag_mac[3]);
    } else {
        mac_to_string(packet.tag_mac, out, size);
    }
}

static inline bool mac_equals(const uint8_t mac_a[6], const uint8_t mac_b[6]) {
    for (int i = 0; i < 6; i++) {
        if (mac_a[i] != mac_b[i]) return false;
    }
    return true;
}

static inline bool is_broadcast_mac(const uint8_t mac[6]) {
    return mac_equals(mac, ESP_NOW_BROADCAST_MAC);
}

#endif // ANCHOR_PROTOCOL_H
