# ESP32-C3 BLE-RSSI Asset Tracking System Firmware

Production-ready, high-performance firmware suite for multi-anchor asset tracking using ESP32-C3 microcontrollers and an nRF52840 BLE tag.

> **Hardware note (verified 2026-12-10).** The directory and the MQTT client ID
> still say "C3", but the anchors actually installed are **classic ESP32**
> modules: `esptool.py --port COM12 flash_id` reports
> `ESP32-D0WD-V3 (revision v3.1)`, 240 MHz dual core, 4 MB flash, MAC
> `20:50:0D:E6:98:FC`. Both `platformio.ini` files therefore target
> `esp32doit-devkit-v1`. Selecting an `esp32-c3-*` board fails at upload time
> with `This chip is ESP32, not ESP32-C3`, and a C3 image cannot boot on
> Xtensa silicon.

---

## 1. System Architecture

```
                       [nRF52840 Asset Tag]
                       (BLE Advertisements)
                       /        |        \
                     BLE       BLE       BLE
                     /          |          \
                    v           v           v
           +-------------+ +-------------+ +--------------------+
           | Secondary 1 | | Secondary 2 | |    Main Anchor     |
           |  (Anchor 2) | |  (Anchor 3) | |     (Anchor 1)     |
           +-------------+ +-------------+ +--------------------+
                  \               /                   |
              ESP-NOW         ESP-NOW           Local BLE Scan
             (Sub-ms)        (Sub-ms)                 |
                  \               /                   v
                   v             v        +---------------------+
                 [ Main Anchor ESP-NOW ]->| Aggregation Engine  |
                 [      Receiver       ]  | (Window: 250ms/4Hz) |
                                          +---------------------+
                                                     |
                                                Wi-Fi Station
                                                     |
                                                     v
                                             [  MQTT Broker   ]
                                        Topic: tracker/tag/<ID>/rssi
```

### Key Engineering Highlights
* **ESP-NOW Mesh / Star Topology**: Secondary Anchors communicate with the Main Anchor using connectionless, sub-millisecond ESP-NOW frames on 2.4 GHz 802.11 physical layer, eliminating router AP overhead, Wi-Fi handshakes, and network congestion.
* **Unified Aggregation Engine**: Local BLE readings (Anchor 1) and remote ESP-NOW packets (Anchors 2 & 3) are timestamped and aggregated into a single JSON message per epoch window (default 250ms / 4 Hz). This slashes Wi-Fi and MQTT network traffic by up to 80% compared to 3 independent Wi-Fi nodes.
* **Coexistence on ESP32-C3**: Optimally handles single-radio 2.4 GHz arbitration between BLE continuous scanning, ESP-NOW packet reception, and 802.11 Wi-Fi station connectivity.
* **Fault Tolerant**: Embedded Hardware Task Watchdog (TWDT), non-blocking reconnection state machines, queue-based ISR handling, and automatic BLE scan stall recovery.

---

## 2. Project Directory Structure

```
blerssi/
├── platformio.ini                    # Root multi-environment configuration
├── esp32c3/
│   ├── README.md                     # Comprehensive setup and calibration guide
│   ├── platformio.ini                # Standalone configuration for esp32c3 directory
│   ├── common/
│   │   └── AnchorProtocol.h          # Shared packet struct, CRC16, and configuration
│   ├── main_anchor/
│   │   └── src/
│   │       └── main.cpp              # Anchor 1 + ESP-NOW receiver + MQTT gateway
│   └── secondary_anchor/
│       └── src/
│           └── main.cpp              # Secondary Anchor (Anchor 2 and Anchor 3)
```

---

## 3. Wi-Fi Channel & Coexistence Details (CRITICAL)

The ESP32-C3 has a **single 2.4 GHz physical radio** shared between Wi-Fi and Bluetooth LE via internal hardware arbitration.

### The Channel Rule
1. When the **Main Anchor** connects to a 2.4 GHz Wi-Fi router, the router's Access Point **dictates the operating channel** (e.g., Channel 1, 6, or 11).
2. ESP-NOW works on raw 802.11 radio frames. Therefore, **Secondary Anchors MUST operate on the exact same Wi-Fi channel as the Main Anchor's AP connection**, or ESP-NOW packets cannot be received!

### Channel Alignment Procedure
1. Flash and power up the **Main Anchor**.
2. Open its serial monitor (`pio device monitor -e main_anchor` at 115200 baud).
3. The Main Anchor will log its Wi-Fi connection, AP channel and the active regulatory domain:
   ```
   [WIFI] Regulatory domain CN, channels 1-13, policy 0
   [WIFI] Target SSID 'WIFI 2' | channel 6 | TX 8 | CPU 80 MHz
   [WIFI] Connected! IP: 192.168.1.150 | AP Operating Channel: 6
   ```
4. Set `CONFIG_WIFI_CHANNEL` in `esp32c3/common/AnchorProtocol.h` to the AP channel, then reflash the secondary anchors. The current configuration uses channel 6. The anchors log the active regulatory domain and warn if the configured channel falls outside it.
5. If the Main Anchor's connected AP channel differs from `CONFIG_WIFI_CHANNEL`, the Main Anchor will print a prominent alert:
   ```
   ****************************************************************
   [CHANNEL NOTICE] Router AP is operating on Wi-Fi Channel 6,
                    while CONFIG_WIFI_CHANNEL is set to 13.
                    Secondary Anchors MUST be set to Channel 6!
   ****************************************************************
   ```

---

## 4. MAC Address Pairing

### Zero-Configuration Discovery (Default)
By default, `CONFIG_MAIN_ANCHOR_MAC` is set to `{0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}` (Broadcast).
In this mode:
* Secondary Anchors broadcast ESP-NOW packets on the designated Wi-Fi channel.
* The Main Anchor receives all packets matching `ESPNOW_PACKET_MAGIC` (`0xB1E5`) with valid CRC16.
* **No manual MAC address configuration is required to get started!**

### Production Unicast Mode (Recommended for Deployment)
Unicast ESP-NOW uses 802.11 MAC-level ACKs for higher reliability:
1. Boot the Main Anchor. Look for the serial log line:
   ```
   --------------------------------------------------
   [WIFI] Main Anchor Physical MAC: 84:F7:03:XX:YY:ZZ
   --------------------------------------------------
   ```
2. In `esp32c3/common/AnchorProtocol.h`, update:
   ```cpp
   #define CONFIG_MAIN_ANCHOR_MAC {0x84, 0xF7, 0x03, 0xXX, 0xYY, 0xZZ}
   ```
3. Re-flash the Secondary Anchors. The TX callback on Secondary Anchors will now report hardware ACKs:
   ```
   [ANCHOR 2][TX] Tag: F4:CE:36:00:01:42 | RSSI: -67 dBm | Seq: 42 | Status: OK
   ```

---

## 5. Target nRF52840 BLE Tag Configuration

In `esp32c3/common/AnchorProtocol.h`, customize your target tag parameters:

```cpp
// Target Tag MAC Address
#define CONFIG_TARGET_TAG_MAC       {0xF4, 0xCE, 0x36, 0x00, 0x01, 0x42}

// Target Service UUID (leave empty "" if only using MAC filter)
#define CONFIG_TARGET_SERVICE_UUID  "12345678-1234-5678-1234-56789abcdef0"

// Filtering Mode:
// - FILTER_MODE_MAC_ONLY: Match only target MAC address
// - FILTER_MODE_UUID_ONLY: Match only advertised Service UUID
// - FILTER_MODE_MAC_OR_UUID: Match either MAC or Service UUID
// - FILTER_MODE_PROMISCUOUS: Capture all BLE advertisements (for RF testing)
#define CONFIG_TAG_FILTER_MODE      FILTER_MODE_MAC_OR_UUID
```

---

## 6. PlatformIO Build & Flashing Instructions

### Available Environments
* `main_anchor`: Main Anchor (Anchor 1 + ESP-NOW Aggregator + Wi-Fi MQTT Gateway)
* `secondary_anchor`: Secondary Anchor 1 (Anchor 2, default)
* `secondary_anchor_3`: Secondary Anchor 2 (Anchor 3, predefined with `-D CURRENT_ANCHOR_ID=3`)

### 1. Build & Flash Main Anchor
```bash
# Build
pio run -e main_anchor

# Upload to Main Anchor board (connect USB to Main Anchor)
pio run -e main_anchor -t upload

# Open Serial Monitor
pio device monitor -e main_anchor
```

### 2. Build & Flash Secondary Anchor 1 (Anchor 2)
```bash
# Upload to Second ESP32-C3 board
pio run -e secondary_anchor -t upload

# Monitor
pio device monitor -e secondary_anchor
```

### 3. Build & Flash Secondary Anchor 2 (Anchor 3)
```bash
# Upload to Third ESP32-C3 board
pio run -e secondary_anchor_3 -t upload

# Monitor
pio device monitor -e secondary_anchor_3
```

---

## 7. MQTT Payload Format

Aggregated payloads are published to topic:
`tracker/tag/<TAG_ID>/rssi`
(e.g., `tracker/tag/F4:CE:36:00:01:42/rssi`)

### JSON Payload Schema:
```json
{
  "tag_id": "F4:CE:36:00:01:42",
  "seq": 104,
  "uptime_ms": 26850,
  "anchors": [
    {
      "id": 1,
      "name": "Anchor_1",
      "rssi": -62,
      "age_ms": 15
    },
    {
      "id": 2,
      "name": "Anchor_2",
      "rssi": -71,
      "age_ms": 32
    },
    {
      "id": 3,
      "name": "Anchor_3",
      "rssi": -85,
      "age_ms": 48
    }
  ]
}
```

### Field Descriptions:
| Field | Type | Description |
|---|---|---|
| `tag_id` | String | MAC address of the detected asset tag |
| `seq` | Integer | Monotonically increasing aggregated message sequence number |
| `uptime_ms` | Integer | Main Anchor local uptime in milliseconds |
| `anchors[].id` | Integer | Anchor ID (1: Main, 2: Secondary 1, 3: Secondary 2) |
| `anchors[].name` | String | Human-readable anchor name |
| `anchors[].rssi` | Integer | Measured RSSI value in dBm |
| `anchors[].age_ms` | Integer | Age of reading relative to publication timestamp (ms) |

---

## 8. Network Configuration Reference

Create the ignored local file `esp32c3/main_anchor/src/local_config.h` using the settings below. Use the Docker host LAN address and the same MQTT credentials as Docker.

```cpp
#define CONFIG_WIFI_SSID        ""
#define CONFIG_WIFI_PASSWORD    ""
#define CONFIG_MQTT_BROKER      "192.168.1.100"
#define CONFIG_MQTT_PORT        1883
#define CONFIG_MQTT_USER        "tracker"
#define CONFIG_MQTT_PASS        ""
#define CONFIG_MQTT_CLIENT_ID   "ESP32C3_Main_Anchor_01"
#define CONFIG_MQTT_BASE_TOPIC  "tracker/tag"
```

---

## 9. Diagnostic & Robustness Features

* **Task Watchdog (TWDT)**: Main Anchor (15s timeout) and Secondary Anchors (10s timeout) monitor the main loop. If a lockup occurs, the watchdog triggers a panic reset.
* **Scan Stall Detection**: If no BLE packets are detected for `BLE_SCAN_STALL_TIMEOUT_MS` (15s), the scanner automatically stops, delays, and restarts continuous scanning.
* **Non-Blocking Connectivity**: Wi-Fi and MQTT reconnect attempts are completely non-blocking, ensuring BLE scanning and ESP-NOW packet processing never stall during network dropouts.
* **CRC16 Verification**: Every ESP-NOW frame carries a CRC16-CCITT checksum over the 20-byte payload to prevent corrupt packets from affecting location accuracy.
