# BLE-RSSI Indoor Asset Tracking System

A full-stack, enterprise-grade Indoor Asset Tracking system utilizing:
- **Asset Tag**: **nRF52840** module advertising every 3 seconds in internal LDO mode, with GATT Immediate Alert Service (IAS) for the buzzer and LED and a standalone bare-module test program.
- **Anchor Network**: **3x ESP32 (D0WD-V3) Devkits** deployed at the room corners. (The `esp32c3/` directory and `ESP32C3_*` MQTT client IDs are legacy names; the installed modules are classic ESP32, 240 MHz dual core, 4 MB flash.)
  - **2 Secondary Anchors**: Continuous NimBLE scanning -> ultra-low-latency ESP-NOW transmission to the Main Anchor.
  - **1 Main Anchor**: Local BLE scanning + ESP-NOW packet reception + multi-anchor window aggregation -> single consolidated MQTT publishing stream.
- **Centralized Trilateration & Filtering Engine**: **Python Docker container** running:
  - Two-Stage Cascaded Kalman Filtering (Stage 1: 1D Per-Anchor RSSI noise & multipath spike rejection; Stage 2: 4-State 2D Kinematic position filter).
  - Robust Non-linear Least Squares (NLS) Trilateration with Huber M-estimator + Closed-form linear fallback.
  - Live synchronization to **Google Firebase** (Realtime Database & Firestore) and MQTT downlink command dispatching.

---

## Workspace Structure

```
blerssi/
├── platformio.ini                      # Unified PlatformIO config for all targets
├── esp32c3/                            # ESP32-C3 Firmware Suite
│   ├── common/
│   │   └── AnchorProtocol.h            # 23-byte wire-packed struct & BLE filter
│   ├── main_anchor/                    # Main Anchor (Anchor 1 + ESP-NOW RX + MQTT Gateway)
│   │   └── src/main.cpp
│   ├── secondary_anchor/               # Secondary Anchors (Anchors 2 & 3 + ESP-NOW TX)
│   │   └── src/main.cpp
│   └── README.md                       # ESP32-C3 flashing & ESP-NOW channel setup guide
├── nrf52840/                           # nRF52840 Asset Tag Suite
│   ├── tag_firmware/                   # Production Tag Firmware
│   │   ├── include/                    # config.h, ble_beacon.h, buzzer_led.h, battery.h
│   │   └── src/                        # LDO mode, 3-second beacon, IAS buzzer alert
│   ├── standalone_test/                # Bare-Module Standalone Test Bench
│   │   └── src/main.cpp                # Safe LDO mode, NO DC-DC/Buzzer/LED, legible logs
│   └── README.md                       # nRF52840 architecture & down-link analysis
└── docker_trilateration/               # Centralized Processing Container
    ├── ARCHITECTURE_DECISION.md        # Edge vs Centralized filtering analysis
    ├── Dockerfile                      # Production Python 3.11-slim container
    ├── docker-compose.yml              # Combined Trilateration + Eclipse Mosquitto broker
    ├── requirements.txt                # Python dependencies (NumPy, SciPy, Firebase, Paho)
    ├── .env.example                    # Anchor coordinates, MQTT, and Firebase settings
    ├── pipeline.py                     # Two-Stage Kalman + Trilateration pipeline
    ├── main.py                         # CLI entrypoint with graceful shutdown
    ├── filters/                        # 1D RSSI Kalman & 2D Kinematic Position Kalman
    ├── solvers/                        # NLS Huber & Linear closed-form trilateration
    ├── cloud/                          # Firebase Realtime DB, Firestore, & Buzz listener
    └── tests/                          # 19 automated unit & regression tests (100% pass)
```

---

## 1. Getting Started with the nRF52840 (Available Now)

Since your nRF52840 is on hand and the other components are in transit, you can immediately inspect and bench-test the nRF52840 using the standalone test program:

### A. Standalone Test Firmware (`nrf52840/standalone_test`)
- **LDO Operation**: Disables both internal DC-DC stages so the firmware can run on modules without external buck inductors.
- **No Peripherals Required**: Runs without external buzzers, LEDs, or resistor dividers.
- **Human-Readable Serial Output (115200 baud)**:
  - Live ASCII boot banner and chip hardware ID.
  - Active advertising channels: `37 (2402 MHz), 38 (2426 MHz), 39 (2480 MHz)`.
  - Advertising interval: `3000 ms` at `+4 dBm`.
  - Battery voltage measured directly via internal SAADC VDD sensing.
  - Interactive UART diagnostic shell (press `b` for battery, `p` for packet decode, `c` for channel info).

To build with PlatformIO:
```bash
pio run -e nrf52840_standalone_test
```

### B. Production Tag Firmware (`nrf52840/tag_firmware`)
- Disables both internal DC-DC stages and runs in LDO mode.
- Advertises every `3000 ms` at `+4 dBm` and uses System ON low-power idle between radio events.
- Implements the **Immediate Alert Service (IAS 0x1802)** and **Find Me Profile**: allows an app or gateway to connect briefly, write to characteristic `0x2A06`, trigger the buzzer and LED for the requested duration, and immediately disconnect back to ultra-low-power mode.

---

## 2. ESP32-C3 Anchor Network (When Components Arrive)

1. **Secondary Anchors (Anchors 2 & 3)**:
   - Target environment: `secondary_anchor_2` and `secondary_anchor_3`.
   - Continuously scan for the nRF52840 tag using NimBLE (100ms interval / 80ms window).
   - Instantly relay RSSI packets to the Main Anchor via ESP-NOW without needing router Wi-Fi association.
2. **Main Anchor (Anchor 1)**:
   - Target environment: `main_anchor`.
   - Scans local BLE RSSI, receives ESP-NOW packets from anchors 2 and 3, and publishes new readings per tag to MQTT. Each batch may contain fewer than three anchors.
     ```json
     {
       "tag_id": "ibeacon-0001-002A",
       "seq": 142,
       "uptime_ms": 123456,
       "anchors": [
         {"id": 1, "rssi": -65, "age_ms": 10},
         {"id": 2, "rssi": -72, "age_ms": 45},
         {"id": 3, "rssi": -68, "age_ms": 20}
       ]
     }
     ```

### Three-anchor bench test

- Flash all three anchors together when changing the shared ESP-NOW packet version. Flash `main_anchor` to COM15, `secondary_anchor_2` to COM12, and `secondary_anchor_3` to COM16 using the root PlatformIO project for these ESP32 boards.
- Both secondaries send to the main anchor at `20:50:0D:07:B7:44` on channel 6 with the current configuration. Check the main anchor's serial output for its current Wi-Fi channel and MQTT connection.
- Power the tag and check for all three anchor IDs across its MQTT RSSI messages. The Docker service requires fresh observations from three configured anchors within the aggregation window before publishing a position.
- The Compose defaults describe a placeholder triangle. For calibration, set `ANCHORS_JSON` in `docker_trilateration/.env` to the measured coordinates and per-anchor RSSI parameters. Assign each physical tag a unique iBeacon major/minor pair under the configured proximity UUID.

---

## 3. Python Docker Trilateration & Firebase Pipeline

### Running the Container:
For a new setup, [create the local MQTT password file](docker_trilateration/README.md#quick-start) before starting Docker Compose.

```bash
cd docker_trilateration
cp .env.example .env
docker compose up -d --build
```
This starts both:
1. **Eclipse Mosquitto MQTT broker** on port `1883`.
2. **Trilateration Engine**, which subscribes to `tracker/tag/+/rssi`, applies two-stage Kalman filtering, computes $(x, y)$ coordinates, and pushes to Firebase.

If Firebase credentials are not yet added, the service operates in **Mock/Offline Mode**, printing structured logs to the console without throwing errors.
