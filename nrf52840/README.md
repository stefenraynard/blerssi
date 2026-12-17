# nRF52840 Ultra-Low-Power BLE Asset Tracking Tag Firmware

A production-grade firmware implementation for Nordic Semiconductor **nRF52840** System-on-Chip (ARM Cortex-M4F @ 64 MHz, SoftDevice S140 BLE 5.0) engineered for indoor asset localization, RSSI trilateration, and downlink audible/visual alerting.

---

## 1. Directory Structure

```text
nrf52840/
├── platformio.ini              # Dedicated PlatformIO project configuration
├── README.md                   # Complete architectural analysis & engineering guide
├── tag_firmware/               # Production Asset Tracking Tag Firmware
│   ├── include/
│   │   ├── config.h            # RF timings, UUIDs, pinouts, and threshold macros
│   │   ├── buzzer_led.h        # Non-blocking alert state machine interface
│   │   ├── battery.h           # Zero-component SAADC VDD measurement interface
│   │   └── ble_beacon.h        # BLE Beacon & Downlink GATT IAS interface
│   └── src/
│       ├── main.cpp            # Main loop, telemetry heartbeat, interactive CLI
│       ├── buzzer_led.cpp      # Non-blocking synchronous Buzzer/LED driver
│       ├── battery.cpp         # Direct SAADC internal VDD register driver
│       └── ble_beacon.cpp      # SoftDevice S140 iBeacon & IAS GATT implementation
└── standalone_test/            # Bare-module bench verification firmware
    └── src/
        └── main.cpp            # Zero-peripheral test (LDO mode, boot diagnostics)
```

---

## 2. Architectural Analysis: The Downlink Alert Dilemma & Hybrid Solution

### 2.1 The Bluetooth Low Energy Core Constraint
In Bluetooth Low Energy (Core Specification v4.0 through v5.4), advertisers transmit on primary advertising channels **37 (2402 MHz)**, **38 (2426 MHz)**, and **39 (2480 MHz)**.

Standard unidirectional asset beacons (such as Apple iBeacon or Eddystone) use the PDU type:
$$\text{ADV\_NONCONN\_IND} \quad \text{(Non-Connectable Undirected Advertising)}$$

#### The Physics & Protocol Problem:
1. When transmitting `ADV_NONCONN_IND`, the radio transmitter (TX) fires sequentially across channels 37, 38, and 39.
2. Immediately upon transmitting the final packet, **the radio frequency synthesizer and receiver (RX) are completely shut down**.
3. The Inter-Frame Space ($T_{\text{IFS}} = 150\,\mu\text{s}$) RX window is **never opened**.
4. Consequently, the tag is **100% RF deaf**. It can never receive downlink trigger packets, alerts, or commands from a smartphone app or ESP32 gateway.

### 2.2 Architectural Comparison of Downlink Options

| Downlink Technique | Average Current | Gateway Latency | Spec Compliance & Compatibility | Verdict |
| :--- | :--- | :--- | :--- | :--- |
| **A. Pure Non-Connectable (`ADV_NONCONN_IND`)** | $\approx 12\,\mu\text{A}$ | $\infty$ (Impossible) | Universal beacon standard | **Rejected**: Cannot receive downlink alerts. |
| **B. Tag in Continuous Scanning (Observer)** | $\approx 6{,}000\,\mu\text{A}$ | $< 50\,\text{ms}$ | High power drain | **Rejected**: Drains a CR2032 coin cell in 36 hours. |
| **C. Duty-Cycled Fast Scanning (Periodic RX)** | $\approx 350\,\mu\text{A}$ | $1 - 5\,\text{s}$ | Custom non-standard protocol | **Suboptimal**: High energy penalty, complex sync. |
| **D. Hybrid Connectable Beacon (`ADV_IND` + IAS + Fast Disconnect)** | $\mathbf{\approx 18\,\mu\text{A}}$ | $\mathbf{< 1\,\text{s}}$ | **Standard BLE SIG Immediate Alert (0x1802)** | **SELECTED**: Ultra-low power + immediate downlink. |

### 2.3 The Hybrid Solution Architecture
The firmware deploys an elegant **Hybrid Connectable Beacon with Fast-Disconnect Immediate Alert Service (IAS)**:

```text
+-----------------------------------------------------------------------------------------+
|                               NORMAL BEACONING STATE (99.9% of time)                   |
|                                                                                         |
|  [TX Ch 37] -> [150us RX] -> [TX Ch 38] -> [150us RX] -> [TX Ch 39] -> [150us RX]     |
|       |                                                                                 |
|       v                                                                                 |
|  Carries full Apple iBeacon payload (UUID, Major, Minor, Calibrated RSSI).             |
|  Gateways & mobile scanners track location via RSSI WITHOUT CONNECTING.                 |
|  The configured advertising interval is 3000 ms.                                       |
+-----------------------------------------------------------------------------------------+
                                        |
                 [Downlink Alert Triggered by User / Gateway]
                                        |
                                        v
+-----------------------------------------------------------------------------------------+
|                             DOWNLINK CONNECTION & EXECUTION                             |
|                                                                                         |
|  1. Central sends CONNECT_IND during the 150us RX window.                               |
|  2. nRF52840 accepts connection and exposes Immediate Alert Service (UUID 0x1802).     |
|  3. Central writes Alert Level (0x02 = High Alert) to Char UUID 0x2A06 (Write-No-Resp).  |
|  4. Tag catches GATT write, arms non-blocking Buzzer/LED state machine for 5-10s.      |
|  5. FAST DISCONNECT: Tag issues Bluefruit.disconnect() immediately (<50ms connection). |
|  6. INACTIVITY WATCHDOG: If Central hangs, auto-disconnect after 6.0 seconds.           |
|  7. The tag resumes advertising while the alert runs.                                   |
+-----------------------------------------------------------------------------------------+
```

---

## 3. Power Supply Configuration

The production tag and standalone test run in internal LDO mode. After Bluefruit starts SoftDevice S140, firmware disables the REG1 and REG0 DC-DC stages through the SoftDevice power API. The production tag’s `d` serial command reports both `DCDCEN` and `DCDCEN0`.

The production tag selects System ON low-power mode. Between application events, its loop blocks so FreeRTOS can enter tickless idle while SoftDevice schedules connectable advertising. BLE connection and alert callbacks wake the loop, and battery telemetry refreshes every five seconds.

---

## 4. RF Advertising & Beacon Payload Specification

### 4.1 Timing Parameters
- **Advertising Interval**: $3000\,\text{ms}$.
- **BLE Interval Unit**: $0.625\,\text{ms}$.
$$\text{Interval Units} = \frac{3000\,\text{ms}}{0.625\,\text{ms}} = 4800 \quad (\texttt{0x12C0})$$
- **Production Tag TX Power**: `+4 dBm`.
- **Channel Mask**: Channels 37, 38, and 39 enabled (`BLE_GAP_ADV_CH_ALL = 0x07`).

### 4.2 Raw Advertising Packet Breakdown (30 Bytes)

```text
Offset  Field Length   Value / Representation   Description
----------------------------------------------------------------------------------
00      0x02           Length: 2 bytes          Flags AD structure length
01      0x01           Type: 0x01               BLE_GAP_AD_TYPE_FLAGS
02      0x06           Value: 0x06              LE General Disc (0x02) | BR/EDR Not Supp (0x04)
----------------------------------------------------------------------------------
03      0x1A           Length: 26 bytes         Manufacturer Specific Data AD length
04      0xFF           Type: 0xFF               BLE_GAP_AD_TYPE_MANUFACTURER_SPECIFIC_DATA
05-06   0x004C         Company ID: Apple        0x4C, 0x00 (Little-Endian)
07      0x02           Beacon Type: 0x02        iBeacon advertisement indicator
08      0x15           Subtype Length: 21 bytes Remaining payload length
09-24   16 Bytes       Proximity UUID           FDA50693-A4E2-4FB1-AFCF-C6EB07647825
25-26   0x0001         Major ID: 1              Site / Floor Zone ID (Big-Endian)
27-28   0x002A         Minor ID: 42             Asset Tag Unit Number (Big-Endian)
29      0xC5 (-59 dBm) Calibrated RSSI @ 1m     Reference TX power for distance estimation
```

### 4.3 Scan Response Telemetry Packet
When an active scanner probes the tag, the tag transmits:
1. Complete Local Name: `nRF52-TAG-42`
2. Immediate Alert Service Solicitation: `0x1802`
3. Custom Telemetry Block:
   - `battery_mv`: Live battery voltage (e.g., $3012\,\text{mV}$)
   - `battery_pct`: Calculated state of charge ($0 - 100\%$)
   - `alert_active`: $1$ if currently buzzing, $0$ if idle
   - `tx_count`: Sequence counter of advertising events

---

## 5. Non-Blocking Buzzer and LED Driver

### 5.1 Hardware Interface
- **Bare module alert wiring**. The LED is active high on `P0.20`. The buzzer’s positive lead goes to VCC and its negative lead goes to `P0.17`, so the bare build drives `P0.17` high at idle and low during the on portion of an alert.
- **Development board wiring**: The Feather, XIAO, and DK targets use their board-specific alert pins. Use the bare-module target only when `P0.20` and `P0.17` are free. The Feather Express and DK connect these pins to onboard flash.
  - Check the buzzer’s current against the GPIO’s standard-drive sink rating. An NPN or N-channel MOSFET low-side driver requires active-high firmware polarity.

### 5.2 State Machine
The state machine operates completely non-blocking without any calls to `delay()`, ensuring the SoftDevice radio ISRs and FreeRTOS scheduler are never starved:
```cpp
void buzzer_led_update(void) {
    if (!s_alert.active) return;
    uint32_t now = millis();

    // Check expiration
    if ((now - s_alert.startTimeMs) >= s_alert.durationMs) {
        buzzer_led_stop();
        return;
    }

    // Synchronous toggle
    if ((now - s_alert.lastToggleMs) >= s_alert.toggleIntervalMs) {
        s_alert.lastToggleMs = now;
        s_alert.outputState = !s_alert.outputState;
        set_hardware_outputs(s_alert.outputState, s_alert.level);
    }
}
```

---

## 6. Zero-Peripheral Battery Monitoring (Internal SAADC)

Standard battery sensing designs require two external resistors to divide the battery voltage down to an ADC range. This introduces parasitic drain:
$$\text{Parasitic Current} = \frac{3.0\,\text{V}}{200\,\text{k}\Omega} = 15\,\mu\text{A}$$
$15\,\mu\text{A}$ doubles the baseline sleep current of the tag!

### The nRF52840 Zero-Component Solution
The nRF52840 internal Successive Approximation Register ADC (SAADC) features an internal channel mapped to supply voltage `VDD`:
$$\text{Input: } \texttt{SAADC\_CH\_PSELP\_PSELP\_VDD}$$
- **Internal Reference**: $0.6\,\text{V}$ bandgap reference.
- **Gain**: $1/6$.
- **Full Scale Input**: $0.6\,\text{V} \times 6 = 3.6\,\text{V}$.
- **Resolution**: $10\text{-bit}$ ($0 - 1023$ counts).
$$\text{Voltage (mV)} = \frac{\text{ADC\_RAW} \times 3600}{1024}$$

The firmware powers ON the SAADC, samples in $10\,\mu\text{s}$, and powers it OFF immediately, consuming negligible nanojoules per measurement.

---

## 7. Standalone Bare-Module Test Bench (`standalone_test`)

Designed for immediate bench verification when plugged into a PC via USB:
1. **LDO Mode**. Both DC-DC stages are disabled. The test advertises every 3 seconds at `+4 dBm`.
2. **NO Buzzer / NO LED**: Zero external GPIO dependency.
3. **Comprehensive Serial Diagnostics**:
   - MCU Hardware Chip ID & Silicon Flash/RAM size
   - Bluetooth MAC Address
   - Internal VDD voltage via internal SAADC
   - Channel mask and packet breakdown
   - Real-time heartbeat burst counter
4. **Interactive Command Console** (via 115200 baud USB serial):
   - `b`: Sample and print battery voltage
   - `p`: Display raw iBeacon packet breakdown
   - `c`: Display RF channels and power status
   - `i`: Display silicon and memory layout
   - `h`: Help menu

---

## 8. Static Verification & Code Inspection Audit

| Inspection Item | Code Location | Configured Value | Verification Outcome |
| :--- | :--- | :--- | :--- |
| **Power Mode** | `tag_firmware/src/ble_beacon.cpp` | `NRF_POWER_DCDC_DISABLE` | Disables REG1 and REG0 DC-DC through the SoftDevice API. |
| **Advertising Interval** | `tag_firmware/include/config.h` | `4800` units $\times 0.625\,\text{ms} = 3000\,\text{ms}$ | Uses the same interval in fast and slow mode. |
| **Channel Mask** | `ble_beacon.cpp:L160` | Channels 37, 38, 39 | **PASS**: All 3 primary channels active. |
| **iBeacon Payload** | `ble_beacon.cpp:L40` | Apple `0x004C`, Type `0x0215`, UUID, Major `1`, Minor `42` | **PASS**: Fully compliant with Apple iBeacon specification. |
| **Downlink IAS GATT** | `ble_beacon.cpp:L98-L140` | UUID `0x1802` / `0x2A06`, Write-No-Resp | **PASS**: SIG-compliant Immediate Alert Service + auto-disconnect. |
| **Watchdog Guard** | `ble_beacon.cpp:L220` | `BLE_CONN_TIMEOUT_MS = 6000` | **PASS**: Disconnects zombie connections after 6 seconds. |
| **Buzzer Non-blocking**| `buzzer_led.cpp:L78-L105` | Timestamp diff `(now - lastToggleMs)` | **PASS**: Zero `delay()` calls; SoftDevice and FreeRTOS run jitter-free. |
| **Bare Test Isolation** | `standalone_test/src/main.cpp` | `NRF_POWER_DCDC_DISABLE` | Uses LDO mode and requires no external alert hardware. |

---

## 9. Compilation & Flashing Instructions

### Supported Hardware
- **Adafruit Feather nRF52840 Express** (`tag_feather_nrf52840`)
- **Seeed Studio XIAO BLE nRF52840** (`tag_seeed_xiao_ble`)
- **Nordic Semiconductor nRF52840-DK** (`tag_nordic_nrf52840_dk`)

### Build Production Tag Firmware

Use a different iBeacon minor for each tag in the same site. The default bare build is `ibeacon-0001-002A` (`nRF52-TAG-42`). The second bare build is `ibeacon-0001-002B` (`nRF52-TAG-43`).
```bash
# Build the bare-module alert tag (P0.20 LED, P0.17 buzzer, LDO mode)
pio run -e nrf52840_tag_bare
pio run -e nrf52840_tag_bare_43
# From the standalone nrf52840 PlatformIO project:
pio run -d nrf52840 -e tag_bare_nrf52840
pio run -d nrf52840 -e tag_bare_nrf52840_43

# Build for Adafruit Feather nRF52840
pio run -d nrf52840 -e tag_feather_nrf52840

# Build for Seeed XIAO BLE
pio run -d nrf52840 -e tag_seeed_xiao_ble

# Upload via USB Bootloader / J-Link
pio run -d nrf52840 -e tag_feather_nrf52840 -t upload
```

### Build Standalone Bare-Module Test
```bash
pio run -d nrf52840 -e standalone_test_feather
pio run -d nrf52840 -e standalone_test_feather -t upload
```

### Serial Monitor
```bash
pio device monitor -b 115200
```
