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
|  MCU enters __WFE() System ON Idle Sleep for 500 ms (2.0 Hz rate). Current: ~18 uA      |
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
|  7. Tag returns immediately to ultra-low-power 2.0 Hz beaconing while buzzing!          |
+-----------------------------------------------------------------------------------------+
```

---

## 3. Power Optimization: Hardware DC-DC Converter (DCDCEN)

The nRF52840 contains two internal power supply architectures:
1. **Internal Low Drop-Out (LDO) Regulator**: Dissipates excess voltage as heat ($P = (V_{\text{in}} - V_{\text{out}}) \times I$).
2. **Internal Switching DC-DC Buck Converter**: Steps down voltage efficiently using high-frequency switching and external LC inductors.

```text
Peak TX Current Comparison at 0 dBm (VDD = 3.0V):
LDO Mode   : [==============================] ~14.8 mA
DC-DC Mode : [==========]                    ~4.8 mA  (>67% Current Reduction!)
```

### Battery Longevity Impact
A standard CR2032 coin cell has an internal series resistance ($R_{\text{int}}$) of $15 - 40\,\Omega$.
- At $14.8\,\text{mA}$, the internal IR voltage drop is $\Delta V = 14.8\,\text{mA} \times 30\,\Omega = 0.44\,\text{V}$, causing premature brownout resets.
- At $4.8\,\text{mA}$, the voltage drop is only $0.14\,\text{V}$, preserving cell voltage and extracting $>90\%$ of chemical capacity.

### Register & SoftDevice Implementation
When Nordic SoftDevice S140 is running, direct register writes to `NRF_POWER->DCDCEN` are mediated by the SoftDevice supervisor. The firmware implements a dual-tier initialization:
```cpp
// 1. SoftDevice Official API
uint32_t err = sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);
if (err != NRF_SUCCESS) {
    // 2. Direct Hardware Fallback
    NRF_POWER->DCDCEN = (POWER_DCDCEN_DCDCEN_Enabled << POWER_DCDCEN_DCDCEN_Pos);
}

// Enable REG0 DC-DC for High Voltage Mode (if powered from USB or LiPo)
#if defined(POWER_DCDCEN0_DCDCEN_Msk)
sd_power_dcdc0_mode_set(NRF_POWER_DCDC_ENABLE);
#endif
```

---

## 4. RF Advertising & Beacon Payload Specification

### 4.1 Timing Parameters
- **Advertising Interval**: $500\,\text{ms}$ ($2.0\,\text{Hz}$).
- **BLE Interval Unit**: $0.625\,\text{ms}$.
$$\text{Interval Units} = \frac{500\,\text{ms}}{0.625\,\text{ms}} = 800 \quad (\texttt{0x0320})$$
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
- **Bare module alert wiring**: LED on `P0.20`, active buzzer driver on `P0.17`. Both outputs are active high.
- **Development board wiring**: The Feather, XIAO, and DK targets use their board-specific alert pins. Use the bare-module target only when `P0.20` and `P0.17` are free. The Feather Express and DK connect these pins to onboard flash.
  - Designed for a 3V active buzzer driven via an NPN transistor (2N2222 / 2N3904) or N-channel MOSFET (BSS138) with a flyback diode.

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
1. **NO DC-DC Enabled**: SoftDevice runs in internal LDO mode. Guarantees safe operation on bare breakout boards or custom modules lacking external LC filter components.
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
| **DC-DC Enablement** | `ble_beacon.cpp:L70-L88` | `sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE)` + `NRF_POWER->DCDCEN` | **PASS**: Configures both REG1 and REG0 buck regulators; falls back to direct register. |
| **Advertising Rate** | `config.h:L22` | `800` units $\times 0.625\,\text{ms} = 500\,\text{ms}$ | **PASS**: Exactly $2.0\,\text{Hz}$ rate. |
| **Channel Mask** | `ble_beacon.cpp:L160` | Channels 37, 38, 39 | **PASS**: All 3 primary channels active. |
| **iBeacon Payload** | `ble_beacon.cpp:L40` | Apple `0x004C`, Type `0x0215`, UUID, Major `1`, Minor `42` | **PASS**: Fully compliant with Apple iBeacon specification. |
| **Downlink IAS GATT** | `ble_beacon.cpp:L98-L140` | UUID `0x1802` / `0x2A06`, Write-No-Resp | **PASS**: SIG-compliant Immediate Alert Service + auto-disconnect. |
| **Watchdog Guard** | `ble_beacon.cpp:L220` | `BLE_CONN_TIMEOUT_MS = 6000` | **PASS**: Disconnects zombie connections after 6 seconds. |
| **Buzzer Non-blocking**| `buzzer_led.cpp:L78-L105` | Timestamp diff `(now - lastToggleMs)` | **PASS**: Zero `delay()` calls; SoftDevice and FreeRTOS run jitter-free. |
| **Bare Test Isolation**| `standalone_test/src/main.cpp:L160`| `sd_power_dcdc_mode_set(NRF_POWER_DCDC_DISABLE)` | **PASS**: LDO mode enforced, zero peripheral requirements. |

---

## 9. Compilation & Flashing Instructions

### Supported Hardware
- **Adafruit Feather nRF52840 Express** (`tag_feather_nrf52840`)
- **Seeed Studio XIAO BLE nRF52840** (`tag_seeed_xiao_ble`)
- **Nordic Semiconductor nRF52840-DK** (`tag_nordic_nrf52840_dk`)

### Build Production Tag Firmware
```bash
# Build the bare-module alert tag (P0.20 LED, P0.17 buzzer, LDO mode)
pio run -e nrf52840_tag_bare
# From the standalone nrf52840 PlatformIO project:
pio run -d nrf52840 -e tag_bare_nrf52840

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
