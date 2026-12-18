# Trible room calibration and sampling

Firebase Realtime Database exports on 16 and 18 December 2026. All sets used BLE tag `ibeacon-0001-002A` and three ESP32 anchors. Room coordinates are in metres.

The calibration service takes the median RSSI in dBm for each anchor at each recorded tag position. It requires at least five readings per anchor and uses a 30–80 second capture window in the current implementation. The saved records contain medians and sample counts. Individual packet RSSI values, exact capture durations, and antenna orientations are unavailable from these records.

The model fits each anchor independently using `RSSI(d) = RSSI at 1 m − 10n × log10(d / 1 m)`, where `d` is the planar anchor-to-tag distance and `n` is the path-loss exponent. The implementation floors `d` at 0.10 m for the fit. The documented medians reproduced the reference RSSI and path-loss exponent in each profile.

## 3.00 × 4.00 m room (active on 16 December 2026)

Profile `-P8UgL-3nAZ2tlT0VoeR`, fit request dated 10/12/2026 (WIB). Firebase returned this version from `room/active` on 16 December.

| Anchor | (x, y) in m | Fitted reference RSSI at 1 m (dBm) | Path-loss exponent |
| --- | --- | ---: | ---: |
| 1 | (0.00, 2.20) | -62.55 | 1.371 |
| 2 | (3.00, 2.20) | -63.38 | 0.756 |
| 3 | (1.40, 0.00) | -60.17 | 1.497 |

The fit used 11 captures at 11 distinct positions. Anchors 1, 2, and 3 contributed 64, 109 and 82 readings, respectively.

| Capture | Tag (x, y) in m | A1 median (dBm) | A2 median (dBm) | A3 median (dBm) | A1 count | A2 count | A3 count |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | (1.50, 2.00) | -62.0 | -55.0 | -74.0 | 5 | 10 | 9 |
| 2 | (1.50, 4.00) | -68.0 | -69.5 | -66.0 | 5 | 6 | 9 |
| 3 | (3.00, 4.00) | -65.0 | -73.0 | -64.0 | 5 | 9 | 10 |
| 4 | (3.00, 0.00) | -78.0 | -74.0 | -76.0 | 5 | 7 | 5 |
| 5 | (2.18, 1.04) | -69.5 | -64.0 | -50.0 | 6 | 11 | 6 |
| 6 | (1.10, 1.45) | -65.0 | -65.0 | -69.5 | 5 | 13 | 12 |
| 7 | (0.67, 1.90) | -62.0 | -57.0 | -61.0 | 6 | 11 | 5 |
| 8 | (0.00, 4.00) | -67.5 | -66.0 | -66.0 | 6 | 8 | 5 |
| 9 | (2.20, 3.20) | -68.0 | -76.0 | -63.0 | 9 | 11 | 5 |
| 10 | (1.90, 2.10) | -68.0 | -56.0 | -74.0 | 5 | 10 | 5 |
| 11 | (1.40, 0.20) | -61.0 | -65.0 | -45.0 | 7 | 13 | 11 |
| Validation | (0.00, 1.45) | -50.0 | -67.5 | -66.0 | 8 | 10 | 5 |

At the held-out validation point (0.00, 1.45) m, the solver estimated (-0.25, 2.00) m, giving a **0.605 m** position error. Firebase validation record `-P8UgMuj9RYBh1G3uIg9`.
The estimated x-coordinate was outside the configured room boundary.

## 3.33 × 3.85 m room (newer saved calibration)

Profile `-P8zKFZYg8Fmpp7X5vLT`, fit request dated 16/12/2026 (WIB). Firebase pointed to the 3.00 × 4.00 m profile at the time of this export.

| Anchor | (x, y) in m | Fitted reference RSSI at 1 m (dBm) | Path-loss exponent |
| --- | --- | ---: | ---: |
| 1 | (0.00, 0.00) | -61.65 | 1.268 |
| 2 | (3.33, 0.00) | -61.68 | 1.402 |
| 3 | (3.30, 3.85) | -56.82 | 1.205 |

The fit used 15 captures at 14 distinct positions. Anchors 1, 2, and 3 contributed 97, 148 and 133 readings, respectively.

| Capture | Tag (x, y) in m | A1 median (dBm) | A2 median (dBm) | A3 median (dBm) | A1 count | A2 count | A3 count |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | (1.67, 1.93) | -60.0 | -61.5 | -58.0 | 9 | 10 | 10 |
| 2 | (0.35, 1.25) | -64.0 | -76.5 | -63.0 | 5 | 8 | 9 |
| 3 | (3.33, 1.75) | -61.0 | -73.0 | -64.0 | 5 | 9 | 9 |
| 4 | (1.30, 3.55) | -66.0 | -66.0 | -49.0 | 7 | 10 | 10 |
| 5 | (1.60, 0.70) | -63.5 | -58.0 | -62.0 | 6 | 10 | 10 |
| 6 | (0.30, 0.30) | -63.0 | -60.0 | -80.5 | 8 | 10 | 10 |
| 7 | (0.00, 3.23) | -68.5 | -71.0 | -70.5 | 8 | 9 | 8 |
| 8 | (0.70, 0.30) | -58.0 | -72.5 | -56.0 | 8 | 10 | 7 |
| 9 | (0.00, 2.00) | -71.0 | -69.5 | -55.0 | 6 | 10 | 9 |
| 10 | (3.33, 3.60) | -78.0 | -79.0 | -53.0 | 8 | 10 | 5 |
| 11 | (3.33, 3.60) | -77.0 | -70.0 | -52.0 | 5 | 8 | 7 |
| 12 | (3.33, 0.00) | -68.0 | -49.0 | -75.0 | 5 | 9 | 10 |
| 13 | (0.00, 0.00) | -47.0 | -65.0 | -53.0 | 7 | 10 | 9 |
| 14 | (3.33, 3.85) | -69.0 | -74.5 | -40.5 | 5 | 12 | 8 |
| 15 | (2.81, 1.62) | -66.0 | -59.0 | -69.5 | 5 | 13 | 12 |
| Validation | (1.35, 2.50) | -63.0 | -63.0 | -55.0 | 5 | 7 | 10 |

At the held-out validation point (1.35, 2.50) m, the solver estimated (2.00, 1.22) m, giving a **1.440 m** position error. Firebase validation record `-P8zKHAckxFw3hbWIS73`.
Captures 10 and 11 are two measurements made at the same position.

## 6.00 × 8.00 m room (active on 18 December 2026)

Profile `-P96NIHs-Gj4nNH4zJkD`, fitted on 18 December 2026 at 11:20:24 WIB. Firebase returned this version from `room/active`. The active profile uses the anchor coordinates below.

| Anchor | (x, y) in m | Fitted reference RSSI at 1 m (dBm) | Path-loss exponent |
| --- | --- | ---: | ---: |
| 1 | (1.00, 5.80) | -53.80 | 2.211 |
| 2 | (1.00, 1.45) | -52.44 | 2.407 |
| 3 | (4.90, 1.60) | -55.30 | 2.347 |

The fit used 11 captures at 10 distinct positions. Anchors 1, 2, and 3 contributed 56, 102, and 117 readings, respectively.

| Capture | Tag (x, y) in m | A1 median (dBm) | A2 median (dBm) | A3 median (dBm) | A1 count | A2 count | A3 count |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | (1.00, 5.80) | -37.0 | -62.0 | -73.0 | 5 | 5 | 8 |
| 2 | (1.00, 4.80) | -48.0 | -54.0 | -75.0 | 5 | 9 | 9 |
| 3 | (2.00, 5.80) | -49.0 | -66.0 | -69.0 | 5 | 12 | 15 |
| 4 | (1.00, 1.45) | -71.0 | -28.0 | -63.0 | 5 | 9 | 15 |
| 5 | (1.00, 2.45) | -59.0 | -46.0 | -73.0 | 5 | 8 | 9 |
| 6 | (2.00, 1.45) | -65.0 | -60.0 | -63.5 | 5 | 13 | 12 |
| 7 | (4.90, 1.60) | -76.0 | -71.0 | -31.0 | 5 | 11 | 12 |
| 8 | (4.90, 1.60) | -72.0 | -78.0 | -29.0 | 5 | 5 | 9 |
| 9 | (3.90, 1.60) | -73.0 | -67.0 | -66.0 | 6 | 5 | 8 |
| 10 | (4.90, 2.60) | -71.0 | -68.0 | -55.5 | 5 | 17 | 10 |
| 11 | (3.00, 4.00) | -63.0 | -63.0 | -64.5 | 5 | 8 | 10 |
| Validation | (3.00, 1.51) | -69.0 | -61.0 | -63.0 | 6 | 5 | 13 |

At the held-out validation point (3.00, 1.51) m, the solver estimated (3.02, 1.30) m, giving a **0.206 m** position error. Firebase validation record `-P96NTmAPbGCa-W1ZB_P`.

Captures 7 and 8 were taken at the same position. Two saved captures existed at (3.00, 4.00) m. The fit reproduces the stored coefficients using the later capture `-P96N28EQiaKXxGQuoJN`, shown as capture 11.

Each profile has one saved held-out check. The reported errors describe those specific points. An overall room accuracy estimate would require additional validation positions.

Firebase source paths are `room/active`, `room/profiles`, `room/checks`, `room/results`, `room/completed_captures`, and `room/calibration_results`. Sampling and fit logic is in `docker_trilateration/cloud/room_calibration.py`.
