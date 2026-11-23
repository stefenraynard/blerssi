# Architectural Decision Record (ADR-001)
## RSSI Filtering & Localization Pipeline Architecture

**Status**: Accepted  
**Date**: November 2026  
**Context**: Asset Tracking System with BLE (nRF52840 Tag), ESP32-C3 Main and Sub-Anchors, MQTT Broker, and Docker Trilateration Service with Firebase Cloud Sync.

---

## 1. Problem Statement

BLE Received Signal Strength Indicator (RSSI) measurements in indoor industrial and office environments are notoriously susceptible to:
1. **Rayleigh / Rician Fast Fading & Multipath Interference**: Reflections from concrete walls, steel beams, and human movement cause signal cancellation and constructive interference, generating high-frequency fluctuations of $\pm 6 \text{ to } 15 \text{ dBm}$.
2. **Slow Fading (Shadowing)**: Obstructions between the beacon and anchor cause systematic signal attenuation.
3. **Outlier Spikes**: Transient packet dropouts, frame collision, or receiver AGC (Automatic Gain Control) switching create non-Gaussian heavy-tailed error distributions.
4. **Asynchronous Anchor Clocks**: BLE advertisement packets are received by 3 or more physically separated anchors at slightly differing microsecond timestamps without hardware nanosecond synchronization.

To compute smooth, physically consistent, and sub-meter-level $(x, y)$ positions without "teleportation" artifacts, we must filter the raw measurements.

A pivotal architectural decision is required:
> **Where should filtering occur: at the edge (on the ESP32 microcontrollers) or centralized (in the Python Docker container)?**

---

## 2. Evaluation: Edge vs. Centralized Filtering

| Evaluation Vector | Edge Filtering (ESP32-C3 Firmware) | Centralized Filtering (Docker Service) |
|---|---|---|
| **Computational Precision** | Limited to single-precision float (32-bit hardware FPU on ESP32-C3 RISC-V). Finite word-length effects can cause numerical instability in matrix inversion during Kalman covariance updates. | Full double-precision (IEEE 754 64-bit float) and optimized LAPACK/BLAS matrix routines (`scipy.optimize`, `numpy`). |
| **Cross-Anchor Temporal Correlation** | Anchors operate as independent nodes (or via ESP-NOW to Main Anchor). Individual anchors only see their own RSSI stream and lack spatial context from peer anchors. | Centralized window aggregator buffers multi-anchor time windows ($t \pm \Delta t$), enabling joint multi-channel filtering and geometric validation. |
| **Outlier & Multipath Rejection** | Simple median or moving average filter. Difficult to run robust loss functions (Huber / Soft L1 M-estimators) across non-linear equations on microcontrollers. | Robust non-linear least squares with M-estimators down-weights multipath outliers based on joint residual errors across all anchors. |
| **Two-Stage Filtering (Sensor + Kinematic)** | Stage 1 (RSSI smoothing) can run, but Stage 2 (2D state-space kinematic model $[x, y, v_x, v_y]$) cannot run until trilateration has solved coordinates across all anchors. | Clean two-stage cascade: Stage 1 (1D Kalman per Anchor RSSI) $\to$ Trilateration Solver $\to$ Stage 2 (2D State-Space Kalman with Constant Velocity kinematic motion model). |
| **Dynamic Re-tuning & Calibration** | Calibration parameters ($A$, $n$, $Q$, $R$) require Over-The-Air (OTA) firmware flashing or complex NVS storage APIs per device. | Dynamic updates via environment variables, `.env`, REST API, or Firebase Remote Config without firmware recompilation or disruption. |
| **Network Bandwidth** | Slightly lower MQTT message rate if edge node aggregates packets before sending. | ESP32 transmits lightweight MQTT JSON packets (`{"tag_id": "...", "anchor_id": "...", "rssi": -65}`); local Docker broker easily handles $10{,}000+$ msgs/sec. |

---

## 3. Decision

We adopt a **Centralized Hybrid Filtering Architecture** hosted in the `docker_trilateration` service:
1. **Raw Transmission with Edge Integrity**: The ESP32 anchors perform minimal hardware checks (sanity clipping of RSSI outside $[-100, -20] \text{ dBm}$) and publish raw or per-packet readings over MQTT.
2. **Centralized Stage 1 (1D Anchor Kalman Filter)**: The Docker container maintains an independent 1D Discrete Kalman Filter for every `(tag_id, anchor_id)` pair. This smooths high-frequency Gaussian noise while preserving step changes when the tag moves.
3. **Centralized Trilateration Solver with Huber M-Estimator**: Robust non-linear optimization with Huber loss minimizes distance residuals, preventing any single multipath-corrupted anchor from pulling the calculated coordinate off-target.
4. **Centralized Stage 2 (2D Kinematic Kalman Filter)**: A 4-state Kalman Filter $[x, y, v_x, v_y]^T$ enforces a constant-velocity motion model with physical velocity bounds ($v_{\max} \le 3.5 \text{ m/s}$ for walking asset). This completely eliminates "teleportation" jumps and estimates true velocity vectors.

---

## 4. Mathematical Specifications

### 4.1 Stage 1: 1D RSSI Kalman Filter
For each anchor $i \in \{1, 2, \dots, M\}$ and tag:
- **State**: $\hat{z}_k \in \mathbb{R}$ (smoothed RSSI in dBm)
- **Time Update (Predict)**:
  $$\hat{z}^-_k = \hat{z}_{k-1}$$
  $$P^-_k = P_{k-1} + Q_{\text{rssi}}$$
- **Measurement Update (Correct)**:
  $$K_k = \frac{P^-_k}{P^-_k + R_{\text{rssi}}}$$
  $$\hat{z}_k = \hat{z}^-_k + K_k \cdot (z_k - \hat{z}^-_k)$$
  $$P_k = (1 - K_k) P^-_k$$
- **Innovation Thresholding**: If $|z_k - \hat{z}^-_k| > 3 \sqrt{P^-_k + R_{\text{rssi}}}$, the measurement is flagged as a multipath transient and damped.

### 4.2 Distance Estimation via Log-Distance Path Loss
$$\hat{d}_i = 10^{\frac{A_i - \hat{z}_{i,k}}{10 \cdot n_i}}$$
Where:
- $A_i$: Reference RSSI at 1 meter distance (calibrated per anchor, typical $-58.0 \text{ dBm}$).
- $n_i$: Path loss exponent (indoor environment, typical $2.2 \text{ to } 3.2$).

### 4.3 Trilateration: Robust Non-linear Least Squares (NLS)
Let anchor coordinates be $(x_i, y_i)$. The geometric distance from estimated tag position $\mathbf{p} = [x, y]^T$ to anchor $i$ is:
$$d_i(\mathbf{p}) = \sqrt{(x - x_i)^2 + (y - y_i)^2}$$
Residual function:
$$r_i(\mathbf{p}) = d_i(\mathbf{p}) - \hat{d}_i$$
Optimization objective with Huber loss function $\rho_\delta(r)$:
$$\min_{\mathbf{p}} \sum_{i=1}^M \rho_\delta(r_i(\mathbf{p}))$$
$$\rho_\delta(r) = \begin{cases} \frac{1}{2} r^2 & \text{for } |r| \le \delta \\ \delta \cdot \left(|r| - \frac{1}{2}\delta\right) & \text{otherwise} \end{cases}$$
- For normal Gaussian errors ($|r| \le \delta$), Huber behaves as ordinary least squares (quadratic penalty).
- For large multipath errors ($|r| > \delta$), Huber switches to linear penalty, capping the influence of outlier anchors.

### 4.4 Fast Fallback: Closed-Form Linear Algebraic Trilateration
Subtracting the circle equation of Anchor 1 from Anchor $i$:
$$2(x_i - x_1) x + 2(y_i - y_1) y = (x_i^2 + y_i^2 - \hat{d}_i^2) - (x_1^2 + y_1^2 - \hat{d}_1^2)$$
Expressed in matrix form $\mathbf{A} \mathbf{p} = \mathbf{b}$, solved via Moore-Penrose pseudo-inverse:
$$\mathbf{p}_{\text{linear}} = (\mathbf{A}^T \mathbf{A})^{-1} \mathbf{A}^T \mathbf{b}$$
This provides the warm-start initial guess $\mathbf{p}_0$ for the non-linear solver and acts as an immediate fallback if NLS iteration limit is reached.

### 4.5 Stage 2: 2D State-Space Kinematic Kalman Filter
State vector: $\mathbf{x}_k = [x, y, v_x, v_y]^T \in \mathbb{R}^4$.
Discrete State Transition Matrix with sample period $\Delta t$:
$$\mathbf{F} = \begin{bmatrix} 1 & 0 & \Delta t & 0 \\ 0 & 1 & 0 & \Delta t \\ 0 & 0 & 1 & 0 \\ 0 & 0 & 0 & 1 \end{bmatrix}$$
Process Noise Covariance (Continuous White Noise Acceleration model):
$$\mathbf{Q}(\Delta t) = q \cdot \begin{bmatrix} \frac{\Delta t^3}{3} & 0 & \frac{\Delta t^2}{2} & 0 \\ 0 & \frac{\Delta t^3}{3} & 0 & \frac{\Delta t^2}{2} \\ \frac{\Delta t^2}{2} & 0 & \Delta t & 0 \\ 0 & \frac{\Delta t^2}{2} & 0 & \Delta t \end{bmatrix}$$
Measurement Matrix and Dynamic Covariance:
$$\mathbf{H} = \begin{bmatrix} 1 & 0 & 0 & 0 \\ 0 & 1 & 0 & 0 \end{bmatrix}, \quad \mathbf{R}_k = \mathbf{R}_0 \cdot (1 + \text{RMSE}_{\text{trilat}}^2)$$
When trilateration residual error $\text{RMSE}_{\text{trilat}}$ is high, $\mathbf{R}_k$ automatically expands, instructing the Kalman filter to trust the kinematic process model and damp erratic position jumps.

---

## 5. System Topology

```
+---------------------------------------------------------------+
|                      BLE Physical Domain                       |
|               [nRF52840 BLE Beacon / Tag]                      |
|                      (Periodic Adv)                           |
+---------------------------------------------------------------+
       | RSSI                 | RSSI                  | RSSI
       v                      v                       v
+--------------+       +--------------+        +--------------+
| Anchor 1     |       | Anchor 2     |        | Main Anchor  |
| (ESP32-C3)   |       | (ESP32-C3)   |        | (ESP32-C3)   |
+--------------+       +--------------+        +--------------+
       \                      /                       |
        \-- ESP-NOW Packets -/                        |
                                                      v
                                        +---------------------------+
                                        | MQTT: tracker/tag/+/rssi  |
                                        +---------------------------+
                                                      |
                                                      v
+---------------------------------------------------------------+
|                 Docker Container: trilateration               |
|                                                               |
|  [MQTT Consumer & Sliding Window Buffer]                      |
|                      |                                        |
|                      v                                        |
|  [Stage 1: 1D Anchor Kalman Filters (RSSI)]                   |
|                      |                                        |
|                      v                                        |
|  [Log-Distance Path Loss Model -> Estimated Radii]            |
|                      |                                        |
|                      v                                        |
|  [Trilateration Solver: Non-linear Least Squares (Huber)]     |
|                      |                                        |
|                      v                                        |
|  [Stage 2: 2D Kinematic Kalman Filter (x, y, vx, vy)]        |
|                      |                                        |
|                      v                                        |
|  [Cloud Dispatcher: Firebase Realtime DB & Firestore]         |
+---------------------------------------------------------------+
                               |
                               v
+---------------------------------------------------------------+
|                       Google Firebase                         |
|   /tags/{tag_id}/location : {x, y, vx, vy, confidence, ...}   |
|   /commands/buzz/{tag_id} : {trigger: true}                   |
+---------------------------------------------------------------+
                               | (Alert Downlink via MQTT)
                               v
                     [Main ESP32 Buzzer/LED]
```
