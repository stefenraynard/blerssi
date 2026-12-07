# BLE RSSI Trilateration & Cloud Pipeline Engine

Production Docker service for indoor BLE asset tracking using geometric multilateration, two-stage Kalman filtering, MQTT messaging, and Google Firebase cloud synchronization.

---

## 1. System Overview & Architecture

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

### Key Engineering Decisions:
See [ARCHITECTURE_DECISION.md](file:///c:/Users/drago/Documents/PlatformIO/Projects/blerssi/docker_trilateration/ARCHITECTURE_DECISION.md) for the complete mathematical and architectural evaluation comparing Edge vs Centralized filtering.

1. **Two-Stage Cascaded Filtering**:
   - **Stage 1 (Per-Anchor 1D Kalman Filter on RSSI)**: Operates independently on raw signal strength for each anchor. Features innovation gating ($3\sigma$) to reject sudden multipath spikes before non-linear conversion.
   - **Stage 2 (4-State 2D Kinematic Kalman Filter on Position)**: Tracks $[x, y, v_x, v_y]^T$ using a Continuous White Noise Acceleration model. Adapts measurement noise covariance $\mathbf{R}$ dynamically using trilateration residual error ($\text{RMSE}^2$) and enforces physical speed bounds ($v_{\max} \le 4.0 \text{ m/s}$) to eliminate teleportation.
2. **Robust Optimization with M-Estimators**:
   - Uses `scipy.optimize.least_squares` with Huber loss ($\delta = 1.2$) or Soft L1 loss to reject multipath-corrupted anchors.
   - Provides an embedded closed-form linear algebraic solver ($O(M)$ Moore-Penrose pseudo-inverse) for warm-start initialization and deterministic fallback.

---

## 2. Mathematical Formulations

### 2.1 Log-Distance Path Loss Model
Converts RSSI ($\text{dBm}$) to distance $d$ ($\text{meters}$):
$$d = 10^{\frac{A - \text{RSSI}}{10 \cdot n}}$$
- $A$: Reference RSSI at 1 meter (calibrated per anchor, typical $-58.0 \text{ dBm}$).
- $n$: Path loss exponent (indoor office / warehouse, typical $2.0 \text{ to } 3.5$).

### 2.2 Trilateration Objective with Huber Loss
$$\min_{\mathbf{p} = [x, y]^T} \sum_{i=1}^M \rho_\delta\left(\sqrt{(x - x_i)^2 + (y - y_i)^2} - \hat{d}_i\right)$$
$$\rho_\delta(r) = \begin{cases} \frac{1}{2} r^2 & \text{for } |r| \le \delta \\ \delta \cdot \left(|r| - \frac{1}{2}\delta\right) & \text{otherwise} \end{cases}$$

### 2.3 Closed-Form Linear Algebraic Formulation
Subtracting the equation of Anchor 1 from Anchor $i$:
$$2(x_i - x_1) x + 2(y_i - y_1) y = (x_i^2 + y_i^2 - \hat{d}_i^2) - (x_1^2 + y_1^2 - \hat{d}_1^2)$$
$$\mathbf{A} \mathbf{p} = \mathbf{b} \implies \mathbf{p}_{\text{linear}} = (\mathbf{A}^T \mathbf{A})^{-1} \mathbf{A}^T \mathbf{b}$$

---

## 3. MQTT Message Topics & Schemas

### Uplink Topics (From ESP32 Anchors to Docker Engine)
- `tracker/tag/{tag_id}/rssi`:
  ```json
  {"anchor_id": "anchor_1", "rssi": -65.2, "timestamp": 1731580000.0}
  ```
- Batch Reading Topic (Main Anchor gateway forwarding multi-anchor readings):
  ```json
  {
    "tag_id": "tag_01",
    "readings": {
      "anchor_1": -62.0,
      "anchor_2": -71.5,
      "anchor_3": -59.0
    }
  }
  ```

### Downlink Topics (From Docker Engine to Anchors / Tag)
- Coordinates Broadcast: `tracker/tag/{tag_id}/coordinates`
- Buzz Alert Downlink: `tracker/command/buzz` and `tracker/tag/{tag_id}/command`
  ```json
  {"tag_id": "tag_01", "command": "buzz", "duration_ms": 3000}
  ```

---

## 4. Google Firebase Cloud Integration

### 4.1 Credentials

The pipeline authenticates with a Google **service account**. Credential sources are tried in this order; the first usable one wins:

| Order | Variable | Form | Notes |
|---|---|---|---|
| 1 | `FIREBASE_CREDENTIALS_B64` | base64 of the JSON key | **Preferred.** No filesystem dependency |
| 2 | `FIREBASE_CREDENTIALS_JSON` | raw JSON text | Convenient for CI secret stores |
| 3 | `FIREBASE_CREDENTIALS_PATH` | path to the JSON key | Requires mounting the file |
| 4 | `FIREBASE_USE_ADC=true` | Application Default Credentials | Google-hosted environments only |

Generate the base64 value:

```powershell
# Windows PowerShell
[Convert]::ToBase64String([IO.File]::ReadAllBytes("serviceAccountKey.json"))
```

```bash
# Linux / macOS
base64 -w0 serviceAccountKey.json
```

> **Why not a file mount?** Bind-mounting a single file into a container on Windows Docker Desktop can silently materialise as a **directory** (the file-sharing layer caches the previous node type at that path). `credentials.Certificate()` then sees a directory and the service used to fall back to mock mode. The env-var form removes the failure mode entirely.

### 4.2 Paths

- Realtime Database: `/tags/{tag_id}/location`
- Realtime Database commands: `/commands/buzz/{tag_id}` = `{trigger, duration_ms, timestamp}`
- Firestore (optional): `tags/{tag_id}` and its `history` subcollection

### 4.3 Fail-loud behaviour

If `FIREBASE_MOCK_MODE=false` and the credentials/URL are unusable, startup **aborts** with a `CRITICAL` log instead of silently logging positions locally. Use `FIREBASE_ALLOW_MOCK_FALLBACK=true` to degrade to mock mode without exiting, or `FIREBASE_MOCK_MODE=true` for deliberate offline runs.

Verify a deployment at any time:

```bash
docker exec asset-trilateration-service \
  python -m docker_trilateration.tools.firebase_check
```

It performs a write/read/delete round trip under `/__healthcheck`, reports the credential source and service account, and exits non-zero if the Realtime Database is not writable.

### 4.4 Access model for the companion app

The Admin SDK bypasses Security Rules, so the rules only govern **clients**. This deployment assumes:

- the companion app **reads** `/tags/**` (positions),
- the companion app **writes** `/commands/**` (buzzer / LED triggers),
- the pipeline writes `/tags/**` and acknowledges commands in `/commands/**`.

Rules live in `firebase/database.rules.json` and `firebase/firestore.rules`:

```json
{
  "rules": {
    ".read": false,
    ".write": false,
    "tags": { ".read": true, ".write": false },
    "commands": { ".read": true, ".write": true }
  }
}
```

Deploy them with the Firebase CLI:

```bash
npx firebase-tools deploy --only database,firestore:rules --project blerssi
```

or paste them into Console → Realtime Database → Rules / Firestore → Rules.

> Default Firebase "test mode" rules expire 30 days after creation and allow **public read and write** until then. Replace them before that window closes.

If the companion app can sign users in (including anonymous auth), tighten `commands` to `"auth != null"` instead of `true`.

### 4.5 Mock / Offline Mode

Enabled by `FIREBASE_MOCK_MODE=true` (or `FIREBASE_ALLOW_MOCK_FALLBACK=true` after a configuration failure). Keeps an in-memory store and logs every sync event as `[Firebase Mock Sync]`; nothing leaves the machine.


---

## 5. Docker Deployment

### Prerequisites
- Docker Engine $\ge 20.10$
- Docker Compose $\ge 2.0$

### Quick Start

Before starting a new deployment, create the local `mosquitto/mqtt_passwd` file from this directory. Use the same password in `.env` as `MQTT_PASSWORD` and in the main anchor's `local_config.h` as `CONFIG_MQTT_PASS`. Use the username `tracker` unless you also change `MQTT_USERNAME` and `CONFIG_MQTT_USER`.

```sh
docker run --rm -it -v "${PWD}/mosquitto:/mosquitto/config" eclipse-mosquitto:2.0 mosquitto_passwd -c /mosquitto/config/mqtt_passwd tracker
```

Use `-c` only to create a new password file. For an existing file, omit `-c` to update an account without overwriting other users.
```bash
cd docker_trilateration
cp .env.example .env
docker compose up -d --build
```

### View Live Logs
```bash
docker compose logs -f trilateration-service
```

---

## 6. Running Automated Tests

The service is an importable package, so run commands from the repository root:
```bash
python -m unittest discover -s docker_trilateration/tests -v
```

To run the service outside Docker (from the repository root):
```bash
python -m docker_trilateration.main
```

> Do not run `python docker_trilateration/main.py` expecting package imports to resolve:
> the module entrypoint (`-m`) is the supported invocation. `main.py` also handles direct
> execution, but `-m` is what the Docker image uses.
