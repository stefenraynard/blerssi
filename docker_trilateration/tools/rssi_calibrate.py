"""RSSI calibration helper for the BLE trilateration deployment.

Subscribes to the anchor MQTT topics, collects per-anchor RSSI samples for a
fixed time window and prints statistics that are directly usable to tune
``ANCHORS_JSON`` in ``docker-compose.yml``.

Usage (inside the trilateration container, which already has paho-mqtt)::

    python -m docker_trilateration.tools.rssi_calibrate --seconds 30

    # Tag is exactly 1.0 m from anchor_1 and 0.30 m from anchor_2:
    python -m docker_trilateration.tools.rssi_calibrate --seconds 30 \
        --distance anchor_1=1.0 --distance anchor_2=0.30 --n 2.5

The optional ``--distance`` values are used to derive ``ref_rssi_1m`` with the
log-distance model ``RSSI(d) = A - 10*n*log10(d)``.
"""
from __future__ import annotations

import argparse
import json
import logging
import math
import statistics
import threading
import time
from typing import Dict, List

try:  # Package import (docker_trilateration.tools.rssi_calibrate)
    from ..config.settings import get_settings
except ImportError:  # Flat deployment (e.g. /app/tools/rssi_calibrate.py)
    from config.settings import get_settings

logger = logging.getLogger("rssi_calibrate")

try:
    import paho.mqtt.client as mqtt
except ImportError:  # pragma: no cover - only relevant outside the image
    mqtt = None


def _parse_anchor_line(payload: bytes) -> List[Dict[str, float]]:
    """Return a list of ``{"anchor_id": ..., "rssi": ...}`` from a payload."""
    try:
        data = json.loads(payload.decode("utf-8", errors="replace"))
    except (ValueError, UnicodeDecodeError):
        return []

    out: List[Dict[str, float]] = []
    anchors = data.get("anchors")
    if isinstance(anchors, list):
        for item in anchors:
            if not isinstance(item, dict):
                continue
            aid = item.get("anchor_id")
            if not aid:
                raw_id = item.get("id")
                if isinstance(raw_id, int):
                    aid = f"anchor_{raw_id}"
                elif isinstance(raw_id, str) and raw_id.isdigit():
                    aid = f"anchor_{int(raw_id)}"
                elif item.get("name"):
                    aid = str(item["name"]).strip().lower().replace(" ", "_")
            rssi = item.get("rssi")
            if aid and isinstance(rssi, (int, float)):
                out.append({"anchor_id": str(aid), "rssi": float(rssi)})
    return out


def _percentile(sorted_values: List[float], q: float) -> float:
    if not sorted_values:
        return float("nan")
    pos = (len(sorted_values) - 1) * q
    lo = math.floor(pos)
    hi = math.ceil(pos)
    if lo == hi:
        return sorted_values[lo]
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (pos - lo)


def collect(seconds: float, host: str, port: int,
            username: str, password: str, client_id: str) -> Dict[str, List[float]]:
    if mqtt is None:
        raise RuntimeError("paho-mqtt is not installed in this environment")

    samples: Dict[str, List[float]] = {}
    lock = threading.Lock()
    done = threading.Event()

    def on_connect(client, userdata, flags, rc):
        if rc != 0:
            logger.error("MQTT connect failed rc=%s", rc)
            done.set()
            return
        client.subscribe("tracker/tag/+/rssi")
        logger.info("Subscribed, sampling for %.1f s ...", seconds)

    def on_message(client, userdata, msg):
        for item in _parse_anchor_line(msg.payload):
            with lock:
                samples.setdefault(item["anchor_id"], []).append(item["rssi"])

    client = mqtt.Client(client_id=f"{client_id}-cal")
    if username:
        client.username_pw_set(username, password)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(host, port, keepalive=30)
    client.loop_start()
    try:
        time.sleep(seconds)
    finally:
        client.loop_stop()
        client.disconnect()

    return samples


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--n", type=float, default=2.5,
                        help="path-loss exponent used to derive ref_rssi_1m")
    parser.add_argument("--distance", action="append", default=[],
                        metavar="ANCHOR=METERS",
                        help="known tag-to-anchor distance, repeatable")
    parser.add_argument("--tag", default=None, help="only count this tag id")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(message)s")

    distances: Dict[str, float] = {}
    for spec in args.distance:
        if "=" not in spec:
            parser.error(f"--distance expects ANCHOR=METERS, got {spec!r}")
        key, value = spec.split("=", 1)
        distances[key.strip()] = float(value)

    settings = get_settings()
    samples = collect(
        seconds=args.seconds,
        host=settings.MQTT_BROKER_HOST,
        port=settings.MQTT_BROKER_PORT,
        username=settings.MQTT_USERNAME,
        password=settings.MQTT_PASSWORD,
        client_id=settings.MQTT_CLIENT_ID,
    )

    if not samples:
        print("No RSSI samples received. Is the main anchor publishing?")
        return 1

    print(f"\n{'anchor':<10}{'count':>7}{'median':>9}{'mean':>9}{'std':>7}{'p10':>7}{'p90':>7}{'min':>6}{'max':>6}")
    print("-" * 68)
    derived = {}
    for anchor in sorted(samples):
        values = sorted(samples[anchor])
        median = statistics.median(values)
        mean = statistics.fmean(values)
        std = statistics.pstdev(values) if len(values) > 1 else 0.0
        print(f"{anchor:<10}{len(values):>7}{median:>9.1f}{mean:>9.1f}{std:>7.1f}"
              f"{_percentile(values, 0.1):>7.1f}{_percentile(values, 0.9):>7.1f}"
              f"{values[0]:>6.0f}{values[-1]:>6.0f}")
        if anchor in distances:
            distance = distances[anchor]
            if distance > 0:
                derived[anchor] = median + 10.0 * args.n * math.log10(distance)

    if derived:
        print(f"\nDerived ref_rssi_1m (n={args.n}) from median RSSI:")
        for anchor, ref in sorted(derived.items()):
            print(f"  {anchor}: {ref:6.1f} dBm   (measured at {distances[anchor]:.2f} m)")

        print("\nANCHORS_JSON fragment (replace x/y with your measured geometry):")
        parts = []
        for anchor in sorted(derived):
            parts.append(
                json.dumps({
                    "anchor_id": anchor,
                    "x": 0.0,
                    "y": 0.0,
                    "ref_rssi_1m": round(derived[anchor], 1),
                    "path_loss_n": args.n,
                }, separators=(",", ":"))
            )
        print("[" + ",".join(parts) + "]")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
