"""Collect live RSSI and manage calibration for one room per deployment."""
from collections import deque
from dataclasses import asdict
import logging
import math
import statistics
import threading
import time
from uuid import uuid4

from ..config.settings import AnchorConfig
from ..solvers.trilateration import solve_trilateration

IDS = ("anchor_1", "anchor_2", "anchor_3")
CAPTURE_MIN_SECONDS = 30
CAPTURE_MAX_SECONDS = 80  # Leave time for tracker polling and the app's 100-second timeout.
CAPTURE_MIN_SAMPLES = 5
# Allow a restarted worker to recover a claimed request after its capture window.
JOB_LEASE_SECONDS = CAPTURE_MAX_SECONDS + 25
log = logging.getLogger("calibration")


def room_geometry(room):
    width, length = (float(room[key]) for key in ("width", "length"))
    if not all(math.isfinite(v) and 0.3 <= v <= 100 for v in (width, length)):
        raise ValueError("Room dimensions must be between 0.3 and 100 m.")
    anchors = {}
    for aid in IDS:
        x, y = (float(room["anchors"][aid][axis]) for axis in ("x", "y"))
        if not (0 <= x <= width and 0 <= y <= length):
            raise ValueError(f"{aid} must be inside the room.")
        anchors[aid] = AnchorConfig(aid, x, y)
    a, b, c = anchors.values()
    if abs((b.x-a.x)*(c.y-a.y) - (b.y-a.y)*(c.x-a.x)) < 0.01:
        raise ValueError("Place three distinct anchors that form a triangle.")
    return width, length, anchors


def fit_room(room, points):
    width, length, anchors = room_geometry(room)
    if len(points) < 3:
        raise ValueError("Capture at least three calibration points.")
    for aid, anchor in anchors.items():
        pairs = [(math.log10(max(0.1, math.hypot(p["x"]-anchor.x, p["y"]-anchor.y))),
                  p["rssis"][aid]) for p in points]
        if max(x for x, _ in pairs) - min(x for x, _ in pairs) < 0.25:
            raise ValueError(f"Capture points at more varied distances from {aid}.")
        slope, intercept = statistics.linear_regression(*zip(*pairs))
        exponent = -slope / 10
        if not 0.5 <= exponent <= 6 or not -120 <= intercept <= -10:
            raise ValueError(f"{aid} has an inconsistent fit. Repeat its calibration positions.")
        anchor.path_loss_n = exponent
        anchor.ref_rssi_1m = intercept
    return {"width": width, "length": length, "anchors": {k: asdict(v) for k, v in anchors.items()}}


class RoomCalibration:
    def __init__(self, root):
        self.room = root.child("room") if root is not None else None
        self.samples = {}
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.worker = None
        self.active = None
        self.capture = None
        self.published_devices = None
        self.worker_id = uuid4().hex
        self.recent_captures = {}
        self.next_result_check = 0
        self.progress_node = "progress"

    def observe(self, measurement):
        if self.room is None or measurement.anchor_id not in IDS:
            return
        now = time.time()
        if not now - 4 <= measurement.timestamp <= now or not -120 <= measurement.rssi < 0:
            return
        with self.lock:
            # Bound retained history and evict devices that have stopped reporting.
            for tag, anchors in list(self.samples.items()):
                if all(now - readings[-1][0] > 100 for readings in anchors.values()):
                    del self.samples[tag]
            if len(self.samples) >= 128 and measurement.tag_id not in self.samples:
                return
            anchors = self.samples.setdefault(measurement.tag_id, {})
            anchors.setdefault(measurement.anchor_id, deque(maxlen=512)).append(
                (measurement.timestamp, measurement.rssi))

    def start(self):
        if self.room is not None:
            self.worker = threading.Thread(target=self._run, name="room-calibration", daemon=True)
            self.worker.start()

    def stop(self):
        self.stop_event.set()
        if self.worker:
            self.worker.join(timeout=2)

    def _run(self):
        while not self.stop_event.is_set():
            try:
                self._poll()
            except Exception:
                log.exception("Room calibration synchronization failed")
            self.stop_event.wait(2)

    def _poll(self):
        active = self.room.child("active").get()
        if active != (self.active or (None, None, None))[0]:
            if active is None:
                self.active = None
            else:
                profile = self.room.child(f"profiles/{active}").get()
                _, _, anchors = room_geometry(profile)
                self.active = (active, profile, {aid: AnchorConfig(**profile["anchors"][aid]) for aid in anchors})

        now = time.time()
        if self.recent_captures and now >= self.next_result_check:
            self._repair_capture_results(now)
        with self.lock:
            devices = {tag: {aid: int(rows[-1][0] * 1000) for aid, rows in data.items()
                             if now - rows[-1][0] <= 15} for tag, data in self.samples.items()}
        devices = {key: value for key, value in devices.items() if value}
        if devices != self.published_devices:
            self.room.update({"devices": devices or None})
            self.published_devices = devices

        # One owned capture at a time. A legacy worker only reads room/requests.
        if self.capture:
            self._advance_capture(now)
            return
        job = self.room.child("calibration_job").get()
        if job and job["expires_at"] > now:
            return
        if not job and not any(self.room.child(queue).order_by_key().limit_to_first(1).get()
                               for queue in ("calibration_requests", "requests")):
            return
        job = self._claim_request(time.time())
        if job:
            key, request = job["key"], job["request"]
            self.progress_node = "calibration_progress" if job.get("protected") else "progress"
            now = time.time()
            try:
                if abs(now - float(request["created_at"]) / 1000) > 120:
                    raise ValueError("Request expired. Try again.")
                result = self._request(key, request, now)
            except (TypeError, ValueError, KeyError, AttributeError, OverflowError) as error:
                result = {"status": "error", "message": str(error)}
            if result is not None:
                self._finish(key, result)

    def _claim_request(self, now):
        def claim(state):
            if not state:
                return state
            job = state.get("calibration_job")
            if job:
                if job["expires_at"] > now:
                    return state
                key, request = job["key"], job["request"]
                protected = job.get("protected", False)
            else:
                protected = bool(state.get("calibration_requests"))
                queue = "calibration_requests" if protected else "requests"
                requests = state.get(queue) or {}
                if not requests:
                    return state
                key = min(requests)
                request = requests.pop(key)
                if not requests:
                    state.pop(queue, None)
                result_node = "calibration_results" if protected else "results"
                if key in state.get(result_node, {}) or key in state.get("completed_captures", {}):
                    return state
            state["calibration_job"] = {
                "key": key, "request": request, "owner": self.worker_id,
                "expires_at": now + JOB_LEASE_SECONDS, "protected": protected,
            }
            return state

        state = self.room.transaction(claim) or {}
        job = state.get("calibration_job")
        return job if job and job["owner"] == self.worker_id else None

    def _finish(self, key, result, updates=None):
        completed_capture = result.get("status") == "done" and "rssis" in result

        def finish(state):
            state = state or {}
            job = state.get("calibration_job") or {}
            if job.get("owner") != self.worker_id or job.get("key") != key:
                return state
            state.pop("calibration_job")
            result_node = "calibration_results" if job.get("protected") else "results"
            changes = {f"{result_node}/{key}": result, **(updates or {})}
            if completed_capture:
                changes[f"completed_captures/{key}"] = result
            for path, value in changes.items():
                parent, _, name = path.rpartition("/")
                node = state.setdefault(parent, {}) if parent else state
                if value is None:
                    node.pop(name, None)
                else:
                    node[name] = value
            return state

        state = self.room.transaction(finish)
        if completed_capture and (state or {}).get("results", {}).get(key) == result:
            self.recent_captures[key] = (time.time() + JOB_LEASE_SECONDS, result)

    def _repair_capture_results(self, now):
        # A legacy worker may have read the request before it was claimed.
        # Restore its late timeout from the protected copy for existing clients.
        self.next_result_check = now + 5
        for key, (expires_at, saved) in list(self.recent_captures.items()):
            if now >= expires_at:
                del self.recent_captures[key]
                continue
            ref = self.room.child(f"results/{key}")
            current = ref.get()
            if current and current.get("status") == "error":
                ref.transaction(lambda value: saved if value == current else value)

    def _request(self, key, request, now):
        action = request["action"]
        if action == "activate":
            version = request.get("version")
            if version is not None and (
                not isinstance(version, str) or len(version) != 20 or
                not all(c.isascii() and (c.isalnum() or c in "-_") for c in version) or
                not self.room.child(f"profiles/{version}").get()
            ):
                raise ValueError("Calibration version does not exist.")
            if version and not self.room.child(f"checks/{version}").get():
                raise ValueError("Validate this calibration at a held-out position before applying it.")
            current = self.room.child("active").get()
            self._finish(key, {"status": "done"}, {"active": version, "previous": current})
            return None
        width, length, _ = room_geometry(request["room"])
        if action == "fit":
            keys = request["points"]
            if not isinstance(keys, list) or not 3 <= len(keys) <= 20 or len(set(keys)) != len(keys):
                raise ValueError("Select 3–20 distinct calibration points.")
            points = [self._point_result(point) for point in keys]
            if any(p["tag"] != request["tag"] or p["room"] != request["room"] or p.get("validation")
                   for p in points):
                raise ValueError("Points must use the same tag and room geometry.")
            profile = fit_room(request["room"], points)
            profile.update(tag=request["tag"], fit_points=[{"x": p["x"], "y": p["y"]} for p in points])
            self._finish(key, {"status": "done", "version": key}, {f"profiles/{key}": profile})
            return None
        if action != "capture":
            raise ValueError("Unknown calibration action.")
        x, y = float(request["x"]), float(request["y"])
        if not (0 <= x <= width and 0 <= y <= length):
            raise ValueError("Put the tag at a point inside the room.")
        tag = request["tag"]
        if not isinstance(tag, str) or not 1 <= len(tag) <= 64:
            raise ValueError("Select a detected tag.")
        self.capture = (key, request, now, x, y)
        return None

    def _point_result(self, key):
        if not isinstance(key, str) or len(key) != 20 or not all(
            c.isascii() and (c.isalnum() or c in "-_") for c in key
        ):
            raise ValueError("Invalid point ID.")
        point = self.room.child(f"completed_captures/{key}").get()
        if point is None:
            point = self.room.child(f"results/{key}").get()
        if not point or point.get("status") != "done" or "rssis" not in point:
            raise ValueError("A selected calibration point has no saved readings. Capture that position again.")
        return point

    def _advance_capture(self, now):
        key, request, start, x, y = self.capture
        end = start + CAPTURE_MAX_SECONDS
        cutoff = min(now, end)
        with self.lock:
            tag = self.samples.get(request["tag"], {})
            samples = {aid: [r for t, r in tag.get(aid, ()) if start <= t <= cutoff] for aid in IDS}
        counts = {aid: len(readings) for aid, readings in samples.items()}
        enough_samples = min(counts.values()) >= CAPTURE_MIN_SAMPLES
        updates = {f"{self.progress_node}/{key}": None}
        if now < start + CAPTURE_MIN_SECONDS or (not enough_samples and now < end + 1):
            self.room.child(f"{self.progress_node}/{key}").set({
                "status": "collecting", "counts": counts,
                "remaining": max(0, math.ceil(end - now)),
            })
            return
        result = {"counts": counts, "remaining": 0}
        if not enough_samples:
            short = ", ".join(f"Anchor {i} ({counts[aid]}/{CAPTURE_MIN_SAMPLES})"
                              for i, aid in enumerate(IDS, start=1)
                              if counts[aid] < CAPTURE_MIN_SAMPLES)
            result.update(status="error", message=f"Not enough readings after {CAPTURE_MAX_SECONDS} seconds: {short}.")
        else:
            rssis = {aid: statistics.median(readings) for aid, readings in samples.items()}
            result.update(status="done", rssis=rssis, x=x, y=y, tag=request["tag"], room=request["room"])
            if request.get("version"):
                try:
                    version = request["version"]
                    if not isinstance(version, str) or len(version) != 20 or not all(
                        c.isascii() and (c.isalnum() or c in "-_") for c in version
                    ):
                        raise ValueError("Invalid draft version.")
                    profile = self.room.child(f"profiles/{version}").get()
                    if profile is None or profile["tag"] != request["tag"]:
                        raise ValueError("Select a draft for this tag.")
                    if any(math.hypot(p["x"] - x, p["y"] - y) < 0.1 for p in profile["fit_points"]):
                        raise ValueError("Move the tag to a position at least 10 cm from training points.")
                    anchors = {aid: AnchorConfig(**profile["anchors"][aid]) for aid in IDS}
                    fix = solve_trilateration(request["tag"], rssis, rssis, anchors)
                    result.update(validation=True, estimated_x=fix.x, estimated_y=fix.y,
                                  error_m=math.hypot(fix.x-x, fix.y-y))
                    updates[f"checks/{version}"] = key
                except (TypeError, ValueError, KeyError) as error:
                    result.update(status="error", message=str(error))
        self._finish(key, result, updates)
        self.capture = None
