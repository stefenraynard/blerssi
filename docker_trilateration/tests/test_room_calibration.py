from copy import deepcopy
import math
import time
import unittest
from unittest.mock import Mock

from docker_trilateration.cloud.room_calibration import (
    CAPTURE_MAX_SECONDS, IDS, JOB_LEASE_SECONDS, RoomCalibration, fit_room, room_geometry,
)
from docker_trilateration.models.schemas import RawRssiMeasurement


class Reference:
    def __init__(self, data, path=()):
        self.data, self.path = data, path

    def child(self, path):
        return Reference(self.data, self.path + tuple(path.split("/")))

    def _parent(self):
        node = self.data
        for part in self.path[:-1]:
            node = node.setdefault(part, {})
        return node

    def get(self):
        node = self.data
        for part in self.path:
            node = node.get(part, {})
        return deepcopy(node) if node != {} else None

    def set(self, value):
        node = self._parent()
        if value is None:
            node.pop(self.path[-1], None)
        else:
            node[self.path[-1]] = deepcopy(value)

    def transaction(self, callback):
        value = callback(self.get())
        self.set(value)
        return deepcopy(value)


class TestRoomCalibration(unittest.TestCase):
    room = {
        "width": 3, "length": 3,
        "anchors": dict(zip(IDS, ({"x": 0, "y": 0}, {"x": 3, "y": 0}, {"x": 0, "y": 3}))),
    }

    def test_fit_recovers_each_anchors_parameters(self):
        _, _, anchors = room_geometry(self.room)
        parameters = dict(zip(IDS, ((-71, 2.1), (-68, 2.6), (-79, 3.0))))
        points = []
        for x, y in ((0.5, 0.5), (2.5, 0.5), (0.5, 2.5), (2.5, 2.5)):
            rssis = {}
            for aid, anchor in anchors.items():
                ref, exponent = parameters[aid]
                distance = math.hypot(x - anchor.x, y - anchor.y)
                rssis[aid] = ref - 10 * exponent * math.log10(distance)
            points.append({"x": x, "y": y, "rssis": rssis})
        fitted = fit_room(self.room, points)["anchors"]
        for aid, (ref, exponent) in parameters.items():
            self.assertAlmostEqual(fitted[aid]["ref_rssi_1m"], ref)
            self.assertAlmostEqual(fitted[aid]["path_loss_n"], exponent)

    def test_rejects_collinear_anchors(self):
        room = {**self.room, "anchors": {**self.room["anchors"], IDS[2]: {"x": 1, "y": 0}}}
        with self.assertRaisesRegex(ValueError, "triangle"):
            room_geometry(room)

    def test_capture_reports_missing_anchor_and_excludes_precapture_samples(self):
        calibration = RoomCalibration(Mock())
        calibration._finish = Mock()
        tag = "ibeacon-0001-002A"
        now = time.time()
        calibration.capture = ("test", {"tag": tag, "room": self.room}, now - 32, 1, 1)
        for aid in IDS[:2]:
            for i in range(5):
                calibration.samples.setdefault(tag, {}).setdefault(aid, []).append((now - 10 + i, -70))
        calibration.samples[tag][IDS[2]] = [(now - 33, -50)] * 9
        calibration.observe(RawRssiMeasurement(tag, IDS[2], -50, now - 10))
        calibration._advance_capture(now)
        calibration._finish.assert_not_called()
        calibration._advance_capture(now - 32 + CAPTURE_MAX_SECONDS + 1)
        result = calibration._finish.call_args.args[1]
        self.assertEqual(result["status"], "error")
        self.assertEqual(result["counts"][IDS[2]], 0)
        self.assertIsNone(calibration.capture)

    def test_capture_succeeds_when_slow_anchor_reports_after_thirty_seconds(self):
        calibration = RoomCalibration(Mock())
        calibration._finish = Mock()
        tag = "ibeacon-0001-0099"
        start = time.time() - 50
        calibration.capture = ("test", {"tag": tag, "room": self.room}, start, 1, 1)
        calibration.samples[tag] = {
            aid: [(start + offset + i, -70) for i in range(5)]
            for aid, offset in zip(IDS, (5, 10, 40))
        }
        calibration._advance_capture(start + 31)
        calibration._finish.assert_not_called()
        calibration._advance_capture(start + 45)
        result = calibration._finish.call_args.args[1]
        self.assertEqual(result["status"], "done")
        self.assertEqual(result["counts"], dict.fromkeys(IDS, 5))

    def test_draft_cannot_apply_until_validated_and_can_restore_defaults(self):
        root = Reference({})
        room = root.child("room")
        calibration = RoomCalibration(root)
        tag = "ibeacon-0001-002A"
        _, _, anchors = room_geometry(self.room)
        positions = ((0.5, 0.5), (2.5, 0.5), (0.5, 2.5), (2.5, 2.5))
        ids = [str(i) * 20 for i in range(4)]
        for key, (x, y) in zip(ids, positions):
            room.child(f"results/{key}").set({
                "status": "done", "room": self.room, "tag": tag, "x": x, "y": y,
                "rssis": {aid: -70 - 25 * math.log10(math.hypot(x-a.x, y-a.y))
                          for aid, a in anchors.items()},
            })
        now = time.time()
        def request(key, payload, start=now):
            room.child(f"requests/{key}").set(payload)
            calibration._claim_request(start)
            calibration._request(key, payload, start)

        draft = "d" * 20
        request(draft, {"action": "fit", "room": self.room, "tag": tag, "points": ids})
        activate = {"action": "activate", "version": draft}
        with self.assertRaisesRegex(ValueError, "held-out"):
            request("apply", activate)
        calibration._finish("apply", {"status": "error"})
        key = "v" * 20
        request(key, {"action": "capture", "room": self.room, "tag": tag,
                      "version": draft, "x": 1, "y": 1}, now - 32)
        calibration.samples[tag] = {aid: [(now - 10, -70 - 25 * math.log10(
            math.hypot(1-a.x, 1-a.y)))] * 5 for aid, a in anchors.items()}
        calibration._advance_capture(now)
        self.assertLess(room.child(f"results/{key}").get()["error_m"], 0.01)
        request("apply-after-check", activate)
        self.assertEqual(room.child("active").get(), draft)
        request("rollback", {"action": "activate"})
        self.assertIsNone(room.child("active").get())
        self.assertEqual(room.child("previous").get(), draft)

    def test_claim_fences_expired_worker_and_fit_uses_archived_capture(self):
        root = Reference({})
        room = root.child("room")
        first, second = RoomCalibration(root), RoomCalibration(root)
        key = "x" * 20
        request = {"action": "capture"}
        room.child(f"requests/{key}").set(request)
        self.assertEqual(first._claim_request(100)["request"], request)
        self.assertIsNone(room.child("requests").get())
        self.assertIsNone(second._claim_request(101))
        self.assertEqual(second._claim_request(100 + JOB_LEASE_SECONDS)["request"], request)

        timeout = {"status": "error", "message": "No readings"}
        first._finish(key, timeout)
        self.assertIsNone(room.child(f"results/{key}").get())
        captured = {"status": "done", "rssis": dict.fromkeys(IDS, -70)}
        second._finish(key, captured)
        room.child(f"results/{key}").set(timeout)
        self.assertEqual(second._point_result(key), captured)
        second._repair_capture_results(time.time())
        self.assertEqual(room.child(f"results/{key}").get(), captured)

    def test_protected_request_ignores_a_legacy_timeout_for_the_same_id(self):
        root = Reference({})
        room = root.child("room")
        worker = RoomCalibration(root)
        key = "p" * 20
        timeout = {"status": "error", "message": "No readings"}
        room.child(f"results/{key}").set(timeout)
        room.child(f"calibration_requests/{key}").set({"action": "capture"})
        self.assertTrue(worker._claim_request(100)["protected"])
        self.assertIsNone(room.child(f"requests/{key}").get())

        captured = {"status": "done", "rssis": dict.fromkeys(IDS, -70)}
        worker._finish(key, captured)
        self.assertEqual(room.child(f"calibration_results/{key}").get(), captured)
        self.assertEqual(room.child(f"results/{key}").get(), timeout)
        self.assertEqual(worker._point_result(key), captured)
