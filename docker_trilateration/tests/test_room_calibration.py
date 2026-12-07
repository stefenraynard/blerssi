import math
import time
import unittest
from unittest.mock import Mock

from docker_trilateration.cloud.room_calibration import CAPTURE_MAX_SECONDS, IDS, RoomCalibration, fit_room, room_geometry
from docker_trilateration.models.schemas import RawRssiMeasurement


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
        class Reference:
            def __init__(self, data, path=""):
                self.data, self.path = data, path

            def child(self, path):
                return Reference(self.data, "/".join(filter(None, (self.path, path))))

            def get(self):
                return self.data.get(self.path)

            def update(self, changes):
                for key, value in changes.items():
                    path = self.child(key).path
                    if value is None:
                        self.data.pop(path, None)
                    else:
                        self.data[path] = value

        store = {}
        calibration = RoomCalibration(Reference(store))
        tag = "ibeacon-0001-002A"
        _, _, anchors = room_geometry(self.room)
        positions = ((0.5, 0.5), (2.5, 0.5), (0.5, 2.5), (2.5, 2.5))
        ids = [str(i) * 20 for i in range(4)]
        for key, (x, y) in zip(ids, positions):
            store[f"room/results/{key}"] = {
                "status": "done", "room": self.room, "tag": tag, "x": x, "y": y,
                "rssis": {aid: -70 - 25 * math.log10(math.hypot(x-a.x, y-a.y))
                          for aid, a in anchors.items()},
            }
        now = time.time()
        draft = "d" * 20
        calibration._request(draft, {"action": "fit", "room": self.room, "tag": tag, "points": ids}, now)
        activate = {"action": "activate", "version": draft}
        with self.assertRaisesRegex(ValueError, "held-out"):
            calibration._request("apply", activate, now)
        key = "v" * 20
        calibration._request(key, {"action": "capture", "room": self.room, "tag": tag,
                                   "version": draft, "x": 1, "y": 1}, now - 32)
        calibration.samples[tag] = {aid: [(now - 10, -70 - 25 * math.log10(
            math.hypot(1-a.x, 1-a.y)))] * 5 for aid, a in anchors.items()}
        calibration._advance_capture(now)
        self.assertLess(store[f"room/results/{key}"]["error_m"], 0.01)
        calibration._request("apply", activate, now)
        self.assertEqual(store["room/active"], draft)
        calibration._request("rollback", {"action": "activate"}, now)
        self.assertNotIn("room/active", store)
        self.assertEqual(store["room/previous"], draft)
