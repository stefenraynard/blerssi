"""Unit tests for Sliding Window Aggregator and Pipeline Integration."""
import time
import unittest
from unittest.mock import MagicMock

from docker_trilateration.config.settings import Settings
from docker_trilateration.models.schemas import RawRssiMeasurement, AggregatedTagReading
from docker_trilateration.mqtt.consumer import SlidingWindowAggregator, MqttTagConsumer
from docker_trilateration.pipeline import TrilaterationPipeline


class TestAggregatorAndPipeline(unittest.TestCase):

    def test_sliding_window_aggregation_emission(self):
        """Verify aggregator emits a synchronized batch once min_anchors (3) readings arrive."""
        emitted_batches = []

        def on_batch(batch: AggregatedTagReading):
            emitted_batches.append(batch)

        agg = SlidingWindowAggregator(window_sec=1.0, min_anchors=3, callback=on_batch)

        now = 1000.0
        # 1st reading from anchor 1
        agg.add_reading(tag_id="tag_A", anchor_id="anchor_1", rssi=-60.0, timestamp=now)
        self.assertEqual(len(emitted_batches), 0, "Should not emit with 1 anchor")

        # 2nd reading from anchor 2
        agg.add_reading(tag_id="tag_A", anchor_id="anchor_2", rssi=-65.0, timestamp=now + 0.1)
        self.assertEqual(len(emitted_batches), 0, "Should not emit with 2 anchors")

        # 3rd reading from anchor 3 -> triggers emission!
        agg.add_reading(tag_id="tag_A", anchor_id="anchor_3", rssi=-70.0, timestamp=now + 0.2)
        self.assertEqual(len(emitted_batches), 1, "Should emit batch when 3 distinct anchors arrive")

        batch = emitted_batches[0]
        self.assertEqual(batch.tag_id, "tag_A")
        self.assertAlmostEqual(batch.readings["anchor_1"], -60.0)
        self.assertAlmostEqual(batch.readings["anchor_2"], -65.0)
        self.assertAlmostEqual(batch.readings["anchor_3"], -70.0)

    def test_fix_uses_only_fresh_readings_for_the_same_tag(self):
        agg = SlidingWindowAggregator(window_sec=4.0, min_anchors=3)
        self.assertIsNone(agg.add_reading("tag_A", "anchor_1", -60, 1000))
        self.assertIsNone(agg.add_reading("tag_A", "anchor_2", -65, 1000))
        self.assertIsNone(agg.add_reading("tag_B", "anchor_3", -75, 1001))
        self.assertIsNone(agg.add_reading("tag_A", "anchor_3", -70, 1005))
        self.assertIsNone(agg.add_reading("tag_A", "anchor_1", -61, 1006))
        batch = agg.add_reading("tag_A", "anchor_2", -66, 1006)
        self.assertEqual(batch.readings, {"anchor_1": -61, "anchor_2": -66, "anchor_3": -70})
        self.assertIsNone(agg.add_reading("tag_A", "anchor_1", -62, 1007))

    def test_gateway_age_is_applied_and_expired_samples_are_rejected(self):
        agg = SlidingWindowAggregator(window_sec=4.0)
        consumer = MqttTagConsumer(aggregator=agg)
        before = time.time()
        readings = consumer.parse_payload("tracker/tag/ibeacon-0001-002A/rssi", b"""
            {"anchors":[{"id":1,"rssi":-60,"age_ms":1000},
                        {"id":2,"rssi":-65,"age_ms":4100}]}
        """)
        self.assertEqual([m.anchor_id for m in readings], ["anchor_1"])
        self.assertGreaterEqual(readings[0].timestamp, before - 1)
        self.assertLessEqual(readings[0].timestamp, time.time() - 1)

    def test_mqtt_consumer_payload_parsing(self):
        """Verify MqttTagConsumer correctly parses standard and custom JSON message formats."""
        consumer = MqttTagConsumer()

        # Format 1: Topic with tag in path, payload with anchor_id and rssi
        payload_1 = b'{"anchor_id": "anchor_1", "rssi": -62.5}'
        m1 = consumer.parse_payload("tracker/tag/tag_123/rssi", payload_1)
        self.assertEqual(len(m1), 1)
        self.assertEqual(m1[0].tag_id, "tag_123")
        self.assertEqual(m1[0].anchor_id, "anchor_1")
        self.assertEqual(m1[0].rssi, -62.5)

        # Format 2: Direct anchor map payload from Main ESP32
        payload_2 = b'{"tag_id": "tag_999", "anchor_1": -58.0, "anchor_2": -64.2, "anchor_3": -71.0}'
        m2 = consumer.parse_payload("tracker/tag/tag_999/rssi", payload_2)
        self.assertEqual(len(m2), 3)
        anchors_parsed = {m.anchor_id: m.rssi for m in m2}
        self.assertEqual(anchors_parsed["anchor_1"], -58.0)
        self.assertEqual(anchors_parsed["anchor_2"], -64.2)
        self.assertEqual(anchors_parsed["anchor_3"], -71.0)

        # Format 3: Aggregated anchors array published by esp32c3/main_anchor
        payload_3 = (
            b'{"tag_id": "CC:7B:5C:99:0F:A4", "seq": 42, "uptime_ms": 1000, '
            b'"anchors": ['
            b'{"id": 1, "name": "Anchor_1", "rssi": -63, "age_ms": 5},'
            b'{"id": 2, "name": "Anchor_2", "rssi": -70, "age_ms": 20},'
            b'{"id": 3, "name": "Anchor_3", "rssi": -66, "age_ms": 40}]}'
        )
        m3 = consumer.parse_payload("tracker/tag/CC:7B:5C:99:0F:A4/rssi", payload_3)
        self.assertEqual(len(m3), 3)
        anchors_parsed_3 = {m.anchor_id: m.rssi for m in m3}
        self.assertEqual(anchors_parsed_3["anchor_1"], -63.0)
        self.assertEqual(anchors_parsed_3["anchor_2"], -70.0)
        self.assertEqual(anchors_parsed_3["anchor_3"], -66.0)
        self.assertTrue(all(m.tag_id == "CC:7B:5C:99:0F:A4" for m in m3))

    def test_end_to_end_pipeline_flow(self):
        """Verify pipeline execution: MQTT input -> Stage 1 Kalman -> Trilateration -> Stage 2 Kalman -> Firebase."""
        settings = Settings()
        settings.FIREBASE_MOCK_MODE = True
        pipeline = TrilaterationPipeline(settings=settings)

        results = []
        pipeline.add_position_listener(lambda r: results.append(r))

        # Feed 3 anchor readings for tag_demo
        now = time.time()
        pipeline.feed_raw_measurement("tag_demo", "anchor_1", -65.0, now)
        pipeline.feed_raw_measurement("tag_demo", "anchor_2", -70.0, now)
        pipeline.feed_raw_measurement("tag_demo", "anchor_3", -68.0, now)

        self.assertEqual(len(results), 1, "Pipeline should produce exactly 1 filtered result")
        res = results[0]
        self.assertEqual(res.tag_id, "tag_demo")
        self.assertTrue(isinstance(res.x, float))
        self.assertTrue(isinstance(res.y, float))
        self.assertGreater(res.confidence, 0.0)

        # Verify Firebase received the payload in mock store
        stored = pipeline.firebase.get_tag_position("tag_demo")
        self.assertIsNotNone(stored)
        self.assertEqual(stored["tag_id"], "tag_demo")
        self.assertEqual(stored["x"], round(res.x, 3))
        self.assertEqual(stored["y"], round(res.y, 3))


if __name__ == "__main__":
    unittest.main()
