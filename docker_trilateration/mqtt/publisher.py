"""MQTT Publisher for calculated positions and downlink commands."""
import json
import logging
from typing import Optional, Dict, Any

try:
    from ..models.schemas import FilteredPositionResult, DownlinkCommand
except ImportError:  # Flat deployment (e.g. /app/mqtt/publisher.py).
    from models.schemas import FilteredPositionResult, DownlinkCommand

logger = logging.getLogger("mqtt_publisher")

try:
    import paho.mqtt.client as mqtt
    PAHO_AVAILABLE = True
except ImportError:
    PAHO_AVAILABLE = False


class MqttDownlinkPublisher:
    """Publishes position updates and downlink commands (e.g. buzzer triggers) to MQTT."""

    def __init__(
        self,
        broker_host: str = "localhost",
        broker_port: int = 1883,
        username: Optional[str] = None,
        password: Optional[str] = None,
        client_id: str = "trilateration-publisher",
    ):
        self.broker_host = broker_host
        self.broker_port = broker_port
        self.username = username
        self.password = password
        self.client_id = client_id
        self._client: Optional[Any] = None
        self._connected = False
        self.on_buzz_result = None

    def connect(self):
        if not PAHO_AVAILABLE:
            logger.info("paho-mqtt not available; publisher running in mock mode.")
            return

        try:
            self._client = mqtt.Client(client_id=self.client_id)
            if self.username and self.password:
                self._client.username_pw_set(self.username, self.password)
            self._client.on_connect = self._subscribe_results
            self._client.on_message = self._read_result
            self._client.connect(self.broker_host, self.broker_port, keepalive=60)
            self._client.loop_start()
            self._connected = True
            logger.info(f"MQTT Publisher connected to {self.broker_host}:{self.broker_port}")
        except Exception as e:
            logger.warning(f"Could not connect MQTT publisher: {e}")

    def publish_position(self, pos: FilteredPositionResult):
        """Publish filtered position to tracker/tag/{tag_id}/coordinates."""
        topic = f"tracker/tag/{pos.tag_id}/coordinates"
        payload = json.dumps(pos.to_firebase_payload())

        if self._client and self._connected:
            self._client.publish(topic, payload, qos=0)
        else:
            logger.debug(f"[Mock MQTT Pub] {topic} -> {payload}")

    def _subscribe_results(self, client, userdata, flags, rc):
        if rc == 0:
            client.subscribe("tracker/command/buzz/result", qos=1)

    def _read_result(self, client, userdata, msg):
        try:
            result = json.loads(msg.payload)
            if self.on_buzz_result and isinstance(result, dict):
                self.on_buzz_result(result)
        except (ValueError, TypeError):
            logger.warning("Malformed buzz result")

    def publish_downlink_command(self, cmd: DownlinkCommand, request_id=None):
        if self._client and self._client.is_connected():
            payload = cmd.to_dict()
            payload["request_id"] = request_id
            return self._client.publish("tracker/command/buzz", json.dumps(payload), qos=1).rc == mqtt.MQTT_ERR_SUCCESS
        return False

    def disconnect(self):
        if self._client and self._connected:
            try:
                self._client.loop_stop()
                self._client.disconnect()
            except Exception:
                pass
            self._connected = False
