from collections import deque
import re
"""Firebase Alert Listener for Downlink Command Triggers (e.g., Buzz Tag)."""
import logging
import threading
import time
from typing import Callable, Optional, Dict, Any

try:
    from ..models.schemas import DownlinkCommand
    from ..mqtt.publisher import MqttDownlinkPublisher
    from .firebase_service import FirebaseService
except ImportError:  # Flat deployment (e.g. /app/cloud/alert_listener.py).
    from models.schemas import DownlinkCommand
    from mqtt.publisher import MqttDownlinkPublisher
    from cloud.firebase_service import FirebaseService

logger = logging.getLogger("alert_listener")


class FirebaseAlertListener:
    """Monitors Firebase for app command triggers (e.g. 'buzz tag') and dispatches MQTT downlinks."""

    def __init__(
        self,
        firebase_service: FirebaseService,
        downlink_publisher: MqttDownlinkPublisher,
        poll_interval: float = 2.0,
    ):
        self.firebase = firebase_service
        self.publisher = downlink_publisher
        self.results = deque(maxlen=100)
        self.publisher.on_buzz_result = self.results.append
        self.poll_interval = poll_interval
        
        self._is_running = False
        self._thread: Optional[threading.Thread] = None

    def start(self):
        """Start listening thread."""
        self._is_running = True
        self._thread = threading.Thread(target=self._run_loop, daemon=True)
        self._thread.start()
        logger.info("Firebase Alert Listener started.")

    def stop(self):
        """Stop listening thread."""
        self._is_running = False
        if self._thread:
            self._thread.join(timeout=1.0)
        logger.info("Firebase Alert Listener stopped.")

    def trigger_alert(self, tag_id: str, command: str = "buzz", duration_ms: int = 3000):
        """Manually or programmatically trigger an alert downlink."""
        cmd = DownlinkCommand(tag_id=tag_id, command=command, duration_ms=duration_ms)
        self.publisher.publish_downlink_command(cmd)

    def _run_loop(self):
        """Continuous polling / listener loop for Realtime DB or mock store."""
        while self._is_running:
            try:
                self._check_pending_alerts()
            except Exception as e:
                logger.error(f"Error checking Firebase alerts: {e}")
            time.sleep(self.poll_interval)

    def _check_pending_alerts(self):
        """Check for unhandled buzz commands in Firebase."""
        if self.firebase.mock_mode:
            # Check mock commands
            commands = self.firebase.mock_db.get("commands", {})
            for tag_id, cmd_data in list(commands.items()):
                if cmd_data.get("active") and not cmd_data.get("dispatched"):
                    logger.info(f"[Mock Cloud Trigger] Buzz requested for tag {tag_id}")
                    cmd = DownlinkCommand(
                        tag_id=tag_id,
                        command=cmd_data.get("command", "buzz"),
                        duration_ms=cmd_data.get("duration_ms", 3000),
                    )
                    self.publisher.publish_downlink_command(cmd)
                    cmd_data["dispatched"] = True
                    cmd_data["dispatched_at"] = time.time()
            return

        if self.firebase._db_ref is None:
            return
        commands_ref = self.firebase._db_ref.child("commands/buzz")
        while self.results:
            result = self.results[0]
            tag, request_id = result.get("tag_id"), result.get("request_id")
            if isinstance(tag, str) and re.fullmatch(r"[A-Za-z0-9:-]{1,64}", tag):
                def finish(current):
                    if (isinstance(current, dict) and current.get("trigger") is True
                            and str(current.get("timestamp")) == request_id):
                        delivered = result.get("status") == "delivered"
                        current.update(trigger=False, status="delivered" if delivered else "failed")
                        if not delivered:
                            current["message"] = "Gateway could not confirm the BLE write."
                    return current
                commands_ref.child(tag).transaction(finish)
            self.results.popleft()

        commands = commands_ref.get() or {}
        now = time.time()
        for tag, item in commands.items():
            if not isinstance(item, dict) or item.get("trigger") is not True:
                continue
            stamp = item.get("timestamp")
            age = now - stamp / 1000 if isinstance(stamp, (int, float)) else float("inf")
            if age > 20 or age < -5:
                def expire(current):
                    if (isinstance(current, dict) and current.get("timestamp") == stamp
                            and current.get("trigger") is True):
                        current.update(trigger=False, status="failed", message="Gateway confirmation timed out.")
                    return current
                commands_ref.child(tag).transaction(expire)
                continue
            if item.get("status") == "sent":
                continue
            duration = item.get("duration_ms", 10000)
            if not isinstance(duration, (int, float)) or not 1000 <= duration <= 15000:
                continue
            cmd = DownlinkCommand(tag_id=tag, command="buzz", duration_ms=int(duration))
            if self.publisher.publish_downlink_command(cmd, request_id=str(stamp)):
                commands_ref.child(tag).child("status").set("sent")
