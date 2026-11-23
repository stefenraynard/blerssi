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
        self.poll_interval = poll_interval
        
        self._is_running = False
        self._thread: Optional[threading.Thread] = None
        self._processed_commands: Dict[str, float] = {}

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

        # Real Firebase Realtime DB check
        if self.firebase._db_ref:
            try:
                commands_ref = self.firebase._db_ref.child("commands/buzz")
                snapshot = commands_ref.get()
                if isinstance(snapshot, dict):
                    for tag_id, item in snapshot.items():
                        if isinstance(item, dict) and item.get("trigger") is True:
                            cmd_id = f"{tag_id}_{item.get('timestamp', time.time())}"
                            if cmd_id not in self._processed_commands:
                                self._processed_commands[cmd_id] = time.time()
                                duration = int(item.get("duration_ms", 3000))
                                
                                logger.info(f"Firebase Trigger: Buzz tag '{tag_id}' for {duration}ms")
                                cmd = DownlinkCommand(tag_id=tag_id, command="buzz", duration_ms=duration)
                                self.publisher.publish_downlink_command(cmd)
                                
                                # Reset trigger in database
                                commands_ref.child(tag_id).update({"trigger": False, "acknowledged_at": time.time()})
            except Exception as e:
                logger.debug(f"Firebase poll check error: {e}")
