"""Service entrypoint for Docker Trilateration & Cloud Pipeline.

Preferred invocation (works both locally and in Docker)::

    python -m docker_trilateration.main

Running this file directly is also supported for convenience.
"""
import logging
import signal
import sys
import time
from pathlib import Path

if __package__:
    # `python -m docker_trilateration.main` (Docker entrypoint).
    from .config.settings import get_settings
    from .pipeline import TrilaterationPipeline
    from .cloud.firebase_service import FirebaseConfigError
else:
    # Executed as a plain script. Support both layouts:
    #   repo checkout: python docker_trilateration/main.py
    #   flat image:    python /app/main.py
    sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
    try:
        from docker_trilateration.config.settings import get_settings
        from docker_trilateration.pipeline import TrilaterationPipeline
        from docker_trilateration.cloud.firebase_service import FirebaseConfigError
    except ImportError:
        from config.settings import get_settings
        from pipeline import TrilaterationPipeline
        from cloud.firebase_service import FirebaseConfigError


def setup_logging(debug: bool = False):
    """Initialize structured console logging."""
    level = logging.DEBUG if debug else logging.INFO
    log_format = "%(asctime)s [%(levelname)s] [%(name)s] %(message)s"
    logging.basicConfig(
        level=level,
        format=log_format,
        datefmt="%Y-%m-%d %H:%M:%S",
        handlers=[logging.StreamHandler(sys.stdout)],
    )
    # google-api/urllib3 emit a DEBUG line per HTTP request, which drowns out
    # the pipeline logs when DEBUG=true.
    logging.getLogger("urllib3").setLevel(logging.WARNING)
    logging.getLogger("google").setLevel(logging.WARNING)


def main():
    settings = get_settings()
    setup_logging(debug=settings.DEBUG)

    logger = logging.getLogger("main")
    logger.info("=" * 65)
    logger.info("   BLE RSSI TRILATERATION & CLOUD PIPELINE SERVICE")
    logger.info("=" * 65)
    logger.info(f"MQTT Broker: {settings.MQTT_BROKER_HOST}:{settings.MQTT_BROKER_PORT}")
    logger.info(f"Trilateration Solver: {settings.TRILATERATION_SOLVER} (Huber delta={settings.TRILATERATION_HUBER_DELTA})")
    logger.info(f"Configured Anchors: {list(settings.ANCHORS.keys())}")
    for aid, cfg in settings.ANCHORS.items():
        logger.info(f"   -> {aid}: pos=({cfg.x}, {cfg.y}) ref_1m={cfg.ref_rssi_1m}dBm n={cfg.path_loss_n}")
    logger.info("=" * 65)

    try:
        pipeline = TrilaterationPipeline(settings=settings)
    except FirebaseConfigError as e:
        logger.critical("Startup aborted: Firebase is misconfigured (%s)", e)
        sys.exit(2)

    if pipeline.firebase.is_live:
        logger.info(
            "Firebase Mode: LIVE CLOUD (project=%s, db=%s, credentials=%s)",
            settings.FIREBASE_PROJECT_ID or "from key",
            settings.FIREBASE_DATABASE_URL,
            pipeline.firebase.credential_source,
        )
    else:
        logger.warning(
            "Firebase Mode: MOCK/OFFLINE - positions are only logged locally, "
            "nothing is uploaded to the cloud."
        )

    # Signal handlers for Docker graceful termination
    def handle_exit(signum, frame):
        logger.info(f"Received shutdown signal ({signum}). Terminating gracefully...")
        pipeline.stop()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_exit)
    signal.signal(signal.SIGTERM, handle_exit)

    pipeline.start()

    # Main thread keepalive loop
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        logger.info("Keyboard interrupt received.")
    finally:
        pipeline.stop()
        logger.info("Service shutdown complete.")


if __name__ == "__main__":
    main()
