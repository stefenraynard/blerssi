"""Firebase connectivity self-check for the trilateration deployment.

Verifies that the configured service account can actually authenticate and
write, instead of trusting the startup banner. Run it inside the container::

    docker exec asset-trilateration-service \
        python -m docker_trilateration.tools.firebase_check

It performs a single write/read/delete cycle under ``/__healthcheck`` and
leaves no data behind. Exit codes: ``0`` healthy, ``1`` misconfigured.
"""
from __future__ import annotations

import logging
import os
import sys

try:  # Package import: docker_trilateration.tools.firebase_check
    from ..cloud.firebase_service import FirebaseConfigError, FirebaseService
    from ..config.settings import get_settings
except ImportError:  # Flat deployment: /app/tools/firebase_check.py
    from cloud.firebase_service import FirebaseConfigError, FirebaseService
    from config.settings import get_settings

logger = logging.getLogger("firebase_check")

PROBE_PATH = "__healthcheck"


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(message)s")
    settings = get_settings()

    print("configured database_url :", settings.FIREBASE_DATABASE_URL)
    print("configured project_id   :", settings.FIREBASE_PROJECT_ID)
    print("credential file path    :", settings.FIREBASE_CREDENTIALS_PATH,
          "(exists)" if os.path.isfile(settings.FIREBASE_CREDENTIALS_PATH) else "(missing)")
    for var in ("FIREBASE_CREDENTIALS_B64", "FIREBASE_CREDENTIALS_JSON"):
        value = os.getenv(var, "")
        print(f"env {var:<24}: {'set' if value else 'unset'}", end="")
        if value:
            print(f" ({len(value)} chars)")
        else:
            print()

    # Never allow silent degradation in a health check: any problem must fail.
    try:
        service = FirebaseService(
            credentials_path=settings.FIREBASE_CREDENTIALS_PATH,
            database_url=settings.FIREBASE_DATABASE_URL,
            project_id=settings.FIREBASE_PROJECT_ID,
            mock_mode=False,
            allow_mock_fallback=False,
        )
    except FirebaseConfigError as exc:
        print(f"\nFAIL: {exc}")
        return 1

    print("\ncredential source       :", service.credential_source)
    print("service account         :", service.service_account_email or "n/a")
    if not service.is_live:
        print("\nFAIL: service fell back to MOCK mode unexpectedly")
        return 1

    if service._db_ref is None:
        print("\nFAIL: Realtime Database reference was not created")
        return 1

    try:
        ref = service._db_ref.child(PROBE_PATH)
        ref.set({"ok": True, "source": "firebase_check"})
        written = ref.get()
        ref.delete()
        remaining = service._db_ref.child(PROBE_PATH).get()
    except Exception as exc:
        print(f"\nFAIL: Realtime Database write/read failed: {exc}")
        return 1

    if not written or remaining is not None:
        print(f"\nFAIL: RTDB round trip mismatch (written={written!r}, remaining={remaining!r})")
        return 1
    print("rtdb write/read/delete  : OK")

    if service._firestore_client is None:
        print("firestore               : not available (RTDB only)")
    else:
        try:
            doc = service._firestore_client.collection("__healthcheck").document("probe")
            doc.set({"ok": True})
            fetched = doc.get()
            doc.delete()
            print("firestore write/read    :", "OK" if fetched.exists else "FAILED")
        except Exception as exc:
            # Firestore is optional: the companion app can work against RTDB
            # alone. Surface the reason without dumping the whole gRPC trace.
            first_line = str(exc).strip().splitlines()[0] if str(exc).strip() else type(exc).__name__
            print("firestore write/read    : unavailable (optional) ->", first_line[:160])
            print("                          enable it at "
                  "https://console.developers.google.com/apis/api/firestore.googleapis.com/overview")

    print("\nPASS: Firebase is configured and writable (Realtime Database).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
