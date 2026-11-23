"""Google Firebase Realtime Database & Firestore Integration."""
import base64
import json
import logging
import os
import time
from pathlib import Path
from typing import Dict, Any, Optional, Tuple

try:
    from ..models.schemas import FilteredPositionResult
except ImportError:  # Flat deployment (e.g. /app/cloud/firebase_service.py).
    from models.schemas import FilteredPositionResult

logger = logging.getLogger("firebase_service")

# Try importing firebase-admin
try:
    import firebase_admin
    from firebase_admin import credentials, db, firestore
    FIREBASE_ADMIN_AVAILABLE = True
except ImportError:
    FIREBASE_ADMIN_AVAILABLE = False


class FirebaseConfigError(RuntimeError):
    """Raised when live Firebase is requested but the credentials are unusable.

    Failing fast is deliberate: silently continuing in mock mode hides
    configuration errors and makes a dead cloud link look healthy.
    """


class FirebaseService:
    """Manages cloud synchronization to Google Firebase Realtime Database and Firestore.

    Credentials are resolved in this order (first usable source wins):

    1. ``FIREBASE_CREDENTIALS_B64`` — base64 of the service-account JSON.
    2. ``FIREBASE_CREDENTIALS_JSON`` — the raw JSON text.
    3. ``FIREBASE_CREDENTIALS_PATH`` — path to a service-account JSON file.
    4. Application Default Credentials, but only when ``FIREBASE_USE_ADC=true``.

    The env-var forms exist because bind-mounting a single file into a Docker
    container on Windows can silently produce a directory (Docker Desktop
    caches the previous node type). The env form has no filesystem dependency.

    Mock/offline mode is only used when ``mock_mode=True`` was requested or
    ``allow_mock_fallback=True``. Otherwise a misconfiguration raises
    :class:`FirebaseConfigError`.
    """

    def __init__(
        self,
        credentials_path: str = "serviceAccountKey.json",
        database_url: Optional[str] = None,
        project_id: Optional[str] = None,
        mock_mode: bool = False,
        allow_mock_fallback: bool = False,
    ):
        self.credentials_path = credentials_path
        self.database_url = database_url
        self.project_id = project_id
        self.mock_mode = mock_mode
        self.allow_mock_fallback = allow_mock_fallback
        self.init_error: Optional[str] = None
        self.credential_source: Optional[str] = None
        self.service_account_email: Optional[str] = None
        self.firestore_error: Optional[str] = None
        self._app: Optional[Any] = None
        self._db_ref: Optional[Any] = None
        self._firestore_client: Optional[Any] = None

        # Local mock database state storage
        self.mock_db: Dict[str, Any] = {
            "tags": {},
            "history": {},
            "commands": {},
        }

        self._initialize()

    @property
    def is_live(self) -> bool:
        """True only when the Admin SDK is initialized and pushing to Firebase."""
        return not self.mock_mode

    def _load_credential_dict(self) -> Tuple[Optional[Dict[str, Any]], str]:
        """Return ``(service_account_dict, source)`` or ``(None, "none")``.

        Raises:
            FirebaseConfigError: a source is configured but cannot be parsed.
        """
        b64 = os.getenv("FIREBASE_CREDENTIALS_B64", "").strip()
        if b64:
            try:
                # Accept wrapped base64 (newlines/whitespace are not significant).
                compact = "".join(b64.split())
                decoded = base64.b64decode(compact, validate=True).decode("utf-8")
                return json.loads(decoded), "env:FIREBASE_CREDENTIALS_B64"
            except Exception as e:
                raise FirebaseConfigError(
                    "FIREBASE_CREDENTIALS_B64 is set but does not decode to "
                    f"service-account JSON: {e}"
                ) from e

        raw = os.getenv("FIREBASE_CREDENTIALS_JSON", "").strip()
        if raw:
            try:
                return json.loads(raw), "env:FIREBASE_CREDENTIALS_JSON"
            except Exception as e:
                raise FirebaseConfigError(
                    f"FIREBASE_CREDENTIALS_JSON is not valid JSON: {e}"
                ) from e

        cred_path = Path(self.credentials_path)
        if cred_path.is_file():
            try:
                return json.loads(cred_path.read_text(encoding="utf-8")), f"file:{cred_path}"
            except Exception as e:
                raise FirebaseConfigError(
                    f"Credential file '{cred_path}' is not valid JSON: {e}"
                ) from e

        return None, "none"

    def _fail(self, message: str):
        """Handle an unusable live configuration."""
        self.init_error = message
        if self.allow_mock_fallback:
            logger.error(
                "Firebase configuration problem: %s. "
                "FIREBASE_ALLOW_MOCK_FALLBACK=true, continuing in MOCK mode "
                "(positions will NOT reach the cloud).",
                message,
            )
            self.mock_mode = True
            return
        logger.critical(
            "Firebase configuration problem: %s. Refusing to run and silently "
            "drop cloud updates. Set FIREBASE_MOCK_MODE=true to run offline "
            "intentionally, or FIREBASE_ALLOW_MOCK_FALLBACK=true to degrade "
            "without exiting.",
            message,
        )
        raise FirebaseConfigError(message)

    def _initialize(self):
        """Initialize Firebase App or activate Mock Mode."""
        if self.mock_mode:
            logger.warning(
                "Firebase MOCK/OFFLINE mode requested: positions are logged "
                "locally and NOT uploaded."
            )
            return

        if not FIREBASE_ADMIN_AVAILABLE:
            self._fail("the firebase-admin package is not installed")
            return

        try:
            cert_dict, source = self._load_credential_dict()
        except FirebaseConfigError as e:
            self._fail(str(e))
            return

        use_adc = os.getenv("FIREBASE_USE_ADC", "").lower() in ("true", "1", "yes")
        if cert_dict is None and not use_adc:
            self._fail(
                "no Firebase credentials found. Set FIREBASE_CREDENTIALS_B64 "
                "(preferred), FIREBASE_CREDENTIALS_JSON, "
                "FIREBASE_CREDENTIALS_PATH, or FIREBASE_USE_ADC=true"
            )
            return

        if not self.database_url:
            self._fail(
                "FIREBASE_DATABASE_URL is empty; the Realtime Database URL is "
                "required in live mode"
            )
            return

        try:
            if cert_dict is None:
                cred = credentials.ApplicationDefault()
                self.credential_source = "application-default"
            else:
                cred = credentials.Certificate(cert_dict)
                self.credential_source = source
                self.service_account_email = getattr(cred, "service_account_email", None)

            options = {}
            if self.database_url:
                options["databaseURL"] = self.database_url
            if self.project_id:
                options["projectId"] = self.project_id

            if not firebase_admin._apps:
                self._app = firebase_admin.initialize_app(cred, options)
            else:
                self._app = firebase_admin.get_app()

            if self.database_url:
                self._db_ref = db.reference()
                logger.info("Connected to Firebase Realtime Database at %s", self.database_url)

            try:
                self._firestore_client = firestore.client()
                logger.info(
                    "Firestore client created (mirroring is verified on the first write)."
                )
            except Exception as e:
                logger.debug("Firestore initialization skipped: %s", e)

            logger.info(
                "Firebase Cloud Service initialized (project=%s, credentials=%s, account=%s)",
                cred.project_id,
                self.credential_source,
                self.service_account_email or "n/a",
            )
            self.mock_mode = False
        except Exception as e:
            self._fail(f"Firebase Admin SDK initialization failed: {e}")

    def push_position(self, pos: FilteredPositionResult) -> bool:
        """Push tag location update to Firebase Realtime Database and Firestore history.
        
        Payload matches requirements:
            {tag_id, x, y, confidence, residuals, raw_rssi, filtered_rssi, last_updated}
        """
        payload = pos.to_firebase_payload()

        if self.mock_mode:
            # Store in local mock state
            self.mock_db["tags"][pos.tag_id] = payload
            if pos.tag_id not in self.mock_db["history"]:
                self.mock_db["history"][pos.tag_id] = []
            self.mock_db["history"][pos.tag_id].append({
                "x": payload["x"],
                "y": payload["y"],
                "timestamp": payload["last_updated"],
            })
            # Keep history trimmed
            if len(self.mock_db["history"][pos.tag_id]) > 100:
                self.mock_db["history"][pos.tag_id].pop(0)

            logger.info(
                f"[Firebase Mock Sync] Tag '{pos.tag_id}' -> "
                f"pos=({payload['x']}, {payload['y']}) "
                f"conf={payload['confidence']} "
                f"res_rmse={payload['rmse_residual']}m"
            )
            return True

        # Real Firebase Sync
        success = True

        # 1. Realtime Database: /tags/{tag_id}/location
        if self._db_ref:
            try:
                tag_node = self._db_ref.child(f"tags/{pos.tag_id}/location")
                tag_node.set(payload)
            except Exception as e:
                logger.error("Error publishing to Realtime Database: %s", e)
                success = False

        # 2. Firestore document: tags/{tag_id} plus a history subcollection.
        # Firestore is optional (the companion app may only use RTDB), so a
        # failure disables mirroring for the rest of the run instead of
        # spamming an error on every position update.
        if self._firestore_client:
            try:
                doc_ref = self._firestore_client.collection("tags").document(pos.tag_id)
                doc_ref.set(payload, merge=True)

                history_ref = doc_ref.collection("history").document(str(int(pos.last_updated * 1000)))
                history_ref.set({
                    "x": payload["x"],
                    "y": payload["y"],
                    "confidence": payload["confidence"],
                    "timestamp": pos.last_updated,
                })
            except Exception as e:
                detail = str(e).strip().splitlines()[0] if str(e).strip() else type(e).__name__
                logger.warning(
                    "Firestore mirroring disabled after write failure: %s. "
                    "Realtime Database updates are unaffected.",
                    detail[:300],
                )
                self._firestore_client = None
                self.firestore_error = str(e)

        if success:
            logger.debug("Pushed position to Firebase for tag %s", pos.tag_id)

        return success

    def get_tag_position(self, tag_id: str) -> Optional[Dict[str, Any]]:
        """Retrieve latest known position for a tag."""
        if self.mock_mode:
            return self.mock_db["tags"].get(tag_id)

        try:
            if self._db_ref:
                return self._db_ref.child(f"tags/{tag_id}/location").get()
            elif self._firestore_client:
                doc = self._firestore_client.collection("tags").document(tag_id).get()
                return doc.to_dict() if doc.exists else None
        except Exception as e:
            logger.error(f"Error reading tag position from Firebase: {e}")
        return None
