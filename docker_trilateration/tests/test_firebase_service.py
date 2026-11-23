"""Unit tests for Firebase credential resolution and fail-loud behaviour."""
import base64
import json
import os
import unittest
from unittest.mock import patch

from docker_trilateration.cloud.firebase_service import (
    FirebaseConfigError,
    FirebaseService,
)


def _b64(payload: dict) -> str:
    return base64.b64encode(json.dumps(payload).encode("utf-8")).decode("ascii")


class TestFirebaseCredentialResolution(unittest.TestCase):

    def setUp(self):
        self._env_patch = patch.dict(os.environ, {}, clear=False)
        self._env_patch.start()
        for key in (
            "FIREBASE_CREDENTIALS_B64",
            "FIREBASE_CREDENTIALS_JSON",
            "FIREBASE_USE_ADC",
            "FIREBASE_ALLOW_MOCK_FALLBACK",
        ):
            os.environ.pop(key, None)

    def tearDown(self):
        self._env_patch.stop()

    def _service(self, **kwargs) -> FirebaseService:
        # mock_mode keeps _initialize() out of the way; resolution is tested directly.
        return FirebaseService(mock_mode=True, **kwargs)

    def test_base64_credentials_are_decoded(self):
        payload = {"type": "service_account", "project_id": "demo"}
        os.environ["FIREBASE_CREDENTIALS_B64"] = _b64(payload)

        cert, source = self._service()._load_credential_dict()

        self.assertEqual(cert, payload)
        self.assertEqual(source, "env:FIREBASE_CREDENTIALS_B64")

    def test_base64_with_wrapping_whitespace_is_accepted(self):
        payload = {"type": "service_account", "project_id": "demo"}
        encoded = _b64(payload)
        os.environ["FIREBASE_CREDENTIALS_B64"] = f"  {encoded[:20]}\n{encoded[20:]}  "

        cert, _ = self._service()._load_credential_dict()

        self.assertEqual(cert, payload)

    def test_raw_json_credentials_are_accepted(self):
        payload = {"type": "service_account", "project_id": "demo"}
        os.environ["FIREBASE_CREDENTIALS_JSON"] = json.dumps(payload)

        cert, source = self._service()._load_credential_dict()

        self.assertEqual(cert, payload)
        self.assertEqual(source, "env:FIREBASE_CREDENTIALS_JSON")

    def test_credentials_file_is_accepted(self):
        payload = {"type": "service_account", "project_id": "demo"}
        path = os.path.join(os.environ.get("TEMP", "."), "test-firebase-key.json")
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(payload, fh)
        try:
            cert, source = self._service(credentials_path=path)._load_credential_dict()
            self.assertEqual(cert, payload)
            self.assertTrue(source.startswith("file:"))
        finally:
            os.remove(path)

    def test_invalid_base64_raises(self):
        os.environ["FIREBASE_CREDENTIALS_B64"] = "not-base64!!"

        with self.assertRaises(FirebaseConfigError):
            self._service()._load_credential_dict()

    def test_no_source_returns_none(self):
        cert, source = self._service(credentials_path="does-not-exist.json")._load_credential_dict()
        self.assertIsNone(cert)
        self.assertEqual(source, "none")

    def test_live_mode_without_credentials_fails_loudly(self):
        """Live mode must never silently degrade to mock when unconfigured."""
        with self.assertRaises(FirebaseConfigError):
            FirebaseService(
                credentials_path="does-not-exist.json",
                database_url="https://example.firebasedatabase.app/",
                mock_mode=False,
                allow_mock_fallback=False,
            )

    def test_explicit_mock_mode_does_not_raise(self):
        service = FirebaseService(mock_mode=True)
        self.assertFalse(service.is_live)
        self.assertIsNone(service.init_error)


if __name__ == "__main__":
    unittest.main()
