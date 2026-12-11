"""三台工控机的 SMB 凭据必须彼此独立，不能被一套全局配置覆盖。"""
import json
import os
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


class CredentialIsolationTests(unittest.TestCase):
    def _load_config(self, env):
        code = (
            "import config, json; print(json.dumps({"
            "'hik_user': config.CAMERA_HIK_USER,"
            "'hik_password': config.CAMERA_HIK_PASSWORD,"
            "'mech_user': config.CAMERA_MECH_USER,"
            "'mech_password': config.CAMERA_MECH_PASSWORD,"
            "'radar_user': config.RADAR_SMB_USER,"
            "'radar_password': config.RADAR_SMB_PASSWORD,"
            "'legacy_global': hasattr(config, 'CAMERA_SHARE_PASSWORD')"
            "}))"
        )
        result = subprocess.run([sys.executable, "-c", code], cwd=str(ROOT), env=env,
                                capture_output=True, text=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stderr)
        return json.loads(result.stdout.strip().splitlines()[-1])

    def test_three_devices_keep_three_passwords(self):
        env = os.environ.copy()
        env.update({
            "HIK_SMB_PASSWORD": "hik-only",
            "MECH_SMB_PASSWORD": "mech-only",
            "RADAR_SMB_PASSWORD": "radar-only",
            "JUSHEN_HIK_SMB_USER": "hik-user",
            "JUSHEN_MECH_SMB_USER": "mech-user",
            "JUSHEN_RADAR_SMB_USER": "radar-user",
            "JUSHEN_CAMERA_SHARE_USER": "wrong-global-user",
            "JUSHEN_CAMERA_SHARE_PASSWORD": "wrong-global-password",
        })
        values = self._load_config(env)
        self.assertEqual(values["hik_user"], "hik-user")
        self.assertEqual(values["hik_password"], "hik-only")
        self.assertEqual(values["mech_user"], "mech-user")
        self.assertEqual(values["mech_password"], "mech-only")
        self.assertEqual(values["radar_user"], "radar-user")
        self.assertEqual(values["radar_password"], "radar-only")
        self.assertFalse(values["legacy_global"])

    def test_mech_does_not_inherit_hik_password_when_only_hik_is_set(self):
        env = os.environ.copy()
        for name in ("HIK_SMB_PASSWORD", "MECH_SMB_PASSWORD", "RADAR_SMB_PASSWORD",
                     "JUSHEN_CAMERA_SHARE_PASSWORD", "JUSHEN_HIK_PASSWORD",
                     "JUSHEN_MECH_PASSWORD"):
            env.pop(name, None)
        env["HIK_SMB_PASSWORD"] = "hik-only"
        values = self._load_config(env)
        self.assertEqual(values["hik_password"], "hik-only")
        self.assertEqual(values["mech_password"], "123456")
        self.assertNotEqual(values["mech_password"], values["hik_password"])


if __name__ == "__main__":
    unittest.main()
