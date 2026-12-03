"""Local configuration lifecycle; no ROS environment or devices required."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


REPO = Path(__file__).resolve().parents[2]


class LocalConfigTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='joint config ')
        self.addCleanup(self.temp.cleanup)
        self.repo = Path(self.temp.name) / 'repo with spaces'
        for name in ('scripts/joint_local_config.sh', 'config/panel.env.example',
                     'joint_capture/config/mid360.json', 'joint_capture/config/hik_trigger.yaml'):
            target = self.repo / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(REPO / name, target)
        self.local = self.repo / 'config/local'

    def load(self, **overrides):
        env = {key: value for key, value in os.environ.items()
               if not key.startswith('JOINT_') and key not in ('INSTA360_SDK_DIR', 'MVS_ROOT', 'LIVOX_SDK_ROOT')}
        env.update(overrides)
        result = subprocess.run(
            ['bash', '-ec', 'source "$1/scripts/joint_local_config.sh"; joint_load_local_config "$1"; '
             'python3 -c \'import json,os; print(json.dumps(dict(os.environ)))\'', 'test', str(self.repo)],
            cwd='/', env=env, text=True, capture_output=True, check=True)
        return json.loads(result.stdout)

    def test_first_run_creates_private_copies_and_exports_absolute_paths(self):
        values = self.load()
        for name in ('panel.env', 'mid360.json', 'hik_trigger.yaml'):
            self.assertTrue((self.local / name).is_file())
            self.assertEqual((self.local / name).stat().st_mode & 0o777, 0o600)
        self.assertEqual(self.local.stat().st_mode & 0o777, 0o700)
        self.assertEqual(values['JOINT_HIK_CONFIG'], str(self.local / 'hik_trigger.yaml'))
        self.assertEqual(values['JOINT_LIDAR_CONFIG'], str(self.local / 'mid360.json'))
        self.assertEqual(values['JOINT_LIDAR_INTERFACE'], '')

    def test_repeated_load_preserves_settings_and_explicit_environment_wins(self):
        self.load()
        (self.local / 'panel.env').write_text(
            'JOINT_LIDAR_INTERFACE="test_nic"\nINSTA360_SDK_DIR="/example/sdk with spaces"\n'
            'JOINT_BAG_DIR="/example/captures"\n')
        (self.local / 'hik_trigger.yaml').write_text('SerialNumber: "TEST_ONLY"\n')
        (self.local / 'mid360.json').write_text('{"local": true}\n')
        values = self.load()
        self.assertEqual(values['JOINT_LIDAR_INTERFACE'], 'test_nic')
        self.assertEqual(values['INSTA360_SDK_DIR'], '/example/sdk with spaces')
        self.assertEqual(values['JOINT_BAG_DIR'], '/example/captures')
        values = self.load(JOINT_LIDAR_INTERFACE='override_nic', INSTA360_SDK_DIR='/override/sdk',
                           JOINT_HIK_CONFIG='/override/camera.yaml', JOINT_LIDAR_CONFIG='/override/lidar.json')
        self.assertEqual(values['JOINT_LIDAR_INTERFACE'], 'override_nic')
        self.assertEqual(values['INSTA360_SDK_DIR'], '/override/sdk')
        self.assertEqual(values['JOINT_HIK_CONFIG'], '/override/camera.yaml')
        self.assertEqual(values['JOINT_LIDAR_CONFIG'], '/override/lidar.json')
        self.assertEqual((self.local / 'hik_trigger.yaml').read_text(), 'SerialNumber: "TEST_ONLY"\n')
        self.assertEqual((self.local / 'mid360.json').read_text(), '{"local": true}\n')


if __name__ == '__main__':
    unittest.main()
