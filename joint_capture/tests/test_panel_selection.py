"""Run with the panel Python environment after sourcing the ROS workspace."""
import importlib.util
from pathlib import Path
import tempfile
import threading
import unittest

spec = importlib.util.spec_from_file_location('joint_server', Path(__file__).parents[1] / 'panel/joint_server.py')
server = importlib.util.module_from_spec(spec)
spec.loader.exec_module(server)


class SelectionTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.panel = server.Panel.__new__(server.Panel)
        self.panel.lock = threading.RLock()
        self.panel.runtime = Path(self.temp.name)
        self.panel.controls = {'exposure_mode': 'manual'}
        self.panel.hik_pending = None
        self.current = {'joint_capture': {'selections': {str(i): '' for i in range(1, 8)}},
                        'recording': {'busy': False}, 'exposure_verified': True,
                        'devices': {name: {'status': 'streaming'} for name in server.DEVICE_BITS}}
        self.panel.state = lambda: self.current

    def test_all_seven_combinations_allow_absent_unselected_devices(self):
        for mask in range(1, 8):
            chosen = [name for name, bit in server.DEVICE_BITS.items() if mask & bit]
            self.current['devices'] = {name: {'status': 'streaming' if name in chosen else 'waiting'}
                                       for name in server.DEVICE_BITS}
            self.current['exposure_verified'] = 'x5' in chosen
            self.panel.control({'action': 'record_start', 'devices': chosen})
            command = self.panel.runtime / 'command'
            self.assertEqual(command.read_text().strip(), f'start {mask}')
            command.unlink()

    def test_invalid_and_empty_selection(self):
        for selection in ([], ['unknown'], ['x5', 'x5'], 'x5', [False], [None], [['x5']]):
            with self.assertRaises(ValueError):
                self.panel.control({'action': 'record_start', 'devices': selection})

    def test_missing_selected_stream_and_unsynced_pair(self):
        self.current['joint_capture']['selections']['3'] = '同步未就绪'
        with self.assertRaisesRegex(ValueError, '同步'):
            self.panel.control({'action': 'record_start', 'devices': ['lidar', 'hik']})
        self.current['devices']['hik']['status'] = 'unsynced'
        self.panel.control({'action': 'record_start', 'devices': ['hik']})

    def test_exposure_only_blocks_selected_x5(self):
        self.current['exposure_verified'] = False
        with self.assertRaisesRegex(ValueError, '曝光'):
            self.panel.control({'action': 'record_start', 'devices': ['x5']})
        self.panel.control({'action': 'record_start', 'devices': ['lidar']})

    def test_busy_and_pending_command_reject_changes(self):
        self.current['recording']['busy'] = True
        with self.assertRaises(ValueError):
            self.panel.control({'action': 'record_start', 'devices': ['lidar']})
        self.current['recording']['busy'] = False
        (self.panel.runtime / 'command').write_text('start 1')
        with self.assertRaises(ValueError):
            self.panel.control({'action': 'record_start', 'devices': ['x5']})
        self.assertEqual((self.panel.runtime / 'command').read_text(), 'start 1')

    def test_unselected_devices_can_connect_during_recording(self):
        state = {'recording': {'status': 'recording', 'devices': ['lidar']}}
        self.assertTrue(server.Panel.device_locked(state, 'lidar'))
        self.assertFalse(server.Panel.device_locked(state, 'x5'))
        self.assertFalse(server.Panel.device_locked(state, 'hik'))

    def test_recover_uses_mtime_for_both_filename_formats(self):
        import os
        previous = server.BAGS
        self.addCleanup(setattr, server, 'BAGS', previous)
        server.BAGS = self.panel.runtime
        for name, timestamp in [('joint_9999999999999999999', 1000), ('joint_2026-12-03_11-22-33_000', 2000)]:
            directory = server.BAGS / name
            directory.mkdir()
            (directory / 'data.mcap').write_bytes(b'old')
            os.utime(directory, (timestamp, timestamp))
        self.assertIn('2026-12-03', self.panel.recover_record()['path'])


if __name__ == '__main__':
    unittest.main()
