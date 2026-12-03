#!/usr/bin/env python3
"""Local HTTP control for an independent ROS 2 bag writer and capture processes."""

import json
import logging
import math
import os
from pathlib import Path
import re
import secrets
import signal
import subprocess
import tempfile
import threading
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from flask import Flask, jsonify, request, send_file
from werkzeug.serving import make_server

PACKAGE = 'joint_capture'
SOURCE = Path(get_package_share_directory(PACKAGE)) / 'config'
BIN = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE
HIK_DRIVER = Path(get_package_prefix('mvs_ros_driver')) / 'lib/mvs_ros_driver/grabImgWithTrigger'
BAGS = Path(os.environ.get('JOINT_BAG_DIR', '~/bags/joint')).expanduser().resolve()
HIK_CONFIG = Path(os.environ.get('JOINT_HIK_CONFIG', str(SOURCE / 'hik_trigger.yaml'))).expanduser()
HIK_SETTINGS = Path(os.environ.get('JOINT_HIK_SETTINGS_PATH',
    str(Path(os.environ.get('XDG_STATE_HOME', Path.home() / '.local/state')) / 'liv_handhold/hik-settings.json'))).expanduser()
LIDAR_CONFIG = Path(os.environ.get('JOINT_LIDAR_CONFIG', str(SOURCE / 'mid360.json'))).expanduser()
INTERFACE = os.environ.get('JOINT_LIDAR_INTERFACE', '')
CONNECTION = os.environ.get('JOINT_LIDAR_CONNECTION', 'handhold-mid360')
BUSY = {'starting', 'opening', 'recording', 'stopping', 'finalizing'}
ACTIVE = {'starting', 'opening', 'recording'}
DEVICE_BITS = {'lidar': 1, 'hik': 2, 'x5': 4}

def selection_mask(devices):
    if (not isinstance(devices, list) or not devices or
            any(not isinstance(d, str) or d not in DEVICE_BITS for d in devices) or
            len(set(devices)) != len(devices)):
        raise ValueError('请至少选择一种录制设备，设备列表不能重复或包含未知设备。')
    return sum(DEVICE_BITS[d] for d in devices)

DEFAULT_CONTROLS = {'profile': 'controlled', 'fps': 30, 'exposure_mode': 'manual',
                    'shutter_denominator': 500, 'iso': 400}

app = Flask(__name__, static_folder='static', static_url_path='/static')
logging.getLogger('werkzeug').setLevel(logging.ERROR)
token = secrets.token_urlsafe(24)


HIK_FIELDS = {
    'ExposureAutoMode': (0, 0, 2),
    'ExposureTime': (5000, 1, 1000000),
    'AutoExposureTimeLower': (100, 1, 1000000),
    'AutoExposureTimeUpper': (20000, 1, 1000000),
    'GainAuto': (2, 0, 2),
    'Gain': (15.0, 0, 25),
    'Gamma': (0.7, 0, 25),
    'image_scale': (0.5, 0.1, 1),
}
HIK_LABELS = {
    'ExposureAutoMode': '曝光模式', 'ExposureTime': '曝光时间',
    'AutoExposureTimeLower': '自动曝光下限', 'AutoExposureTimeUpper': '自动曝光上限',
    'GainAuto': '增益模式', 'Gain': '增益', 'Gamma': 'Gamma',
    'GammaSelector': 'Gamma 模式', 'image_scale': '图像缩放',
}


def hik_field_pattern(name):
    return rf'(?m)^{re.escape(name)}[ \t]*:[ \t]*([^#\r\n]*)(?:#[^\r\n]*)?$'


def hik_defaults(config):
    result = {}
    for name, (default, _, _) in HIK_FIELDS.items():
        raw = re.search(hik_field_pattern(name), config)
        result[name] = type(default)(raw[1].strip()) if raw else default
    return result


def validate_hik(values, defaults, limits=None):
    if not isinstance(values, dict) or not values or set(values) - HIK_FIELDS.keys():
        raise ValueError('海康参数格式无效。')
    limits = limits or {}
    for name, value in values.items():
        default, low, high = HIK_FIELDS[name]
        number_type = (int,) if type(default) is int else (int, float)
        if name in limits:
            low = max(low, limits[name][0])
            high = min(high, limits[name][1])
        if type(value) not in number_type or not low <= value <= high:
            raise ValueError(f'{HIK_LABELS[name]}超出相机支持范围（{low:g}–{high:g}）。')
    config = {**defaults, **values}
    if config['AutoExposureTimeLower'] > config['AutoExposureTimeUpper']:
        raise ValueError('自动曝光下限不能高于上限。')
    return config


def hik_config_text(base, settings):
    for name, value in settings.items():
        line = f'{name}: {value}'
        base, count = re.subn(hik_field_pattern(name), line, base, count=1)
        if not count:
            base += f'\n{line}\n'
    return base


def hik_rejected(requested, report):
    failed = set(report.get('failed', ()))
    values = report.get('values', {})
    for name in ('ExposureAutoMode', 'GainAuto'):
        if requested[name] != 1 and name in values and values[name] != requested[name]:
            failed.add(name)
    numeric = ['Gamma', 'image_scale']
    if requested['ExposureAutoMode'] == 0:
        numeric.append('ExposureTime')
    elif requested['ExposureAutoMode'] == 2:
        numeric.extend(('AutoExposureTimeLower', 'AutoExposureTimeUpper'))
    if requested['GainAuto'] == 0:
        numeric.append('Gain')
    absolute_tolerances = {'ExposureTime': 2.0, 'Gain': 0.1, 'Gamma': 0.01}
    for name in numeric:
        if name in values and not math.isclose(values[name], requested[name], rel_tol=0.005,
                                               abs_tol=absolute_tolerances.get(name, 0.0001)):
            failed.add(name)
    return '、'.join(HIK_LABELS.get(name, name) for name in sorted(failed))


def read_json(path, default=None):
    try:
        return json.loads(path.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return default


def usb_nodes(vendor, product):
    nodes = []
    for device in Path('/sys/bus/usb/devices').iterdir():
        try:
            if (device / 'idVendor').read_text().strip() != vendor or (device / 'idProduct').read_text().strip() != product:
                continue
            bus = int((device / 'busnum').read_text())
            address = int((device / 'devnum').read_text())
            nodes.append(Path(f'/dev/bus/usb/{bus:03d}/{address:03d}'))
        except (OSError, ValueError):
            continue
    return nodes


class Child:
    def __init__(self, runtime, name):
        self.log = runtime / f'{name}.log'
        self.process = None
        self.started = 0
        self.next_start = 0
        self.stopped = None

    def start(self, args):
        with self.log.open('w', encoding='utf-8') as out:
            self.process = subprocess.Popen(args, stdout=out, stderr=subprocess.STDOUT,
                                            cwd=self.log.parent, start_new_session=True)
        self.started = time.monotonic()
        self.stopped = None
        self.next_start = self.started + 4

    def running(self):
        return self.process is not None and self.process.poll() is None

    def can_start(self):
        return not self.running() and time.monotonic() >= self.next_start

    def stop(self):
        if self.running() and self.stopped is None:
            self.process.send_signal(signal.SIGINT)
            self.stopped = time.monotonic()

    def reap(self):
        if self.running() and self.stopped is not None and time.monotonic() - self.stopped > 15:
            os.killpg(self.process.pid, signal.SIGKILL)

    def wait(self):
        if self.process:
            self.process.wait()

    def failure(self):
        if self.process is None or self.running() or self.stopped is not None:
            return ''
        try:
            with self.log.open('rb') as file:
                file.seek(max(0, self.log.stat().st_size - 8192))
                lines = file.read().decode('utf-8', errors='replace').splitlines()
            meaningful = [line.strip() for line in lines if any(term in line for term in
                ('[ERROR]', 'fail', 'Fail', '失败', 'error')) and 'XOpenDisplay' not in line]
            if meaningful:
                return meaningful[-1]
        except OSError:
            pass
        return f'进程退出（{self.process.returncode}）'


class Panel:
    def __init__(self, runtime):
        self.runtime = runtime
        self.children = {name: Child(runtime, name) for name in ('recorder', 'x5', 'hik', 'lidar', 'ethernet')}
        self.lock = threading.RLock()
        self.done = threading.Event()
        self.x5_dir = runtime / 'x5'
        self.x5_dir.mkdir()
        self.x5_session = 0
        self.controls = dict(DEFAULT_CONTROLS)
        self.x5_enabled = True
        self.x5_restart = False
        self.x5_device = None
        self.hik_base = HIK_CONFIG.read_text(encoding='utf-8')
        self.hik_origin = str(HIK_CONFIG.resolve())
        self.hik_controls = hik_defaults(self.hik_base)
        saved = read_json(HIK_SETTINGS, {})
        if isinstance(saved, dict) and saved.get('config') == self.hik_origin:
            try:
                self.hik_controls = validate_hik(saved['controls'], self.hik_controls)
            except (KeyError, ValueError):
                logging.warning('Ignoring invalid saved Hikrobot settings: %s', HIK_SETTINGS)
        self.hik_pending = None
        self.hik_report = {}
        self.hik_feedback = ''
        self.hik_start_count = 0
        self.hik_config_path = runtime / 'hik-runtime.yaml'
        self.hik_report_path = runtime / 'hik-settings.json'
        self.devices = {}
        self.backend = {}
        self.network_error = ''
        self.last_network_check = 0
        self.last_record = self.recover_record()
        self.host_ip = json.loads(LIDAR_CONFIG.read_text(encoding='utf-8'))['MID360']['host_net_info']['point_data_ip']
        self.monitor = threading.Thread(target=self.run, name='capture-supervisor')

    def recover_record(self):
        for directory in sorted((p for p in BAGS.glob('joint_*') if p.is_dir()), key=lambda p: p.stat().st_mtime_ns, reverse=True):
            path = next(directory.glob('*.mcap'), None)
            if path:
                return read_json(directory / 'capture.json') or {
                    'status': 'interrupted', 'path': str(path),
                    'message': '上次录制进程未确认完成，已保留 MCAP 文件。'}
        return {'status': 'idle'}

    def command(self, command):
        path = self.runtime / 'command'
        if path.exists():
            raise ValueError('上一条录制指令正在处理。')
        temp = self.runtime / 'command.http'
        temp.write_text(command.splitlines()[0] + '\n', encoding='utf-8')
        temp.replace(path)

    def backend_status(self):
        return read_json(self.runtime / 'recorder.json', {}) if self.children['recorder'].running() else {}

    def recording(self, backend):
        live = backend.get('recording', {})
        if live.get('status') and live['status'] != 'idle':
            self.last_record = dict(live)
        state = dict(self.last_record)
        if not backend and state.get('status') in BUSY:
            fault = self.children['recorder'].failure()
            state.update(status='interrupted', message=f'录制进程退出，已保留已写数据。{fault}')
            self.last_record = dict(state)
        state['busy'] = state.get('status') in BUSY
        state['can_stop'] = state.get('status') in ACTIVE
        state['root'] = str(BAGS)
        disk = os.statvfs(BAGS)
        state['disk_free'] = disk.f_bavail * disk.f_frsize
        return state

    def x5_state(self):
        return read_json(self.x5_dir / 'state.json', {})

    def check_x5(self, backend):
        child = self.children['x5']
        nodes = usb_nodes('2e1a', '0002')
        node = nodes[0] if len(nodes) == 1 else None
        state = self.x5_state()
        current = child.running()
        if not self.x5_enabled:
            child.stop()
            return 'stopped', 'X5 预览已断开。'
        if len(nodes) > 1:
            child.stop()
            return 'error', '检测到多台 X5，请只连接一台。'
        if node is None:
            child.stop()
            return 'waiting', '未检测到 X5 USB。请连接 X5，并在相机上选择「安卓手机控制」。'
        if not os.access(node, os.R_OK | os.W_OK):
            child.stop()
            return 'permission', f'X5 USB 设备没有读写权限（{node}）。'
        if current and (node != self.x5_device or self.x5_restart):
            child.stop()
        if current and child.stopped is None:
            if state.get('status') == 'streaming' and time.time() - state.get('updated_at', 0) < 3:
                for field, label in [('video_age_ms', '视频'), ('imu_age_ms', 'IMU')]:
                    if not 0 <= state.get(field, -1) < 2000:
                        child.stop()
                        return 'error', f'X5 {label}流已中断。'
                if self.fresh(backend, '/x5/exposure'):
                    return 'streaming', state.get('preview_error', '')
                if time.monotonic() - child.started > 10:
                    child.stop()
                    return 'error', 'X5 曝光回调中断。'
            if state.get('status') == 'error':
                child.stop()
                return 'error', state.get('message', 'X5 采集进程报错。')
            if time.monotonic() - child.started > 30:
                child.stop()
                return 'error', 'X5 SDK 启动超时或设备无数据。'
        if not current and child.can_start() and not self.device_locked(backend, 'x5'):
            for name in ('state.json', 'frame.jpg'):
                (self.x5_dir / name).unlink(missing_ok=True)
            c = self.controls
            child.start([BIN / 'x5_live_ros', self.x5_dir, '2656x1328',
                         '--profile', 'controlled', '--fps', '30', '--exposure', c['exposure_mode'],
                         '--shutter', str(c['shutter_denominator']), '--iso', str(c['iso'])])
            self.x5_session += 1
            self.x5_device = node
            self.x5_restart = False
        if not child.running() and state.get('status') == 'error':
            return 'error', state.get('message', child.failure())
        return 'connecting', '已连接 X5 USB，正在等待视频、IMU 和曝光回调。'

    @staticmethod
    def fresh(state, topic):
        age = state.get('topics', {}).get(topic, {}).get('age_ms', -1)
        return 0 <= age < 2000

    def check_hik(self, backend):
        child = self.children['hik']
        if not usb_nodes('2bdf', '0001'):
            child.stop()
            return 'waiting', '未检测到海康 USB。'
        count = backend.get('topics', {}).get('/left_camera/image', {}).get('count', 0)
        previous_error = child.failure()
        if previous_error and self.hik_pending:
            self.hik_pending = None
            self.hik_feedback = f'应用海康参数失败，正在恢复原设置。{previous_error}'
        if child.can_start() and not self.device_locked(backend, 'hik'):
            self.hik_report_path.unlink(missing_ok=True)
            self.hik_report = {}
            self.hik_start_count = count
            config = self.hik_pending or self.hik_controls
            self.hik_config_path.write_text(hik_config_text(self.hik_base, config), encoding='utf-8')
            child.start([HIK_DRIVER, '--ros-args', '-p', f'config_file:={self.hik_config_path}',
                         '-p', f'settings_status_file:={self.hik_report_path}', '-p', 'publish_capture_status:=true'])
        if child.running() and child.stopped is None:
            if not self.hik_report:
                self.hik_report = read_json(self.hik_report_path, {})
            if self.hik_pending and not self.hik_report and time.monotonic() - child.started > 12:
                self.hik_pending = None
                self.hik_feedback = '等待读回海康参数超时，正在恢复原设置。'
                child.stop()
                return 'connecting', self.hik_feedback
            if self.hik_pending and self.hik_report:
                rejected = hik_rejected(self.hik_pending, self.hik_report)
                if rejected:
                    self.hik_pending = None
                    self.hik_feedback = f'相机未接受 {rejected}，正在恢复原设置。'
                    child.stop()
                    return 'connecting', self.hik_feedback
                self.hik_controls, self.hik_pending = self.hik_pending, None
                self.hik_feedback = '海康参数已应用。'
                try:
                    HIK_SETTINGS.parent.mkdir(parents=True, exist_ok=True)
                    with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=HIK_SETTINGS.parent,
                                                     prefix='.hik-', delete=False) as file:
                        saved_path = Path(file.name)
                        try:
                            json.dump({'config': self.hik_origin, 'controls': self.hik_controls}, file)
                            file.flush()
                            saved_path.replace(HIK_SETTINGS)
                        finally:
                            saved_path.unlink(missing_ok=True)
                except OSError as error:
                    self.hik_feedback = f'海康参数已应用，保存设置失败。{error}'
            if count < self.hik_start_count:
                self.hik_start_count = 0
            if count > self.hik_start_count and self.fresh(backend, '/left_camera/image'):
                if not backend.get('hik_sync'):
                    return 'unsynced', '正在收到硬触发图像，等待图像时间戳与 MID360 匹配。'
                return 'streaming', 'Line0 硬触发，图像时间戳已匹配 MID360。'
        if previous_error:
            return 'error', previous_error
        if self.hik_pending:
            return 'connecting', '正在重连海康并应用参数。'
        return 'connecting', '已检测到海康 USB，等待 Line0 外部触发图像。'


    def ethernet(self):
        if not INTERFACE:
            self.network_error = '请在 config/local/panel.env 中设置 JOINT_LIDAR_INTERFACE（MID360 网卡名）。'
            return self.network_error
        now = time.monotonic()
        if now - self.last_network_check < 2:
            return self.network_error
        self.last_network_check = now
        try:
            carrier = (Path('/sys/class/net') / INTERFACE / 'carrier').read_text().strip() == '1'
        except OSError:
            carrier = False
        if not carrier:
            self.network_error = f'{INTERFACE} 无物理链路，检查 MID360 供电和网线。'
            return self.network_error
        result = subprocess.run(['ip', '-4', '-o', 'addr', 'show', 'dev', INTERFACE],
                                text=True, capture_output=True, timeout=2)
        addresses = [fields[3].split('/')[0] for line in result.stdout.splitlines()
                     if len(fields := line.split()) >= 4 and fields[2] == 'inet']
        self.network_error = ''
        if self.host_ip not in addresses:
            self.network_error = f'{INTERFACE} 尚未配置 MID360 主机地址 {self.host_ip}。'
            child = self.children['ethernet']
            if failure := child.failure():
                self.network_error += ' ' + failure
            if child.can_start():
                child.start(['nmcli', '--wait', '5', 'connection', 'up', CONNECTION, 'ifname', INTERFACE])
                child.next_start = time.monotonic() + 10
        return self.network_error

    def check_lidar(self, backend):
        child = self.children['lidar']
        if problem := self.ethernet():
            child.stop()
            return 'waiting', problem
        if self.fresh(backend, '/livox/lidar') and self.fresh(backend, '/livox/imu'):
            return 'streaming', '正在收到 MID360 点云和 IMU。'
        previous_error = child.failure()
        if child.can_start() and not self.device_locked(backend, 'lidar'):
            child.start(['ros2', 'launch', 'livox_ros_driver2', 'msg_MID360_launch.py',
                         f'user_config_path:={LIDAR_CONFIG}'])
        if previous_error:
            return 'error', previous_error
        return 'connecting', '等待 MID360 点云和 IMU 数据。'

    @staticmethod
    def device_locked(backend, device):
        rec = backend.get('recording', {})
        return rec.get('status') in BUSY and device in rec.get('devices', DEVICE_BITS)

    def run(self):
        while not self.done.is_set():
            try:
                with self.lock:
                    backend = self.backend_status()
                    rec = self.recording(backend)
                    recorder = self.children['recorder']
                    if recorder.can_start():
                        (self.runtime / 'recorder.json').unlink(missing_ok=True)
                        (self.runtime / 'command').unlink(missing_ok=True)
                        recorder.start([BIN / 'joint_recorder', self.runtime, BAGS, SOURCE / 'mcap.yaml'])
                    self.devices = {name: dict(zip(('status', 'message'), check(backend)))
                                    for name, check in [('x5', self.check_x5), ('hik', self.check_hik),
                                                        ('lidar', self.check_lidar)]}
                    if rec['status'] in ACTIVE:
                        for name, device in self.devices.items():
                            if name in rec.get('devices', DEVICE_BITS) and device['status'] in {'waiting', 'permission', 'error', 'stopped'}:
                                if not (self.runtime / 'command').exists():
                                    self.command('abort ' + (device['message'] or f'{name} 数据流中断。'))
                                break
                    for child in self.children.values():
                        if child is not recorder:
                            child.reap()
            except (OSError, ValueError, subprocess.SubprocessError):
                logging.exception('Capture supervisor')
            self.done.wait(0.35)

    def stop(self):
        self.done.set()
        self.monitor.join()
        recorder = self.children['recorder']
        recorder.stop()
        recorder.wait()
        for name, child in self.children.items():
            if name != 'recorder':
                child.stop()
        while any(child.running() for child in self.children.values()):
            for child in self.children.values():
                child.reap()
            time.sleep(0.1)

    def state(self):
        with self.lock:
            backend = self.backend_status()
            recording = self.recording(backend)
            state = self.x5_state()
            state.update(self.devices.get('x5', {'status': 'connecting', 'message': ''}))
            return dict(state, joint=True, command_pending=(self.runtime / 'command').exists(), devices=self.devices, joint_capture=backend, recording=recording,
                        session_id=self.x5_session, resolution='2656x1328', controls=self.controls,
                        hik_controls={'requested': self.hik_pending or self.hik_controls,
                                      'applying': self.hik_pending is not None,
                                      'actual': self.hik_report.get('values', {}),
                                      'limits': self.hik_report.get('limits', {}),
                                      'failed': self.hik_report.get('failed', []),
                                      'message': self.hik_feedback})

    def control(self, data):
        with self.lock:
            state = self.state()
            backend = state['joint_capture']
            recording = state['recording']
            action = data.get('action')
            if action == 'record_start':
                if recording['busy'] or (self.runtime / 'command').exists():
                    raise ValueError('录制或保存正在进行。')
                devices = data.get('devices', list(DEVICE_BITS))
                mask = selection_mask(devices)
                problem = backend.get('selections', {}).get(str(mask), '等待录制进程就绪。')
                if problem:
                    raise ValueError(problem)
                for name in devices:
                    allowed = {'streaming', 'unsynced'} if name == 'hik' and 'lidar' not in devices else {'streaming'}
                    device = state.get('devices', {}).get(name, {})
                    if device.get('status') not in allowed:
                        raise ValueError(device.get('message') or f'{name} 尚未就绪。')
                if 'hik' in devices and self.hik_pending:
                    raise ValueError('海康正在应用参数。')
                if 'x5' in devices and self.controls['exposure_mode'] == 'manual' and not state.get('exposure_verified'):
                    raise ValueError('等待 X5 实际快门曝光回调核验。')
                self.command(f'start {mask}')
            elif action == 'record_stop':
                if not recording['can_stop']:
                    raise ValueError('当前没有可停止的录制。')
                self.command('stop')
            elif action == 'hik_configure':
                if recording['busy'] or (self.runtime / 'command').exists():
                    raise ValueError('录制与保存期间锁定海康采集参数。')
                if self.hik_pending:
                    raise ValueError('海康正在应用上一组参数。')
                self.hik_pending = validate_hik(data.get('hik_controls'), self.hik_controls,
                                                self.hik_report.get('limits'))
                self.hik_feedback = ''
                self.devices['hik'] = {'status': 'connecting', 'message': '正在重连海康并应用参数。'}
                self.children['hik'].stop()
            elif action in ('start', 'stop', 'configure'):
                if recording['busy'] or (self.runtime / 'command').exists():
                    raise ValueError('录制与保存期间锁定 X5 采集参数。')
                if action == 'stop':
                    self.x5_enabled = False
                    self.children['x5'].stop()
                    return
                values = data.get('controls', {})
                if not isinstance(values, dict) or set(values) - set(DEFAULT_CONTROLS):
                    raise ValueError('X5 曝光参数格式无效。')
                controls = {**self.controls, **values}
                if data.get('resolution', '2656x1328') != '2656x1328' or controls['profile'] != 'controlled' or controls['fps'] != 30:
                    raise ValueError('联录固定使用 2656 × 1328 可控曝光模式，约 30 fps。')
                if (controls['exposure_mode'] not in ('auto', 'manual') or
                        type(controls['shutter_denominator']) is not int or
                        controls['shutter_denominator'] not in (60, 100, 120, 200, 240, 500, 1000) or
                        type(controls['iso']) is not int or controls['iso'] not in (100, 400, 800, 1600)):
                    raise ValueError('X5 曝光参数超出支持档位。')
                self.controls = controls
                self.x5_restart = True
                if action == 'start':
                    self.x5_enabled = True
                if self.x5_enabled:
                    self.devices['x5'] = {'status': 'connecting', 'message': '正在应用 X5 曝光参数。'}
            else:
                raise ValueError('未知操作。')


@app.after_request
def headers(response):
    response.headers['Cache-Control'] = 'no-store'
    response.headers['X-Content-Type-Options'] = 'nosniff'
    response.headers['Referrer-Policy'] = 'same-origin'
    return response


@app.get('/')
def index():
    return send_file(Path(__file__).parent / 'static/joint.html')


@app.get('/api/config')
def config():
    return jsonify(token=token, joint=True)


@app.get('/api/state')
def state():
    return jsonify(panel.state())


@app.get('/api/frame')
@app.get('/api/hik-frame')
def frame():
    current = panel.state()
    if request.path == '/api/hik-frame':
        path = panel.runtime / 'hik.jpg'
        ready = current.get('devices', {}).get('hik', {}).get('status') in ('streaming', 'unsynced')
    else:
        path = panel.x5_dir / 'frame.jpg'
        ready = current['status'] == 'streaming'
    if ready:
        try:
            return send_file(path.open('rb'), mimetype='image/jpeg', conditional=False, etag=False)
        except FileNotFoundError:
            pass
    return 'Waiting for frame', 404


@app.get('/api/lidar-preview')
def lidar_preview():
    if not panel.fresh(panel.backend_status(), '/livox/lidar'):
        return 'Waiting for LiDAR', 404
    try:
        cloud = (panel.runtime / 'lidar-preview.bin').open('rb')
    except FileNotFoundError:
        return 'Waiting for point preview', 404
    age = time.time() - os.fstat(cloud.fileno()).st_mtime
    if age > 2:
        cloud.close()
        return 'Waiting for a current point preview', 404
    return send_file(cloud, mimetype='application/octet-stream', conditional=False, etag=False)


@app.post('/api/control')
def control():
    if not secrets.compare_digest(request.headers.get('X-Panel-Token', ''), token):
        return jsonify(error='Invalid control token'), 403
    data = request.get_json(silent=True)
    if not isinstance(data, dict):
        return jsonify(error='Expected a JSON object'), 400
    try:
        panel.control(data)
    except ValueError as error:
        return jsonify(error=str(error)), 409
    except OSError as error:
        return jsonify(error=str(error)), 500
    return jsonify(ok=True)


def interrupted(*_):
    raise SystemExit(0)


if __name__ == '__main__':
    BAGS.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='joint-capture-', dir='/dev/shm') as directory:
        port = int(os.environ.get('JOINT_PANEL_PORT', '8765'))
        with make_server('127.0.0.1', port, app, threaded=True) as server:
            panel = Panel(Path(directory))
            signal.signal(signal.SIGINT, interrupted)
            signal.signal(signal.SIGTERM, interrupted)
            panel.monitor.start()
            try:
                print(f'Joint recording panel: http://127.0.0.1:{server.server_port}', flush=True)
                server.serve_forever()
            finally:
                signal.signal(signal.SIGINT, signal.SIG_IGN)
                signal.signal(signal.SIGTERM, signal.SIG_IGN)
                panel.stop()
