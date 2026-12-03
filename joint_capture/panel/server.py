#!/usr/bin/env python3
"""Loopback-only X5 preview and durable, explicitly started recording."""
import csv
from dataclasses import dataclass
from datetime import datetime
import json
import logging
import os
from pathlib import Path
import platform
import secrets
import signal
import statistics
import shutil
import subprocess
import tempfile
import threading
import time
from zoneinfo import ZoneInfo

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from flask import Flask, jsonify, request, send_file
from werkzeug.serving import make_server

PACKAGE = 'joint_capture'
BIN = Path(get_package_prefix(PACKAGE)) / 'lib' / PACKAGE
PANEL_SHARE = Path(get_package_share_directory(PACKAGE)) / 'panel'
RECORDINGS = Path(os.environ.get('X5_RECORDINGS_DIR', '~/bags/x5')).expanduser().resolve()
RECORDINGS.mkdir(parents=True, exist_ok=True)
app = Flask(__name__, static_folder=str(PANEL_SHARE / 'static'), static_url_path='/static')
logging.getLogger('werkzeug').setLevel(logging.ERROR)
TOKEN = secrets.token_urlsafe(24)
LOCK = threading.RLock()
runtime_root = tempfile.TemporaryDirectory(prefix='x5-panel-', dir='/dev/shm' if Path('/dev/shm').exists() else None)
bridge = finalizer = None
session_id = 0
connection = ('waiting', '')
auto_connect = True
restart_requested = False
has_previewed = False
retry_at = 0
shutdown_requested = threading.Event()
USB_DEVICES = Path('/sys/bus/usb/devices')
USB_NODES = Path('/dev/bus/usb')
POLL_INTERVAL = 0.5
RETRY_INTERVAL = 3
START_TIMEOUT = 25
PREVIEW_TIMEOUT = 5
last_resolution = '2656x1328'
last_controls = {'profile': 'controlled', 'fps': 30, 'exposure_mode': 'manual', 'shutter_denominator': 500, 'iso': 400}
CAPABILITIES = {
    'tested_firmware': 'v1.10.7', 'tested_sdk': '2.1.1.1', 'tested_date': '2026-11-19',
    'fps': [30], 'shutters': [60, 100, 120, 200, 240, 500, 1000], 'iso': [100, 400, 800, 1600],
    'profiles': [
        {'resolution': '1920x960', 'profile': 'live', 'label': '1920 × 960 · 自动曝光实时流'},
        {'resolution': '3840x1920', 'profile': 'live', 'label': '3840 × 1920 · 自动曝光实时流'},
        {'resolution': '2656x1328', 'profile': 'controlled', 'label': '2656 × 1328 · 可控曝光预览'},
    ],
    'fps_note': 'USB 预览实测约 29.97 fps。普通视频模式设置 24/25/50/60 fps 后，USB 预览仍约 30 fps。',
}
recording = {'status': 'idle'}
BUSY = {'starting', 'recording', 'stopping', 'finalizing'}
ACTIVE = {'starting', 'recording'}
recording_interruption = ''


@dataclass(frozen=True)
class Bridge:
    process: subprocess.Popen
    directory: Path
    device: Path
    session_id: int
    started_at: float


def read_json(path, default=None):
    try:
        return json.loads(path.read_text())
    except (OSError, ValueError):
        return {} if default is None else default


def atomic_json(path, value):
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('w') as f:
        json.dump(value, f, ensure_ascii=False, indent=2)
        f.flush()
        os.fsync(f.fileno())
    temporary.replace(path)
    fd = os.open(path.parent, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def capture_interrupted(capture):
    reason = capture.get('stop_reason')
    return capture.get('status') == 'interrupted' or (
        reason in ('camera_error', 'camera_shutdown') and capture.get('message') == f'录制被中断：{reason}')


# Recover the last session's status without treating an interrupted recording as complete.
last = read_json(RECORDINGS / '.last_session.json')
if last.get('name') and Path(last['name']).name == last['name']:
    previous = RECORDINGS / last['name']
    metadata = read_json(previous / 'metadata.json')
    if metadata:
        recording = {'status': metadata.get('status', 'interrupted'), 'path': str(previous), 'message': metadata.get('message', '')}
        capture = read_json(previous / 'capture.json')
        if recording['status'] in BUSY or (recording['status'] == 'error' and capture_interrupted(capture)):
            recording.update(status='interrupted', message='上次录制未正常完成，已保留原始文件；可用索引工具检查恢复。')
            metadata.update(status=recording['status'], message=recording['message'], capture=capture)
            try:
                atomic_json(previous / 'metadata.json', metadata)
            except OSError:
                logging.exception('Could not update metadata for the previous recording')


def stop_camera():
    global bridge
    if bridge is None:
        return
    process = bridge.process
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=3)
    shutil.rmtree(bridge.directory, ignore_errors=True)
    bridge = None


def find_usb_camera():
    nodes = []
    for device in USB_DEVICES.glob('*'):
        try:
            if (device / 'idVendor').read_text().strip() != '2e1a':
                continue
            if (device / 'idProduct').read_text().strip() != '0002':
                continue
            bus = int((device / 'busnum').read_text())
            address = int((device / 'devnum').read_text())
            nodes.append(USB_NODES / f'{bus:03d}' / f'{address:03d}')
        except (OSError, ValueError):
            continue  # A sysfs device can disappear during enumeration.
    if not nodes:
        return None, ('disconnected', '相机已断开，重新插入后会自动恢复预览。') if has_previewed else (
            'waiting', '请连接 X5 并在相机上选择「安卓手机控制」。')
    if len(nodes) != 1:
        return None, ('error', '检测到多台 X5，请只连接一台。')
    node = nodes[0]
    if not node.exists():
        return None, ('connecting', '已检测到 X5，正在等待 USB 设备节点。')
    if not os.access(node, os.R_OK | os.W_OK):
        return None, ('permission', f'已检测到 X5，但没有 USB 读写权限（{node}）。请按 README 配置 udev 规则。')
    return node, None


def validated_controls(data):
    resolution = data.get('resolution', last_resolution)
    profile = next((p for p in CAPABILITIES['profiles'] if p['resolution'] == resolution), None)
    if not profile:
        raise ValueError('未经验证的图像模式。')
    values = dict(last_controls)
    supplied = data.get('controls', {})
    if not isinstance(supplied, dict):
        raise ValueError('采集参数格式无效。')
    if set(supplied) - set(values):
        raise ValueError('包含未知采集参数。')
    values.update(supplied)
    if 'profile' in supplied and supplied['profile'] != profile['profile']:
        raise ValueError('图像模式与参数模式不匹配。')
    values['profile'] = profile['profile']
    if type(values['fps']) is not int or values['fps'] != 30:
        raise ValueError('当前 USB 预览仅开放实测有效的 30 fps。')
    for key, allowed in [('shutter_denominator', CAPABILITIES['shutters']), ('iso', CAPABILITIES['iso'])]:
        if type(values[key]) is not int or values[key] not in allowed:
            raise ValueError('未经验证的快门或 ISO 档位。')
    if profile['profile'] == 'live':
        if supplied.get('exposure_mode', 'preserve') != 'preserve':
            raise ValueError('该实时流模式没有有效的手动曝光控制，请选择可控曝光预览。')
        values['exposure_mode'] = 'preserve'
    elif values['exposure_mode'] not in ('auto', 'manual'):
        if 'exposure_mode' in supplied:
            raise ValueError('曝光模式无效。')
        values['exposure_mode'] = 'auto'
    return resolution, values


def start_camera(device, record_path=None):
    global bridge, connection, session_id
    session_id += 1
    directory = Path(runtime_root.name) / str(session_id)
    directory.mkdir()
    args = [str(BIN / 'x5_live'), str(directory), last_resolution]
    if record_path is not None:
        args.append(str(record_path))
    controls = last_controls
    args += ['--profile', controls['profile'], '--fps', str(controls['fps']), '--exposure', controls['exposure_mode'],
             '--shutter', str(controls['shutter_denominator']), '--iso', str(controls['iso'])]
    try:
        with (directory / 'bridge.log').open('w') as log:
            process = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    except OSError:
        shutil.rmtree(directory, ignore_errors=True)
        raise
    bridge = Bridge(process, directory, device, session_id, time.monotonic())
    connection = ('connecting', '已检测到 X5，正在等待第一张实时画面。')


def image_age(data):
    age = data.get('image_age_ms', -1)
    return age / 1000 + max(0, time.time() - data.get('updated_at', 0)) if age >= 0 else float('inf')


def camera_state():
    status, message = connection
    current = bridge
    data = {'resolution': last_resolution, 'controls': dict(last_controls)}
    if status == 'streaming' and current is not None:
        data.update(read_json(current.directory / 'state.json'))
        if data.get('status') == 'streaming' and data.get('image_id'):
            data['image_age_ms'] = image_age(data) * 1000
        else:
            status, message = 'connecting', '正在等待实时画面。'
    data.update(status=status, message=message, session_id=current.session_id if current else session_id)
    data['server_time'] = time.time()
    return data


def recording_state():
    result = dict(recording)
    result['busy'] = recording['status'] in BUSY
    result['can_stop'] = recording['status'] in ('starting', 'recording')
    if result.get('path'):
        directory = Path(result['path'])
        capture = read_json(directory / 'capture.json')
        result.update({k: v for k, v in capture.items() if k not in ('status', 'message', 'path')})
        if result['status'] == 'starting' and capture.get('status') == 'recording':
            result['status'] = 'recording'
        metadata = read_json(directory / 'metadata.json')
        result['index'] = metadata.get('frame_index', {})
        result['resolution'] = metadata.get('resolution', '')
    result['free_gib'] = round(shutil.disk_usage(RECORDINGS).free / 1024**3, 1)
    result['root'] = str(RECORDINGS)
    return result


def begin_recording():
    global recording, connection, recording_interruption
    with LOCK:
        if recording['status'] in BUSY:
            raise ValueError('请先停止当前录制并等待保存完成。')
        state = camera_state()
        device, _ = find_usb_camera()
        if bridge is None or device != bridge.device or bridge.process.poll() is not None or (
                state['status'] != 'streaming' or state.get('image_age_ms', 99999) > 2000):
            raise ValueError('请先连接相机并确认实时图像正常。')
        if last_controls['exposure_mode'] == 'manual' and not state.get('exposure_verified'):
            raise ValueError('实际曝光尚未匹配所选快门，请等待曝光验证通过后再录制。')
        if shutil.disk_usage(RECORDINGS).free < 1024**3:
            raise ValueError('剩余磁盘空间不足 1 GiB，无法开始录制。')
        stamp = datetime.now(ZoneInfo('Asia/Shanghai')).strftime('%Y%m%d_%H%M%S')
        directory = RECORDINGS / f'x5_{stamp}_{secrets.token_hex(3)}'
        directory.mkdir()
        metadata = {
            'schema_version': 1, 'status': 'recording', 'created_at': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(),
            'source': 'Insta360 CameraSDK USB preview, full selected stream resolution',
            'model': 'Insta360 X5', 'firmware': state.get('firmware'), 'sdk_package': 'CameraSDK-2.1.1.1-Linux',
            'resolution': last_resolution, 'codec': state.get('codec'), 'requested_fps': last_controls['fps'],
            'controls_requested': dict(last_controls), 'controls_validation': CAPABILITIES,
            'exposure_readback_before_recording': state.get('exposure_readback'),
            'host': platform.node(), 'host_boot_id': Path('/proc/sys/kernel/random/boot_id').read_text().strip(),
            'clock_domains': {
                'sdk_timestamp_raw': 'Unmodified camera clock. Milliseconds observed on this SDK/firmware; epoch is not host Unix time.',
                'host_unix_ns': 'CLOCK_REALTIME at SDK callback entry, nanoseconds since Unix epoch; arrival time, not exposure time.',
                'host_monotonic_ns': 'steady_clock/CLOCK_MONOTONIC at callback entry, nanoseconds, same host boot only.',
                'imu_batch': 'Every sample keeps its own camera timestamp; samples from one callback share host arrival timestamps.',
            },
            'imu_units': 'SDK raw values; no scale, axis, or extrinsic transformation applied.',
            'synchronization': 'No hardware sync or MID360 clock offset has been applied. Host arrival times are for diagnosis/coarse alignment.',
            'video': 'Original H.264/H.265 dual-fisheye stream. No browser resize, rotation or frame-rate reduction is saved.',
            'zero_timestamps': 'Zero timestamps and cached startup frames predating the IMU window by over 100 ms are preserved and flagged invalid; timestamps are never fabricated.',
            'frame_index': {},
        }
        atomic_json(directory / 'metadata.json', metadata)
        atomic_json(RECORDINGS / '.last_session.json', {'name': directory.name})
        recording = {'status': 'starting', 'path': str(directory), 'message': ''}
        recording_interruption = ''
        try:
            # A fresh stream gives this file its own parameter sets and initial keyframe.
            connection = ('connecting', '正在启动录制画面。')
            stop_camera()
            if not device.exists():
                recording_interruption = '启动录制时相机已断开，已保留会话目录。'
                end_recording()
                return
            start_camera(device, directory)
        except Exception as error:
            recording.update(status='error', message=str(error))
            metadata.update(status='error', message=str(error))
            atomic_json(directory / 'metadata.json', metadata)
            raise


def finish_recording(directory, current):
    final_status, message, summary = 'error', '', {}
    try:
        deadline = time.monotonic() + 45
        stop_sent = False
        while True:
            with LOCK:
                exited = current is None or current.process.poll() is not None
                capture = read_json(directory / 'capture.json')
                interruption = recording_interruption
                if capture.get('status') in ('stopped', 'error', 'interrupted') or exited:
                    break
                if not current.device.exists() and current is bridge:
                    interruption = '相机已断开，已保留本段写入的文件。'
                    camera_failed('disconnected', '相机已断开，重新插入后会自动恢复预览。')
                    capture = read_json(directory / 'capture.json')
                    break
                if time.monotonic() > deadline:
                    interruption = '等待录制关闭超时，已保留写入的文件。'
                    if current is bridge:
                        camera_failed('error', interruption)
                    capture = read_json(directory / 'capture.json')
                    break
                if not interruption and capture.get('status') == 'recording' and not stop_sent:
                    current.process.send_signal(signal.SIGUSR1)
                    stop_sent = True
            time.sleep(0.1)
        if capture.get('status') == 'error' and not capture_interrupted(capture):
            raise RuntimeError(capture.get('message') or '录制被中断，原始文件已保留。')
        if interruption or capture.get('status') != 'stopped' or capture.get('stop_reason') != 'user_stop':
            final_status = 'interrupted'
            message = interruption or '采集意外结束，已保留写入的文件。'
            return
        with LOCK:
            recording['status'] = 'finalizing'
        with (directory / 'index.log').open('w') as log:
            completed = subprocess.run([str(BIN / 'x5_index'), str(directory)], stdout=subprocess.PIPE, stderr=log, text=True, timeout=3600)
        if completed.returncode:
            raise RuntimeError('逐帧解码校验失败，原始文件已保留；详情见 index.log。')
        summary = json.loads(completed.stdout)
        settings = read_json(directory / 'metadata.json').get('controls_requested', {})
        if settings.get('exposure_mode') == 'manual':
            target = 1 / settings['shutter_denominator']
            with (directory / 'frames.csv').open(newline='') as f:
                exposures = [float(row['exposure_time_raw']) for row in csv.DictReader(f)
                             if row['timestamp_valid'] == '1' and row['exposure_time_raw']]
            summary['exposure_validation'] = {
                'target_s': target, 'matched_valid_frames': len(exposures),
                'median_s': statistics.median(exposures) if exposures else None,
                'out_of_tolerance_frames': sum(abs(v - target) > max(.00003, target * .02) for v in exposures),
            }
        final_status = 'complete'
    except Exception as error:
        message = str(error)
    finally:
        metadata = read_json(directory / 'metadata.json')
        metadata.update(status=final_status, message=message, frame_index=summary, capture=read_json(directory / 'capture.json'))
        metadata['finished_at'] = datetime.now(ZoneInfo('Asia/Shanghai')).isoformat()
        try:
            atomic_json(directory / 'metadata.json', metadata)
        except OSError as error:
            final_status, message = 'error', f'保存录制元信息失败：{error}'
        with LOCK:
            recording.update(status=final_status, message=message)


def end_recording():
    global finalizer
    with LOCK:
        if recording['status'] in ('stopping', 'finalizing'):
            return
        if recording['status'] not in ACTIVE:
            raise ValueError('当前没有正在进行的录制。')
        directory = Path(recording['path'])
        recording['status'] = 'stopping'
        finalizer = threading.Thread(target=finish_recording, args=(directory, bridge), name='x5-record-finalizer')
        finalizer.start()


def camera_failed(status, message):
    global connection, retry_at, recording_interruption
    connection = (status, message)
    retry_at = time.monotonic() + RETRY_INTERVAL
    if recording['status'] in ACTIVE or recording['status'] == 'stopping':
        capture = read_json(Path(recording['path']) / 'capture.json')
        if (capture.get('status') != 'error' or capture_interrupted(capture)) and not (
                capture.get('status') == 'stopped' and capture.get('stop_reason') == 'user_stop'):
            recording_interruption = f'{message} 已保留本段写入的文件。'
        if recording['status'] in ACTIVE:
            end_recording()
    stop_camera()


def monitor_camera_once():
    global connection, restart_requested, retry_at, has_previewed
    if restart_requested:
        stop_camera()
        restart_requested = False
        retry_at = 0
    if not auto_connect:
        stop_camera()
        return

    device, unavailable = find_usb_camera()
    if bridge is None:
        if unavailable:
            connection = unavailable
        elif recording['status'] not in BUSY and time.monotonic() >= retry_at and not shutdown_requested.is_set():
            start_camera(device)
        elif connection[0] in ('waiting', 'disconnected', 'permission', 'stopped'):
            connection = ('connecting', '已检测到 X5，正在等待重新连接。')
        return
    if device != bridge.device:
        camera_failed(*(unavailable or ('disconnected', 'USB 设备已变化，正在重新连接相机。')))
        return

    state = read_json(bridge.directory / 'state.json')
    if state.get('status') == 'error' or bridge.process.poll() is not None:
        camera_failed('error', state.get('message') or '采集进程已退出，稍后重试。')
        return
    age = image_age(state)
    if state.get('image_id') and age < PREVIEW_TIMEOUT:
        has_previewed = True
        connection = ('streaming', '')
    elif state.get('image_id') or time.monotonic() - bridge.started_at >= START_TIMEOUT:
        camera_failed('error', '未收到实时画面，稍后重新连接。')
        return

    if recording['status'] in ACTIVE:
        capture = read_json(Path(recording['path']) / 'capture.json')
        if capture.get('status') in ('error', 'interrupted'):
            end_recording()


def monitor_camera():
    global connection, retry_at
    while not shutdown_requested.is_set():
        delay = POLL_INTERVAL
        with LOCK:
            try:
                monitor_camera_once()
            except (OSError, subprocess.TimeoutExpired) as error:
                connection = ('error', f'处理相机连接失败：{error}')
                retry_at = time.monotonic() + RETRY_INTERVAL
                logging.warning('Camera monitor: %s', error)
                delay = RETRY_INTERVAL
        shutdown_requested.wait(delay)


@app.after_request
def headers(response):
    response.headers['Cache-Control'] = 'no-store'
    response.headers['X-Content-Type-Options'] = 'nosniff'
    response.headers['Referrer-Policy'] = 'same-origin'
    return response


@app.get('/')
def index():
    return send_file(PANEL_SHARE / 'static/index.html')


@app.get('/api/config')
def config():
    return jsonify(token=TOKEN, capabilities=CAPABILITIES)


@app.get('/api/state')
def state():
    data = camera_state()
    data['recording'] = recording_state()
    return jsonify(data)


@app.get('/api/frame')
def frame():
    current = bridge
    if connection[0] != 'streaming' or current is None or current.process.poll() is not None:
        return 'No active preview', 404
    try:
        image = (current.directory / 'frame.jpg').open('rb')
    except FileNotFoundError:
        return 'Waiting for first frame', 404
    return send_file(image, mimetype='image/jpeg', conditional=False, etag=False)


@app.post('/api/control')
def control():
    global auto_connect, connection, restart_requested, last_resolution, last_controls
    if request.headers.get('X-Panel-Token') != TOKEN:
        return jsonify(error='Invalid control token'), 403
    data = request.get_json(silent=True) or {}
    if not isinstance(data, dict):
        return jsonify(error='Expected a JSON object'), 400
    try:
        with LOCK:
            if shutdown_requested.is_set():
                return jsonify(error='面板正在退出。'), 503
            action = data.get('action')
            if action == 'record_start':
                begin_recording()
            elif action == 'record_stop':
                end_recording()
            elif action in ('start', 'stop', 'configure'):
                if recording['status'] in BUSY:
                    raise ValueError('录制期间不能修改曝光、图像模式或断开，请先停止录制并等待保存完成。')
                if action == 'stop':
                    auto_connect = False
                    connection = ('stopped', '预览已手动断开。点击「连接相机」可恢复自动连接。')
                else:
                    last_resolution, last_controls = validated_controls(data)
                    if action == 'start':
                        auto_connect = True
                    if auto_connect:
                        restart_requested = True
                        connection = ('connecting', '正在连接相机。')
            else:
                return jsonify(error='Unknown action'), 400
    except ValueError as error:
        return jsonify(error=str(error)), 409
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        return jsonify(error=str(error)), 500
    return jsonify(ok=True)


def interrupt_server(*_):
    raise SystemExit(0)


if __name__ == '__main__':
    port = int(os.environ.get('X5_PANEL_PORT', '8765'))
    with make_server('127.0.0.1', port, app, threaded=True) as server:
        monitor = threading.Thread(target=monitor_camera, name='x5-camera-monitor')
        signal.signal(signal.SIGTERM, interrupt_server)
        signal.signal(signal.SIGINT, interrupt_server)
        monitor.start()
        try:
            print(f'X5 live panel: http://127.0.0.1:{server.server_port}', flush=True)
            server.serve_forever()
        finally:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            shutdown_requested.set()
            monitor.join()
            with LOCK:
                if recording['status'] in ACTIVE:
                    end_recording()
            # Keep the bridge alive until an intentional stop has closed the writer.
            while recording['status'] == 'stopping':
                time.sleep(0.1)
            with LOCK:
                stop_camera()
            if finalizer is not None:
                finalizer.join()
