#!/usr/bin/env python3
"""Exercise the real ROS/MCAP writer with synthetic streams (no cameras required).

Source the built workspace, then run with /usr/bin/python3. Uses ROS domain 187
by default and temporary output; video bytes are synthetic, not a codec test.
"""
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time

os.environ['ROS_DOMAIN_ID'] = os.environ.get('JOINT_TEST_DOMAIN_ID', '187')
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import String, UInt64MultiArray
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from joint_capture_msgs.msg import X5Video, X5ImuBatch, X5ImuSample, X5Exposure
import rosbag2_py

TOPICS = ['/livox/lidar', '/livox/imu', '/left_camera/image', '/x5/video', '/x5/imu', '/x5/exposure', '/x5/session']
BITS = [1, 1, 2, 4, 4, 4, 4]


def run_case(mask, directory):
    runtime, output = directory / 'runtime', directory / 'bags'
    runtime.mkdir(parents=True)
    output.mkdir()
    node = rclpy.create_node(f'selection_test_{mask}')
    publishers = [node.create_publisher(cls, topic, 20) for cls, topic in
                  zip([CustomMsg, Imu, Image, X5Video, X5ImuBatch, X5Exposure], TOPICS)]
    session = node.create_publisher(String, TOPICS[6], QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    hik_status = node.create_publisher(UInt64MultiArray, '/left_camera/capture_status', 20)
    binary = Path(get_package_prefix('joint_capture')) / 'lib/joint_capture/joint_recorder'
    config = Path(get_package_share_directory('joint_capture')) / 'config/mcap.yaml'
    log = (directory / 'recorder.log').open('w')
    process = subprocess.Popen([str(binary), str(runtime), str(output), str(config)], stdout=log, stderr=subprocess.STDOUT)
    sequence = 0

    def publish(noise=False):
        nonlocal sequence
        sequence += 1
        wall, mono = time.time_ns(), time.monotonic_ns()
        stamp = 1_000_000_000 + sequence * 10_000_000
        point = CustomMsg(timebase=stamp, point_num=1, points=[CustomPoint(x=1.0, y=2.0, z=3.0)])
        imu = Imu()
        imu.header.stamp.sec, imu.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        image = Image(height=2, width=2, encoding='rgb8', step=6, data=[0] * 12)
        image.header.stamp = imu.header.stamp
        video = X5Video(sequence=sequence, sdk_timestamp_raw=sequence * 10, host_unix_ns=wall,
                        host_monotonic_ns=mono, stream_index=0, codec='h264', random_access=True,
                        decoder_config=[0, 0, 0, 1, 103], data=[0, 0, 0, 1, 101])
        gyro = X5ImuBatch(sequence=sequence, host_unix_ns=wall, host_monotonic_ns=mono,
                          samples=[X5ImuSample(sdk_timestamp_raw=sequence, ax=1.0)])
        exposure = X5Exposure(sequence=sequence, host_unix_ns=wall, host_monotonic_ns=mono,
                               sdk_timestamp_raw=float(sequence), exposure_time_raw=0.002)
        messages = [point, imu, image, video, gyro, exposure]
        for i, (publisher, message) in enumerate(zip(publishers, messages)):
            if mask & BITS[i]:
                publisher.publish(message)
            elif noise:
                if i in (3, 4, 5):
                    message.sequence += sequence * 1000  # Deliberate unselected sequence gaps.
                if i == 0:
                    message.timebase = 1000 - sequence  # Deliberate unselected timestamp regression.
                if i == 1:
                    message.header.stamp.sec = 0
                    message.header.stamp.nanosec = 1000 - sequence
                publisher.publish(message)
        if mask & 4 or noise:
            session.publish(String(data='{"test":1}' if mask & 4 else json.dumps({'changed': sequence})))
        hik_status.publish(UInt64MultiArray(data=[sequence, sequence if noise and not mask & 2 else 0, 0, sequence]))
        rclpy.spin_once(node, timeout_sec=0)
        time.sleep(0.015)

    def state():
        try:
            return json.loads((runtime / 'recorder.json').read_text())
        except (OSError, ValueError):
            return {}

    def until(predicate, timeout=12, noise=False):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            assert process.poll() is None, (directory / 'recorder.log').read_text()
            publish(noise)
            current = state()
            if predicate(current):
                return current
        raise AssertionError(f'mask {mask} timed out: {state()}')

    def command(value):
        temp = runtime / 'test-command'
        temp.write_text(value + '\n')
        temp.replace(runtime / 'command')

    try:
        until(lambda s: s.get('selections', {}).get(str(mask)) == '')
        command(f'start {mask}')
        until(lambda s: s.get('recording', {}).get('status') == 'recording')
        for _ in range(70):
            publish(noise=True)
        assert state()['recording']['status'] == 'recording', state()
        command('stop')
        result = until(lambda s: s.get('recording', {}).get('status') not in
                       ('idle', 'starting', 'opening', 'recording', 'stopping', 'finalizing'), noise=True)['recording']
        assert result['status'] == 'complete', result
        assert result['checked'], result
        assert result['devices'] == [name for name, bit in [('lidar', 1), ('hik', 2), ('x5', 4)] if mask & bit]
        path = Path(result['path'])
        assert re.fullmatch(r'joint_\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_\d{3}', path.parent.name), path
        reader = rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=str(path.parent), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
        expected = {topic for topic, bit in zip(TOPICS, BITS) if mask & bit}
        assert {entry.name for entry in reader.get_all_topics_and_types()} == expected
        counts = {topic: 0 for topic in expected}
        while reader.has_next():
            topic, _, _ = reader.read_next()
            counts[topic] += 1
        assert all(counts.values()), counts
        assert all(result['readback'][topic] == count for topic, count in counts.items()), result
        print(f'mask {mask}: complete, {len(expected)} topics, {sum(counts.values())} messages', flush=True)
    finally:
        process.send_signal(signal.SIGTERM)
        try:
            process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        log.close()
        node.destroy_node()


def main():
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory(prefix='joint-selection-test-') as directory:
            for mask in range(1, 8):
                run_case(mask, Path(directory) / str(mask))
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()
