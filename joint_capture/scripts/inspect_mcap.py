#!/usr/bin/env python3
"""Count messages and export the original Annex B X5 video from a joint MCAP."""

import argparse
from collections import Counter
from contextlib import ExitStack
import json
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message


def inspect(path, export):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('cdr', 'cdr'))
    x5_topics = ('/x5/video', '/x5/imu', '/x5/exposure', '/x5/session')
    models = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()
              if topic.name in x5_topics}
    counts = Counter()
    samples = 0
    codec = None
    payload_bytes = 0
    first_video = None
    first_imu = None
    config = None
    exposure_min = None
    exposure_max = None
    with ExitStack() as stack:
        out = stack.enter_context(export.open('xb')) if export else None
        while reader.has_next():
            topic, data, _ = reader.read_next()
            counts[topic] += 1
            if topic not in models:
                continue
            msg = deserialize_message(data, models[topic])
            if topic == '/x5/session':
                config = json.loads(msg.data)
            elif topic == '/x5/imu':
                if msg.samples and first_imu is None:
                    first_imu = msg.samples[0].sdk_timestamp_raw
                samples += len(msg.samples)
            elif topic == '/x5/exposure':
                exposure_min = msg.exposure_time_raw if exposure_min is None else min(exposure_min, msg.exposure_time_raw)
                exposure_max = msg.exposure_time_raw if exposure_max is None else max(exposure_max, msg.exposure_time_raw)
            elif topic == '/x5/video':
                if codec is None:
                    codec = msg.codec
                    first_video = msg.sdk_timestamp_raw
                    if out:
                        out.write(bytes(msg.decoder_config))
                if msg.codec != codec or msg.stream_index != 0:
                    raise ValueError('X5 codec or stream index changed during recording')
                payload_bytes += len(msg.data)
                if out:
                    out.write(bytes(msg.data))
    return {'counts': dict(sorted(counts.items())), 'x5_imu_samples': samples,
            'x5_codec': codec, 'x5_original_video_bytes': payload_bytes,
            'first_x5_video_sdk_timestamp_raw': first_video,
            'first_x5_imu_sdk_timestamp_raw': first_imu, 'x5_exposure_raw_range_s': [exposure_min, exposure_max],
            'x5_session': config}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='bag directory or closed .mcap')
    parser.add_argument('--video', type=Path, help='export to a new .h264 or .h265 file')
    args = parser.parse_args()
    print(json.dumps(inspect(args.path, args.video), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
