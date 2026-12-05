#!/usr/bin/env python3
"""Extract rectified ROS images and reconstruct a sparse scene with COLMAP."""

import argparse
import csv
import json
import math
from pathlib import Path
import subprocess

import numpy as np


def extract(args):
    import cv2
    from cv_bridge import CvBridge
    from rclpy.serialization import deserialize_message
    import rosbag2_py as bag
    from sensor_msgs.msg import CameraInfo, Image

    if not math.isfinite(args.hz) or args.hz <= 0:
        raise ValueError('Sampling rate must be finite and positive')
    images = args.output / 'images'
    images.mkdir(parents=True)
    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(args.bag), storage_id=args.storage),
                bag.ConverterOptions('', ''))
    topics = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    expected = {args.image_topic: 'sensor_msgs/msg/Image',
                args.info_topic: 'sensor_msgs/msg/CameraInfo'}
    for topic, message_type in expected.items():
        if topics.get(topic) != message_type:
            raise ValueError(f'Expected {message_type} on {topic}; found {topics.get(topic)}')
    reader.set_filter(bag.StorageFilter(topics=list(expected)))
    calibration = None
    bridge = CvBridge()
    count = 0
    next_sample = None
    first_stamp = last_stamp = None
    image_signature = None
    with (args.output / 'frames.csv').open('w', newline='') as stream:
        index = csv.writer(stream)
        index.writerow(['image', 'bag_timestamp_ns', 'image_timestamp_ns'])
        while reader.has_next():
            topic, data, stamp = reader.read_next()
            if topic == args.info_topic:
                if calibration is None:
                    info = deserialize_message(data, CameraInfo)
                    calibration = dict(width=info.width, height=info.height,
                                       frame=info.header.frame_id,
                                       intrinsics=[info.p[i] for i in (0, 5, 2, 6)])
                continue
            if next_sample is not None and stamp < next_sample:
                continue
            message = deserialize_message(data, Image)
            signature = (message.width, message.height, message.header.frame_id)
            if image_signature is not None and signature != image_signature:
                raise ValueError('Image size or optical frame changed during extraction')
            image_signature = signature
            name = f'{count:06d}.png'
            image = bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
            if not cv2.imwrite(str(images / name), image):
                raise OSError(f'Could not write {name}')
            image_stamp = message.header.stamp
            index.writerow([name, stamp, image_stamp.sec * 10**9 + image_stamp.nanosec])
            count += 1
            if first_stamp is None:
                first_stamp = stamp
            last_stamp = stamp
            sample_slot = math.floor((stamp - first_stamp) * args.hz / 10**9)
            next_sample = first_stamp + round((sample_slot + 1) * 10**9 / args.hz)
    if count < 2 or calibration is None:
        raise ValueError('Need at least two images and a matching CameraInfo message')
    if image_signature != (calibration['width'], calibration['height'], calibration['frame']):
        raise ValueError('CameraInfo size or optical frame does not match the extracted images')
    if not all(math.isfinite(x) for x in calibration['intrinsics']) or min(calibration['intrinsics'][:2]) <= 0:
        raise ValueError('CameraInfo has invalid rectified intrinsics')
    calibration.update(image_count=count, sampling_hz=args.hz, image_topic=args.image_topic,
                       duration_s=(last_stamp - first_stamp) / 10**9)
    (args.output / 'camera.json').write_text(json.dumps(calibration, indent=2) + '\n')
    print(f'Extracted {count} images over {calibration["duration_s"]:.1f} s')


def image_poses(path):
    """Read COLMAP text poses, whose transform maps world coordinates to camera."""
    with path.open() as stream:
        for line in stream:
            if not line.strip() or line.startswith('#'):
                continue
            yield line.split(maxsplit=9)
            next(stream)  # Associated 2D observations are on the second line.


def camera_center(values):
    w, x, y, z, tx, ty, tz = map(float, values)
    rotation = np.array([
        [1 - 2 * (y*y + z*z), 2 * (x*y - w*z), 2 * (x*z + w*y)],
        [2 * (x*y + w*z), 1 - 2 * (x*x + z*z), 2 * (y*z - w*x)],
        [2 * (x*z - w*y), 2 * (y*z + w*x), 1 - 2 * (x*x + y*y)],
    ])
    return -rotation.T @ (tx, ty, tz)


def reconstruct(args):
    camera = json.loads((args.input / 'camera.json').read_text())
    args.output.mkdir(parents=True)
    database = args.output / 'features.db'
    images = args.input / 'images'
    models = args.output / 'sparse'
    models.mkdir()

    def colmap(command, *options):
        subprocess.run([args.colmap, command, *map(str, options)], check=True)

    colmap('feature_extractor', '--database_path', database, '--image_path', images,
           '--ImageReader.single_camera', 1, '--ImageReader.camera_model', 'PINHOLE',
           '--ImageReader.camera_params', ','.join(map(str, camera['intrinsics'])),
           '--SiftExtraction.use_gpu', 0, '--SiftExtraction.num_threads', args.threads)
    colmap('sequential_matcher', '--database_path', database, '--SiftMatching.use_gpu', 0,
           '--SiftMatching.num_threads', args.threads, '--SequentialMatching.overlap', args.overlap)
    colmap('mapper', '--database_path', database, '--image_path', images, '--output_path', models,
           '--Mapper.num_threads', args.threads, '--Mapper.ba_refine_focal_length', 0,
           '--Mapper.ba_refine_principal_point', 0, '--Mapper.ba_refine_extra_params', 0)

    candidates = []
    for model in sorted(models.iterdir()):
        if not (model / 'images.bin').is_file():
            continue
        colmap('model_converter', '--input_path', model, '--output_path', model, '--output_type', 'TXT')
        poses = list(image_poses(model / 'images.txt'))
        candidates.append((len(poses), model, poses))
    if not candidates:
        raise ValueError('COLMAP failed to reconstruct any connected component')
    count, model, poses = max(candidates, key=lambda candidate: candidate[0])
    colmap('model_converter', '--input_path', model, '--output_path',
           args.output / 'point_cloud.ply', '--output_type', 'PLY')
    with (args.output / 'camera_poses.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['image', 'x', 'y', 'z', 'qw_world_to_camera', 'qx', 'qy', 'qz'])
        for pose in sorted(poses, key=lambda row: row[9]):
            writer.writerow([pose[9], *camera_center(pose[1:8]), *pose[1:5]])
    points = sum(1 for line in (model / 'points3D.txt').read_text().splitlines()
                 if line.strip() and not line.startswith('#'))
    summary = dict(model=str(model.relative_to(args.output)), registered_images=count,
                   extracted_images=camera['image_count'], points=points,
                   components=len(candidates), metric_scale=False)
    (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(f'Largest component: {count}/{camera["image_count"]} registered images, {points} points')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    extraction = commands.add_parser('extract')
    extraction.add_argument('bag', type=Path)
    extraction.add_argument('output', type=Path)
    extraction.add_argument('--storage', choices=['mcap', 'sqlite3'], default='mcap')
    extraction.add_argument('--image-topic', default='/oak/rgb/image_rect')
    extraction.add_argument('--info-topic', default='/oak/rgb/camera_info')
    extraction.add_argument('--hz', type=float, default=1.0)
    extraction.set_defaults(run=extract)
    reconstruction = commands.add_parser('reconstruct')
    reconstruction.add_argument('input', type=Path)
    reconstruction.add_argument('output', type=Path)
    reconstruction.add_argument('--colmap', default='colmap')
    reconstruction.add_argument('--overlap', type=int, default=10)
    reconstruction.add_argument('--threads', type=int, default=4)
    reconstruction.set_defaults(run=reconstruct)
    args = parser.parse_args()
    try:
        args.run(args)
    except (OSError, ValueError, subprocess.CalledProcessError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
