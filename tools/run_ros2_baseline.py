#!/usr/bin/env python3
"""Replay a rosbag2 through DDS and record a Jazzy frontend acceptance summary."""
import argparse
from collections import Counter, defaultdict, deque
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time


try:
    from tools.gaussian_replay_options import (add_gaussian_arguments,
        gaussian_parameters, validate_gaussian_arguments)
    from tools.mapping_log import (
        count_published_updates, glog_severity, read_input_counts,
        read_mapping_log, read_node_logs, read_path_max_poses,
        read_sensor_input_stats, summarize_frontend_updates,
        summarize_stage_timing_capture)
except ImportError:
    from gaussian_replay_options import (add_gaussian_arguments,
        gaussian_parameters, validate_gaussian_arguments)
    from mapping_log import (
        count_published_updates, glog_severity, read_input_counts,
        read_mapping_log, read_node_logs, read_path_max_poses,
        read_sensor_input_stats, summarize_frontend_updates,
        summarize_stage_timing_capture)


def exited_cleanly(returncode, log):
    return (returncode == 0
            and not any(text in log for text in (
                'terminate called', 'Segmentation fault', 'AddressSanitizer', '[FATAL]'))
            and not any(glog_severity(line) == 'F' for line in log.splitlines()))


def stage_timing_errors(enabled, updates, timings, capture):
    errors = list(capture['errors'])
    if enabled and any(updates.values()) and not timings and capture['format'] == 'none':
        errors.append('Stage timing enabled but no samples were captured after frontend updates')
    return errors


def count_mismatches(expected, observed):
    return {topic: dict(expected=expected.get(topic, 0), observed=observed.get(topic, 0))
            for topic in expected.keys() | observed.keys()
            if expected.get(topic, 0) != observed.get(topic, 0)}


def output_issues(lio, vio, counts, path_size, odometry, path_max_poses=None):
    expected = {'/aft_mapped_to_init': lio, '/rgb_img': vio,
                '/cloud_registered': lio + vio}
    issues = count_mismatches(expected, counts)
    expected_path_size = lio if path_max_poses is None else min(lio, path_max_poses)
    if path_size != expected_path_size:
        issues['path_size'] = dict(expected=expected_path_size, observed=path_size)
    if len(odometry) != lio:
        issues['odometry_rows'] = dict(expected=lio, observed=len(odometry))
    for pose in odometry:
        if len(pose) != 7 or not all(math.isfinite(value) for value in pose):
            issues['odometry_values'] = 'non-finite or invalid pose'
            break
        norm = math.sqrt(sum(value * value for value in pose[3:7]))
        if not math.isclose(norm, 1.0, abs_tol=1e-5):
            issues['odometry_values'] = 'quaternion is not normalized'
            break
    return issues


def file_digest(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            digest.update(block)
    return digest.hexdigest()


def load_config(path):
    import yaml
    result = {}

    def flatten(mapping, prefix=''):
        for name, value in mapping.items():
            key = prefix + '.' + name if prefix else name
            if isinstance(value, dict):
                flatten(value, key)
            else:
                if key.startswith('extrin_calib.') and isinstance(value, list):
                    value = [float(number) for number in value]
                result[key] = value
    flatten(yaml.safe_load(Path(path).read_text()))
    return result


def parse_arguments(arguments=None):
    """Validate feature requirements before creating output or importing ROS."""
    parser = argparse.ArgumentParser(description=__doc__)
    package = Path(__file__).resolve().parents[1]
    parser.add_argument('--bag', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--executable', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=package / 'config/avia.yaml')
    parser.add_argument('--camera', type=Path, default=package / 'config/camera_pinhole.yaml')
    parser.add_argument('--duration', type=float, default=30)
    parser.add_argument('--rate', type=float, default=.5)
    parser.add_argument('--cpu-affinity', type=int,
                        help='Pin the mapping process to one logical CPU before exec')
    parser.add_argument('--image-queue-size', type=int,
                        help='Override the positive image publication queue depth (node default: 1)')
    parser.add_argument('--stage-timing', action='store_true',
                        help='Enable detailed stage timing in the node')
    parser.add_argument('--domain', type=int, default=74)
    parser.add_argument('--save-products', action='store_true')
    parser.add_argument('--save-keyframes', action='store_true')
    parser.add_argument('--save-submaps', action='store_true')
    parser.add_argument('--default-threads', action='store_true')
    parser.add_argument('--submap-mode', choices=('keyframe_groups', 'online'),
                        help='Select the submap index format (default: keyframe_groups)')
    parser.add_argument('--geometry-submaps', action='store_true',
                        help='Enable online geometry submaps and their required inputs')
    loop = parser.add_mutually_exclusive_group()
    loop.add_argument('--loop-closure', action='store_true',
                      help='Detect loops and optimize the pose graph')
    loop.add_argument('--loop-detection-only', action='store_true',
                      help='Detect loops and record matches')
    parser.add_argument('--global-output', action='store_true',
                        help='Publish map correction and current global pose using online storage')
    parser.add_argument('--keyframe-trajectory', action='store_true',
                        help='Record versioned keyframe history; enables global output and online storage')
    parser.add_argument('--geometry-map', action='store_true',
                        help='Record versioned geometry maps; enables global output and online storage')
    add_gaussian_arguments(parser)
    args = parser.parse_args(arguments)
    args.pose_graph_enabled = args.loop_closure
    args.loop_closure = args.loop_closure or args.loop_detection_only
    validate_gaussian_arguments(args, parser, args.output / 'node-output/keyframes')
    if args.geometry_map and args.submap_mode == 'keyframe_groups':
        parser.error('--geometry-map requires online submaps')
    if args.keyframe_trajectory or args.geometry_map:
        args.global_output = True
    if args.global_output and args.submap_mode == 'keyframe_groups':
        parser.error('--global-output requires online submaps')
    if args.loop_closure and args.submap_mode == 'keyframe_groups':
        flag = '--loop-detection-only' if args.loop_detection_only else '--loop-closure'
        parser.error(flag + ' requires online submaps')
    if args.geometry_submaps and args.submap_mode == 'keyframe_groups':
        parser.error('--geometry-submaps requires online submaps')
    if args.submap_mode is None:
        args.submap_mode = 'online' if (args.geometry_submaps or args.loop_closure or args.global_output or args.gaussian_socket) else 'keyframe_groups'
    if args.image_queue_size is not None and args.image_queue_size <= 0:
        parser.error('--image-queue-size must be positive')
    if args.submap_mode == 'online':
        args.save_submaps = True
    if args.save_submaps:
        args.save_keyframes = True
    return args


def use_local_discovery(environment):
    environment.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    # The legacy variable overrides discovery range even when set to zero.
    environment.pop('ROS_LOCALHOST_ONLY', None)
    environment['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'


def cdr_payload(data, recorded_size):
    # Cyclone DDS may expose the final CDR alignment bytes to raw subscribers.
    if len(data) == recorded_size:
        return data
    padding = -recorded_size % 4
    if len(data) != recorded_size + padding or data[recorded_size:] != bytes(padding):
        raise ValueError('Unexpected serialized message length or CDR padding')
    return memoryview(data)[:recorded_size]


def open_bag(directory):
    if not (directory / 'metadata.yaml').is_file():
        raise ValueError(f'Missing metadata.yaml in {directory}')
    import rosbag2_py

    reader = rosbag2_py.SequentialReader()
    # Let rosbag2 read the storage identifier from the bag metadata.
    options = rosbag2_py.StorageOptions(uri=str(directory), storage_id='')
    try:
        reader.open(options, rosbag2_py.ConverterOptions('', ''))
    except RuntimeError as error:
        raise RuntimeError(f'Cannot open rosbag2 directory {directory}: {error}') from error
    return reader


def sensor_messages(reader, topics):
    # Recorded clocks, transforms and mapper output must not enter either pass.
    while reader.has_next():
        topic, data, timestamp = reader.read_next()
        if topic in topics:
            yield topic, data, timestamp


def copy_trajectory(output, parameters):
    trajectory = output / 'node-output/result' / (parameters['evo.seq_name'] + '.txt')
    shutil.copy2(trajectory, output / 'trajectory.tum')


def main():
    args = parse_arguments()
    try:
        from .cpu_affinity import with_cpu_affinity
    except ImportError:
        from cpu_affinity import with_cpu_affinity
    if not math.isfinite(args.duration) or not math.isfinite(args.rate) or args.duration <= 0 or args.rate <= 0:
        raise ValueError('Duration and playback rate must be finite and positive')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    use_local_discovery(os.environ)
    before = open_bag(args.bag)

    default_configs = Path(__file__).resolve().parents[1] / 'config'
    parameters = load_config(default_configs / 'backend.yaml')
    parameters.update(load_config(default_configs / 'gaussian.yaml'))
    parameters.update(load_config(args.config))
    parameters.update(load_config(args.camera))
    parameters.update(gaussian_parameters(args))
    parameters.update({'use_sim_time': True,
                       'evo.pose_output_en': True, 'evo.seq_name': 'ros2_baseline',
                       'output.directory': str(output / 'node-output')})
    image_enabled = parameters.get('common.img_en', 1)
    imu_enabled = parameters.get('imu.imu_en', image_enabled)
    topics = {}
    if parameters.get('common.lidar_en', 1):
        topics['lidar'] = parameters.get('common.lid_topic', '/livox/lidar')
    if imu_enabled:
        topics['imu'] = parameters.get('common.imu_topic', '/livox/imu')
    if image_enabled:
        topics['image'] = parameters.get('common.img_topic', '/left_camera/image')
    mapper_topics = set(topics.values())
    types = {item.name: item.type for item in before.get_all_topics_and_types()}
    sensor_types = {'lidar': 'livox_ros_driver2/msg/CustomMsg',
                    'imu': 'sensor_msgs/msg/Imu', 'image': 'sensor_msgs/msg/Image'}
    for sensor, topic in topics.items():
        if types.get(topic) != sensor_types[sensor]:
            raise ValueError(f"Expected {sensor_types[sensor]} on {topic}, "
                             f"got {types.get(topic, 'missing topic')}")
        # Match the reliable publishers created by this replay process.
        parameters[f'qos_overrides.{topic}.subscription.reliability'] = 'reliable'
    expected = Counter()
    expected_hash = defaultdict(hashlib.sha256)
    start = None
    for topic, data, timestamp in sensor_messages(before, mapper_topics):
        if start is None:
            start = timestamp
        if timestamp >= start + round(args.duration * 1e9):
            break
        expected[topic] += 1
        expected_hash[topic].update(data)
    del before
    if start is None or not expected:
        raise ValueError('Bag has no selected input')

    import numpy as np
    import psutil
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.serialization import serialize_message
    from rclpy.utilities import get_rmw_implementation_identifier
    from rosgraph_msgs.msg import Clock
    from nav_msgs.msg import Odometry, Path as RosPath
    from geometry_msgs.msg import PoseStamped
    from tf2_msgs.msg import TFMessage
    from sensor_msgs.msg import Image, PointCloud2
    from rosidl_runtime_py.utilities import get_message
    import yaml
    from output_digest import cloud_digest, image_digest

    if args.image_queue_size is not None:
        parameters['publish.image_queue_size'] = args.image_queue_size
    if args.stage_timing:
        parameters['diagnostics.stage_timing'] = True
    # Allow the reliable observer to catch up during large image retransmissions.
    image_queue_size = parameters.setdefault('publish.image_queue_size', 32)
    observer_image_depth = max(20, image_queue_size)
    if args.save_keyframes:
        parameters['keyframes.enabled'] = True
    if args.save_submaps:
        parameters['submaps.enabled'] = True
        parameters['submaps.mode'] = args.submap_mode
    if args.global_output:
        parameters['global_output.enabled'] = True
    if args.keyframe_trajectory:
        parameters['global_output.trajectory.enabled'] = True
    if args.geometry_map:
        parameters['global_output.geometry.enabled'] = True
    if args.loop_closure:
        parameters['loop_closure.enabled'] = True
        parameters['pose_graph.enabled'] = args.pose_graph_enabled
    if args.geometry_submaps:
        parameters['submaps.geometry.enabled'] = True
    if args.save_products:
        parameters.update({'pcd_save.pcd_save_en': True, 'pcd_save.colmap_output_en': True,
                           'pcd_save.interval': -1, 'image_save.img_save_en': True})
    keyframes_enabled = parameters.get('keyframes.enabled', False)
    loop_enabled = parameters.get('loop_closure.enabled', False)
    gaussian_finalize_timeout_ms = parameters.get('gaussian.finalize_timeout_ms', 60000)
    shutdown_timeout = (gaussian_finalize_timeout_ms / 1000 + 90
                        if parameters.get('gaussian.finalize_on_shutdown', False) else 40)
    config = output / 'parameters.yaml'
    config.write_text(yaml.safe_dump({'laserMapping': {'ros__parameters': parameters}}))
    child_env = os.environ.copy()
    if args.default_threads:
        child_env.pop('OMP_THREAD_LIMIT', None)
    else:
        child_env['OMP_THREAD_LIMIT'] = '1'
    child_env.update(ROS_HOME=str(output / 'ros-home'), ROS_LOG_DIR=str(output / 'ros-logs'))
    child_env.update(GLOG_minloglevel='0', GLOG_log_prefix='1', GLOG_logtostdout='0')
    rclpy.init(args=[])
    observer = rclpy.create_node('livo_baseline_observer')
    received, outputs = Counter(), Counter()
    observed_hash = defaultdict(hashlib.sha256)
    publishers, subscriptions = {}, []
    semantic = {'/cloud_registered': [], '/rgb_img': []}
    odometry, cloud_sizes = [], []
    global_observation = dict(enabled=parameters.get('global_output.enabled', False),
                              publish_tf=parameters.get('global_output.publish_tf', True),
                              map_frame=parameters.get('global_output.map_frame', 'map'),
                              raw_poses=[], global_poses=[], tf_messages=[])
    trajectory_observation = dict(
        enabled=parameters.get('global_output.trajectory.enabled', False),
        samples=[], path_samples=[])
    geometry_observation = dict(
        enabled=parameters.get('global_output.geometry.enabled', False),
        samples=[], errors=[])
    try:
        from .gaussian_preview_report import (gaussian_render_record, gaussian_image_record,
                gaussian_reception_errors)
        from .geometry_map_records import geometry_map_record
        from .trajectory_records import trajectory_record, trajectory_path_record
    except ImportError:
        from gaussian_preview_report import (gaussian_render_record, gaussian_image_record,
                gaussian_reception_errors)
        from geometry_map_records import geometry_map_record
        from trajectory_records import trajectory_record, trajectory_path_record

    gaussian_observation = dict(enabled=parameters.get('gaussian.publish_preview', False),
        optical_frame=parameters.get('gaussian.preview_frame_id', 'gaussian_camera_optical'),
        map_frame=global_observation['map_frame'], samples=[], image_samples=[], errors=[])

    def receive_gaussian(message, mirror=False):
        try:
            value = (gaussian_image_record(message, stamp_ns) if mirror
                     else gaussian_render_record(message, stamp_ns))
            gaussian_observation['image_samples' if mirror else 'samples'].append(value)
        except Exception as error:
            gaussian_observation['errors'].append(str(error))

    def stamp_ns(stamp):
        return stamp.sec * 1000000000 + stamp.nanosec

    def receive_geometry(message):
        try:
            geometry_observation['samples'].append(geometry_map_record(message, stamp_ns))
        except Exception as error:
            geometry_observation['errors'].append(str(error))

    def pose_record(message, pose):
        return dict(stamp_ns=stamp_ns(message.header.stamp), frame=message.header.frame_id,
                    translation=[pose.position.x, pose.position.y, pose.position.z],
                    rotation_xyzw=[pose.orientation.x, pose.orientation.y,
                                   pose.orientation.z, pose.orientation.w])

    def receive_global(message):
        global_observation['global_poses'].append(pose_record(message, message.pose))

    def receive_tf(message):
        rows = []
        for transform in message.transforms:
            value = transform.transform
            rows.append(dict(stamp_ns=stamp_ns(transform.header.stamp),
                             parent=transform.header.frame_id, child=transform.child_frame_id,
                             translation=[value.translation.x, value.translation.y, value.translation.z],
                             rotation_xyzw=[value.rotation.x, value.rotation.y, value.rotation.z, value.rotation.w]))
        global_observation['tf_messages'].append(rows)

    latest_path = None
    peak_rss = 0

    pending_sizes = defaultdict(deque)
    padding_bytes = Counter()

    def input_callback(topic):
        def receive(data):
            received[topic] += 1
            if pending_sizes[topic]:
                payload = cdr_payload(data, pending_sizes[topic].popleft())
                padding_bytes[topic] += len(data) - len(payload)
                observed_hash[topic].update(payload)
        return receive

    for topic in expected:
        message = get_message(types[topic])
        depth = 20 if types[topic] == 'sensor_msgs/msg/Image' else 2000
        qos = QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)
        publishers[topic] = observer.create_publisher(message, topic, qos)
        subscriptions.append(observer.create_subscription(message, topic, input_callback(topic), qos, raw=True))
    clock = observer.create_publisher(Clock, '/clock', 10)

    def receive_odom(message):
        outputs['/aft_mapped_to_init'] += 1
        pose = message.pose.pose
        global_observation['raw_poses'].append(pose_record(message, pose))
        odometry.append([pose.position.x, pose.position.y, pose.position.z,
                         pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])

    def receive_cloud(message):
        outputs['/cloud_registered'] += 1
        cloud_sizes.append(message.width * message.height)
        semantic['/cloud_registered'].append(cloud_digest(message))

    def receive_image(message):
        outputs['/rgb_img'] += 1
        semantic['/rgb_img'].append(image_digest(message))

    def receive_path(message):
        nonlocal latest_path
        latest_path = message

    subscriptions += [observer.create_subscription(Odometry, '/aft_mapped_to_init', receive_odom, 2000),
                      observer.create_subscription(PointCloud2, '/cloud_registered', receive_cloud, 100),
                      observer.create_subscription(Image, '/rgb_img', receive_image, observer_image_depth),
                      observer.create_subscription(RosPath, '/path', receive_path, 10)]
    subscriptions += [observer.create_subscription(PoseStamped, '/global_pose', receive_global, 2000),
                      observer.create_subscription(TFMessage, '/tf', receive_tf, 2000)]
    if trajectory_observation['enabled']:
        from livo_atlas.msg import KeyframeTrajectory
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions += [
            observer.create_subscription(KeyframeTrajectory, '/keyframe_trajectory',
                                         lambda msg: trajectory_observation['samples'].append(
                                             trajectory_record(msg, stamp_ns)), qos),
            observer.create_subscription(RosPath, '/keyframe_path',
                                         lambda msg: trajectory_observation['path_samples'].append(
                                             trajectory_path_record(msg, stamp_ns)), qos),
        ]
    if geometry_observation['enabled']:
        from livo_atlas.msg import GeometryMap
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions.append(observer.create_subscription(
            GeometryMap, '/geometry_map', receive_geometry, qos))
    if gaussian_observation['enabled']:
        from livo_atlas.msg import GaussianRenderFrame
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscriptions += [
            observer.create_subscription(GaussianRenderFrame, '/gaussian_render', receive_gaussian, qos),
            observer.create_subscription(Image, '/gaussian_render/image',
                                         lambda msg: receive_gaussian(msg, True), qos),
        ]
    log_path = output / 'node.log'
    stderr_path = output / 'node-stderr.log'
    process = None
    try:
        with log_path.open('w') as log, stderr_path.open('w') as stderr_log:
            command = with_cpu_affinity(
                ['nice', '-n', '10', str(args.executable), '--ros-args', '--params-file', str(config)],
                args.cpu_affinity)
            process = subprocess.Popen(command, env=child_env,
                                       stdout=log, stderr=stderr_log)
            deadline = time.monotonic() + 15
            while time.monotonic() < deadline:
                rclpy.spin_once(observer, timeout_sec=.02)
                if process.poll() is not None:
                    raise RuntimeError('Node failed during startup: ' +
                                       '\n'.join(read_node_logs(output)))
                if all(pub.get_subscription_count() >= 2 for pub in publishers.values()):
                    # The mapper and the raw-payload observer request QoS independently.
                    mapper_reliability = {
                        topic: endpoint.qos_profile.reliability.short_key
                        for topic in publishers
                        for endpoint in observer.get_subscriptions_info_by_topic(topic)
                        if endpoint.node_name == 'laserMapping'}
                    if mapper_reliability.keys() == publishers.keys():
                        break
            else:
                raise TimeoutError('DDS inputs did not discover the required subscribers')
            mapping_affinity = psutil.Process(process.pid).cpu_affinity()
            # Allow output subscriptions and /clock discovery to settle.
            settle = time.monotonic() + 1
            while time.monotonic() < settle:
                message = Clock()
                message.clock.sec, message.clock.nanosec = divmod(start, 1000000000)
                clock.publish(message)
                rclpy.spin_once(observer, timeout_sec=.01)
            stream = open_bag(args.bag)
            began = time.monotonic()
            last_published_timestamp = start
            confirmed_running_until = began
            for topic, data, timestamp in sensor_messages(stream, mapper_topics):
                if timestamp >= start + round(args.duration * 1e9):
                    break
                due = began + (timestamp - start) * 1e-9 / args.rate
                while time.monotonic() < due:
                    rclpy.spin_once(observer, timeout_sec=min(.01, max(0, due - time.monotonic())))
                    if process.poll() is not None:
                        raise RuntimeError('Node exited during playback')
                message = Clock()
                message.clock.sec, message.clock.nanosec = divmod(timestamp, 1000000000)
                clock.publish(message)
                confirmed_running_until = time.monotonic()
                pending_sizes[topic].append(len(data))
                publishers[topic].publish(data)
                last_published_timestamp = timestamp
                rclpy.spin_once(observer, timeout_sec=0)
                peak_rss = max(peak_rss, psutil.Process(process.pid).memory_info().rss)
            playback_eof_steady_seconds = time.monotonic()
            playback_wall_s = playback_eof_steady_seconds - began
            input_span_s = (last_published_timestamp - start) * 1e-9
            del stream
            settle = time.monotonic() + 3
            while time.monotonic() < settle:
                rclpy.spin_once(observer, timeout_sec=.02)
                if process.poll() is not None:
                    raise RuntimeError('Node exited while draining inputs')
            process.send_signal(signal.SIGINT)
            process.wait(timeout=shutdown_timeout)
            # Drain the final already-published output samples.
            settle = time.monotonic() + .2
            while time.monotonic() < settle:
                rclpy.spin_once(observer, timeout_sec=.01)
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=30)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        observer.destroy_node()
        rclpy.shutdown()
    node_log = read_mapping_log(output)
    try:
        from .geometry_diagnostics import summarize_geometry_timings
    except ImportError:
        from geometry_diagnostics import summarize_geometry_timings
    geometry_timings = summarize_geometry_timings(node_log, np)
    node_counts = read_input_counts(node_log, topics)
    mismatches = count_mismatches(dict(expected), dict(received))
    expected_node = {topic: expected.get(topic, 0) for topic in topics.values()}
    node_mismatches = count_mismatches(expected_node, node_counts)
    payload_exact = all(expected_hash[topic].digest() == observed_hash[topic].digest() for topic in expected)
    node_output = output / 'node-output'
    debug_files = ['mat_pre.txt', 'mat_out.txt'] + (['imu.txt'] if imu_enabled else [])
    for name in debug_files:
        shutil.copy2(node_output / name, output / name)
    copy_trajectory(output, parameters)
    if keyframes_enabled:
        shutil.move(str(node_output / 'keyframes'), str(output / 'keyframes'))
    if args.save_products:
        for name in ('pcd', 'image', 'Colmap'):
            shutil.copytree(node_output / name, output / 'products' / name)
    arrays = {name: np.loadtxt(output / name, ndmin=2)
              for name in ['trajectory.tum'] + debug_files}
    finite = all(np.isfinite(value).all() for value in arrays.values())
    poses = arrays['trajectory.tum']
    trajectory_valid = (poses.shape[1] == 8 and len(poses) > 0 and
                        bool((np.diff(poses[:, 0]) > 0).all()) and
                        bool(np.allclose(np.linalg.norm(poses[:, 4:8], axis=1), 1, atol=1e-5)))
    clean = exited_cleanly(process.returncode, node_log)
    updates, timings = summarize_frontend_updates(node_log, np)
    published_updates = count_published_updates(node_log, updates)
    stage_timings, buffer_peaks, timing_capture = summarize_stage_timing_capture(node_log, np)
    timing_errors = stage_timing_errors(args.stage_timing, updates, stage_timings, timing_capture)
    lio, vio = updates['lio'], updates['vio']
    path_max_poses = read_path_max_poses(node_log)
    path_size = 0
    path_bytes = 0
    if latest_path is not None:
        path_size = len(latest_path.poses)
        path_bytes = len(serialize_message(latest_path))
        (output / 'path.json').write_text(json.dumps(
            trajectory_path_record(latest_path, stamp_ns)) + '\n')
    publication_issues = output_issues(published_updates['lio'], published_updates['vio'],
                                       dict(outputs), path_size, odometry, path_max_poses)
    if geometry_observation['enabled'] and not geometry_observation['samples']:
        geometry_observation['errors'].append('No geometry map messages received')
    gaussian_observation['errors'] = gaussian_reception_errors(gaussian_observation)
    (output / 'gaussian-publication.json').write_text(
        json.dumps(gaussian_observation, indent=2, allow_nan=False) + '\n')
    (output / 'global-output.json').write_text(json.dumps(global_observation, indent=2) + '\n')
    (output / 'keyframe-trajectory.json').write_text(
        json.dumps(trajectory_observation, indent=2) + '\n')
    (output / 'geometry-map.json').write_text(
        json.dumps(geometry_observation, indent=2) + '\n')
    (output / 'semantic-output.json').write_text(json.dumps(semantic, indent=2))
    np.savetxt(output / 'odometry.txt', np.asarray(odometry))
    summary = dict(passed=clean and not mismatches and not node_mismatches and payload_exact and finite and trajectory_valid and not publication_issues and not geometry_observation['errors'] and not gaussian_observation['errors'] and not timing_errors,
                   clean_shutdown=clean, returncode=process.returncode, duration_requested_s=args.duration,
                   gaussian_publish_preview=gaussian_observation['enabled'],
                   keyframes_enabled=keyframes_enabled,
                   submaps_enabled=parameters.get('submaps.enabled', False),
                   submap_mode=parameters.get('submaps.mode', 'keyframe_groups'),
                   geometry_enabled=parameters.get('submaps.geometry.enabled', False),
                   geometry_map_enabled=geometry_observation['enabled'],
                   geometry_map_samples=len(geometry_observation['samples']),
                   loop_closure_enabled=loop_enabled,
                   pose_graph_enabled=parameters.get('pose_graph.enabled', loop_enabled),
                   geometry_timing_seconds=geometry_timings,
                   playback_rate=args.rate, domain_id=args.domain, rmw=get_rmw_implementation_identifier(),
                   playback_started_steady_seconds=began,
                   playback_eof_steady_seconds=playback_eof_steady_seconds,
                   playback_confirmed_running_until_steady_seconds=confirmed_running_until,
                   playback_input_cutoff_steady_seconds=confirmed_running_until,
                   playback_input_cutoff_source='source_publish_begin',
                   joint_render_enabled=parameters.get('gaussian.joint_render_enabled', False),
                   joint_render_policy=parameters.get('gaussian.joint_render_policy', 'temporal'),
                   playback_wall_s=playback_wall_s, input_span_s=input_span_s,
                   requested_cpu_affinity=args.cpu_affinity, mapping_cpu_affinity=mapping_affinity,
                   image_queue_size=image_queue_size, observer_image_depth=observer_image_depth,
                   replay_publisher_reliability='reliable', input_observer_reliability='reliable',
                   mapper_input_reliability=mapper_reliability,
                   expected_input_counts=dict(expected), observed_counts=dict(received),
                   node_input_counts=node_counts, input_count_mismatches=mismatches,
                   node_input_count_mismatches=node_mismatches, input_serialized_payloads_exact=payload_exact,
                   input_cdr_padding_bytes=dict(padding_bytes),
                   outputs=dict(outputs), trajectory_rows=len(poses), path_size=path_size,
                   path_max_poses=path_max_poses, path_serialized_bytes=path_bytes,
                   lio_cycles=lio, vio_cycles=vio, timing_seconds=timings,
                   stage_timing_seconds=stage_timings, sensor_buffer_peaks=buffer_peaks,
                   stage_timing_capture=timing_capture,
                   stage_timing_errors=timing_errors,
                   sensor_input=read_sensor_input_stats(node_log),
                   ros_published_updates=published_updates,
                   output_issues=publication_issues,
                   arrays={name: dict(shape=list(value.shape), finite=bool(np.isfinite(value).all())) for name, value in arrays.items()},
                   peak_sampled_rss_mib=peak_rss / 1048576, default_threads=args.default_threads,
                   executable=str(args.executable), executable_sha256=file_digest(args.executable),
                   bag_metadata_sha256=file_digest(args.bag / 'metadata.yaml'),
                   cloud_sizes=cloud_sizes, odometry_rows=len(odometry),
                   files={str(path.relative_to(output)): file_digest(path) for path in output.rglob('*')
                          if path.is_file() and path.suffix in ('.txt', '.pcd', '.png')})
    (output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
    print(json.dumps({key: summary[key] for key in ('passed', 'trajectory_rows', 'lio_cycles', 'vio_cycles',
                     'node_input_count_mismatches', 'input_serialized_payloads_exact', 'peak_sampled_rss_mib')}, indent=2))
    if not summary['passed']:
        raise RuntimeError('Jazzy playback requires investigation; see summary.json')


if __name__ == '__main__':
    main()
