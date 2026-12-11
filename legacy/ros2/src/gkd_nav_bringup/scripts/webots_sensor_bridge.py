#!/usr/bin/env python3
"""Webots -> ROS 2 sensor bridge that mimics the MID-360 driver topics.

Connects to an <extern> Webots robot, steps the simulation in lock step and publishes
  /clock         simulation time (all other nodes run with use_sim_time:=true)
  /livox/imu     sensor_msgs/Imu, acceleration in g like the official driver
  /livox/lidar   livox_ros_driver2/CustomMsg
and drives the four omni wheels from /cmd_vel (geometry_msgs/Twist, body frame
x forward, y left, yaw rate counter-clockwise). The command stops after `cmd_timeout`.

A Webots lidar frame is sampled at one simulation instant, so there is no motion
distortion. The per-point time stamps are therefore compressed into `scan_span`
seconds (default 1 ms) instead of the real 100 ms sweep; spreading them over 100 ms
would make Point-LIO undistort a motion that did not happen inside the frame.
"""
import collections
import ctypes
import math
import os
import struct
import sys
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, Twist
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from visualization_msgs.msg import Marker

POINT_DTYPE = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                        ('layer', '<i4'), ('t', '<f4')])  # Webots LidarPoint, 20 bytes


def to_time(ns):
    return Time(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def quat_from_matrix(r):
    """Quaternion (x, y, z, w) from a 3x3 rotation matrix."""
    t = r[0, 0] + r[1, 1] + r[2, 2]
    if t > 0:
        k = 0.5 / math.sqrt(t + 1.0)
        return ((r[2, 1] - r[1, 2]) * k, (r[0, 2] - r[2, 0]) * k, (r[1, 0] - r[0, 1]) * k, 0.25 / k)
    i = int(np.argmax(np.diag(r)))
    j, k2 = (i + 1) % 3, (i + 2) % 3
    k = 2.0 * math.sqrt(1.0 + r[i, i] - r[j, j] - r[k2, k2])
    q = [0.0] * 4
    q[i] = 0.25 * k
    q[j] = (r[j, i] + r[i, j]) / k
    q[k2] = (r[k2, i] + r[i, k2]) / k
    q[3] = (r[k2, j] - r[j, k2]) / k
    return tuple(q)


def main():
    rclpy.init(args=sys.argv)
    node = Node('webots_sensor_bridge')
    p = {name: node.declare_parameter(name, default).value for name, default in {
        'webots_url': 'tcp://localhost:1234/ROBO',
        'lidar_name': 'lidar', 'gyro_name': 'gyro', 'accelerometer_name': 'accelerometer',
        'frame_id': 'livox_frame',
        'lidar_period_ms': 100,
        'acceleration_scale': 9.81,  # m/s^2 per g; must equal point_lio acceleration_scale
        'point_stride': 2,           # keep every n-th finite point (MID-360 is ~20k/frame)
        'scan_span': 0.001,          # seconds the point offset_time values are spread over
        # 'point_time': stamp each point with the acquisition time Webots reports (real
        # sweep span, no assumption about the step). 'step_end': old behaviour, the whole
        # frame is squeezed into scan_span and ends at the current step.
        'lidar_time': 'step_end',
        'min_range': 0.0,
        'wheel_names': ['wheel_fl', 'wheel_fr', 'wheel_bl', 'wheel_br'],
        'wheel_x': [0.2, 0.2, -0.2, -0.2],   # wheel centres in the robot frame, metres
        'wheel_y': [0.2, -0.2, 0.2, -0.2],
        'wheel_radius': 0.0762,
        'cmd_timeout': 0.5,                  # seconds without /cmd_vel before stopping
        'ground_truth': True,                # publish the Webots pose for localization checks
        'sensor_offset': [0.0, 0.0, 0.574],  # IMU position in the Webots robot frame
        'odom_frame': 'odom',
        'ground_truth_path_length': 4000,
        # Sensor imperfections (ground truth is unaffected). All values are ESTIMATES for a
        # MID-360 class sensor, not taken from a datasheet; replace them with measured ones.
        'sensor_noise': True,        # master switch; False publishes ideal data
        'noise_seed': -1,            # >= 0 makes the noise repeatable
        'gyro_noise': 0.005,         # rad/s, white noise std per sample
        'gyro_bias': 0.003,          # rad/s, std of the constant turn-on bias per axis
        'gyro_bias_walk': 0.0005,    # rad/s per sqrt(s), bias random walk
        'accel_noise': 0.03,         # m/s^2, white noise std per sample
        'accel_bias': 0.03,          # m/s^2, std of the constant turn-on bias per axis
        'accel_bias_walk': 0.002,    # m/s^2 per sqrt(s), bias random walk
        'lidar_range_noise': 0.0,    # m, range noise std along the ray (0.02 made terrain_map steps fail)
        'lidar_outlier_ratio': 0.0,  # share of points replaced by a spurious return (0.003 tried)
    }.items()}
    log = node.get_logger()

    # The container needs no Webots install: the ROS driver ships a matching libController.
    os.environ.setdefault('WEBOTS_HOME', get_package_prefix('webots_ros2_driver'))
    os.environ['WEBOTS_CONTROLLER_URL'] = p['webots_url']
    from controller import Supervisor
    from controller.wb import wb

    clock_pub = node.create_publisher(Clock, '/clock', 10)
    imu_pub = node.create_publisher(Imu, 'livox/imu', qos_profile_sensor_data)
    lidar_pub = node.create_publisher(CustomMsg, 'livox/lidar', qos_profile_sensor_data)

    log.info(f"connecting to {p['webots_url']} (blocks until Webots accepts)")
    robot = Supervisor()
    dt = int(robot.getBasicTimeStep())
    if dt > 20:
        log.warn(f'basicTimeStep is {dt} ms; set it to 5 ms for a 200 Hz IMU '
                 '(Point-LIO rejects IMU gaps above 50 ms)')
    lidar = robot.getDevice(p['lidar_name'])
    gyro = robot.getDevice(p['gyro_name'])
    accel = robot.getDevice(p['accelerometer_name'])
    for key, dev in (('lidar_name', lidar), ('gyro_name', gyro), ('accelerometer_name', accel)):
        if dev is None:
            log.error(f'device "{p[key]}" not found in the Webots robot')
            sys.exit(1)
    period = max(dt, int(round(p['lidar_period_ms'] / dt)) * dt)
    lidar.enable(period)
    lidar.enablePointCloud()
    gyro.enable(dt)
    accel.enable(dt)
    count = lidar.getHorizontalResolution() * lidar.getNumberOfLayers()
    wheels = [robot.getDevice(n) for n in p['wheel_names']]
    if any(w is None for w in wheels):
        log.error(f"wheel motors {p['wheel_names']} not found in the Webots robot")
        sys.exit(1)
    for w in wheels:
        w.setPosition(float('inf'))
        w.setVelocity(0.0)
    # Wheel i rolls along (dx, dy) = rotate(axis toward the centre, -90 deg); its rim speed
    # is the dot product of that direction with the body velocity at the wheel centre.
    wheel_dirs = []
    for x, y in zip(p['wheel_x'], p['wheel_y']):
        r = (x * x + y * y) ** 0.5
        wheel_dirs.append((-y / r, x / r))  # rolling direction: axis (toward centre) rotated -90 deg
    wheel_radius = float(p['wheel_radius'])
    cmd = {'v': (0.0, 0.0, 0.0), 'time': -1e9}

    def on_cmd(m):
        cmd['v'] = (m.linear.x, m.linear.y, m.angular.z)
        cmd['time'] = robot.getTime()

    node.create_subscription(Twist, 'cmd_vel', on_cmd, 10)
    # Ground truth: IMU pose in the frame of its first sample, which is the odom frame of Point-LIO.
    gt = {'node': None, 'p0': None, 'r0': None, 'hist': collections.deque(maxlen=800), 'poses': []}
    if p['ground_truth']:
        try:
            gt['node'] = robot.getSelf()
        except Exception as exc:  # noqa: BLE001
            log.warn(f'ground truth disabled: {exc}')
        if gt['node'] is None:
            log.warn('ground truth disabled: set `supervisor TRUE` on the ROBO robot in the world')
    odom_frame = p['odom_frame']
    gt_odom_pub = node.create_publisher(Odometry, 'ground_truth/odometry', 10)
    gt_path_pub = node.create_publisher(Path, 'ground_truth/path', 1)
    err_pub = node.create_publisher(Marker, 'localization/error', 1)
    offset = np.array(p['sensor_offset'], dtype=float)
    gt_path = Path()
    gt_path.header.frame_id = odom_frame

    def sample_ground_truth(ns, stamp):
        n = gt['node']
        pos = np.array(n.getPosition())
        rot = np.array(n.getOrientation()).reshape(3, 3)
        pos = pos + rot @ offset
        if gt['p0'] is None:
            gt['p0'], gt['r0'] = pos, rot
        rel_p = gt['r0'].T @ (pos - gt['p0'])
        rel_r = gt['r0'].T @ rot
        q = quat_from_matrix(rel_r)
        gt['hist'].append((ns, rel_p, rel_r))
        m = Odometry()
        m.header.stamp, m.header.frame_id, m.child_frame_id = stamp, odom_frame, 'ground_truth'
        m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z = map(float, rel_p)
        m.pose.pose.orientation.x, m.pose.pose.orientation.y = q[0], q[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = q[2], q[3]
        gt_odom_pub.publish(m)
        return m.pose.pose

    def on_estimate(m):
        if not gt['hist']:
            return
        ns = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        t_ns, g_p, g_r = min(gt['hist'], key=lambda h: abs(h[0] - ns))
        if abs(t_ns - ns) > 20_000_000:
            return
        e = m.pose.pose
        est_p = np.array([e.position.x, e.position.y, e.position.z])
        x, y, z, w = e.orientation.x, e.orientation.y, e.orientation.z, e.orientation.w
        est_r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                          [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                          [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        pos_err = float(np.linalg.norm(est_p - g_p))
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(g_r.T @ est_r) - 1) / 2))))
        mk = Marker()
        mk.header.stamp, mk.header.frame_id = m.header.stamp, odom_frame
        mk.ns, mk.id, mk.type, mk.action = 'localization_error', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = e.position.x, e.position.y, e.position.z + 0.8
        mk.pose.orientation.w = 1.0
        mk.scale.z = 0.25
        mk.color.r = mk.color.g = mk.color.b = mk.color.a = 1.0
        mk.text = f'position error {pos_err * 100:.1f} cm\nrotation error {ang:.2f} deg'
        err_pub.publish(mk)

    node.create_subscription(Odometry, 'point_lio/odometry', on_estimate, 10)
    last_path_ns = [0]

    log.info(f'connected: dt={dt} ms, lidar {count} points every {period} ms')

    stride = max(1, int(p['point_stride']))
    span_ns = max(0, int(round(p['scan_span'] * 1e9)))
    scale = float(p['acceleration_scale'])

    noisy = bool(p['sensor_noise'])
    rng = np.random.default_rng(None if int(p['noise_seed']) < 0 else int(p['noise_seed']))
    dt_s = dt * 1e-3
    gyro_bias = rng.normal(0.0, p['gyro_bias'], 3) if noisy else np.zeros(3)
    accel_bias = rng.normal(0.0, p['accel_bias'], 3) if noisy else np.zeros(3)
    if noisy:
        log.info(f'sensor noise on (estimated values): gyro {p["gyro_noise"]} rad/s, bias '
                 f'{np.round(gyro_bias, 4).tolist()}; accel {p["accel_noise"]} m/s^2, bias '
                 f'{np.round(accel_bias, 4).tolist()}; lidar range {p["lidar_range_noise"]} m, '
                 f'outliers {p["lidar_outlier_ratio"]}')
    frame = p['frame_id']
    last_marker = None
    frames, build_time, wall0 = 0, 0.0, time.monotonic()
    point_time = p['lidar_time'] == 'point_time'
    warned_clock = False
    spread_max = lag_min = lag_max = None

    while robot.step(dt) != -1 and rclpy.ok():
        ns = int(round(robot.getTime() * 1e9))
        stamp = to_time(ns)
        clock_pub.publish(Clock(clock=stamp))
        rclpy.spin_once(node, timeout_sec=0.0)
        if gt['node'] is not None:
            pose = sample_ground_truth(ns, stamp)
            if ns - last_path_ns[0] >= 100_000_000:  # path points every 0.1 s
                last_path_ns[0] = ns
                ps = PoseStamped()
                ps.header.stamp, ps.header.frame_id, ps.pose = stamp, odom_frame, pose
                gt_path.poses.append(ps)
                del gt_path.poses[:-int(p['ground_truth_path_length'])]
                gt_path.header.stamp = stamp
                gt_path_pub.publish(gt_path)
        vx, vy, wz = cmd['v'] if robot.getTime() - cmd['time'] <= p['cmd_timeout'] else (0., 0., 0.)
        for w, (dx, dy), x, y in zip(wheels, wheel_dirs, p['wheel_x'], p['wheel_y']):
            w.setVelocity((dx * (vx - wz * y) + dy * (vy + wz * x)) / wheel_radius)

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, frame
        imu.orientation_covariance[0] = -1.0  # no orientation estimate
        g = np.array(gyro.getValues())
        a = np.array(accel.getValues())
        if noisy:
            gyro_bias += rng.normal(0.0, p['gyro_bias_walk'] * math.sqrt(dt_s), 3)
            accel_bias += rng.normal(0.0, p['accel_bias_walk'] * math.sqrt(dt_s), 3)
            g = g + gyro_bias + rng.normal(0.0, p['gyro_noise'], 3)
            a = a + accel_bias + rng.normal(0.0, p['accel_noise'], 3)
        gx, gy, gz = g.tolist()
        ax, ay, az = a.tolist()
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = gx, gy, gz
        imu.linear_acceleration.x = ax / scale
        imu.linear_acceleration.y = ay / scale
        imu.linear_acceleration.z = az / scale
        imu_pub.publish(imu)  # before the scan, so the scan end is covered by IMU data

        ptr = wb.wb_lidar_get_point_cloud(lidar._tag)
        if not ptr:
            continue
        address = ctypes.cast(ptr, ctypes.c_void_p).value
        marker = struct.unpack('<f', ctypes.string_at(address + 16, 4))[0]  # point 0 time
        if marker == last_marker:
            continue  # no new lidar frame this step
        last_marker = marker

        started = time.perf_counter()
        cloud = np.frombuffer(ctypes.string_at(address, count * POINT_DTYPE.itemsize),
                              dtype=POINT_DTYPE)
        keep = np.isfinite(cloud['x']) & np.isfinite(cloud['y']) & np.isfinite(cloud['z'])
        if p['min_range'] > 0.0:
            keep &= (cloud['x'] ** 2 + cloud['y'] ** 2 + cloud['z'] ** 2) >= p['min_range'] ** 2
        cloud = cloud[keep][::stride]
        if cloud.size == 0:
            continue
        if noisy:
            cloud = cloud.copy()
            xyz = np.stack([cloud['x'], cloud['y'], cloud['z']], axis=1).astype(np.float64)
            r = np.linalg.norm(xyz, axis=1)
            new_r = r + rng.normal(0.0, p['lidar_range_noise'], r.size)
            spurious = rng.random(r.size) < p['lidar_outlier_ratio']
            if spurious.any():  # a return from dust or a reflection, somewhere before the surface
                low = np.minimum(max(p['min_range'], 0.5), r[spurious])
                new_r[spurious] = rng.uniform(low, r[spurious])
            xyz *= (np.maximum(new_r, 0.0) / np.maximum(r, 1e-9))[:, None]
            cloud['x'], cloud['y'], cloud['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        t = cloud['t'].astype(np.float64)
        spread = t.max() - t.min()
        now = ns * 1e-9
        lag_lo, lag_hi = now - t.max(), now - t.min()
        spread_max = spread if spread_max is None else max(spread_max, spread)
        lag_min = lag_lo if lag_min is None else min(lag_min, lag_lo)
        lag_max = lag_hi if lag_max is None else max(lag_max, lag_hi)
        use_point_time = point_time
        if use_point_time and not (-1e-3 <= lag_lo and lag_hi <= 0.5 and spread <= 0.2):
            # The reported times are not on the simulation clock; do not trust them.
            if not warned_clock:
                warned_clock = True
                log.warn(f'point times unusable (spread {spread:.4f}s, now-t in '
                         f'[{lag_lo:.4f}, {lag_hi:.4f}]s); falling back to step_end')
            use_point_time = False
        if use_point_time:
            # offset_time = real acquisition time minus the first point's time (ns).
            origin_s = float(t.min())
            offsets = np.round((t - origin_s) * 1e9).astype(np.uint32)
            base_ns = int(round(origin_s * 1e9))
        else:
            rel = (t - t.min()) / spread if spread > 0 else np.zeros_like(t)
            offsets = (rel * span_ns).astype(np.uint32)
            base_ns = ns - int(offsets.max())  # last point lands on the current step

        msg = CustomMsg()
        msg.header.stamp, msg.header.frame_id = stamp, frame
        msg.timebase = base_ns
        msg.point_num = int(cloud.size)
        msg.lidar_id = 0
        msg.points = [CustomPoint(x=x, y=y, z=z, reflectivity=100, tag=0, line=int(ly),
                                  offset_time=int(o))
                      for x, y, z, ly, o in zip(cloud['x'].tolist(), cloud['y'].tolist(),
                                                cloud['z'].tolist(), cloud['layer'].tolist(),
                                                offsets.tolist())]
        lidar_pub.publish(msg)

        frames += 1
        build_time += time.perf_counter() - started
        if frames % 50 == 0:
            log.info(f'{frames} frames, {len(msg.points)} points/frame, '
                     f'{build_time / frames * 1e3:.1f} ms/frame to build, '
                     f'lidar_time={"point_time" if use_point_time else "step_end"} '
                     f'spread<={spread_max:.4f}s now-t in [{lag_min:.4f}, {lag_max:.4f}]s, '
                     f'sim {ns * 1e-9:.1f}s in {time.monotonic() - wall0:.1f}s wall')

    log.info('Webots connection closed')
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
