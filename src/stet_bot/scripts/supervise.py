#!/usr/bin/env python3
"""Own separate process groups and wait for actual ROS data between launches."""
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import psutil
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import JointState, LaserScan, Imu, CameraInfo, Image
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState
from tf2_ros import Buffer, TransformListener

stack = []
stopping = False


def interrupt(*_):
    global stopping
    stopping = True


def start(label, *args):
    if stopping:
        raise KeyboardInterrupt
    print('Starting', label, flush=True)
    proc = subprocess.Popen(['ros2', *args], start_new_session=True)
    stack.append((label, proc))
    return proc


def stop(label, proc):
    print('Stopping', label, flush=True)
    try:
        children = psutil.Process(proc.pid).children(recursive=True)
    except psutil.NoSuchProcess:
        children = []
    for sig, timeout in [(signal.SIGINT, 15), (signal.SIGTERM, 6), (signal.SIGKILL, 3)]:
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass
        if sig != signal.SIGINT:
            for child in children:
                try:
                    child.send_signal(sig)
                except psutil.NoSuchProcess:
                    pass
        try:
            proc.wait(timeout=timeout)
        except subprocess.TimeoutExpired:
            continue
        _, children = psutil.wait_procs(children, timeout=2)
        if not children:
            return


def tick(node, deadline):
    if stopping:
        raise KeyboardInterrupt
    for label, proc in stack:
        if proc.poll() is not None:
            raise RuntimeError(f'{label} exited with status {proc.returncode}')
    if time.monotonic() > deadline:
        raise TimeoutError('Startup deadline exceeded')
    rclpy.spin_once(node, timeout_sec=.1)


def run(node):
    conflicts = {'controller_manager', 'bt_navigator', 'amcl', 'basic_navigator',
                 'collision_monitor', 'courier_velocity_guard', 'ros_gz_bridge'}
    for process in psutil.process_iter(['cmdline']):
        args = process.info['cmdline'] or []
        if args and (args[0].startswith('gz sim') or '/lib/nav2_' in args[0]
                     or any(a.endswith('/stet_bot/mission') for a in args[:2])):
            raise RuntimeError(f'Existing stack detected (pid {process.pid}). Stop it first.')
    until = time.monotonic() + 2
    while time.monotonic() < until:
        tick(node, until + 1)
        if conflicts.intersection(node.get_node_names()):
            raise RuntimeError('Existing ROS stack detected. Stop it first.')
    tf = Buffer()
    listener = TransformListener(tf, node)
    pending = {'/wall_pose': PoseWithCovarianceStamped, '/scan': LaserScan, '/imu': Imu, '/joint_states': JointState,
               '/rgbd/image': Image, '/rgbd/depth_image': Image, '/rgbd/camera_info': CameraInfo}
    subs = [node.create_subscription(kind, topic, lambda msg, key=topic: pending.pop(key, None),
                                     qos_profile_sensor_data) for topic, kind in pending.items()]
    # VMware SVGA3D returns all-infinite GPU LiDAR scans on this lab VM.
    os.environ.setdefault('LIBGL_ALWAYS_SOFTWARE', '1')
    os.environ.setdefault('LP_NUM_THREADS', '2')
    start('Gazebo', 'launch', 'stet_bot', 'lab.launch.py',
          *(['gz_mode:=-s'] if sys.argv[1] == 'false' else []))
    deadline = time.monotonic() + 120
    controllers = {'arm_controller', 'hand_controller', 'joint_state_broadcaster'}
    while pending or not tf.can_transform('odom', 'base_footprint', rclpy.time.Time()):
        tick(node, deadline)
    for sub in subs:
        node.destroy_subscription(sub)
    print('Received scan, IMU, RGB, depth, intrinsics, joints and odom TF', flush=True)
    client = node.create_client(ListControllers, '/controller_manager/list_controllers')
    while controllers:
        tick(node, deadline)
        if client.wait_for_service(timeout_sec=.4):
            future = client.call_async(ListControllers.Request())
            while not future.done():
                tick(node, deadline)
            controllers -= {c.name for c in future.result().controller if c.state == 'active'}
            time.sleep(.25)
    print('All three controllers active', flush=True)
    node.destroy_client(client)
    start('Nav2', 'launch', 'stet_bot', 'navigation.launch.py')
    deadline = time.monotonic() + 120
    for name in ('amcl', 'bt_navigator', 'collision_monitor'):
        active(node, name, deadline)
    while not tf.can_transform('map', 'base_footprint', rclpy.time.Time()):
        tick(node, deadline)
    print('Map to base TF ready', flush=True)
    mission = start('mission', 'run', 'stet_bot', 'mission', '--ros-args', '-p', 'use_sim_time:=true')
    deadline = time.monotonic() + 1200
    while mission.poll() is None:
        if stopping:
            raise KeyboardInterrupt
        if any(proc.poll() is not None for _, proc in stack[:-1]):
            raise RuntimeError('A required launch exited')
        if time.monotonic() > deadline:
            raise TimeoutError('Mission exceeded 20 minutes')
        time.sleep(.2)
    return mission.returncode


def active(node, name, deadline):
    client = node.create_client(GetState, '/' + name + '/get_state')
    while True:
        tick(node, deadline)
        if not client.wait_for_service(timeout_sec=.4):
            continue
        future = client.call_async(GetState.Request())
        while not future.done():
            tick(node, deadline)
        if future.result().current_state.label == 'active':
            print(name, 'active', flush=True)
            node.destroy_client(client)
            return
        time.sleep(.25)


if __name__ == '__main__':
    with (Path.home() / '.stet_bot.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        signal.signal(signal.SIGINT, interrupt)
        signal.signal(signal.SIGTERM, interrupt)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('courier_supervisor')
        try:
            sys.exit(run(node))
        except KeyboardInterrupt:
            pass
        finally:
            for stage in reversed(stack):
                stop(*stage)
            node.destroy_node()
            rclpy.shutdown()
