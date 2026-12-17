#!/usr/bin/env python3
"""Own separate process groups and wait for actual ROS data between launches."""
import fcntl
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Path as Trail, OccupancyGrid
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseStamped
import psutil
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import JointState, LaserScan, Imu, CameraInfo, Image
from controller_manager_msgs.srv import ListControllers
from lifecycle_msgs.srv import GetState, ChangeState
from lifecycle_msgs.msg import Transition
from tf2_ros import TransformException, Buffer, TransformListener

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
            # ros2 launch forwards SIGINT to its nodes. Signalling the group
            # too would interrupt their cleanup a second time.
            if sig == signal.SIGINT and proc.args[1] == 'launch':
                # ros_gz_sim starts the simulator through a shell. That
                # shell does not forward launch's SIGINT to the simulator.
                if label == 'Gazebo':
                    for child in children:
                        try:
                            args = child.cmdline()
                            if args and args[0].startswith('gz sim '):
                                child.send_signal(sig)
                                child.wait(timeout=3)
                                break
                        except (psutil.NoSuchProcess, psutil.TimeoutExpired):
                            continue
                proc.send_signal(sig)
            else:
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


def mapping_scan(node):
    # camera_mast is 10 mm radius at (+.35, +.14) relative to lidar.
    # Allow one range bin for quantisation. Never clear space behind the mast.
    pub = node.create_publisher(LaserScan, '/slam_scan', 10)

    def remove_mast(scan):
        for i, distance in enumerate(scan.ranges):
            angle = scan.angle_min + i * scan.angle_increment
            if math.hypot(distance * math.cos(angle) - .35,
                          distance * math.sin(angle) - .14) <= .020:
                scan.ranges[i] = math.nan
        pub.publish(scan)

    node.create_subscription(LaserScan, '/scan', remove_mast, qos_profile_sensor_data)


def show_demo(node, tf, config):
    trail = Trail()
    trail.header.frame_id = 'map'
    pub = node.create_publisher(Trail, '/travelled_path', 1)

    def sample():
        try:
            transform = tf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException:
            return
        pos = transform.transform.translation
        trail.header.stamp = transform.header.stamp
        if trail.poses:
            last = trail.poses[-1].pose.position
            if math.hypot(pos.x - last.x, pos.y - last.y) < .025:
                return
        pose = PoseStamped(header=transform.header)
        pose.pose.position.x, pose.pose.position.y = pos.x, pos.y
        pose.pose.orientation = transform.transform.rotation
        trail.poses.append(pose)
        if len(trail.poses) > 3000:
            trail.poses.pop(0)

    node.create_timer(.2, sample)
    node.create_timer(.5, lambda: pub.publish(trail) if trail.poses else None)
    start('RViz', 'run', 'rviz2', 'rviz2', '-d', str(config / 'demo.rviz'),
          '--ros-args', '-p', 'use_sim_time:=true', '-r', '__node:=courier_rviz')
    deadline = time.monotonic() + 60
    pending = {'/map', '/scan', '/robot_description', '/travelled_path', '/plan'}
    while pending:
        tick(node, deadline)
        for topic in pending.copy():
            if any(info.node_name == 'courier_rviz'
                   for info in node.get_subscriptions_info_by_topic(topic)):
                pending.remove(topic)
    print('RViz map, LiDAR, robot and paths connected', flush=True)


def survey(node):
    # Drive along the clear centre aisle, stopping well before the pickup table.
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    deadline = time.monotonic() + 150
    while not client.wait_for_server(timeout_sec=.2):
        tick(node, deadline)
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x = 1.0
    goal.pose.pose.orientation.w = 1.0
    print('Starting 1 m mapping drive', flush=True)
    request = client.send_goal_async(goal)
    while not request.done():
        tick(node, deadline)
    handle = request.result()
    if not handle.accepted:
        raise RuntimeError('Mapping goal rejected')
    result = handle.get_result_async()
    try:
        while not result.done():
            tick(node, deadline)
    finally:
        if not result.done():
            handle.cancel_goal_async()
    if result.result().status != GoalStatus.STATUS_SUCCEEDED:
        raise RuntimeError(f'Mapping drive failed: {result.result().status}')
    client.destroy()
    print('Mapping drive complete. SLAM remains live until Ctrl+C.', flush=True)
    while True:
        tick(node, math.inf)


def run(node):
    demo = len(sys.argv) > 2
    mode = sys.argv[2] if demo else 'navigation'
    config = Path(get_package_share_directory('stet_bot')) / 'config'

    conflicts = {'slam_toolbox', 'map_server', 'controller_manager', 'bt_navigator', 'amcl', 'basic_navigator',
                 'collision_monitor', 'courier_velocity_guard', 'ros_gz_bridge'}
    for process in psutil.process_iter(['cmdline']):
        args = process.info['cmdline'] or []
        if args and (args[0].startswith('gz sim') or '/lib/nav2_' in args[0]
                     or any(a.endswith('/stet_bot/mission') for a in args[:2])):
            raise RuntimeError(f'Existing stack detected (pid {process.pid}). Stop it first.')
    until = time.monotonic() + 2
    while time.monotonic() < until:
        tick(node, until + 1)
        if conflicts.intersection(node.get_node_names()) or node.count_publishers('/map'):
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
    # A stalled Gazebo server can open its GUI without starting the world.
    # Retry only before the first clock tick, with no Nav2 or mission running.
    for attempt in range(2):
        start('Gazebo', 'launch', 'stet_bot', 'lab.launch.py',
              *(['gz_mode:=-s'] if sys.argv[1] == 'false' else []))
        deadline = time.monotonic() + 120
        while node.get_clock().now().nanoseconds == 0:
            tick(node, deadline)
            if attempt == 0 and time.monotonic() > deadline - 75:
                print('No Gazebo clock in 45 s. Stopping before one retry.', flush=True)
                stop(*stack.pop())
                if any((p.info['cmdline'] or [''])[0].startswith('gz sim')
                       for p in psutil.process_iter(['cmdline'])):
                    raise RuntimeError('Gazebo still running. Cannot retry safely.')
                break
        else:
            break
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
    if tf.can_transform('map', 'odom', rclpy.time.Time()):
        raise RuntimeError('Another map to odom publisher is already running')
    if mode == 'slam':
        mapping_scan(node)
        maps = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        sub = node.create_subscription(OccupancyGrid, '/map', maps.append, qos)
        start('SLAM Toolbox', 'launch', 'slam_toolbox', 'online_async_launch.py',
              'use_sim_time:=true', 'autostart:=false', 'slam_params_file:=' + str(config / 'slam.yaml'))
        deadline = time.monotonic() + 120
        transitions = node.create_client(ChangeState, '/slam_toolbox/change_state')
        while not transitions.wait_for_service(timeout_sec=.2):
            tick(node, deadline)
        for step in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            request = ChangeState.Request()
            request.transition.id = step
            future = transitions.call_async(request)
            while not future.done():
                tick(node, deadline)
            if not future.result().success:
                raise RuntimeError(f'SLAM lifecycle transition {step} failed')
        node.destroy_client(transitions)
        active(node, 'slam_toolbox', deadline)
        while not maps or not maps[-1].data or not tf.can_transform('map', 'base_footprint', rclpy.time.Time()):
            tick(node, deadline)
        node.destroy_subscription(sub)
        print('SLAM map ready', flush=True)
    else:
        start('Nav2 localization', 'launch', 'stet_bot', 'navigation.launch.py', 'stage:=localization')
        deadline = time.monotonic() + 90
        while not tf.can_transform('map', 'base_footprint', rclpy.time.Time()):
            tick(node, deadline)
        active(node, 'amcl', deadline)
    start('Nav2', 'launch', 'stet_bot', 'navigation.launch.py', 'stage:=servers')
    deadline = time.monotonic() + 120
    for name in ('bt_navigator', 'collision_monitor'):
        active(node, name, deadline)
    while not tf.can_transform('map', 'base_footprint', rclpy.time.Time()):
        tick(node, deadline)
    print('Map to base TF ready', flush=True)
    if demo:
        show_demo(node, tf, config)
    if mode == 'slam':
        return survey(node)
    mission = start('mission', 'run', 'stet_bot', 'mission', '--ros-args', '-p', 'use_sim_time:=true')
    deadline = time.monotonic() + 1200
    while mission.poll() is None:
        if stopping:
            raise KeyboardInterrupt
        if any(proc.poll() is not None for _, proc in stack[:-1]):
            raise RuntimeError('A required launch exited')
        if time.monotonic() > deadline:
            raise TimeoutError('Mission exceeded 20 minutes')
        rclpy.spin_once(node, timeout_sec=.1)
    return mission.returncode


def active(node, name, deadline):
    client = node.create_client(GetState, '/' + name + '/get_state')
    while True:
        tick(node, deadline)
        if not client.wait_for_service(timeout_sec=.4):
            continue
        future = client.call_async(GetState.Request())
        # A get_state response can be lost during initial DDS discovery.
        reply_by = time.monotonic() + 3
        while not future.done() and time.monotonic() < reply_by:
            tick(node, deadline)
        if not future.done():
            client.remove_pending_request(future)
            continue
        if future.result().current_state.label == 'active':
            print(name, 'active', flush=True)
            node.destroy_client(client)
            return
        time.sleep(.25)


if __name__ == '__main__':
    with (Path.home() / '.stet_bot.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            sys.exit('A stet_bot demo or mission is already running. Stop it first.')
        signal.signal(signal.SIGINT, interrupt)
        signal.signal(signal.SIGTERM, interrupt)
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node('courier_supervisor', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        try:
            sys.exit(run(node))
        except KeyboardInterrupt:
            pass
        finally:
            for stage in reversed(stack):
                stop(*stage)
            node.destroy_node()
            rclpy.shutdown()
