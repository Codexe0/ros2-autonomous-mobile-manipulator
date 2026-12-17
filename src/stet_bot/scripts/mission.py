#!/usr/bin/env python3
"""Run from the specified home pose in a freshly started lab world."""
import math
import re
import subprocess
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from collections import deque

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose, PoseStamped
from lifecycle_msgs.srv import GetState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes
from nav2_msgs.msg import CollisionMonitorState
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState, LaserScan
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from tf2_ros import Buffer, TransformListener


def arm_angles(x, y, z):
    """Finger centre in base_footprint, metres. Positive pitch points down."""
    radial = math.hypot(x - .12, y) - .0725
    down = .315 - z
    cosine = (radial**2 + down**2 - .20**2 - .18**2) / (2 * .20 * .18)
    if abs(cosine) > 1:
        raise ValueError(f'Outside arm workspace: {(x, y, z)}')
    elbow = math.acos(cosine)
    shoulder = math.atan2(down, radial) - math.atan2(.18 * math.sin(elbow), .20 + .18 * cosine)
    return [math.atan2(y, x - .12), shoulder, elbow, -shoulder - elbow]


def world_pose(model):
    """Read model XYZ and RPY from Gazebo CLI output."""
    raw = subprocess.check_output(
        ['gz', 'model', '-m', model, '--pose'],
        text=True,
        timeout=12
    )

    match = re.search(
        r'Pose\s*\[ XYZ.*?\]\s*\[ RPY.*?\]:\s*'
        r'\[([^\]]+)\]\s*\[([^\]]+)\]',
        raw,
        re.DOTALL
    )

    if not match:
        raise RuntimeError(
            f'Could not parse {model} pose from Gazebo output: {raw}'
        )

    try:
        xyz = [float(v) for v in match.group(1).split()]
        rpy = [float(v) for v in match.group(2).split()]
    except ValueError as exc:
        raise RuntimeError(f'Invalid numeric pose for {model}: {raw}') from exc

    pose = np.array([xyz, rpy], dtype=float)

    if pose.shape != (2, 3) or not np.isfinite(pose).all():
        raise RuntimeError(f'Invalid pose dimensions or values for {model}: {raw}')

    return pose


def world_position(model):
    return tuple(world_pose(model)[0])


def rotation(rpy):
    r, p, y = rpy
    cr, cp, cy = np.cos([r, p, y])
    sr, sp, sy = np.sin([r, p, y])
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])


def delivery_geometry():
    path = Path(get_package_share_directory('stet_bot')) / 'worlds/room.sdf'
    world = ET.parse(path).getroot().find('world')
    def box(name):
        model = world.find(f"model[@name='{name}']")
        link = model.find('link')
        solid = link.find('collision')
        if link.find('pose') is not None or solid.find('pose') is not None:
            raise ValueError(f'Update delivery geometry for offset {name} collision')
        return np.array(model.findtext('pose').split(), float), np.array(
            solid.findtext('geometry/box/size').split(), float)
    table, size = box('delivery')
    if np.any(table[3:5]):
        raise ValueError('Delivery surface must be level')
    return table, size, box('parcel')[1]


class Courier(BasicNavigator):
    def __init__(self):
        super().__init__()
        self.move_group = ActionClient(self, MoveGroup, 'move_action')
        self.hand_pub = self.create_publisher(JointTrajectory, 'hand_controller/joint_trajectory', 5)
        self.slides = None
        self.create_subscription(JointState, '/joint_states', self.joint_feedback, qos_profile_sensor_data)
        self.frames = {}
        self.cv = CvBridge()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.delivery_obstacle = None
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                                 self.monitor_event, 10)
        for key, msg_type, topic in [('rgb', Image, 'image'), ('depth', Image, 'depth_image'),
                                     ('info', CameraInfo, 'camera_info')]:
            self.create_subscription(msg_type, '/rgbd/' + topic,
                                     lambda msg, k=key: self.frames.update({k: msg}), qos_profile_sensor_data)

    def monitor_event(self, msg):
        self.info(f'Collision monitor: action={msg.action_type}, polygon={msg.polygon_name}')

    def require_monitor(self):
        client = self.create_client(GetState, '/collision_monitor/get_state')
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Collision monitor lifecycle service unavailable')
            future = client.call_async(GetState.Request())
            rclpy.spin_until_future_complete(self, future, timeout_sec=5)
            if not future.done() or future.result().current_state.label != 'active':
                raise RuntimeError('Collision monitor is not active')
            publishers = self.get_publishers_info_by_topic('/cmd_vel')
            names = {p.node_name for p in publishers}
            self.info(f'Final /cmd_vel publisher endpoints: {sorted(names)}')
            if 'collision_monitor' not in names or names - {'collision_monitor', 'docking_server'}:
                raise RuntimeError('Unexpected /cmd_vel routing; check for competing controllers')
        finally:
            self.destroy_client(client)
        scans = deque(maxlen=3)
        sub = self.create_subscription(LaserScan, '/scan', lambda msg: scans.append(msg), qos_profile_sensor_data)
        try:
            deadline = time.monotonic() + 25
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=.1)
                for scan in reversed(scans):
                    stamp = rclpy.time.Time.from_msg(scan.header.stamp)
                    age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
                    if scan is scans[0] and time.monotonic() >= getattr(self,"next_log",0):
                        self.next_log = time.monotonic() + 2
                        self.info(f"age={age}, ranges={min(scan.ranges)}, tf={self.tf.can_transform('map',scan.header.frame_id,stamp,return_debug_tuple=True)}")
                    if (0 <= age < .5 and self.tf.can_transform('map', scan.header.frame_id, stamp)
                            and any(scan.range_min <= r <= scan.range_max for r in scan.ranges)):
                        self.info(f'Live /scan in {scan.header.frame_id}, age={age:.3f} s; monitor active')
                        return
            self.info(f"Scans={len(scans)}, TF={self.tf.all_frames_as_string()}")
            raise RuntimeError('No recent, transformable /scan with valid ranges')
        finally:
            self.destroy_subscription(sub)

    def pose(self, x, y, yaw=0.):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z = math.sin(yaw/2)
        p.pose.orientation.w = math.cos(yaw/2)
        return p

    def drive(self, x, y, yaw=0.):
        self.info(f'Navigation goal ({x:.3f}, {y:.3f})')
        if self.goToPose(self.pose(x, y, yaw)) is False:
            raise RuntimeError('Navigation goal rejected')
        self.wait_motion()

    def wait_motion(self):
        deadline = time.monotonic() + 240
        while not self.isTaskComplete():
            if time.monotonic() > deadline:
                self.cancelTask()
                raise RuntimeError('Navigation timed out')
        if self.getResult() != TaskResult.SUCCEEDED:
            raise RuntimeError('Navigation failed at current waypoint')

    def arm(self, angles):
        if not self.move_group.wait_for_server(timeout_sec=20):
            raise RuntimeError('MoveIt move_action unavailable')
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'arm'
        req.pipeline_id = 'ompl'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.
        req.start_state.is_diff = True
        req.max_velocity_scaling_factor = .5
        req.max_acceleration_scaling_factor = .5
        limits = Constraints()
        for joint, angle in zip(['turret', 'shoulder', 'elbow', 'wrist'], angles):
            limits.joint_constraints.append(JointConstraint(joint_name=joint, position=float(angle),
                tolerance_above=.008, tolerance_below=.008, weight=1.))
        req.goal_constraints = [limits]
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        if self.delivery_obstacle is not None:
            goal.planning_options.planning_scene_diff.world.collision_objects = [self.delivery_obstacle]
        future = self.move_group.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, future, timeout_sec=10)
        handle = future.result() if future.done() else None
        if not handle or not handle.accepted:
            raise RuntimeError('MoveIt goal was not accepted')
        result = handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, result, timeout_sec=80)
        except KeyboardInterrupt:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel, timeout_sec=2)
            raise
        if not result.done():
            handle.cancel_goal_async()
            raise RuntimeError('Arm execution timed out')
        code = result.result().result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'MoveIt execution error {code}')

    def joint_feedback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if 'left_slide' in positions and 'right_slide' in positions:
            self.slides = (rclpy.time.Time.from_msg(msg.header.stamp).nanoseconds,
                           positions['left_slide'], positions['right_slide'])

    def hand(self, opening):
        cmd = JointTrajectory(joint_names=['left_slide', 'right_slide'])
        cmd.points = [JointTrajectoryPoint(positions=[opening, opening], time_from_start=Duration(sec=1))]
        self.hand_pub.publish(cmd)
        end = self.get_clock().now().nanoseconds + 1800000000
        deadline = time.monotonic() + 20
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=.1)
            if time.monotonic() > deadline:
                raise RuntimeError('Simulation clock stalled while moving fingers')

        if self.slides is None or self.slides[0] < end - 300000000:
            raise RuntimeError('No recent finger joint feedback')
        _, left, right = self.slides
        # Inner pad separation from the Xacro slide origins and pad thickness.
        gap = .036 + left + right
        self.info(f'Gripper slides {left:.4f}, {right:.4f} m, inner gap {gap:.4f} m')
        if opening > .02:
            if not (left > .029 and right > .029):
                raise RuntimeError('Fingers failed to open')
        elif not .046 <= gap <= .056:
            raise RuntimeError('Finger separation inconsistent with 50 mm parcel')

    def detect(self):
        self.frames.clear()
        deadline = time.monotonic() + 25
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
            if len(self.frames) != 3:
                continue
            rgb, depth, info = (self.frames[k] for k in ('rgb', 'depth', 'info'))
            if rgb.header.stamp != depth.header.stamp:
                continue
            img = self.cv.imgmsg_to_cv2(rgb, 'rgb8').astype(np.float32)
            depth_m = self.cv.imgmsg_to_cv2(depth, '32FC1')
            red, green, blue = img.transpose(2, 0, 1)
            valid = (red > 60) & (red > 1.7 * green) & (red > 1.7 * blue)
            rows, cols = np.where(valid & np.isfinite(depth_m) & (depth_m > .05))
            if len(rows) < 12:
                continue
            d = float(np.median(depth_m[rows, cols]))
            u, v = np.median(cols), np.median(rows)
            # Camera points forward, optical right is base -Y, optical down is base -Z.
            xyz = (.20 + d + .025, .14 - (u - info.k[2]) * d / info.k[0],
                   .31 - (v - info.k[5]) * d / info.k[4])
            self.info('RGB-D target (base frame, m): %.3f %.3f %.3f' % xyz)
            return xyz
        raise RuntimeError('No synchronized red target with valid depth')

    def deliver(self, stow):
        table, size, parcel_size = delivery_geometry()
        centre = table[:3]
        table_axes = rotation(table[3:])
        heading = table[5]
        inward = table_axes[:2, 0]
        # West face opens onto the room interior. The east and north sides face walls.
        edge_to_base = .32 + .065
        dock = centre[:2] - inward * (size[0]/2 + edge_to_base)
        stage = dock - .45 * inward
        self.info(f'Delivery stage={stage}, docking goal={dock}, yaw={heading:.3f}')
        self.require_monitor()
        self.drive(*stage, heading)
        self.drive(*dock, heading)

        base, angles = world_pose('courier')
        axes = rotation(angles)
        yaw_error = math.remainder(angles[2] - heading, 2*math.pi)
        self.info(f'Docked world XYZ={base}, RPY={angles}')
        if (np.linalg.norm(base[:2]-dock) > .045 or abs(yaw_error) > .09
                or np.max(np.abs(angles[:2])) > .01):
            raise RuntimeError('Base outside delivery pose envelope; holding parcel')
        # Model origin is base_footprint in this URDF. Check settling before extending.
        second, second_angles = world_pose('courier')
        if np.linalg.norm(second-base) > .002 or np.linalg.norm(rotation(second_angles)-axes) > .006:
            raise RuntimeError('Base still moving after docking')
        base, axes = second, rotation(second_angles)
        local = lambda point: axes.T @ (point - base)
        top = centre[2] + size[2]/2
        obstacle = CollisionObject()
        obstacle.id = 'delivery_table'
        obstacle.header.frame_id = 'base_footprint'
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = map(float, local(centre))
        # Compose inverse(base RPY) with the table yaw via the relative rotation matrix.
        rel = axes.T @ table_axes
        w = math.sqrt(1 + np.trace(rel))/2
        pose.orientation.w = w
        pose.orientation.x = (rel[2,1]-rel[1,2])/(4*w)
        pose.orientation.y = (rel[0,2]-rel[2,0])/(4*w)
        pose.orientation.z = (rel[1,0]-rel[0,1])/(4*w)
        obstacle.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size.tolist())]
        obstacle.primitive_poses = [pose]
        obstacle.operation = CollisionObject.ADD
        self.delivery_obstacle = obstacle

        def measure(label):
            xyz, rpy = world_pose('parcel')
            delta = table_axes.T @ (xyz-centre)
            half = np.abs(table_axes.T @ rotation(rpy)) @ (parcel_size/2)
            error = np.linalg.norm(delta[:2])
            margin = size[:2]/2 - np.abs(delta[:2]) - half[:2]
            gap = xyz[2] - half[2] - top
            self.info(f'{label}: world XYZ={xyz}, centre error={error:.4f} m, '
                      f'edge clearance={margin} m, bottom gap={gap:.4f} m')
            return xyz, error, margin, gap

        hover = np.array([*centre[:2], top + parcel_size[2]/2 + .065])
        finger = local(hover)
        self.info(f'Parcel hover target world={hover}, finger target base={finger}')
        self.arm(arm_angles(*finger))
        xyz, _, _, gap = measure('Held at hover')
        correction = hover - xyz
        if np.linalg.norm(correction) > .025 or gap < .035:
            raise RuntimeError('Unexpected grasp offset at hover; keeping fingers closed')
        # Small simulation-feedback correction compensates an off-centre grasp.
        release = hover.copy()
        release[2] += .010 - gap
        release[:2] -= (xyz-hover)[:2]
        self.info(f'Parcel release target XY={centre[:2]}, bottom Z={top+.010:.3f}; '
                  f'finger target base={local(release)}')
        if release[2] - .0225 < top + .003:
            raise RuntimeError('Insufficient finger clearance at release')
        self.arm(arm_angles(*local(release)))
        _, error, margin, gap = measure('Before release')
        if error > .012 or min(margin) < .005 or not .002 <= gap <= .018:
            raise RuntimeError('Release gate failed; keeping fingers closed')
        self.hand(.032)
        release[2] += .065
        self.arm(arm_angles(*local(release)))
        self.arm(stow)

        def verify_placed(label):
            _, error, margin, gap = measure(label)
            if error > .025 or min(margin) < .005 or abs(gap) > .004:
                raise RuntimeError('Parcel failed delivery centre, support or edge check')

        verify_placed('After withdrawal')
        self.delivery_obstacle = None
        self.require_monitor()
        if self.backup(backup_dist=.40, backup_speed=.08, time_allowance=15) is False:
            raise RuntimeError('Collision-checked retreat rejected')
        self.wait_motion()
        retreat = np.array(world_position('courier'))
        self.info(f'After retreat base XYZ={retreat}')
        if (base[:2]-retreat[:2]) @ inward < .32:
            raise RuntimeError('Insufficient separation after retreat')
        verify_placed('After retreat')
        return verify_placed

    def run(self):
        self.setInitialPose(self.pose(0, 0))
        self.waitUntilNav2Active()
        self.require_monitor()
        stow = [0., -1.4, 2.4, -1.]
        self.arm(stow)
        self.hand(.032)
        self.detect()
        self.drive(1.30, 0)
        x, y, _ = self.detect()
        tf = self.tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        q = tf.rotation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))
        self.drive(tf.translation.x + math.cos(yaw)*x - math.sin(yaw)*y - .48,
                   tf.translation.y + math.sin(yaw)*x + math.cos(yaw)*y)
        x, y, z = self.detect()
        self.arm(arm_angles(x, y, z + .085))
        self.arm(arm_angles(x, y, z + .002))
        self.hand(.001)
        self.arm(arm_angles(x, y, z + .10))
        lifted = world_position('parcel')
        self.info(f'Lift check: {lifted}')
        if lifted[2] < .32:
            raise RuntimeError('Cube did not clear pickup table')
        self.arm(stow)
        self.require_monitor()
        if self.backup(backup_dist=.40, backup_speed=.10, time_allowance=15) is False:
            raise RuntimeError('Pickup retreat rejected')
        self.wait_motion()
        verify_placed = self.deliver(stow)
        self.drive(0., 0.)
        home = world_position('courier')
        if math.hypot(home[0], home[1]) > .15:
            raise RuntimeError(f'Home error exceeds 15 cm: {home}')
        verify_placed('At home')
        self.info(f'Mission complete. Final base position: {home}')


def main():
    # Keep the context alive during Ctrl+C so MoveIt can acknowledge cancellation.
    rclpy.init(signal_handler_options=SignalHandlerOptions.SIGTERM)
    robot = Courier()
    try:
        robot.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        print('Mission interrupted', flush=True)
    finally:
        robot.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
