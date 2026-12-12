#!/usr/bin/env python3
"""Headless Sim MCU + SLAM + Nav2 integration test for linorobot2.

Provides:
  1. --laser-only : Virtual 10x6 m room LaserScan publisher (/scan from /odom)
     with an interior obstacle wall at x=2.0, y in [-1.5, 1.5], so slam_toolbox
     and Nav2 can run end-to-end against sim_mcu without physical LiDAR.
  2. Default mode : Verifies /odom/unfiltered, /odom, /imu/data, /scan, /map,
     waits for /navigate_to_pose, sends a goal behind the obstacle wall, and
     asserts that Nav2 issues /cmd_vel, sim_mcu moves (/odom advances), and
     NavigateToPose SUCCEEDS.
"""

import argparse
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
try:
    from nav2_msgs.action import NavigateToPose
except ImportError:
    NavigateToPose = None
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, LaserScan


# Virtual 10x6 m room with an obstacle wall at x=2.0, y in [-1.5, 1.5]
ROOM_SEGMENTS = [
    (-3.0, -3.0, 7.0, -3.0),  # bottom wall
    (7.0, -3.0, 7.0, 3.0),    # right wall
    (7.0, 3.0, -3.0, 3.0),    # top wall
    (-3.0, 3.0, -3.0, -3.0),  # left wall
    (2.0, -1.5, 2.0, 1.5),    # interior obstacle wall
]


def _ray_segment_dist(ox: float, oy: float, dx: float, dy: float,
                      x1: float, y1: float, x2: float, y2: float) -> float:
    sx = x2 - x1
    sy = y2 - y1
    denom = dx * sy - dy * sx
    if abs(denom) < 1e-9:
        return math.inf
    qx = x1 - ox
    qy = y1 - oy
    t = (qx * sy - qy * sx) / denom
    u = (qx * dy - qy * dx) / denom
    if t > 0.0 and 0.0 <= u <= 1.0:
        return t
    return math.inf


class SimLaserNode(Node):
    """Raycasts ROOM_SEGMENTS from current /odom pose and publishes /scan."""

    def __init__(self, frame_id: str = 'laser'):
        super().__init__('sim_laser_node')
        self.frame_id = frame_id
        self.pose_x = 0.0
        self.pose_y = 0.0
        self.pose_yaw = 0.0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.scan_pub = self.create_publisher(LaserScan, '/scan', sensor_qos)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.num_points = 360
        self.angle_min = -math.pi
        self.angle_max = math.pi
        self.angle_step = (self.angle_max - self.angle_min) / self.num_points
        self.create_timer(0.1, self._publish_scan)
        self.get_logger().info('SimLaserNode active (10 Hz, 10x6m virtual room)')

    def _odom_cb(self, msg: Odometry):
        self.pose_x = msg.pose.pose.position.x
        self.pose_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        self.pose_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _publish_scan(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = self.angle_min
        msg.angle_max = self.angle_max
        msg.angle_increment = self.angle_step
        msg.time_increment = 0.0
        msg.scan_time = 0.1
        msg.range_min = 0.05
        msg.range_max = 12.0

        ranges = []
        ox, oy = self.pose_x, self.pose_y
        for i in range(self.num_points):
            ang = self.pose_yaw + self.angle_min + i * self.angle_step
            dx = math.cos(ang)
            dy = math.sin(ang)
            best = 12.0
            for x1, y1, x2, y2 in ROOM_SEGMENTS:
                d = _ray_segment_dist(ox, oy, dx, dy, x1, y1, x2, y2)
                if d < best:
                    best = d
            ranges.append(float(best))
        msg.ranges = ranges
        self.scan_pub.publish(msg)


class NavVerifierNode(Node):
    """Verifies bringup topics, SLAM map, and Nav2 goal execution."""

    def __init__(self, bringup_only: bool = False):
        super().__init__('sim_mcu_nav_verifier')
        self.bringup_only = bringup_only
        self.seen = {
            '/odom/unfiltered': False,
            '/odom': False,
            '/imu/data': False,
        }
        if not bringup_only:
            self.seen['/scan'] = False
            self.seen['/map'] = False
        self.odom_start = None
        self.odom_now = None
        self.cmd_vel_nonzero = 0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
            durability=DurabilityPolicy.VOLATILE,
        )
        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.create_subscription(Odometry, '/odom/unfiltered', self._cb_unfiltered, 10)
        self.create_subscription(Odometry, '/odom', self._cb_odom, 10)
        self.create_subscription(Imu, '/imu/data', self._cb_imu, sensor_qos)
        if not bringup_only:
            self.create_subscription(LaserScan, '/scan', self._cb_scan, sensor_qos)
            self.create_subscription(OccupancyGrid, '/map', self._cb_map, map_qos)
            self.create_subscription(Twist, '/cmd_vel', self._cb_cmd_vel, 10)
            if NavigateToPose is None:
                raise RuntimeError('nav2_msgs is required unless --bringup-only is set')
            self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        else:
            self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
            self.nav_client = None

    def _cb_unfiltered(self, _msg):
        self.seen['/odom/unfiltered'] = True

    def _cb_odom(self, msg: Odometry):
        self.seen['/odom'] = True
        pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.odom_start is None:
            self.odom_start = pos
        self.odom_now = pos

    def _cb_imu(self, _msg):
        self.seen['/imu/data'] = True

    def _cb_scan(self, _msg):
        self.seen['/scan'] = True

    def _cb_map(self, _msg):
        self.seen['/map'] = True

    def _cb_cmd_vel(self, msg: Twist):
        if abs(msg.linear.x) > 1e-3 or abs(msg.angular.z) > 1e-3:
            self.cmd_vel_nonzero += 1

    def wait_for_topics(self, timeout_s: float) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if all(self.seen.values()):
                return True
        missing = [k for k, v in self.seen.items() if not v]
        print(f'FAIL: missing topics after {timeout_s:.0f}s: {missing}', flush=True)
        return False

    def run_goal(self, goal_x: float, goal_y: float, timeout_s: float) -> bool:
        print('Waiting for /navigate_to_pose action server...', flush=True)
        if not self.nav_client.wait_for_server(timeout_sec=60.0):
            print('FAIL: /navigate_to_pose action server not available', flush=True)
            return False

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.orientation.w = 1.0

        print(f'Sending NavigateToPose goal ({goal_x:.2f}, {goal_y:.2f})...', flush=True)
        # bt_navigator advertises /navigate_to_pose during on_configure before
        # lifecycle_manager finishes activating it; retry briefly if rejected.
        goal_handle = None
        accept_deadline = time.monotonic() + 30.0
        while time.monotonic() < accept_deadline:
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            send_future = self.nav_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, send_future, timeout_sec=10.0)
            candidate = send_future.result()
            if candidate is not None and candidate.accepted:
                goal_handle = candidate
                break
            time.sleep(1.0)
        if goal_handle is None or not goal_handle.accepted:
            print('FAIL: NavigateToPose goal rejected', flush=True)
            return False

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.2)

        if not result_future.done():
            print(f'FAIL: NavigateToPose timed out after {timeout_s:.0f}s '
                  f'(odom={self.odom_now}, cmd_vel_msgs={self.cmd_vel_nonzero})', flush=True)
            return False

        status = result_future.result().status
        dist = 0.0
        if self.odom_start and self.odom_now:
            dist = math.hypot(
                self.odom_now[0] - self.odom_start[0],
                self.odom_now[1] - self.odom_start[1],
            )
        print(
            f'Result status={status} cmd_vel_nonzero={self.cmd_vel_nonzero} '
            f'odom_displacement={dist:.2f}m final_odom={self.odom_now}',
            flush=True,
        )
        if status != GoalStatus.STATUS_SUCCEEDED:
            print(f'FAIL: NavigateToPose ended with status {status}', flush=True)
            return False
        if self.cmd_vel_nonzero < 5:
            print(f'FAIL: expected active /cmd_vel commands, got {self.cmd_vel_nonzero}', flush=True)
            return False
        if dist < 0.5:
            print(f'FAIL: robot odom moved only {dist:.2f}m (< 0.5m)', flush=True)
            return False
        return True

    def run_bringup_drive(self, duration_s: float = 3.5, linear_x: float = 0.25) -> bool:
        start = self.odom_now
        cmd = Twist()
        cmd.linear.x = linear_x
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            self.cmd_vel_pub.publish(cmd)
            rclpy.spin_once(self, timeout_sec=0.1)
        self.cmd_vel_pub.publish(Twist())
        rclpy.spin_once(self, timeout_sec=0.2)
        dist = 0.0
        if start and self.odom_now:
            dist = math.hypot(self.odom_now[0] - start[0], self.odom_now[1] - start[1])
        print(f'Bringup drive odom_displacement={dist:.2f}m final_odom={self.odom_now}', flush=True)
        if dist < 0.3:
            print(f'FAIL: robot odom moved only {dist:.2f}m (< 0.3m)', flush=True)
            return False
        return True


def main() -> int:
    parser = argparse.ArgumentParser(description='Sim MCU + SLAM + Nav2 integration test')
    parser.add_argument('--laser-only', action='store_true', help='Run virtual LaserScan node only')
    parser.add_argument('--bringup-only', action='store_true',
                        help='Verify Sim MCU + bringup EKF + /cmd_vel -> /odom without SLAM/Nav2')
    parser.add_argument('--goal-x', type=float, default=3.0)
    parser.add_argument('--goal-y', type=float, default=0.0)
    parser.add_argument('--topic-timeout', type=float, default=60.0)
    parser.add_argument('--goal-timeout', type=float, default=120.0)
    args = parser.parse_args()

    rclpy.init()
    if args.laser_only:
        node = SimLaserNode()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return 0

    verifier = NavVerifierNode(bringup_only=args.bringup_only)
    try:
        if not verifier.wait_for_topics(args.topic_timeout):
            return 1
        if args.bringup_only:
            print('OK: bringup topics active (/odom/unfiltered, /odom, /imu/data)', flush=True)
            if not verifier.run_bringup_drive():
                return 1
            print('SIM_MCU_BRINGUP_PASS', flush=True)
            return 0
        print('OK: all bringup + SLAM topics active (/odom/unfiltered, /odom, /imu/data, /scan, /map)',
              flush=True)
        if not verifier.run_goal(args.goal_x, args.goal_y, args.goal_timeout):
            return 1
        print('SIM_MCU_SLAM_NAV2_PASS', flush=True)
        return 0
    finally:
        verifier.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
