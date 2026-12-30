#!/usr/bin/env python3
import argparse
import math
import sys
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus


STATUS_NAMES = {
    GoalStatus.STATUS_UNKNOWN: 'UNKNOWN',
    GoalStatus.STATUS_ACCEPTED: 'ACCEPTED',
    GoalStatus.STATUS_EXECUTING: 'EXECUTING',
    GoalStatus.STATUS_CANCELING: 'CANCELING',
    GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
    GoalStatus.STATUS_CANCELED: 'CANCELED',
    GoalStatus.STATUS_ABORTED: 'ABORTED',
}


def quat_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class LabGoalRunner(Node):
    def __init__(self):
        super().__init__('lab_goal_runner')
        self.odom = None
        self.last_cmd = None
        self.last_cmd_time = 0.0
        self.last_plan_len = 0
        self.last_plan_max_lat = 0.0
        self.plan_replan_count = 0
        self.costmap = None
        self.goal_heading = None
        self.start_xy = None

        self.create_subscription(Odometry, '/Odometry', self._odom_cb, 20)
        self.create_subscription(Twist, '/aft_cmd_vel', self._cmd_cb, 20)
        self.create_subscription(Path, '/plan', self._plan_cb, 10)

        cm_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._cm_cb, cm_qos)
        self.stop_pub = self.create_publisher(Twist, '/aft_cmd_vel', 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def _odom_cb(self, msg: Odometry):
        self.odom = msg

    def _cmd_cb(self, msg: Twist):
        self.last_cmd = msg
        self.last_cmd_time = time.monotonic()

    def _plan_cb(self, msg: Path):
        self.last_plan_len = len(msg.poses)
        self.plan_replan_count += 1
        if self.start_xy is not None and self.goal_heading is not None and msg.poses:
            rx, ry = self.start_xy
            ch, sh = math.cos(self.goal_heading), math.sin(self.goal_heading)
            max_lat = 0.0
            for ps in msg.poses:
                dx = ps.pose.position.x - rx
                dy = ps.pose.position.y - ry
                lat = -dx * sh + dy * ch
                if abs(lat) > abs(max_lat):
                    max_lat = lat
            self.last_plan_max_lat = max_lat

    def _cm_cb(self, msg: OccupancyGrid):
        self.costmap = msg

    def get_pose(self):
        if self.odom is None:
            return None
        p = self.odom.pose.pose.position
        yaw = quat_to_yaw(self.odom.pose.pose.orientation)
        return (p.x, p.y, yaw)

    def query_cost(self, wx, wy):
        if self.costmap is None:
            return None
        info = self.costmap.info
        gx = int(math.floor((wx - info.origin.position.x) / info.resolution))
        gy = int(math.floor((wy - info.origin.position.y) / info.resolution))
        if gx < 0 or gy < 0 or gx >= info.width or gy >= info.height:
            return -2
        return int(self.costmap.data[gy * info.width + gx])

    def send_stop(self):
        t = Twist()
        for _ in range(4):
            self.stop_pub.publish(t)
            time.sleep(0.03)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--dist', type=float, default=4.0)
    parser.add_argument('--timeout', type=float, default=55.0)
    parser.add_argument('--chassis-yaw-offset', type=float, default=180.0,
                        help='Angle (deg) from LiDAR +X to chassis forward +X (180 when cable port faces front)')
    args = parser.parse_args()

    rclpy.init()
    node = LabGoalRunner()

    t0 = time.monotonic()
    while rclpy.ok() and node.odom is None and (time.monotonic() - t0) < 8.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.odom is None:
        print('ERROR: No /Odometry received within 8s.', flush=True)
        rclpy.shutdown()
        sys.exit(2)

    if not node.client.wait_for_server(timeout_sec=8.0):
        print('ERROR: navigate_to_pose action server not available.', flush=True)
        rclpy.shutdown()
        sys.exit(3)

    t_cm = time.monotonic()
    while rclpy.ok() and node.costmap is None and (time.monotonic() - t_cm) < 2.0:
        rclpy.spin_once(node, timeout_sec=0.1)

    rx, ry, lidar_yaw = node.get_pose()
    heading = lidar_yaw + math.radians(args.chassis_yaw_offset)
    node.start_xy = (rx, ry)
    node.goal_heading = heading
    ch, sh = math.cos(heading), math.sin(heading)
    tx = rx + args.dist * ch
    ty = ry + args.dist * sh

    print(
        f'START odom=({rx:.3f}, {ry:.3f}, lidar_yaw={math.degrees(lidar_yaw):.1f}deg, '
        f'chassis_fwd={math.degrees(heading):.1f}deg) -> GOAL=({tx:.3f}, {ty:.3f}) dist={args.dist:.2f}m',
        flush=True,
    )
    if node.costmap is not None:
        samples = []
        for d in (0.0, 1.0, 2.0, 3.0, args.dist):
            c = node.query_cost(rx + d * ch, ry + d * sh)
            samples.append(f'{d:.1f}m:{c}')
        print('COSTMAP chassis-forward profile: ' + ' '.join(samples), flush=True)

    goal_msg = NavigateToPose.Goal()
    goal_msg.pose.header.frame_id = 'map'
    goal_msg.pose.header.stamp = node.get_clock().now().to_msg()
    goal_msg.pose.pose.position.x = tx
    goal_msg.pose.pose.position.y = ty
    goal_msg.pose.pose.position.z = 0.0
    goal_msg.pose.pose.orientation.z = math.sin(lidar_yaw / 2.0)
    goal_msg.pose.pose.orientation.w = math.cos(lidar_yaw / 2.0)

    send_fut = node.client.send_goal_async(goal_msg)
    t_send = time.monotonic()
    while rclpy.ok() and not send_fut.done() and (time.monotonic() - t_send) < 5.0:
        rclpy.spin_once(node, timeout_sec=0.05)

    if not send_fut.done():
        print('ERROR: send_goal timed out.', flush=True)
        node.send_stop()
        rclpy.shutdown()
        sys.exit(4)

    goal_handle = send_fut.result()
    if not goal_handle.accepted:
        print('ERROR: Goal REJECTED by bt_navigator.', flush=True)
        node.send_stop()
        rclpy.shutdown()
        sys.exit(5)

    print('GOAL ACCEPTED. Monitoring execution (with real-time replanning & wrong-way guard)...', flush=True)
    res_fut = goal_handle.get_result_async()

    start_t = time.monotonic()
    last_print = 0.0
    max_lat_signed = 0.0
    max_speed = 0.0
    abort_reason = None

    try:
        while rclpy.ok() and not res_fut.done():
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            elapsed = now - start_t
            cx, cy_pos, _ = node.get_pose()
            dx = cx - rx
            dy = cy_pos - ry
            fwd = dx * ch + dy * sh
            lat = -dx * sh + dy * ch
            if abs(lat) > abs(max_lat_signed):
                max_lat_signed = lat
            rem = math.hypot(tx - cx, ty - cy_pos)

            vx = vy = wz = 0.0
            if node.last_cmd is not None and (now - node.last_cmd_time) < 1.0:
                vx = node.last_cmd.linear.x
                vy = node.last_cmd.linear.y
                wz = node.last_cmd.angular.z
                spd = math.hypot(vx, vy)
                if spd > max_speed:
                    max_speed = spd

            # Safety guard: if robot is moving consistently in the WRONG direction (>0.25m away from goal in first 3s)
            if elapsed < 4.0 and fwd < -0.25 and rem > args.dist + 0.22:
                abort_reason = f'WRONG_WAY_GUARD (fwd={fwd:+.2f}m, rem={rem:.2f}m)'
                print(f'SAFETY ABORT: {abort_reason}. Canceling goal!', flush=True)
                cancel_fut = goal_handle.cancel_goal_async()
                t_c = time.monotonic()
                while rclpy.ok() and not cancel_fut.done() and (time.monotonic() - t_c) < 2.0:
                    rclpy.spin_once(node, timeout_sec=0.05)
                break

            if elapsed - last_print >= 1.0:
                last_print = elapsed
                print(
                    f't={elapsed:4.1f}s | fwd={fwd:+5.2f}m lat={lat:+5.2f}m rem={rem:4.2f}m | '
                    f'aft_cmd=({vx:+.2f},{vy:+.2f}) | plan={node.last_plan_len}pts(lat={node.last_plan_max_lat:+.2f}m, replans={node.plan_replan_count})',
                    flush=True,
                )

            if elapsed >= args.timeout:
                abort_reason = f'TIMEOUT ({args.timeout:.0f}s)'
                print(f'{abort_reason} reached. Canceling goal...', flush=True)
                cancel_fut = goal_handle.cancel_goal_async()
                t_c = time.monotonic()
                while rclpy.ok() and not cancel_fut.done() and (time.monotonic() - t_c) < 2.0:
                    rclpy.spin_once(node, timeout_sec=0.05)
                break
    except KeyboardInterrupt:
        abort_reason = 'INTERRUPTED'
        goal_handle.cancel_goal_async()
        time.sleep(0.5)
    finally:
        node.send_stop()

    elapsed = time.monotonic() - start_t
    cx, cy_pos, _ = node.get_pose()
    dx = cx - rx
    dy = cy_pos - ry
    fwd = dx * ch + dy * sh
    lat = -dx * sh + dy * ch
    rem = math.hypot(tx - cx, ty - cy_pos)

    if res_fut.done():
        status = res_fut.result().status
        status_str = STATUS_NAMES.get(status, str(status))
    elif abort_reason:
        status_str = abort_reason
    else:
        status_str = 'UNKNOWN'

    print(
        f'RESULT status={status_str} elapsed={elapsed:.1f}s | '
        f'final_fwd={fwd:+.3f}m final_lat={lat:+.3f}m rem={rem:.3f}m | '
        f'max_detour={max_lat_signed:+.3f}m max_speed={max_speed:.2f}m/s replans={node.plan_replan_count}',
        flush=True,
    )
    rclpy.shutdown()


if __name__ == '__main__':
    main()
