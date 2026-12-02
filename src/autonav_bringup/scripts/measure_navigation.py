#!/usr/bin/env python3
"""Send a tour of goals through Nav2 and measure how well the stack executes them.

    ros2 run autonav_bringup measure_navigation.py
    ros2 run autonav_bringup measure_navigation.py --ros-args -p laps:=2

For every goal this records, against Gazebo ground truth:

  reached            did the NavigateToPose action succeed
  final error        distance from the robot to the requested goal when it stopped
  time               simulated seconds from goal acceptance to result
  path length        length of the plan our A* produced
  driven             distance the robot actually travelled
  cross-track RMSE   how tightly Pure Pursuit held the planned path
  min clearance      smallest LiDAR return seen while driving (collision proxy)

Cross-track error is measured against /plan, the path our own planner published, so it
scores the controller rather than the planner. Clearance uses the raw scan because that is
the quantity that actually decides whether the robot hits a rack.
"""
import math
import sys

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Goals in the map frame, all in the clear aisles between the racks.
# See OBSTACLES in autonav_description/scripts/generate_world.py.
GOALS = [
    (9.5, 1.0, 0.0),        # east along the south aisle
    (12.5, 4.0, 1.57),      # into the east bay, clear of the pillar at x = 9.6-9.9
    (1.2, 6.4, 3.14),       # all the way west along the middle, then up
    (6.0, 6.4, 0.0),        # east along the north aisle
    (1.0, 1.0, -1.57),      # back to the start
]


def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(0.5 * yaw), math.cos(0.5 * yaw))


def point_to_segment_distance(p, a, b):
    """Shortest distance from point p to the segment ab, all (x, y) tuples."""
    abx, aby = b[0] - a[0], b[1] - a[1]
    apx, apy = p[0] - a[0], p[1] - a[1]
    denom = abx * abx + aby * aby
    if denom < 1e-12:
        return math.hypot(apx, apy)
    t = max(0.0, min(1.0, (apx * abx + apy * aby) / denom))
    return math.hypot(apx - t * abx, apy - t * aby)


class GoalRecord:
    def __init__(self, index, goal):
        self.index = index
        self.goal = goal
        self.reached = False
        self.status = "not attempted"
        self.duration = 0.0
        self.final_error = float("nan")
        self.plan_length = 0.0
        self.driven = 0.0
        self.sq_cross_track = 0.0
        self.cross_track_samples = 0
        self.max_cross_track = 0.0
        self.min_clearance = float("inf")

    @property
    def cross_track_rmse(self):
        if not self.cross_track_samples:
            return float("nan")
        return math.sqrt(self.sq_cross_track / self.cross_track_samples)

    def row(self):
        clearance = "    n/a" if math.isinf(self.min_clearance) else f"{self.min_clearance:7.2f}"
        return (
            f"  {self.index:<4d} {'yes' if self.reached else 'NO ':>7s} "
            f"{self.final_error:10.3f} {self.duration:7.1f} {self.plan_length:9.2f} "
            f"{self.driven:8.2f} {self.cross_track_rmse * 100:9.1f} "
            f"{self.max_cross_track * 100:8.1f} {clearance}"
        )


class NavigationBenchmark(Node):
    def __init__(self):
        super().__init__("measure_navigation")
        self.laps = int(self.declare_parameter("laps", 1).value)
        self.goal_timeout = self.declare_parameter("goal_timeout", 120.0).value
        self.server_timeout = self.declare_parameter("server_timeout", 120.0).value

        self.truth = None
        self.plan = []
        self.records = []
        self.active = None

        self.create_subscription(
            Odometry, "/ground_truth/odom", self._on_truth, qos_profile_sensor_data)
        self.create_subscription(Path, "/plan", self._on_plan, 10)
        self.create_subscription(
            LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")

    # ---------------------------------------------------------------- subscriptions

    def _on_truth(self, msg):
        p = msg.pose.pose
        pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.active is not None and self.truth is not None:
            step = math.hypot(pose[0] - self.truth[0], pose[1] - self.truth[1])
            # Ignore the sub-millimetre jitter of a stationary robot.
            if step > 1e-4:
                self.active.driven += step
            if len(self.plan) >= 2:
                d = min(
                    point_to_segment_distance(pose, self.plan[i], self.plan[i + 1])
                    for i in range(len(self.plan) - 1))
                self.active.sq_cross_track += d * d
                self.active.cross_track_samples += 1
                self.active.max_cross_track = max(self.active.max_cross_track, d)
        self.truth = pose

    def _on_plan(self, msg):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if self.active is None or len(self.plan) < 2:
            return
        length = sum(
            math.hypot(self.plan[i + 1][0] - self.plan[i][0],
                       self.plan[i + 1][1] - self.plan[i][1])
            for i in range(len(self.plan) - 1))
        # Nav2 replans continuously, and each replan covers only the *remaining* path, so
        # the last plan before a goal completes is almost zero-length. The figure worth
        # reporting is the first full plan, which is what "planned path length" means.
        if self.active.plan_length == 0.0:
            self.active.plan_length = length

    def _on_scan(self, msg):
        if self.active is None:
            return
        for r in msg.ranges:
            if msg.range_min < r < msg.range_max and r < self.active.min_clearance:
                self.active.min_clearance = r

    # ---------------------------------------------------------------- driving

    def spin_until(self, predicate, timeout):
        """Spin until predicate() is true or `timeout` simulated seconds elapse."""
        start = self.get_clock().now()
        while rclpy.ok():
            if predicate():
                return True
            if (self.get_clock().now() - start).nanoseconds * 1e-9 > timeout:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
        return False

    def wait_for_stack(self):
        self.get_logger().info("Waiting for ground truth and the navigate_to_pose server")
        if not self.spin_until(lambda: self.truth is not None, 60.0):
            self.get_logger().error("No /ground_truth/odom -- is the simulation running?")
            return False
        # The action server only appears once the BT navigator has been activated by the
        # lifecycle manager, which takes a while on a slow laptop.
        if not self.spin_until(
                lambda: self.client.server_is_ready() or self.client.wait_for_server(
                    timeout_sec=0.1),
                self.server_timeout):
            self.get_logger().error("navigate_to_pose never became available")
            return False
        self.get_logger().info("Stack is ready")
        return True

    def run_goal(self, record):
        x, y, yaw = record.goal
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.plan = []
        self.active = record
        started = self.get_clock().now()

        send_future = self.client.send_goal_async(goal)
        if not self.spin_until(lambda: send_future.done(), 30.0):
            record.status = "send timed out"
            self.active = None
            return
        handle = send_future.result()
        if handle is None or not handle.accepted:
            record.status = "rejected"
            self.active = None
            return

        self.get_logger().info(f"Goal {record.index} ({x:.1f}, {y:.1f}) accepted; driving")
        result_future = handle.get_result_async()
        if not self.spin_until(lambda: result_future.done(), self.goal_timeout):
            record.status = f"timed out after {self.goal_timeout:.0f} s"
            handle.cancel_goal_async()
            self.spin_until(lambda: False, 3.0)
        else:
            status = result_future.result().status
            record.reached = status == GoalStatus.STATUS_SUCCEEDED
            record.status = {
                GoalStatus.STATUS_SUCCEEDED: "succeeded",
                GoalStatus.STATUS_ABORTED: "aborted",
                GoalStatus.STATUS_CANCELED: "cancelled",
            }.get(status, f"status {status}")

        record.duration = (self.get_clock().now() - started).nanoseconds * 1e-9
        if self.truth is not None:
            record.final_error = math.hypot(self.truth[0] - x, self.truth[1] - y)
        self.get_logger().info(
            f"Goal {record.index}: {record.status}, {record.final_error:.2f} m from the goal "
            f"after {record.duration:.0f} s")
        self.active = None

    def run(self):
        if not self.wait_for_stack():
            return False
        index = 0
        for _ in range(self.laps):
            for goal in GOALS:
                index += 1
                record = GoalRecord(index, goal)
                self.records.append(record)
                self.run_goal(record)
        return True

    # ---------------------------------------------------------------- report

    def report(self):
        print()
        print("Autonomous navigation through Nav2 with the AutoNav planner and controller")
        print()
        print(f"  {'goal':<4s} {'reached':>7s} {'err (m)':>10s} {'t (s)':>7s} "
              f"{'plan (m)':>9s} {'drove':>8s} {'xtrack cm':>9s} {'max cm':>8s} "
              f"{'clear m':>7s}")
        print("  " + "-" * 80)
        for record in self.records:
            print(record.row())
        print()

        reached = [r for r in self.records if r.reached]
        print(f"  Reached {len(reached)} of {len(self.records)} goals.")
        if reached:
            errors = [r.final_error for r in reached]
            xtracks = [r.cross_track_rmse for r in reached if r.cross_track_samples]
            clearances = [r.min_clearance for r in reached if not math.isinf(r.min_clearance)]
            plan_total = sum(r.plan_length for r in reached)
            drove_total = sum(r.driven for r in reached)
            print(f"  Mean final error    {sum(errors) / len(errors) * 100:.1f} cm "
                  f"(worst {max(errors) * 100:.1f} cm)")
            if xtracks:
                print(f"  Cross-track RMSE    {sum(xtracks) / len(xtracks) * 100:.1f} cm "
                      f"(worst goal {max(xtracks) * 100:.1f} cm)")
            if clearances:
                print(f"  Closest obstacle    {min(clearances):.2f} m")
            if plan_total > 0:
                print(f"  Planned {plan_total:.1f} m, drove {drove_total:.1f} m "
                      f"({drove_total / plan_total:.2f}x)")
        for record in self.records:
            if not record.reached:
                print(f"  Goal {record.index} {record.goal}: {record.status}")


def main():
    rclpy.init()
    node = NavigationBenchmark()
    ok = False
    try:
        ok = node.run()
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted; reporting what was collected")
    finally:
        node.report()
        node.destroy_node()
        rclpy.shutdown()
    reached = sum(1 for r in node.records if r.reached)
    return 0 if ok and reached == len(node.records) and node.records else 1


if __name__ == "__main__":
    sys.exit(main())
