#!/usr/bin/env python3
"""Drive a fixed route through the warehouse and measure how well each estimator tracks it.

    ros2 run autonav_localization measure_localization.py
    ros2 run autonav_localization measure_localization.py --ros-args -p laps:=2

Reports position and heading RMSE for three estimates against Gazebo's ground truth:

  wheel odometry   /wheel/odom, integrated by the diff-drive plugin  (the drift baseline)
  EKF              TF odom -> base_footprint, from ekf_node
  MCL              TF map  -> base_footprint, i.e. the EKF plus the MCL map correction

The route is deliberately corner-heavy: the robot stops and turns 90 degrees in place at
each waypoint, which is exactly where the miscalibrated wheel separation hurts most.

Waypoint following uses ground truth on purpose. This script measures *localization*, not
control -- closing the loop on an estimate would mix the two. Path tracking from an
estimated pose is Pure Pursuit's job, in autonav_nav2_plugins.

Everything runs in one process: on a laptop each `ros2` CLI invocation costs 3-5 s of
start-up, so a shell loop around the CLI would dominate the measurement.
"""
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer, TransformListener, TransformException

# Collision-free corridors between the racks; see OBSTACLES in generate_world.py.
# The robot spawns at (1.0, 1.0) facing +x.
ROUTE = [
    (9.5, 1.0),   # east along the south aisle
    (9.5, 4.0),   # north, stopping short of the pillar at x = 9.6
    (1.2, 4.0),   # west along the middle aisle
    (1.2, 6.4),   # north up the west corridor
    (8.0, 6.4),   # east along the north aisle
]
SPAWN = (1.0, 1.0, 0.0)  # must match sim.launch.py's x/y/yaw

LINEAR_SPEED = 0.45       # m/s
ANGULAR_SPEED = 0.7       # rad/s for the in-place turns
POSITION_TOLERANCE = 0.12  # m
HEADING_TOLERANCE = 0.03   # rad


def normalize(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Pose composition a (+) b, matching autonav::compose."""
    ca, sa = math.cos(a[2]), math.sin(a[2])
    return (a[0] + ca * b[0] - sa * b[1], a[1] + sa * b[0] + ca * b[1], normalize(a[2] + b[2]))


class Stats:
    """Running RMSE and peak error for one estimator."""

    def __init__(self, name):
        self.name = name
        self.n = 0
        self.sq_position = 0.0
        self.sq_heading = 0.0
        self.max_position = 0.0
        self.max_heading = 0.0
        self.missing = 0

    def add(self, estimate, truth):
        if estimate is None:
            self.missing += 1
            return
        d = math.hypot(estimate[0] - truth[0], estimate[1] - truth[1])
        a = abs(normalize(estimate[2] - truth[2]))
        self.n += 1
        self.sq_position += d * d
        self.sq_heading += a * a
        self.max_position = max(self.max_position, d)
        self.max_heading = max(self.max_heading, a)

    @property
    def position_rmse(self):
        return math.sqrt(self.sq_position / self.n) if self.n else float("nan")

    @property
    def heading_rmse(self):
        return math.sqrt(self.sq_heading / self.n) if self.n else float("nan")

    def row(self):
        return (
            f"  {self.name:<16s} {self.position_rmse * 100:8.1f} {self.max_position * 100:9.1f} "
            f"{math.degrees(self.heading_rmse):9.2f} {math.degrees(self.max_heading):10.2f} "
            f"{self.n:8d} {self.missing:8d}"
        )


class LocalizationBenchmark(Node):
    def __init__(self):
        super().__init__("measure_localization")
        self.laps = self.declare_parameter("laps", 1).value
        self.timeout = self.declare_parameter("timeout", 420.0).value
        self.sample_period = self.declare_parameter("sample_period", 0.1).value
        self.settle_time = self.declare_parameter("settle_time", 3.0).value

        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.odom_frame = self.declare_parameter("odom_frame", "odom").value
        self.base_frame = self.declare_parameter("base_frame", "base_footprint").value

        self.truth = None
        self.wheel = None

        # Global-localization convergence: the first moment MCL's error drops below
        # `converge_threshold` and stays there for `converge_hold` seconds. An EKF has no
        # equivalent -- it cannot recover from a wrong initial pose at all -- so this is
        # the measurement that justifies running MCL alongside it.
        self.converge_threshold = self.declare_parameter("converge_threshold", 0.3).value
        # Time of the LAST sample that was still outside the threshold. Reporting the first
        # time the error dipped below it would hide a later divergence -- and a symmetric map
        # makes exactly that happen, so the metric has to be the sustained one.
        self._last_bad = None
        self._t0 = None
        self.csv_path = self.declare_parameter("csv", "").value
        self._csv = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(
            Odometry, "ground_truth/odom", self._on_truth, qos_profile_sensor_data)
        self.create_subscription(
            Odometry, "wheel/odom", self._on_wheel, qos_profile_sensor_data)
        self.cmd_pub = self.create_publisher(Twist, "cmd_vel", 10)

        self.stats = {
            "wheel": Stats("wheel odometry"),
            "ekf": Stats("EKF"),
            "mcl": Stats("MCL"),
        }

        self.waypoints = ROUTE * int(self.laps)
        self.index = 0
        self.turning = True
        self.started = None
        self.last_sample = None
        self.finished = False
        self.timer = self.create_timer(0.05, self._tick)

    # ---------------------------------------------------------------- subscriptions

    def _on_truth(self, msg):
        p = msg.pose.pose
        self.truth = (p.position.x, p.position.y, yaw_of(p.orientation))

    def _on_wheel(self, msg):
        p = msg.pose.pose
        # Wheel odometry lives in the odom frame, whose origin is the spawn pose.
        self.wheel = compose(SPAWN, (p.position.x, p.position.y, yaw_of(p.orientation)))

    def _tf_pose(self, parent):
        """Pose of base_frame in `parent`, or None if TF is not available yet."""
        try:
            tf = self.tf_buffer.lookup_transform(
                parent, self.base_frame, rclpy.time.Time(), timeout=Duration(seconds=0.0))
        except TransformException:
            return None
        t = tf.transform.translation
        return (t.x, t.y, yaw_of(tf.transform.rotation))

    # ---------------------------------------------------------------- control + sampling

    def _tick(self):
        now = self.get_clock().now()
        if self.truth is None:
            return
        if self.started is None:
            self.started = now
            self.get_logger().info("Ground truth is live; letting the filters settle")
            return

        elapsed = (now - self.started).nanoseconds * 1e-9
        # Give the localizers a moment to converge before scoring them.
        if elapsed < self.settle_time:
            return
        if elapsed > self.timeout:
            self.get_logger().error(f"Timed out after {elapsed:.0f} s with the route unfinished")
            self._stop()
            return

        self._sample(now)

        if self.index >= len(self.waypoints):
            self.get_logger().info(f"Route complete in {elapsed:.0f} s of simulated time")
            self._stop()
            return

        self._drive()

    def _sample(self, now):
        if self.last_sample is not None:
            if (now - self.last_sample).nanoseconds * 1e-9 < self.sample_period:
                return
        self.last_sample = now
        if self._t0 is None:
            self._t0 = now
        t = (now - self._t0).nanoseconds * 1e-9

        ekf_odom = self._tf_pose(self.odom_frame)
        ekf = compose(SPAWN, ekf_odom) if ekf_odom else None
        mcl = self._tf_pose(self.map_frame)

        self._track_convergence(now, mcl, t)
        self.stats["wheel"].add(self.wheel, self.truth)
        self.stats["ekf"].add(ekf, self.truth)
        self.stats["mcl"].add(mcl, self.truth)
        self._write_csv(t, ekf, mcl)

    def _write_csv(self, t, ekf, mcl):
        if not self.csv_path:
            return
        if self._csv is None:
            self._csv = open(self.csv_path, "w")
            self._csv.write("t,truth_x,truth_y,truth_yaw,wheel_err,ekf_err,mcl_err,"
                            "wheel_yaw_err,ekf_yaw_err,mcl_yaw_err\n")

        def err(e):
            if e is None:
                return ("", "")
            return (f"{math.hypot(e[0] - self.truth[0], e[1] - self.truth[1]):.4f}",
                    f"{math.degrees(abs(normalize(e[2] - self.truth[2]))):.3f}")

        w, wa = err(self.wheel)
        e, ea = err(ekf)
        m, ma = err(mcl)
        self._csv.write(
            f"{t:.2f},{self.truth[0]:.4f},{self.truth[1]:.4f},{self.truth[2]:.4f},"
            f"{w},{e},{m},{wa},{ea},{ma}\n")

    def _track_convergence(self, now, mcl, t):
        if mcl is None:
            self._last_bad = t
            return
        error = math.hypot(mcl[0] - self.truth[0], mcl[1] - self.truth[1])
        if error > self.converge_threshold:
            if self._last_bad is None or t - self._last_bad > 1.0:
                self.get_logger().warn(
                    f"t={t:6.1f}s MCL off by {error:5.2f} m / "
                    f"{math.degrees(abs(normalize(mcl[2] - self.truth[2]))):6.1f} deg")
            self._last_bad = t

    def _drive(self):
        goal = self.waypoints[self.index]
        dx = goal[0] - self.truth[0]
        dy = goal[1] - self.truth[1]
        distance = math.hypot(dx, dy)
        cmd = Twist()

        if distance < POSITION_TOLERANCE:
            self.index += 1
            self.turning = True
            self.cmd_pub.publish(cmd)  # stop squarely at the corner
            if self.index < len(self.waypoints):
                self.get_logger().info(
                    f"Reached waypoint {self.index}/{len(self.waypoints)}; turning")
            return

        heading_error = normalize(math.atan2(dy, dx) - self.truth[2])
        if self.turning:
            # Turn in place first: this is the manoeuvre that exposes the odometry error.
            if abs(heading_error) < HEADING_TOLERANCE:
                self.turning = False
            else:
                cmd.angular.z = math.copysign(
                    min(ANGULAR_SPEED, 2.0 * abs(heading_error)), heading_error)
        if not self.turning:
            cmd.linear.x = min(LINEAR_SPEED, 1.2 * distance)
            cmd.angular.z = 0.6 * heading_error  # small correction to hold the line
        self.cmd_pub.publish(cmd)

    def _stop(self):
        self.cmd_pub.publish(Twist())
        self.finished = True
        self.timer.cancel()

    # ---------------------------------------------------------------- report

    def report(self):
        print()
        print("Localization accuracy vs Gazebo ground truth")
        print(f"route: {len(self.waypoints)} waypoints, {int(self.laps)} lap(s), "
              f"sampled every {self.sample_period:.2f} s of simulated time")
        print()
        print(f"  {'estimator':<16s} {'RMSE cm':>8s} {'max cm':>9s} "
              f"{'RMSE deg':>9s} {'max deg':>10s} {'samples':>8s} {'no data':>8s}")
        print("  " + "-" * 73)
        for key in ("wheel", "ekf", "mcl"):
            print(self.stats[key].row())
        print()

        total = (self.last_sample - self._t0).nanoseconds * 1e-9 if self._t0 else 0.0
        if self._last_bad is None:
            print(f"  MCL stayed within {self.converge_threshold:.2f} m of ground truth for the "
                  f"whole {total:.0f} s run.")
        elif self._last_bad < total - 5.0:
            print(f"  MCL settled within {self.converge_threshold:.2f} m after "
                  f"{self._last_bad:.1f} s and stayed there for the remaining "
                  f"{total - self._last_bad:.0f} s.")
        else:
            print(f"  MCL never sustained {self.converge_threshold:.2f} m accuracy; it was "
                  f"still off at t={self._last_bad:.1f} s of a {total:.0f} s run.")
        print()

        wheel, mcl = self.stats["wheel"], self.stats["mcl"]
        if wheel.n and mcl.n and mcl.position_rmse > 0:
            print(f"  MCL reduces position RMSE {wheel.position_rmse / mcl.position_rmse:.1f}x "
                  f"and heading RMSE {wheel.heading_rmse / mcl.heading_rmse:.1f}x "
                  f"versus raw wheel odometry.")
        for stats in self.stats.values():
            if stats.n == 0:
                print(f"  WARNING: no samples for {stats.name}; was the stack running?")


def main():
    rclpy.init()
    node = LocalizationBenchmark()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.get_logger().warn("Interrupted; reporting what was collected")
        node._stop()
    finally:
        node.report()
        if node._csv:
            node._csv.close()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if node.stats["mcl"].n else 1


if __name__ == "__main__":
    sys.exit(main())
