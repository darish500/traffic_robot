#!/usr/bin/env python3
"""
robot_behavior.py — Direct cmd_vel drive.

Odom starts at (0,0) regardless of world spawn position.
We track RELATIVE displacement from our starting odom position.

Route (in odom-relative coords):
  OUTBOUND : drive +X for 98 m (world: -50 → +48)
  STOP LINE: at odom_x ≈ 43 m  (world x=0 zebra, robot starts at world -50)
  DELIVER  : stop 6 s
  RETURN   : drive -X for 98 m back to odom start, but on y=+2.5 lane
  STOP LINE: at odom_x ≈ 57 m on return (world x=0 from world +48)
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from std_msgs.msg import String
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class Phase:
    WAIT_ODOM  = "WAIT_ODOM"
    OUTBOUND   = "OUTBOUND"
    STOP_WAIT  = "STOP_WAIT"
    DELIVERING = "DELIVERING"
    RETURN     = "RETURN"
    DONE       = "DONE"


class RobotBehaviorNode(Node):

    # Odom-relative distances
    # Robot spawns at world (-50, -2.5).
    # Delivery zone is at world (+48, -2.5)  → odom +98 m in X
    # Zebra crossing is at world (0, 0)       → odom +50 m in X
    # Stop line outbound: 1m before zebra     → odom +49 m
    # Stop line return:   1m past zebra       → odom +51 m  (from outbound start)
    # Return home: full 98 m back             → odom +98 m total → back to 0

    OUTBOUND_DIST    = 98.0    # total outbound distance
    STOP_OUT_DIST    = 49.0    # outbound stop line (odom x from start)
    STOP_RET_DIST    = 47.0    # return stop line distance from delivery (odom)
    DELIVERY_DIST    = 98.0    # same as outbound

    OUTBOUND_Y_TARGET =  0.0   # odom y for outbound lane (spawned on lane)
    RETURN_Y_TARGET   =  2.5   # odom y offset for return lane

    CRUISE_SPEED     =  1.5    # m/s
    ALIGN_GAIN       =  1.5    # lateral correction gain
    MAX_ANG          =  1.0    # rad/s cap
    DELIVERY_WAIT    =  6.0    # seconds

    def __init__(self):
        super().__init__("robot_behavior")
        cb = ReentrantCallbackGroup()

        # ── state ──────────────────────────────────────────────────────────────
        self.phase          = Phase.WAIT_ODOM
        self.traffic        = "GREEN"
        self.ped_signal     = "DONT_WALK"

        # odom tracking
        self.start_x        = None   # set on first odom
        self.start_y        = None
        self.cur_x          = 0.0
        self.cur_y          = 0.0
        self.cur_yaw        = 0.0

        # relative position from start
        self.rel_x          = 0.0
        self.rel_y          = 0.0

        self.delivery_start = None
        self.stop_start     = None
        self.prev_phase     = None   # to know where to return after stop

        # ── subscribers ────────────────────────────────────────────────────────
        self.create_subscription(String, "/traffic_light/state",
            self._traffic_cb, 10, callback_group=cb)
        self.create_subscription(String, "/pedestrian_signal/state",
            self._ped_cb, 10, callback_group=cb)
        self.create_subscription(Odometry, "/odom",
            self._odom_cb, 10, callback_group=cb)

        # ── publishers ─────────────────────────────────────────────────────────
        self.cmd_pub    = self.create_publisher(Twist, "/cmd_vel", 10)
        self.status_pub = self.create_publisher(String, "/robot/mission_status", 10)

        self.create_timer(0.05, self._loop,       callback_group=cb)
        self.create_timer(2.0,  self._log_status, callback_group=cb)

        self.get_logger().info("Robot Behavior: waiting for first odom...")

    # ── subscribers ────────────────────────────────────────────────────────────
    def _traffic_cb(self, msg):
        prev = self.traffic
        self.traffic = msg.data
        if prev != self.traffic:
            self.get_logger().info(f"Traffic: {prev} → {self.traffic}")

    def _ped_cb(self, msg):
        self.ped_signal = msg.data

    def _odom_cb(self, msg):
        self.cur_x = msg.pose.pose.position.x
        self.cur_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.cur_yaw = math.atan2(siny, cosy)

        if self.start_x is None:
            self.start_x = self.cur_x
            self.start_y = self.cur_y
            self.get_logger().info(
                f"Odom origin locked: ({self.start_x:.2f}, {self.start_y:.2f})")

        self.rel_x = self.cur_x - self.start_x
        self.rel_y = self.cur_y - self.start_y

    # ── main loop ──────────────────────────────────────────────────────────────
    def _loop(self):
        if self.start_x is None:
            return

        if self.phase == Phase.WAIT_ODOM:
            self.get_logger().info("Odom ready — starting delivery mission!")
            self.phase = Phase.OUTBOUND

        elif self.phase == Phase.OUTBOUND:
            self._outbound()

        elif self.phase == Phase.STOP_WAIT:
            self._stop_wait()

        elif self.phase == Phase.DELIVERING:
            self._delivering()

        elif self.phase == Phase.RETURN:
            self._return()

        elif self.phase == Phase.DONE:
            self._stop()

    # ── outbound ───────────────────────────────────────────────────────────────
    def _outbound(self):
        # arrived at delivery?
        if self.rel_x >= self.OUTBOUND_DIST - 1.0:
            self.get_logger().info(
                f"Arrived at delivery! rel_x={self.rel_x:.1f}")
            self._stop()
            self.phase = Phase.DELIVERING
            self.delivery_start = self.get_clock().now()
            return

        # approaching stop line?
        dist_to_stop = self.STOP_OUT_DIST - self.rel_x
        if 0 <= dist_to_stop <= 4.0 and self.traffic in ("RED", "YELLOW"):
            self.get_logger().info(
                f"Stopping at outbound stop line | rel_x={self.rel_x:.1f} "
                f"light={self.traffic}")
            self._stop()
            self.stop_start  = self.get_clock().now()
            self.prev_phase  = Phase.OUTBOUND
            self.phase       = Phase.STOP_WAIT
            return

        self._drive(target_rel_y=self.OUTBOUND_Y_TARGET, forward=True)

    # ── stop wait ──────────────────────────────────────────────────────────────
    def _stop_wait(self):
        self._stop()
        if self.traffic == "GREEN" and self.ped_signal == "DONT_WALK":
            elapsed = (self.get_clock().now() - self.stop_start).nanoseconds * 1e-9
            if elapsed >= 0.5:   # brief debounce
                self.get_logger().info("Green + clear — resuming!")
                self.phase = self.prev_phase

    # ── delivering ─────────────────────────────────────────────────────────────
    def _delivering(self):
        self._stop()
        elapsed = (self.get_clock().now() - self.delivery_start).nanoseconds * 1e-9
        if elapsed >= self.DELIVERY_WAIT:
            self.get_logger().info("Delivery done! Starting return journey.")
            # Record current position as return journey start
            self.return_start_x = self.cur_x
            self.return_start_y = self.cur_y
            self.phase = Phase.RETURN

    # ── return ─────────────────────────────────────────────────────────────────
    def _return(self):
        # distance travelled on return leg (negative X direction)
        ret_dist = self.return_start_x - self.cur_x

        # arrived back at start?
        if ret_dist >= self.OUTBOUND_DIST - 1.0:
            self.get_logger().info("Mission complete! Back at base.")
            self._stop()
            self.phase = Phase.DONE
            return

        # approaching return stop line? (world zebra is 48m into return)
        dist_to_stop = self.STOP_RET_DIST - ret_dist
        if 0 <= dist_to_stop <= 4.0 and self.traffic in ("RED", "YELLOW"):
            self.get_logger().info(
                f"Stopping at return stop line | ret_dist={ret_dist:.1f} "
                f"light={self.traffic}")
            self._stop()
            self.stop_start = self.get_clock().now()
            self.prev_phase = Phase.RETURN
            self.phase      = Phase.STOP_WAIT
            return

        # drive backward on return lane (odom y offset = +2.5 from outbound)
        self._drive(
            target_rel_y=self.RETURN_Y_TARGET,
            forward=False,
            ref_y=self.return_start_y,
        )

    # ── low-level drive ────────────────────────────────────────────────────────
    def _drive(self, target_rel_y: float, forward: bool, ref_y: float = None):
        if ref_y is None:
            ref_y = self.start_y

        target_y_abs = ref_y + target_rel_y
        lat_err      = target_y_abs - self.cur_y

        desired_yaw  = 0.0 if forward else math.pi
        yaw_err      = desired_yaw - self.cur_yaw
        while yaw_err >  math.pi: yaw_err -= 2 * math.pi
        while yaw_err < -math.pi: yaw_err += 2 * math.pi

        angular = self.ALIGN_GAIN * (yaw_err + 0.4 * lat_err)
        angular = max(-self.MAX_ANG, min(self.MAX_ANG, angular))

        twist = Twist()
        twist.linear.x  = self.CRUISE_SPEED if forward else -self.CRUISE_SPEED
        twist.angular.z = angular
        self.cmd_pub.publish(twist)

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _log_status(self):
        msg = String()
        msg.data = (
            f"phase={self.phase} | "
            f"rel_x={self.rel_x:.1f} rel_y={self.rel_y:.1f} | "
            f"traffic={self.traffic} ped={self.ped_signal}"
        )
        self.status_pub.publish(msg)
        self.get_logger().info(msg.data)


def main(args=None):
    rclpy.init(args=args)
    node = RobotBehaviorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
