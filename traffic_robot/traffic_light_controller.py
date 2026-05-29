#!/usr/bin/env python3
"""
traffic_light_controller.py
============================
Manages the traffic light state machine for the delivery robot simulation.

State cycle:
  GREEN  (go)         -> robot may move
  YELLOW (slow down)  -> robot decelerates / prepares to stop
  RED    (stop)       -> robot must stop at stop line

Publishes:
  /traffic_light/state        [std_msgs/String]  – "RED" | "YELLOW" | "GREEN"
  /traffic_light/phase_timer  [std_msgs/Float32] – seconds remaining in current phase
  /world/traffic_city/model/traffic_light_pole_outbound/link/base_link/visual/... 
    -> uses gz transport SetEntityPose trick: we publish marker colours via
       /traffic_light/marker  [visualization_msgs/MarkerArray]  for RViz
    -> For Gazebo live colour, we publish to /gz/cmd/visual_material

Also handles pedestrian signal (inverse of vehicle signal):
  /pedestrian_signal/state    [std_msgs/String]  – "WALK" | "DONT_WALK"
"""

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String, Float32, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray
import time


class TrafficPhase:
    GREEN  = "GREEN"
    YELLOW = "YELLOW"
    RED    = "RED"


class TrafficLightController(Node):

    # Default phase durations (seconds) – overridable via ROS params
    DEFAULT_GREEN_DURATION  = 12.0
    DEFAULT_YELLOW_DURATION = 3.0
    DEFAULT_RED_DURATION    = 10.0

    # Traffic light pole positions in world (matching SDF)
    LIGHT_POSITIONS = {
        "outbound": {"x": -8.0, "y": -2.0, "z": 4.85},   # at zebra, outbound lane
        "inbound":  {"x":  8.0, "y":  2.0, "z": 4.85},   # at zebra, inbound lane
    }

    def __init__(self):
        super().__init__("traffic_light_controller")

        # ── parameters ────────────────────────────────────────────────────────
        self.declare_parameter("green_duration",  self.DEFAULT_GREEN_DURATION)
        self.declare_parameter("yellow_duration", self.DEFAULT_YELLOW_DURATION)
        self.declare_parameter("red_duration",    self.DEFAULT_RED_DURATION)
        self.declare_parameter("start_phase",     TrafficPhase.GREEN)

        self.green_duration  = self.get_parameter("green_duration").value
        self.yellow_duration = self.get_parameter("yellow_duration").value
        self.red_duration    = self.get_parameter("red_duration").value
        start_phase          = self.get_parameter("start_phase").value

        # Phase durations map
        self.phase_durations = {
            TrafficPhase.GREEN:  self.green_duration,
            TrafficPhase.YELLOW: self.yellow_duration,
            TrafficPhase.RED:    self.red_duration,
        }
        self.phase_sequence = [
            TrafficPhase.GREEN,
            TrafficPhase.YELLOW,
            TrafficPhase.RED,
        ]

        # ── state ─────────────────────────────────────────────────────────────
        self.current_phase     = start_phase
        self.phase_start_time  = self.get_clock().now()
        self.phase_index       = self.phase_sequence.index(self.current_phase)

        # ── publishers ────────────────────────────────────────────────────────
        self.state_pub = self.create_publisher(
            String, "/traffic_light/state", 10)

        self.timer_pub = self.create_publisher(
            Float32, "/traffic_light/phase_timer", 10)

        self.ped_state_pub = self.create_publisher(
            String, "/pedestrian_signal/state", 10)

        self.marker_pub = self.create_publisher(
            MarkerArray, "/traffic_light/markers", 10)

        # ── timer ─────────────────────────────────────────────────────────────
        self.timer = self.create_timer(0.1, self.update_callback)

        self.get_logger().info(
            f"Traffic Light Controller started | phase={self.current_phase} "
            f"G={self.green_duration}s Y={self.yellow_duration}s R={self.red_duration}s"
        )

    # ──────────────────────────────────────────────────────────────────────────
    def update_callback(self):
        now          = self.get_clock().now()
        elapsed      = (now - self.phase_start_time).nanoseconds * 1e-9
        phase_dur    = self.phase_durations[self.current_phase]
        remaining    = max(0.0, phase_dur - elapsed)

        # ── phase transition ─────────────────────────────────────────────────
        if elapsed >= phase_dur:
            self.advance_phase()
            return  # publish on next tick

        # ── publish state ────────────────────────────────────────────────────
        state_msg = String()
        state_msg.data = self.current_phase
        self.state_pub.publish(state_msg)

        timer_msg = Float32()
        timer_msg.data = float(remaining)
        self.timer_pub.publish(timer_msg)

        # ── pedestrian signal (inverse) ───────────────────────────────────────
        ped_msg = String()
        if self.current_phase == TrafficPhase.RED:
            ped_msg.data = "WALK"
        else:
            ped_msg.data = "DONT_WALK"
        self.ped_state_pub.publish(ped_msg)

        # ── RViz markers ─────────────────────────────────────────────────────
        self.publish_markers()

    # ──────────────────────────────────────────────────────────────────────────
    def advance_phase(self):
        self.phase_index      = (self.phase_index + 1) % len(self.phase_sequence)
        self.current_phase    = self.phase_sequence[self.phase_index]
        self.phase_start_time = self.get_clock().now()

        self.get_logger().info(
            f"Traffic light → {self.current_phase} "
            f"(duration: {self.phase_durations[self.current_phase]:.1f}s)"
        )

    # ──────────────────────────────────────────────────────────────────────────
    def publish_markers(self):
        """Publish coloured sphere markers for RViz visualisation."""
        marker_array = MarkerArray()

        light_colors = {
            TrafficPhase.RED:    {"red": (1.0,0.0,0.0), "yellow": (0.1,0.1,0.0), "green": (0.0,0.05,0.0)},
            TrafficPhase.YELLOW: {"red": (0.1,0.0,0.0), "yellow": (1.0,0.8,0.0), "green": (0.0,0.05,0.0)},
            TrafficPhase.GREEN:  {"red": (0.1,0.0,0.0), "yellow": (0.1,0.1,0.0), "green": (0.0,1.0,0.0)},
        }
        colors = light_colors[self.current_phase]

        # Two traffic light poles
        poles = [
            {"id_base": 0,  "x": -8.0, "y": -2.0},
            {"id_base": 10, "x":  8.0, "y":  2.0},
        ]

        light_z = {"red": 4.85, "yellow": 4.48, "green": 4.10}
        alpha   = {"red": 1.0 if self.current_phase==TrafficPhase.RED else 0.25,
                   "yellow": 1.0 if self.current_phase==TrafficPhase.YELLOW else 0.25,
                   "green": 1.0 if self.current_phase==TrafficPhase.GREEN else 0.25}

        stamp = self.get_clock().now().to_msg()

        for pole in poles:
            for i, colour_name in enumerate(["red", "yellow", "green"]):
                m = Marker()
                m.header.frame_id = "map"
                m.header.stamp    = stamp
                m.ns              = "traffic_lights"
                m.id              = pole["id_base"] + i
                m.type            = Marker.SPHERE
                m.action          = Marker.ADD
                m.pose.position.x = pole["x"]
                m.pose.position.y = pole["y"]
                m.pose.position.z = light_z[colour_name]
                m.pose.orientation.w = 1.0
                m.scale.x = m.scale.y = m.scale.z = 0.24
                rgb = colors[colour_name]
                m.color.r = rgb[0]
                m.color.g = rgb[1]
                m.color.b = rgb[2]
                m.color.a = alpha[colour_name]
                marker_array.markers.append(m)

        # HUD text marker showing current phase
        hud = Marker()
        hud.header.frame_id = "map"
        hud.header.stamp    = stamp
        hud.ns   = "traffic_hud"
        hud.id   = 99
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = 0.0
        hud.pose.position.y = 0.0
        hud.pose.position.z = 7.0
        hud.pose.orientation.w = 1.0
        hud.scale.z = 0.5
        if self.current_phase == TrafficPhase.RED:
            hud.color = ColorRGBA(r=1.0, g=0.0, b=0.0, a=1.0)
        elif self.current_phase == TrafficPhase.YELLOW:
            hud.color = ColorRGBA(r=1.0, g=0.8, b=0.0, a=1.0)
        else:
            hud.color = ColorRGBA(r=0.0, g=1.0, b=0.0, a=1.0)
        hud.text = f"TRAFFIC: {self.current_phase}"
        marker_array.markers.append(hud)

        self.marker_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = TrafficLightController()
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
