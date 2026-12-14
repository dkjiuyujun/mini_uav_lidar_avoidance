"""Run a known-map waypoint route in PX4 SITL through ROS 2."""

import argparse
import os
import re
from math import dist, isfinite, nan
from time import monotonic

import rclpy
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint
from px4_msgs.msg import VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from control.waypoint_follower import WaypointFollower
from planner.grid_astar import plan, segment_clearance
from planner.static_map import load_scenario


class StaticAvoidanceSITL(Node):
    flight_timeout = 160.0
    flight_phase = "following static route"

    def __init__(self, scenario, startup_timeout=60.0):
        super().__init__("mini_uav_static_avoidance")
        self.scenario = scenario
        self.mode_pub = self.create_publisher(OffboardControlMode, "/fmu/in/offboard_control_mode", 10)
        self.target_pub = self.create_publisher(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", 10)
        self.command_pub = self.create_publisher(VehicleCommand, "/fmu/in/vehicle_command", 10)
        self.sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.VOLATILE)
        self.subscriptions_found = {}
        self.position = None
        self.status = None
        self.position_at = self.status_at = 0.0
        self.origin = None
        self.reset_counters = None
        self.phase = "waiting for PX4 telemetry"
        self.phase_since = monotonic()
        self.phase_timeout = startup_timeout
        self.last_command = 0.0
        self.last_preflight_notice = 0.0
        self.done = False
        self.failed = False
        self.configure_route()
        self.tick_timer = self.create_timer(0.1, self.tick)
        self.get_logger().info(self.phase)

    def configure_route(self):
        self.route = plan(self.scenario)
        self.follower = WaypointFollower(self.route, self.scenario.speed)

    def discover_telemetry(self):
        self.discover_topic("vehicle_local_position", VehicleLocalPosition, self.update_position)
        self.discover_topic("vehicle_status", VehicleStatus, self.update_status)

    def discover_topic(self, name, message_type, callback):
        if name in self.subscriptions_found:
            return
        candidates = [
            topic for topic, types in self.get_topic_names_and_types()
            if re.fullmatch(f"/fmu/out/{name}(?:_v[0-9]+)?", topic)
            and f"px4_msgs/msg/{message_type.__name__}" in types
        ]
        if candidates:
            topic = min(candidates, key=len)
            self.subscriptions_found[name] = self.create_subscription(
                message_type, topic, callback, self.sensor_qos,
            )
            self.get_logger().info(f"Subscribed to {topic}")

    def ready_for_arm(self):
        return True

    def enu_point(self, position):
        east, north = self.scenario.start
        return east + position.y - self.origin[1], north + position.x - self.origin[0]

    def update_position(self, message):
        self.position, self.position_at = message, monotonic()

    def update_status(self, message):
        self.status, self.status_at = message, monotonic()

    def stamp(self):
        return self.get_clock().now().nanoseconds // 1000

    def change_phase(self, phase, timeout):
        self.phase, self.phase_since, self.phase_timeout = phase, monotonic(), timeout
        self.last_command = 0.0
        self.get_logger().info(phase)

    def send_command(self, code, param1=nan, param2=nan):
        if monotonic() - self.last_command < 1.0:
            return
        self.last_command = monotonic()
        msg = VehicleCommand()
        msg.timestamp = self.stamp()
        msg.command, msg.param1, msg.param2 = code, float(param1), float(param2)
        msg.param3 = msg.param4 = msg.param5 = msg.param6 = msg.param7 = nan
        msg.target_system = msg.target_component = msg.source_system = 1
        msg.source_component = 191
        msg.from_external = True
        self.command_pub.publish(msg)

    def send_heartbeat(self):
        msg = OffboardControlMode()
        msg.timestamp = self.stamp()
        msg.position = True
        self.mode_pub.publish(msg)

    def send_target(self, point, height):
        east, north = point
        start_east, start_north = self.scenario.start
        local_north, local_east, local_down = self.origin
        msg = TrajectorySetpoint()
        msg.timestamp = self.stamp()
        msg.position = [local_north + north - start_north,
                        local_east + east - start_east, local_down - height]
        msg.velocity = msg.acceleration = msg.jerk = [nan, nan, nan]
        msg.yaw = msg.yawspeed = nan
        self.target_pub.publish(msg)

    def is_armed(self):
        return self.status is not None and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    def is_offboard(self):
        return self.status is not None and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def abort(self, reason):
        self.get_logger().error(reason)
        self.failed = True
        if self.is_armed() and monotonic() - self.status_at < 2.0:
            self.change_phase("landing after abort", 40.0)
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            return
        self.done = True

    def tick(self):
        now = monotonic()
        elapsed = now - self.phase_since
        position = self.position
        if self.phase.startswith("landing"):
            if now - self.status_at < 2.0 and not self.is_armed():
                self.done = True
                self.get_logger().info("Landing finished.")
            elif elapsed > self.phase_timeout:
                self.get_logger().error("Landing did not complete before the timeout.")
                self.failed = self.done = True
            else:
                self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            return

        position_ready = (
            position is not None and now - self.position_at < 1.0 and position.xy_valid
            and position.z_valid and all(isfinite(v) for v in (position.x, position.y, position.z))
        )
        status_ready = self.status is not None and now - self.status_at < 2.0
        if self.phase == "waiting for PX4 telemetry":
            self.discover_telemetry()
            if position_ready and status_ready:
                if self.is_armed():
                    self.get_logger().error("Start with a freshly spawned, disarmed SITL vehicle.")
                    self.failed = self.done = True
                    return
                self.origin = (position.x, position.y, position.z)
                self.reset_counters = (position.xy_reset_counter, position.z_reset_counter)
                self.change_phase("priming offboard heartbeat", 5.0)
            elif elapsed > self.phase_timeout:
                self.abort("PX4 telemetry timed out. Check MicroXRCEAgent and px4_msgs versions.")
            return

        if elapsed > self.phase_timeout or not (position_ready and status_ready):
            self.abort(f"Telemetry or phase timed out: {self.phase}")
            return
        if (position.xy_reset_counter, position.z_reset_counter) != self.reset_counters:
            self.abort("PX4 reset its local origin.")
            return

        self.send_heartbeat()
        if self.phase == "priming offboard heartbeat":
            if elapsed >= 1.5:
                self.change_phase("requesting offboard", 8.0)
            return
        if self.phase == "requesting offboard":
            if self.is_offboard():
                self.change_phase("arming in offboard", 90.0)
            else:
                self.send_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                return
        if not self.is_offboard():
            self.abort("PX4 left offboard mode.")
            return
        if self.phase == "arming in offboard":
            self.send_target(self.scenario.start, 0.0)
            if self.is_armed():
                self.change_phase("taking off", 25.0)
            elif not getattr(self.status, "pre_flight_checks_pass", True):
                if now - self.last_preflight_notice >= 5.0:
                    self.last_preflight_notice = now
                    self.get_logger().warning(
                        "Waiting for PX4 preflight checks. If PX4 reports no GCS, "
                        "open QGroundControl and verify the MAVLink connection."
                    )
                return
            elif not self.ready_for_arm():
                if now - self.last_preflight_notice >= 5.0:
                    self.last_preflight_notice = now
                    self.get_logger().warning("Waiting for valid laser and attitude messages.")
                return
            else:
                self.send_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                return
        if not self.is_armed():
            self.abort("PX4 disarmed unexpectedly.")
            return
        height = self.origin[2] - position.z
        if self.phase == "taking off":
            self.send_target(self.scenario.start, self.scenario.height)
            if abs(height - self.scenario.height) < 0.20:
                self.change_phase(self.flight_phase, self.flight_timeout)
            return

        if self.flight_step(self.enu_point(position)):
            self.get_logger().info("Goal reached.")
            self.change_phase("landing at goal", 40.0)
            self.send_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    def flight_step(self, point):
        if segment_clearance(point, point, self.scenario.circles) < self.scenario.clearance / 2:
            self.abort("SITL tracking left the expected clearance corridor.")
            return False
        target = self.follower.update(point, 0.1)
        self.send_target(target, self.scenario.height)
        return self.follower.done and dist(point, self.scenario.goal) <= 0.25


def main(node_type=StaticAvoidanceSITL, scenario_loader=load_scenario):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/scenario.json")
    parser.add_argument("--startup-timeout", type=float,
                        default=os.environ.get("PX4_READY_TIMEOUT", "60"),
                        help="Maximum time to wait for PX4 telemetry, in seconds.")
    parser.add_argument("--execute", action="store_true", required=True,
                        help="Use only with an isolated local PX4 SITL instance.")
    args = parser.parse_args()
    if not isfinite(args.startup_timeout) or args.startup_timeout <= 0:
        parser.error("--startup-timeout must be a finite positive number.")
    scenario = scenario_loader(args.config)
    rclpy.init()
    node = None
    try:
        node = node_type(scenario, args.startup_timeout)
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
        return int(node.failed or not node.done)
    except KeyboardInterrupt:
        return 130
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
