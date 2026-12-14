"""Follow a sensor-built map in the isolated PX4/Gazebo simulation."""
import json
import os
from collections import deque
from math import asin, atan2, cos, dist, isfinite, pi, sin, sqrt
from pathlib import Path
from time import monotonic, time

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from px4_msgs.msg import VehicleAttitude
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

from control.px4_sitl import StaticAvoidanceSITL, main
from control.waypoint_follower import WaypointFollower
from planner.lidar_grid import LidarGrid
from planner.static_map import load_scenario


class LidarAvoidanceSITL(StaticAvoidanceSITL):
    flight_timeout = 240.0
    flight_phase = "following lidar route"

    def configure_route(self):
        task = self.scenario
        self.grid = LidarGrid(task.bounds, task.grid, task.clearance)
        self.follower = None
        self.ends_at_goal = False
        self.visited = set()
        self.last_scan_at = self.last_map_at = self.last_plan_at = 0.0
        self.attitude = None
        self.attitude_at = 0.0
        self.hold_position = None
        self.replan_after = 0.0
        self.breadcrumbs = deque(maxlen=40)
        self.retreat_target = None
        trace = os.environ.get("LIDAR_TRACE_PATH")
        self.trace_path = Path(trace) if trace else None
        self.trace_last = 0.0
        self.trace_reason = None
        self.scan_state = "waiting for scan"
        self.latest_scan = None
        self.map_pub = self.create_publisher(OccupancyGrid, "/avoidance/map", 1)
        self.transforms = TransformBroadcaster(self)
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self.update_scan, qos_profile_sensor_data,
        )

    def discover_telemetry(self):
        super().discover_telemetry()
        self.discover_topic("vehicle_attitude", VehicleAttitude, self.update_attitude)

    def update_attitude(self, message):
        q = tuple(message.q)
        norm = sqrt(sum(v * v for v in q))
        if not isfinite(norm) or norm < 0.5:
            self.attitude = None
            return
        w, x, y, z = (v / norm for v in q)
        roll = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
        yaw = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.attitude = roll, -pitch, pi / 2 - yaw
        self.attitude_at = monotonic()

    def ready_for_arm(self):
        return monotonic() - self.last_scan_at < 0.6 and self.attitude is not None and (
            monotonic() - self.attitude_at < 0.35
        )

    def update_scan(self, msg):
        now = monotonic()
        if not msg.ranges or not (isfinite(msg.range_min) and isfinite(msg.range_max)
                                  and 0 <= msg.range_min < msg.range_max):
            self.scan_state = "invalid scan metadata"
            return
        if not any(msg.range_min <= value <= msg.range_max or value == float("inf")
                   for value in msg.ranges):
            self.scan_state = "scan has no usable rays"
            return
        self.last_scan_at = now
        if self.trace_path is not None:
            self.latest_scan = {
                "angle_min": msg.angle_min, "angle_increment": msg.angle_increment,
                "range_min": msg.range_min, "range_max": msg.range_max,
                "ranges": [value if isfinite(value) else ("inf" if value > 0 else None)
                           for value in msg.ranges],
            }
        if self.origin is None or self.attitude is None or self.position is None:
            self.scan_state = "awaiting pose"
            return
        if now - min(self.position_at, self.attitude_at) > 0.35:
            self.scan_state = "pose is stale"
            return
        if not (self.position.xy_valid and self.position.z_valid
                and all(isfinite(v) for v in (self.position.x, self.position.y, self.position.z))):
            self.scan_state = "position invalid"
            return
        roll, pitch, yaw = self.attitude
        height = self.origin[2] - self.position.z
        if height < self.scenario.height - 0.22:
            self.scan_state = "below mapping height"
            return
        if cos(roll) * cos(pitch) < 0.985:
            self.scan_state = "tilt outside mapping limit"
            return
        self.scan_state = "mapping"
        east, north = self.enu_point(self.position)
        # Rotate the 0.35 m mounting offset into ENU.
        up = 0.35
        east += up * (cos(yaw) * sin(pitch) * cos(roll) + sin(yaw) * sin(roll))
        north += up * (sin(yaw) * sin(pitch) * cos(roll) - cos(yaw) * sin(roll))
        self.publish_scan_transform(msg, east, north, height + up * cos(roll) * cos(pitch))
        if now - self.last_map_at < 0.19:
            return
        usable = self.grid.observe(
            (east, north), yaw, msg.angle_min, msg.angle_increment, msg.ranges,
            msg.range_min, msg.range_max,
        )
        if usable:
            self.last_map_at = now
            self.publish_map()

    def publish_map(self):
        message = OccupancyGrid()
        message.header.frame_id = "map"
        message.header.stamp = self.get_clock().now().to_msg()
        message.info.resolution = self.grid.resolution
        message.info.width, message.info.height = self.grid.width, self.grid.height
        message.info.origin.position.x, message.info.origin.position.y = self.grid.origin
        message.info.origin.orientation.w = 1.0
        message.data = self.grid.values()
        self.map_pub.publish(message)

    def publish_scan_transform(self, scan, east, north, height):
        if not scan.header.frame_id:
            return
        roll, pitch, yaw = (angle / 2 for angle in self.attitude)
        cr, sr, cp, sp, cy, sy = cos(roll), sin(roll), cos(pitch), sin(pitch), cos(yaw), sin(yaw)
        msg = TransformStamped()
        msg.header.frame_id = "map"
        msg.header.stamp = scan.header.stamp
        msg.child_frame_id = scan.header.frame_id
        msg.transform.translation.x = east
        msg.transform.translation.y = north
        msg.transform.translation.z = height
        msg.transform.rotation.w = cr * cp * cy + sr * sp * sy
        msg.transform.rotation.x = sr * cp * cy - cr * sp * sy
        msg.transform.rotation.y = cr * sp * cy + sr * cp * sy
        msg.transform.rotation.z = cr * cp * sy - sr * sp * cy
        self.transforms.sendTransform(msg)

    def record(self, reason, point=None, *, force=False):
        if self.trace_path is None:
            return
        now = monotonic()
        if not force and reason == self.trace_reason and now - self.trace_last < 3.0:
            return
        self.trace_reason, self.trace_last = reason, now
        if point is not None and not all(isfinite(value) for value in point):
            point = None
        cell = self.grid.cell(point) if point is not None else None
        sample = {
            "time": time(),
            "phase": self.phase,
            "reason": reason,
            "scan_state": self.scan_state,
            "point": point,
            "cell": cell,
            "cell_is_free": cell in self.grid.free,
            "cell_is_hit": cell in self.grid.hits,
            "cell_is_inflated": cell in self.grid.blocked,
            "goal": self.scenario.goal,
            "bounds": self.scenario.bounds,
            "resolution": self.grid.resolution,
            "clearance": self.scenario.clearance,
            "free": sorted(self.grid.free),
            "hits": sorted(self.grid.hits),
            "visited": sorted(self.visited),
            "scan": self.latest_scan,
            "scan_age": round(now - self.last_scan_at, 3) if self.last_scan_at else None,
            "map_age": round(now - self.last_map_at, 3) if self.last_map_at else None,
            "attitude_age": round(now - self.attitude_at, 3) if self.attitude_at else None,
            "route": self.follower.route if self.follower else None,
            "route_index": self.follower.index if self.follower else None,
            "hold": self.hold_position,
            "retreat": self.retreat_target,
        }
        try:
            with self.trace_path.open("a", encoding="utf-8") as trace:
                trace.write(json.dumps(sample, separators=(",", ":")) + "\n")
        except OSError as error:
            self.get_logger().warning(f"Lidar trace disabled: {error}")
            self.trace_path = None

    def abort(self, reason):
        point = self.enu_point(self.position) if self.origin is not None and self.position is not None else None
        self.record(reason, point, force=True)
        super().abort(reason)

    def hold(self, point):
        if self.hold_position is None:
            self.hold_position = point
        self.send_target(self.hold_position, self.scenario.height)

    def pause_route(self, point, now, reason):
        if self.follower is not None:
            self.get_logger().warning(reason)
        self.record(reason, point)
        self.follower = None
        self.replan_after = now + 0.6
        self.hold(point)
        return False

    def planned_leg_clear(self, point):
        # Inspect the planned leg from the projected position. The separate
        # setpoint check covers the actual motion from the measured position.
        follower = self.follower
        start, end = follower.route[follower.index - 1:follower.index + 1]
        dx, dy = end[0] - start[0], end[1] - start[1]
        length2 = dx * dx + dy * dy
        if length2 == 0.0:
            return self.grid.clear(point, end)
        fraction = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length2
        fraction = min(1.0, max(0.0, fraction))
        projected = (start[0] + fraction * dx, start[1] + fraction * dy)
        return self.grid.clear(projected, end)

    def retreat(self, point):
        if self.retreat_target is not None:
            if dist(point, self.retreat_target) <= 0.16 and self.grid.traversable(self.grid.cell(point)):
                self.retreat_target = None
                return self.pause_route(point, monotonic(), "Retreat complete; replanning.")
            if not self.grid.can_retreat(point, self.retreat_target, min_gain=-0.04):
                self.retreat_target = None
        if self.retreat_target is None:
            self.retreat_target = self.grid.retreat_waypoint(point, self.breadcrumbs)
            if self.retreat_target is not None:
                self.get_logger().warning("Inside planning margin; retreating through observed free space.")
        if self.retreat_target is None:
            self.record("outside traversable grid; no safe retreat", point)
            self.hold(point)
            return False
        self.record("retreating", point)
        self.hold_position = None
        distance = dist(point, self.retreat_target)
        fraction = min(1.0, 0.30 / max(distance, 1e-6))
        target = tuple(a + (b - a) * fraction for a, b in zip(point, self.retreat_target))
        self.send_target(target, self.scenario.height)
        return False

    def flight_step(self, point):
        now = monotonic()
        if now - self.last_map_at > 0.7:
            self.retreat_target = None
            return self.pause_route(point, now, "Laser map stale; holding position.")

        if self.retreat_target is not None or not self.grid.traversable(self.grid.cell(point)):
            if self.follower is not None:
                return self.pause_route(point, now, "Planned leg blocked; holding for a new scan.")
            if now < self.replan_after:
                self.hold(point)
                return False
            return self.retreat(point)
        if not self.breadcrumbs or dist(point, self.breadcrumbs[-1]) >= 0.20:
            self.breadcrumbs.append(point)

        if self.follower is not None and not self.planned_leg_clear(point):
            return self.pause_route(point, now, "Planned leg blocked; holding for a new scan.")

        if self.follower is None:
            if now < self.replan_after or now - self.last_plan_at < 0.5:
                self.hold(point)
                return False
            self.last_plan_at = now
            result = self.grid.route(point, self.scenario.goal, self.visited)
            if result is None or result[0] is None:
                self.record("no route to goal or an unvisited frontier", point)
                self.hold(point)
                return False
            route, self.ends_at_goal = result
            self.follower = WaypointFollower(route, self.scenario.speed, reach_radius=0.12)
            self.get_logger().info(
                f"Laser route: {len(route)} points to "
                f"{'goal' if self.ends_at_goal else 'frontier'} {route[-1]}."
            )

        target = self.follower.update(point, 0.1)
        if not self.grid.clear(point, target):
            return self.pause_route(point, now, "Next setpoint blocked; holding for a new scan.")
        self.hold_position = None
        self.send_target(target, self.scenario.height)
        self.record("following", point)
        if self.follower.done:
            if self.ends_at_goal and dist(point, self.scenario.goal) <= 0.25:
                return True
            self.visited.add(self.grid.cell(self.follower.route[-1]))
            self.follower = None
        return False


def load_task(config_path):
    return load_scenario(config_path, read_obstacles=False)


if __name__ == "__main__":
    raise SystemExit(main(LidarAvoidanceSITL, load_task))
