"""
Publish a LaserScan shortened by add-only virtual walls.

Subscribes to the raw scan, looks up the laser pose in the map frame from TF
at the scan's timestamp, and ray-casts every beam against the walls drawn
with ``virtual_wall_editor``. Each beam becomes min(real, virtual), so real
obstacles are never hidden.

Whenever the pose can't be trusted (no TF, stale TF, AMCL uncertain, laser
inside a wall) the raw scan is passed through unchanged, so the downstream
planner falls back to today's behaviour.

Do NOT feed the output to AMCL: localising against walls that were placed
using the current pose estimate is circular.
"""

import array
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from geometry_msgs.msg import Point, PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from lidar_filter.virtual_walls import VirtualWallFilter, load_walls, rasterize


def _yaw_from_quaternion(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class VirtualWallNode(Node):
    def __init__(self):
        super().__init__("virtual_wall_filter")

        p = self.declare_parameter
        p("walls_path", "")
        p("scan_input_topic", "/scan")
        p("scan_output_topic", "/scan/virtual")
        p("map_frame", "map")
        p("laser_frame", "")  # empty: use scan.header.frame_id
        p("wall_thickness", 0.09)
        p("max_cast_range", 10.0)
        p("fov_deg", 90.0)
        p("guard_margin", 0.05)
        p("tf_timeout", 0.0)  # s; 0 = never block, use the newest TF within max_pose_age
        p("max_pose_age", 0.1)
        p("use_amcl_health", True)
        p("amcl_pose_topic", "/amcl_pose")
        p("max_pos_std", 0.15)
        p("max_yaw_std_deg", 5.0)
        p("publish_markers", True)
        p("queue_depth", 1)  # 1: always process the newest scan, never build a backlog

        g = self.get_parameter
        walls_path = str(g("walls_path").value)
        if not walls_path:
            raise RuntimeError("walls_path parameter must point to a .walls.yaml file")
        self.map_frame = str(g("map_frame").value)
        self.laser_frame = str(g("laser_frame").value)
        self.tf_timeout = Duration(seconds=float(g("tf_timeout").value))
        self.max_pose_age = float(g("max_pose_age").value)
        self.use_amcl_health = bool(g("use_amcl_health").value)
        self.max_pos_std = float(g("max_pos_std").value)
        self.max_yaw_std = math.radians(float(g("max_yaw_std_deg").value))
        thickness = float(g("wall_thickness").value)

        self.wall_set = load_walls(walls_path)
        if self.wall_set.frame_id != self.map_frame:
            self.get_logger().warn(
                f"walls file frame '{self.wall_set.frame_id}' != map_frame '{self.map_frame}'"
            )
        occupied = rasterize(self.wall_set.grid, self.wall_set.walls, thickness)
        self.filter = VirtualWallFilter(
            self.wall_set.grid,
            occupied,
            max_cast_range=float(g("max_cast_range").value),
            fov=math.radians(float(g("fov_deg").value)),
            guard_margin=float(g("guard_margin").value),
        )
        self.get_logger().info(
            f"loaded {len(self.wall_set.walls)} virtual walls from {walls_path} "
            f"({int(occupied.sum())} cells at {self.wall_set.grid.resolution} m, "
            f"thickness {thickness} m)"
        )

        self.tf_buffer = Buffer()
        # TF gets its own node + executor thread. In Humble,
        # TransformListener(node, spin_thread=True) adds the *whole* node to a
        # second executor, so scan callbacks would also run on the TF thread:
        # TF falls behind (seconds at 1 kHz /tf) and two threads publish
        # scans concurrently (filtered and raw interleaved).
        # use_global_arguments=False: a node rename (launch `name=`) applies
        # to every node in the process and would give this one the same name.
        self._tf_node = rclpy.create_node(
            f"{self.get_name()}_tf",
            use_global_arguments=False,
            parameter_overrides=[
                Parameter("use_sim_time", value=bool(g("use_sim_time").value))
            ],
        )
        self.tf_listener = TransformListener(self.tf_buffer, self._tf_node)
        self._tf_executor = SingleThreadedExecutor()
        self._tf_executor.add_node(self._tf_node)
        self._tf_thread = threading.Thread(target=self._tf_executor.spin, daemon=True)
        self._tf_thread.start()

        self.amcl_ok = not self.use_amcl_health
        self.amcl_reason = "no AMCL pose received yet"
        if self.use_amcl_health:
            amcl_qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.create_subscription(
                PoseWithCovarianceStamped, g("amcl_pose_topic").value, self._amcl_cb, amcl_qos
            )

        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=int(g("queue_depth").value),
        )
        self.scan_pub = self.create_publisher(LaserScan, g("scan_output_topic").value, 10)
        self.active_pub = self.create_publisher(Bool, "~/active", 10)
        self.create_subscription(LaserScan, g("scan_input_topic").value, self._scan_cb, scan_qos)

        latched = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        if g("publish_markers").value:
            self.marker_pub = self.create_publisher(MarkerArray, "~/walls", latched)
            self._marker_msg = self._markers(thickness)
            self.marker_pub.publish(self._marker_msg)
            # Latched for late transient-local subscribers, and re-sent every
            # second because RViz subscribes volatile by default.
            self.create_timer(1.0, lambda: self.marker_pub.publish(self._marker_msg))

        self._last_active = None
        self._times = []
        self._last_timing_log = time.monotonic()

    # ---------------------------------------------------------------- inputs

    def destroy_node(self):
        self._tf_executor.shutdown()
        self._tf_node.destroy_node()
        super().destroy_node()

    def _amcl_cb(self, msg: PoseWithCovarianceStamped):
        cov = msg.pose.covariance
        pos_std = math.sqrt(max(cov[0], 0.0) + max(cov[7], 0.0))
        yaw_std = math.sqrt(max(cov[35], 0.0))
        if pos_std > self.max_pos_std:
            self.amcl_ok = False
            self.amcl_reason = f"AMCL position std {pos_std:.2f} m > {self.max_pos_std:.2f} m"
        elif yaw_std > self.max_yaw_std:
            self.amcl_ok = False
            self.amcl_reason = (
                f"AMCL yaw std {math.degrees(yaw_std):.1f} deg > "
                f"{math.degrees(self.max_yaw_std):.1f} deg"
            )
        else:
            self.amcl_ok = True
            self.amcl_reason = ""

    def _laser_pose(self, msg: LaserScan):
        """Return ((x, y, yaw), None) or (None, reason)."""
        frame = self.laser_frame or msg.header.frame_id
        stamp = Time.from_msg(msg.header.stamp)
        try:
            tf = self.tf_buffer.lookup_transform(
                self.map_frame, frame, stamp, timeout=self.tf_timeout
            )
        except TransformException:
            # Fall back to the newest transform if it is close enough in time.
            try:
                tf = self.tf_buffer.lookup_transform(self.map_frame, frame, Time())
            except TransformException as e:
                return None, f"no TF {self.map_frame} -> {frame}: {e}"
            age = abs((stamp - Time.from_msg(tf.header.stamp)).nanoseconds) * 1e-9
            if age > self.max_pose_age:
                return None, f"TF {self.map_frame} -> {frame} is {age * 1e3:.0f} ms from scan"
        t = tf.transform.translation
        return (t.x, t.y, _yaw_from_quaternion(tf.transform.rotation)), None

    # ---------------------------------------------------------------- main

    def _scan_cb(self, msg: LaserScan):
        start = time.perf_counter()
        pose, reason = self._laser_pose(msg)
        if pose is not None and not self.amcl_ok:
            reason = self.amcl_reason
        out_ranges = None
        if reason is None:
            ranges = np.asarray(msg.ranges, dtype=np.float64)
            angles = msg.angle_min + np.arange(ranges.size) * msg.angle_increment
            filtered = self.filter.filter_scan(ranges, angles, *pose)
            if self.filter.last_guard_triggered:
                reason = "laser is inside a virtual wall (bad pose or wall on the track?)"
            else:
                out_ranges = filtered

        if out_ranges is None:
            self.get_logger().warn(
                f"passing raw scan through: {reason}", throttle_duration_sec=1.0
            )
            self.scan_pub.publish(msg)
        else:
            msg.ranges = array.array("f", out_ranges.astype(np.float32).tobytes())
            self.scan_pub.publish(msg)  # header (frame, stamp) unchanged

        active = out_ranges is not None
        self.active_pub.publish(Bool(data=active))
        if active != self._last_active:
            # Separate call sites: rclpy forbids one site changing severity.
            if active:
                self.get_logger().info("virtual walls ACTIVE")
            else:
                self.get_logger().warn(f"virtual walls INACTIVE: {reason}")
            self._last_active = active
        self._log_timing(time.perf_counter() - start)

    def _log_timing(self, dt):
        self._times.append(dt)
        now = time.monotonic()
        if now - self._last_timing_log >= 10.0 and self._times:
            t = np.asarray(self._times) * 1e3
            self.get_logger().info(
                f"scan processing: mean {t.mean():.2f} ms, max {t.max():.2f} ms "
                f"over {t.size} scans"
            )
            self._times = []
            self._last_timing_log = now

    def _markers(self, thickness) -> MarkerArray:
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, wall in enumerate(self.wall_set.walls):
            m = Marker()
            m.header.frame_id = self.map_frame
            m.ns = "virtual_walls"
            m.id = i
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = max(thickness, 0.02)
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.15, 0.1, 0.8
            m.pose.orientation.w = 1.0
            pts = list(wall.points)
            if wall.closed and len(pts) >= 3:
                pts.append(pts[0])
            m.points = [Point(x=float(x), y=float(y), z=0.05) for x, y in pts]
            arr.markers.append(m)
        return arr


def main(args=None):
    rclpy.init(args=args)
    node = VirtualWallNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
