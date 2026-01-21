#!/usr/bin/env python3
import math
from typing import List

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from px4_msgs.msg import ObstacleDistance

UINT16_MAX = 65535


def norm_rad_pi(angle_rad: float) -> float:
    """Normalize angle to [-pi, pi)."""
    return (angle_rad + math.pi) % (2.0 * math.pi) - math.pi


def clamp_int(x: int, lo: int, hi: int) -> int:
    return lo if x < lo else hi if x > hi else x


class ScanToObstacleDistance(Node):
    """
    /scan (LaserScan) -> /fmu/in/obstacle_distance (px4_msgs/ObstacleDistance)

    Default contract:
      - FOV: 180 deg front (-90..+90)
      - bin_deg: 5 deg => 36 bins
      - distances[0..35] filled, distances[36..71]=UINT16_MAX
      - unit: cm
      - no obstacle: max_cm+1
      - unknown: UINT16_MAX
      - frame: MAV_FRAME_BODY_FRD
      - timestamp: us
    """

    def __init__(self):
        super().__init__("scan_to_obstacle_distance")

        # -------- Parameters --------
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("out_topic", "/fmu/in/obstacle_distance")

        self.declare_parameter("fov_deg", 180.0)
        self.declare_parameter("bin_deg", 5.0)

        # If 0 => auto from LaserScan.range_min/max (with clamps)
        self.declare_parameter("min_cm", 0)
        self.declare_parameter("max_cm", 0)

        self.declare_parameter("invert_angle", True)   # LaserScan CCW -> PX4 CW
        self.declare_parameter("yaw_offset_deg", 0.0)  # mounting correction (+cw in PX4)
        self.declare_parameter("no_data_as_no_obstacle", False)

        # Bin reduction method
        self.declare_parameter("use_quantile", False)
        self.declare_parameter("quantile", 0.10)       # 10th percentile

        # publish throttle (Hz). If <=0 => publish every scan.
        self.declare_parameter("publish_hz", 0.0)

        self.declare_parameter("debug", False)
        self.declare_parameter("debug_print_every_n", 20)

        self.scan_topic = str(self.get_parameter("scan_topic").value)
        self.out_topic = str(self.get_parameter("out_topic").value)

        self.fov_deg = float(self.get_parameter("fov_deg").value)
        self.bin_deg = float(self.get_parameter("bin_deg").value)

        self.min_cm_param = int(self.get_parameter("min_cm").value)
        self.max_cm_param = int(self.get_parameter("max_cm").value)

        self.invert_angle = bool(self.get_parameter("invert_angle").value)
        self.yaw_offset_deg = float(self.get_parameter("yaw_offset_deg").value)
        self.no_data_as_no_obstacle = bool(self.get_parameter("no_data_as_no_obstacle").value)

        self.use_quantile = bool(self.get_parameter("use_quantile").value)
        self.quantile = float(self.get_parameter("quantile").value)

        self.publish_hz = float(self.get_parameter("publish_hz").value)
        self.debug = bool(self.get_parameter("debug").value)
        self.debug_every_n = int(self.get_parameter("debug_print_every_n").value)

        if self.fov_deg <= 0.0 or self.fov_deg > 360.0:
            raise ValueError("fov_deg must be in (0, 360].")
        if self.bin_deg <= 0.0:
            raise ValueError("bin_deg must be > 0.")
        if not (0.0 <= self.quantile <= 1.0):
            raise ValueError("quantile must be in [0,1].")

        self.half_fov = self.fov_deg / 2.0
        self.bin_count = int(round(self.fov_deg / self.bin_deg))

        if self.bin_count <= 0:
            raise ValueError("bin_count computed as <=0. Check fov_deg/bin_deg.")
        if self.bin_count > 72:
            self.get_logger().warn(
                f"bin_count={self.bin_count} > 72, clamping to 72. Consider increasing bin_deg."
            )
            self.bin_count = 72
            self.bin_deg = self.fov_deg / 72.0

        # PX4: angle_offset is angle of index-0 element. We set index-0 = -half_fov.
        self.angle_offset = -self.half_fov

        # Throttle publish
        self._last_pub_time_ns = 0
        self._pub_period_ns = 0
        if self.publish_hz and self.publish_hz > 0.0:
            self._pub_period_ns = int(1e9 / self.publish_hz)

        pub_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub = self.create_publisher(ObstacleDistance, self.out_topic, pub_qos)
        self.sub = self.create_subscription(LaserScan, self.scan_topic, self.on_scan, qos_profile_sensor_data)

        self._pub_count = 0
        self._logged_scan_info = False

        self.get_logger().info(
            f"Sub: {self.scan_topic} -> Pub: {self.out_topic} | "
            f"FOV={self.fov_deg} bin={self.bin_deg} bins={self.bin_count} "
            f"invert_angle={self.invert_angle} yaw_offset_deg={self.yaw_offset_deg} "
            f"use_quantile={self.use_quantile} publish_hz={self.publish_hz}"
        )

    def _should_publish_now(self) -> bool:
        if self._pub_period_ns <= 0:
            return True
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_pub_time_ns >= self._pub_period_ns:
            self._last_pub_time_ns = now_ns
            return True
        return False

    def on_scan(self, scan: LaserScan):
        if not self._should_publish_now():
            return

        if not self._logged_scan_info:
            self._logged_scan_info = True
            amin = math.degrees(scan.angle_min)
            amax = math.degrees(scan.angle_max)
            ainc = math.degrees(scan.angle_increment)
            self.get_logger().info(
                f"LaserScan: angle_min={amin:.1f}deg angle_max={amax:.1f}deg inc={ainc:.3f}deg "
                f"range_min={scan.range_min:.3f}m range_max={scan.range_max:.3f}m frame_id='{scan.header.frame_id}'"
            )

        min_cm = self.min_cm_param if self.min_cm_param > 0 else int(round(max(scan.range_min, 0.02) * 100.0))
        max_cm = self.max_cm_param if self.max_cm_param > 0 else int(round(min(scan.range_max, 50.0) * 100.0))
        min_cm = clamp_int(min_cm, 1, 2000)
        max_cm = clamp_int(max_cm, min_cm + 1, 60000)

        no_obstacle = max_cm + 1

        bins: List[List[int]] = [[] for _ in range(self.bin_count)]

        angle = scan.angle_min
        yaw_off_rad = math.radians(self.yaw_offset_deg)

        for r in scan.ranges:
            if r is None or math.isnan(r):
                angle += scan.angle_increment
                continue

            a = norm_rad_pi(angle)

            # Convert to PX4 clockwise convention if requested
            if self.invert_angle:
                a = -a

            # Apply mounting yaw offset (in PX4 convention: +cw)
            a = norm_rad_pi(a + yaw_off_rad)

            a_deg = math.degrees(a)

            if a_deg < -self.half_fov or a_deg > self.half_fov:
                angle += scan.angle_increment
                continue

            if math.isinf(r):
                cm = no_obstacle
            else:
                cm = int(round(r * 100.0))
                if cm < min_cm:
                    cm = min_cm
                elif cm > max_cm:
                    cm = no_obstacle

            idx = int((a_deg + self.half_fov) / self.bin_deg)
            if idx < 0:
                idx = 0
            elif idx >= self.bin_count:
                idx = self.bin_count - 1

            bins[idx].append(cm)
            angle += scan.angle_increment

        distances = [UINT16_MAX] * 72

        for i in range(self.bin_count):
            if not bins[i]:
                distances[i] = no_obstacle if self.no_data_as_no_obstacle else UINT16_MAX
                continue

            vals = [v for v in bins[i] if v != UINT16_MAX]
            if not vals:
                distances[i] = no_obstacle if self.no_data_as_no_obstacle else UINT16_MAX
                continue

            if self.use_quantile:
                vals.sort()
                pos = int(round(self.quantile * (len(vals) - 1)))
                pos = clamp_int(pos, 0, len(vals) - 1)
                distances[i] = vals[pos]
            else:
                distances[i] = min(vals)

        msg = ObstacleDistance()
        msg.timestamp = int(self.get_clock().now().nanoseconds // 1000)  # us

        if hasattr(ObstacleDistance, "MAV_FRAME_BODY_FRD"):
            msg.frame = ObstacleDistance.MAV_FRAME_BODY_FRD
        else:
            msg.frame = 12  # fallback

        if hasattr(ObstacleDistance, "MAV_DISTANCE_SENSOR_LASER"):
            msg.sensor_type = ObstacleDistance.MAV_DISTANCE_SENSOR_LASER
        else:
            msg.sensor_type = 0

        msg.increment = float(self.bin_deg)
        msg.angle_offset = float(self.angle_offset)
        msg.min_distance = int(min_cm)
        msg.max_distance = int(max_cm)
        msg.distances = distances

        self.pub.publish(msg)

        self._pub_count += 1
        if self.debug and (self._pub_count % max(1, self.debug_every_n) == 0):
            front = distances[:self.bin_count]
            def sec(a, b):
                v = [x for x in front[a:b] if x not in (UINT16_MAX, no_obstacle)]
                return min(v) if v else None
            s0, s1, s2 = sec(0,6), sec(6,12), sec(12,18)
            s3, s4, s5 = sec(18,24), sec(24,30), sec(30,36) if self.bin_count>=36 else None
            self.get_logger().info(
                f"OD#{self._pub_count}: S0={s0} S1={s1} S2={s2} S3={s3} S4={s4} S5={s5}"
            )


def main():
    rclpy.init()
    node = ScanToObstacleDistance()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()



