#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from px4_msgs.msg import ObstacleDistance

UINT16_MAX = 65535

class ObstacleDistanceInspector(Node):
    def __init__(self):
        super().__init__("obstacle_distance_inspector")
        self.declare_parameter("topic", "/fmu/in/obstacle_distance")
        self.declare_parameter("bin_count", 36)
        self.declare_parameter("print_hz", 2.0)

        self.topic = str(self.get_parameter("topic").value)
        self.bin_count = int(self.get_parameter("bin_count").value)

        qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub = self.create_subscription(ObstacleDistance, self.topic, self.cb, qos)

        self.last = None
        self.timer = self.create_timer(1.0 / float(self.get_parameter("print_hz").value), self.print_once)

    def cb(self, msg: ObstacleDistance):
        self.last = msg

    def _sector_min(self, d, a, b, no_obs):
        vals = [x for x in d[a:b] if x not in (UINT16_MAX, no_obs)]
        return min(vals) if vals else None

    def print_once(self):
        if self.last is None:
            self.get_logger().warn("No obstacle_distance received yet.")
            return

        msg = self.last
        d = list(msg.distances[:self.bin_count])
        no_obs = int(msg.max_distance) + 1

        s0 = self._sector_min(d, 0, 6, no_obs)
        s1 = self._sector_min(d, 6, 12, no_obs)
        s2 = self._sector_min(d, 12, 18, no_obs)
        s3 = self._sector_min(d, 18, 24, no_obs)
        s4 = self._sector_min(d, 24, 30, no_obs)
        s5 = self._sector_min(d, 30, 36, no_obs)

        self.get_logger().info(
            f"S0={s0} S1={s1} S2={s2} S3={s3} S4={s4} S5={s5} | inc={msg.increment} off={msg.angle_offset}"
        )

def main():
    rclpy.init()
    node = ObstacleDistanceInspector()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()



