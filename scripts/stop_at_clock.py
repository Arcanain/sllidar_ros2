#!/usr/bin/env python3
"""/clock が指定の時刻（bag の開始 + end_sec）に達したら終了する。launch はこの終了を合図に bag の再生を止める。"""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rosgraph_msgs.msg import Clock


class StopAtClock(Node):
    def __init__(self, stop_ns: int):
        super().__init__('stop_at_clock')
        self.stop_ns_ = stop_ns
        self.done_ = False
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(Clock, '/clock', self.clockCallback, qos)

    def clockCallback(self, msg: Clock) -> None:
        now_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec
        if now_ns >= self.stop_ns_ and not self.done_:
            self.get_logger().info('reached end time, stopping playback')
            self.done_ = True


def main() -> None:
    rclpy.init(args=sys.argv)
    node = StopAtClock(int(sys.argv[1]))
    while rclpy.ok() and not node.done_:
        rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
