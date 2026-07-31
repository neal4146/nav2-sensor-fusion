#!/usr/bin/env python3
"""Fakes GPS dropout under fusion_world's covered corridor.

gz-sim's navsat sensor has no line-of-sight/occlusion model - a roof over
the robot does nothing to the simulated fix on its own (see
fusion_world.sdf). This node is what actually turns the "GPS-denied
corridor" from set dressing into a real failure to fuse against: it watches
ground truth, and whenever the robot is inside the corridor's footprint, it
marks the republished fix STATUS_NO_FIX instead of passing the raw sensor
value through.

Republishing at the sensor's own rate with an explicit no-fix status
(rather than simply not publishing) means the denial window has a clean,
unambiguous start/end in any bag recorded for M6's evaluation, instead of
looking identical to "topic momentarily dropped a message."
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus
from nav_msgs.msg import Odometry


class GpsDenialNode(Node):

    def __init__(self):
        super().__init__('gps_denial_node')

        # Defaults match gps_denied_corridor's footprint in fusion_world.sdf
        # (pose x=13, roof size 6.0 x 4.0 -> x:[10,16], y:[-2,2]). Exposed
        # as parameters, not hardcoded, so a different world can override
        # them without editing this file.
        self.declare_parameter('zone_x_min', 10.0)
        self.declare_parameter('zone_x_max', 16.0)
        self.declare_parameter('zone_y_min', -2.0)
        self.declare_parameter('zone_y_max', 2.0)

        self._x_min = self.get_parameter('zone_x_min').value
        self._x_max = self.get_parameter('zone_x_max').value
        self._y_min = self.get_parameter('zone_y_min').value
        self._y_max = self.get_parameter('zone_y_max').value

        self._denied = False

        self.create_subscription(
            Odometry, 'ground_truth/odometry', self._ground_truth_cb, 10)
        self.create_subscription(
            NavSatFix, 'gps/fix_raw', self._fix_cb, 10)
        self._fix_pub = self.create_publisher(NavSatFix, 'gps/fix', 10)

        self.get_logger().info(
            f'GPS-denial zone: x in [{self._x_min}, {self._x_max}], '
            f'y in [{self._y_min}, {self._y_max}]')

    def _ground_truth_cb(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        inside = self._x_min <= x <= self._x_max and self._y_min <= y <= self._y_max
        if inside != self._denied:
            state = 'DENIED (entering covered corridor)' if inside else 'RESTORED (leaving covered corridor)'
            self.get_logger().info(f'GPS {state} at x={x:.2f}, y={y:.2f}')
        self._denied = inside

    def _fix_cb(self, msg: NavSatFix) -> None:
        if self._denied:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN
        self._fix_pub.publish(msg)


def main():
    rclpy.init()
    node = GpsDenialNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
