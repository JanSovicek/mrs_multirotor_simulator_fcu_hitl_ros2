#!/usr/bin/python3
"""
RViz markers for comparing the simulator ground truth with the FCU estimate.

For each odometry source a MarkerArray is published with:
  * axes at the odometry pose: sim x = red, y = green, z = blue; FCU x = red, y = green, z = orange (label colour)
  * a text label above the pose in the source's colour

  /multirotor_simulator/<uav>/odom  ->  /<uav>/rviz/odom_sim   "Sim Odometry"
  /<uav>/hw_api/odometry            ->  /<uav>/rviz/odom_fcu   "FCU Odometry"

The markers are drawn in the odometry's own frame_id, so the FCU markers rely on the static transform from
./static_tf.py. They expire after --lifetime seconds, so a source that stops publishing disappears from RViz.

Usage: ./odom_markers.py [--uav uav1] [--rate 30] [--axes-length 1.0]
"""

import argparse
import os
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

# name, input topic, output topic, label, label colour (r, g, b), label height above the pose [m],
# axis colours ((r, g, b) of x, y, z)
SOURCES = [
    ("sim", "/multirotor_simulator/{uav}/odom", "/{uav}/rviz/odom_sim", "SimOdometry", (0.10, 0.45, 1.00), 1.4,
     ((1.00, 0.00, 0.00), (0.00, 0.80, 0.00), (0.00, 0.00, 1.00))),
    ("fcu", "/{uav}/hw_api/odometry",          "/{uav}/rviz/odom_fcu", "FcuOdometry", (1.00, 0.45, 0.00), 1.8,
     ((1.00, 0.00, 0.00), (0.00, 0.80, 0.00), (1.00, 0.45, 0.00))),
]


class OdomMarkers(Node):

    def __init__(self, args):
        super().__init__("odom_markers")
        self.args = args
        self.period = 1.0 / args.rate if args.rate > 0 else 0.0
        self.last_pub = {}
        self.pubs = {}

        for name, topic_in, topic_out, label, color, label_height, axis_colors in SOURCES:
            topic_in = topic_in.format(uav=args.uav)
            topic_out = topic_out.format(uav=args.uav)
            self.pubs[name] = self.create_publisher(MarkerArray, topic_out, 5)
            self.last_pub[name] = 0.0
            # sensor-data QoS (best effort) is compatible with both reliable and best-effort publishers
            self.create_subscription(
                Odometry, topic_in,
                lambda msg, n=name, l=label, c=color, h=label_height, a=axis_colors: self.callback(msg, n, l, c, h, a),
                qos_profile_sensor_data)
            self.get_logger().info(f"{topic_in} -> {topic_out} ('{label}')")

    def callback(self, msg, name, label, color, label_height, axis_colors):
        now = time.monotonic()
        if now - self.last_pub[name] < self.period:
            return
        self.last_pub[name] = now

        lifetime = Duration(seconds=self.args.lifetime).to_msg()
        L = self.args.axes_length
        markers = MarkerArray()

        # axes: arrows defined in the body frame, placed with the odometry pose
        for i, (end, rgb) in enumerate(zip(((L, 0.0, 0.0), (0.0, L, 0.0), (0.0, 0.0, L)), axis_colors)):
            m = Marker()
            m.header.frame_id = msg.header.frame_id  # stamp left at 0 -> latest transform
            m.ns = f"{name}_axes"
            m.id = i
            m.type = Marker.ARROW
            m.action = Marker.ADD
            m.pose = msg.pose.pose
            m.points = [Point(x=0.0, y=0.0, z=0.0), Point(x=end[0], y=end[1], z=end[2])]
            m.scale.x = self.args.shaft_diameter
            m.scale.y = 2.0 * self.args.shaft_diameter
            m.scale.z = 0.2 * L
            m.color = ColorRGBA(r=rgb[0], g=rgb[1], b=rgb[2], a=1.0)
            m.lifetime = lifetime
            markers.markers.append(m)

        # label: above the pose in the world frame, always facing the camera
        t = Marker()
        t.header.frame_id = msg.header.frame_id
        t.ns = f"{name}_label"
        t.id = 0
        t.type = Marker.TEXT_VIEW_FACING
        t.action = Marker.ADD
        t.pose.position.x = msg.pose.pose.position.x
        t.pose.position.y = msg.pose.pose.position.y
        t.pose.position.z = msg.pose.pose.position.z + label_height
        t.pose.orientation.w = 1.0
        t.scale.z = self.args.text_size
        t.color = ColorRGBA(r=color[0], g=color[1], b=color[2], a=1.0)
        t.text = label
        t.lifetime = lifetime
        markers.markers.append(t)

        self.pubs[name].publish(markers)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--uav", default=os.environ.get("UAV_NAME", "uav1"), help="UAV name (default $UAV_NAME)")
    parser.add_argument("--rate", type=float, default=30.0, help="max marker rate per source [Hz], 0 = every message")
    parser.add_argument("--axes-length", type=float, default=1.0, help="axis length [m]")
    parser.add_argument("--shaft-diameter", type=float, default=0.08, help="axis shaft diameter [m]")
    parser.add_argument("--text-size", type=float, default=0.3, help="label height [m]")
    parser.add_argument("--lifetime", type=float, default=0.5, help="marker lifetime [s]")
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = OdomMarkers(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
