#! /usr/bin/env python3

import rclpy
# import the ROS2 python libraries
from rclpy.node import Node
# import the Twist module from geometry_msgs interface
from geometry_msgs.msg import Point, PoseArray
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.duration import Duration
from rclpy.qos import ReliabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import QoSDurabilityPolicy
from rclpy.qos import QoSLivelinessPolicy
from rclpy.qos import QoSReliabilityPolicy

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor


class CircleMarkerPublisher(Node):

    def __init__(self):

        self.group1 = MutuallyExclusiveCallbackGroup()
        self.group2 = MutuallyExclusiveCallbackGroup()
        super().__init__('cicle_marker_publisher_node')

        self.marker_array_obj = MarkerArray()

        self.subscriber = self.create_subscription(
            PoseArray,
            '/objects_detected',
            self.cicles_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
            callback_group=self.group1)

        qos_profile_publisher = QoSProfile(depth=10)
        qos_profile_publisher.durability = QoSDurabilityPolicy.VOLATILE
        qos_profile_publisher.deadline = Duration(seconds=2)
        qos_profile_publisher.liveliness = QoSLivelinessPolicy.AUTOMATIC
        qos_profile_publisher.liveliness_lease_duration = Duration(seconds=2)
        qos_profile_publisher.reliability = QoSReliabilityPolicy.BEST_EFFORT

        self.init_marker_array()

        self.publisher_ = self.create_publisher(
            MarkerArray, 'marker_basic', qos_profile=qos_profile_publisher)

        timer_period = 0.1
        self.timer = self.create_timer(
            timer_period, self.timer_callback, callback_group=self.group2)

    def timer_callback(self):
        self.publisher_.publish(self.marker_array_obj)
        self.get_logger().info('Publishing: "%s"' % self.marker_array_obj)

    def cicles_callback(self, msg, BASIC_RADIUS=0.1):
        poses_list = msg.poses
        self.get_logger().info('OBJECTS DETECTED: "%s"' % poses_list)
        radius = BASIC_RADIUS
        self.update_marker_values(poses_list, radius)

    def update_marker_values(self, in_pose_array, radius):

        array_markers_aux = []

        for pose_obj in in_pose_array:
            marker_object = self.init_marker(index=0, z_val=0.0)
            my_point = Point()
            my_point.x = pose_obj.position.x
            my_point.y = pose_obj.position.y
            my_point.z = 0.0
            marker_object.pose.position = my_point

            marker_object.pose.orientation.x = 0.0
            marker_object.pose.orientation.y = 0.0
            marker_object.pose.orientation.z = 0.0
            marker_object.pose.orientation.w = 1.0
            # We need the diameter
            marker_object.scale.x = 1.0 * (radius)
            marker_object.scale.y = 1.0 * (radius)
            marker_object.scale.z = 1.0 * (radius)

            array_markers_aux.append(marker_object)

        self.marker_array_obj.markers = array_markers_aux

        self.get_logger().warning('UPDATED Markers: "%s"' % marker_object)

    def init_marker_array(self):

        self.marker_array_obj.markers.append(
            self.init_marker(index=0, z_val=0.0))

    def init_marker(self, index=0, z_val=0.0):

        marker_object = Marker()
        marker_object.header.frame_id = "barista_1/laser_sensor_link"
        marker_object.header.stamp = self.get_clock().now().to_msg()
        marker_object.ns = ""
        marker_object.id = index
        marker_object.type = Marker.SPHERE
        marker_object.action = Marker.ADD

        my_point = Point()
        my_point.x = 0.0
        my_point.z = 0.0
        marker_object.pose.position = my_point

        marker_object.pose.orientation.x = 0.0
        marker_object.pose.orientation.y = 0.0
        marker_object.pose.orientation.z = 0.0
        marker_object.pose.orientation.w = 1.0
        marker_object.scale.x = 1.0
        marker_object.scale.y = 1.0
        marker_object.scale.z = 1.0

        marker_object.color.r = 1.0
        marker_object.color.g = 1.0
        marker_object.color.b = 1.0
        # This has to be, otherwise it will be transparent
        marker_object.color.a = 1.0

        # If we want it for ever, 0, otherwise seconds before desapearing
        """
        builtin_interfaces/Duration lifetime
            int32 sec
            uint32 nanosec

        """
        durantion_obj = Duration().to_msg()
        self.get_logger().info(str(durantion_obj))
        marker_object.lifetime = durantion_obj

        return marker_object


def main(args=None):
    # initialize the ROS communication
    rclpy.init(args=args)
    # declare the node constructor
    simple_publisher = CircleMarkerPublisher()

    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(simple_publisher)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        simple_publisher.destroy_node()

    # shutdown the ROS communication
    rclpy.shutdown()


if __name__ == '__main__':
    main()
