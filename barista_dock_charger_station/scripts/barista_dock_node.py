#! /usr/bin/env python3

import math
import rclpy
import numpy as np
from rclpy.node import Node
from statistics import mean
from math import degrees, radians
from sensor_msgs.msg import LaserScan


class DockDetector(Node):

    def __init__(self):
        super().__init__('dock_detector')
        
        # define variables
        self.ranges = []
        self.front_range = 0.0
        
        self.subscription = self.create_subscription(
            LaserScan,
            'barista_1/scan',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning

    def listener_callback(self, msg):
        self.ranges = msg.ranges
        # length of ranges is 720
        # front of robot corresponds to ranges[0]
        self.process_scan()
        
    def print_front_range(self):
        print(self.front_range)
        
        
    def process_scan(self):
        
        # get useful values
        self.front_range = self.ranges[0]
        self.right_range = self.ranges[540]
        self.left_range = self.ranges[180]
        self.back_range = self.ranges[360]
        self.robot_right_side = self.ranges[0:359]
        self.robot_left_side = self.ranges[360:719]
        
        np_ranges = np.array(self.ranges)
        np_robot_right_side = np.array(self.robot_right_side)
        np_robot_left_side = np.array(self.robot_left_side)
        
        np_reading_jumps = np.diff(np_ranges)
        big_reading_jumps = np.where(np_reading_jumps > 0.1)
        # big_reading_jumps = []
        # if np.abs(np_reading_jumps.all()) > 2.0:
        #     np.append(big_reading_jumps)
        print(big_reading_jumps)
        
        
        
 
        
    


def main(args=None):
    rclpy.init(args=args)

    dock_detector = DockDetector()

    rclpy.spin(dock_detector)

    # Destroy the node explicitly
    # (optional - otherwise it will be done automatically
    # when the garbage collector destroys the node object)
    dock_detector.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
