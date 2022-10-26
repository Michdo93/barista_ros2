#! /usr/bin/env python3

import math
from time import sleep
import rclpy
import numpy as np
from rclpy.node import Node
from statistics import mean
from math import degrees, radians
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import ReliabilityPolicy, QoSProfile
from rclpy.callback_groups import ReentrantCallbackGroup


class DockDetector(Node):

    def __init__(self):
        super().__init__('dock_detector')
        
        # define variables
        self.ranges = []
        self.front_range = 0.0
        self.group1 = ReentrantCallbackGroup()
        
        # velocity command
        self.cmd = Twist()
        
        self.subscription = self.create_subscription(
            LaserScan,
            'barista_1/scan',
            self.listener_callback,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
            callback_group=self.group1)
        self.subscription  # prevent unused variable warning
        
        self.publisher = self.create_publisher(Twist, 'barista_1/cmd_vel', 10)
        
        self.timer = self.create_timer(0.1, self.timer_callback, callback_group=self.group1)

    def listener_callback(self, msg):
        self.ranges = msg.ranges
        # length of ranges is 720 for simulation, 1000 for rplidar a1, and
        # front of robot varies from lidar to lidar
        self.process_scan()
        
    def rotate(self, direction):
        if direction == "left":
            self.cmd.angular.z = 0.2
            self.cmd.linear.x = 0.0
        else:
            self.cmd.angular.z = -0.2
            self.cmd.linear.x = 0.0
        self.publisher.publish(self.cmd)
        
    def stop_robot(self):
        self.cmd.angular.z = 0.0
        self.cmd.linear.x = 0.0
        self.publisher.publish(self.cmd)
        
        
    def timer_callback(self):
        # print(self.front_range)
        # print(self.obstacle[0])
        
        # for i in enumerate(self.continuous_readings):
            
        #     if i == 0:
        #         self.stop_robot()
        #         print("extension commenced")
        #     else:
        #         self.rotate("left")
        #         print("normal")
        pass
        
    def process_scan(self):
        
        # get useful values
        self.front_range = self.ranges[0]
        self.right_range = self.ranges[540]
        self.left_range = self.ranges[180]
        self.back_range = self.ranges[360]
        self.robot_right_side = self.ranges[0:359]
        self.robot_left_side = self.ranges[360:719]
        
        msg = Twist()
        msg.angular.z = 0.2
        
        np_ranges = np.array(self.ranges)
        
        abs_np_reading_jumps = np.abs(np.diff(np_ranges))
        
        condition = abs_np_reading_jumps > 0.1
        
        
        big_reading_jumps = np.where(condition)[0]
        big_reading_ranges = np_ranges[1:][condition]
        
   
        self.continuous_readings = [np_ranges[:big_reading_jumps[0]]]
        
        for current, next in zip(big_reading_jumps, big_reading_jumps[1:]):
            self.continuous_readings.append(np_ranges[1:][current:next])
     
            
        self.continuous_readings.append(np_ranges[1:][big_reading_jumps[-1]:])
        obstacle = []
        
        
        for i, reading in enumerate(self.continuous_readings):
            eval_reading = []
            # print()
            if i == 0:
                print("extension commenced")
                angle = big_reading_jumps[0] + (720 - big_reading_jumps[-1])
                eval_reading = reading.tolist()
                eval_reading.extend(np_ranges[1:][big_reading_jumps[-1]:])
                self.stop_robot()

                
            elif i == len(self.continuous_readings)-1:
                print("last extension")
                angle = 720 - big_reading_jumps[-1]
                eval_reading = np_ranges[:big_reading_jumps[0]].tolist()
                eval_reading.extend(reading.tolist())
            else:
                print("normal execution")
                eval_reading = reading
                angle = big_reading_jumps[i] - big_reading_jumps[i - 1]
                self.rotate("left")
                
            
            try:
                b = eval_reading[0]
                a = eval_reading[-1]
                c = math.sqrt(math.pow(a,2) + math.pow(b,2) - 2 * a * b * math.cos(math.radians(angle/2)))
                # print("angle:{}, a: {}, b: {}, c: {}".format(angle, a, b, c))
                if c > 0.27 and c < 0.33:
                    if b < 2.0:
                        # print(big_reading_jumps[i], c)
                        self.obstacle = eval_reading.copy()
                        break
                    else:
                        print("obstacle is far")
            except IndexError:
                pass
                
                
        # print("dock: ", np.array(obstacle))
        
        # self.publisher.publish(msg)
        
        
                


def main(args=None):
    rclpy.init(args=args)

    # dock_detector = DockDetector()

    # rclpy.spin(dock_detector)

    # # Destroy the node explicitly
    # # (optional - otherwise it will be done automatically
    # # when the garbage collector destroys the node object)
    # dock_detector.destroy_node()
    # rclpy.shutdown()
    
    try:
        dock_detector = DockDetector()
        
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(dock_detector)
        
        try:
            executor.spin()
        finally:
            executor.shutdown()
            dock_detector.destroy_node()
    
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()


