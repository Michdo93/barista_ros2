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
        self.lidar_readings_length = None
        self.ranges = []
        self.front_range = 0.0
        self.group1 = ReentrantCallbackGroup()
        
        # velocity command
        self.cmd = Twist()
        
        self.subscription = self.create_subscription(
            LaserScan,
            'barista_2/scan',
            self.listener_callback,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
            callback_group=self.group1)
        self.subscription  # prevent unused variable warning
        
        self.publisher = self.create_publisher(Twist, 'barista_2/cmd_vel', 10)
        
        self.timer = self.create_timer(0.1, self.timer_callback, callback_group=self.group1)
        
    

    def listener_callback(self, msg):
        self.ranges = msg.ranges
        self.lidar_readings_length = len(self.ranges)
        # length of ranges is 720 for simulation, 1000 for rplidar a1, and
        # front of robot varies from lidar to lidar
        self.process_scan()
        
    def rotate(self, direction):
        if direction == "left":
            self.cmd.angular.z = 0.2
            self.cmd.linear.x = 0.0
        elif direction == "right":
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
        
        index2angle = lambda r: r/(self.lidar_readings_length/360)
        
        # get useful values
        # self.front_range = self.ranges[500]
        # self.right_range = self.ranges[250]
        # self.left_range = self.ranges[750]
        # self.back_range = self.ranges[0]
        # self.robot_right_side = self.ranges[0:500]
        # self.robot_left_side = self.ranges[500:1000]
                
        msg = Twist()        
        np_ranges = np.array(self.ranges)
        
        abs_np_reading_jumps = np.abs(np.diff(np_ranges))
        
        condition = abs_np_reading_jumps > 0.1
        
        
        big_reading_jumps = np.where(condition)[0]
        big_reading_ranges = np_ranges[1:][condition]
        
   
        self.continuous_readings = [np_ranges[:big_reading_jumps[0]]]
        
        for current, next in zip(big_reading_jumps, big_reading_jumps[1:]):
            self.continuous_readings.append(np_ranges[1:][current:next])
     
            
        self.continuous_readings.append(np_ranges[1:][big_reading_jumps[-1]:])
        self.obstacle = []
        
        
        for i, reading in enumerate(self.continuous_readings):
            eval_reading = []
            # print()
            if i == 0:
                print("extension commenced")
                pre_angle = big_reading_jumps[0] + (self.lidar_readings_length - big_reading_jumps[-1])
                eval_reading = reading.tolist()
                eval_reading.extend(np_ranges[1:][big_reading_jumps[-1]:])
                self.rotate("left")

                
            elif i == len(self.continuous_readings)-1:
                print("last extension")
                pre_angle = self.lidar_readings_length - big_reading_jumps[-1]
                eval_reading = np_ranges[:big_reading_jumps[0]].tolist()
                eval_reading.extend(reading.tolist())
                self.rotate("left")
            else:
                print("normal execution")
                eval_reading = reading
                pre_angle = big_reading_jumps[i] - big_reading_jumps[i - 1]
                if index2angle(big_reading_jumps[i - 1]) > 175 and index2angle(big_reading_jumps[i -1]) < 185:
                    self.stop_robot()
                else:
                    self.rotate("left")                
            
            try:
                b = eval_reading[0]
                a = eval_reading[-1]
                angle = index2angle(pre_angle)
                c = math.sqrt(math.pow(a,2) + math.pow(b,2) - 2 * a * b * math.cos(math.radians(angle)))
                # print("angle:{}, a: {}, b: {}, c: {}".format(angle, a, b, c))
                if c > 0.27 and c < 0.33:
                    # print("checking c condition")
                    if b < 2.0:
                        print(big_reading_jumps[i], c, angle, index2angle(big_reading_jumps[i - 1]), index2angle(big_reading_jumps[i]))
                        self.obstacle = eval_reading.copy()
                        break
                    else:
                        print("obstacle is far")
            except IndexError:
                pass
                
                
        # print("dock: {}, c: {}".format(np.array(self.obstacle), c))
        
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


