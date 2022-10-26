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
        
        # create callback group since there will be a publisher that depends on a continuous callback from subscriber
        self.group1 = ReentrantCallbackGroup()
        
        # velocity command
        self.cmd = Twist()
        
        # lidar subscriber, with callback part group1
        self.subscription = self.create_subscription(
            LaserScan,
            'barista_1/scan',
            self.listener_callback,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
            callback_group=self.group1)
        self.subscription  # prevent unused variable warning
        
        # velocity publisher
        self.publisher = self.create_publisher(Twist, 'barista_1/cmd_vel', 10)
        # timer function with its own callback part of group1
        self.timer = self.create_timer(0.1, self.timer_callback, callback_group=self.group1)

    def listener_callback(self, msg):
        # length of ranges is 720 for simulation, 1000 for rplidar a1, 726 for Hokuyo URG-04LX-UG01 and
        # front of robot varies from lidar to lidar
        self.ranges = msg.ranges                            # store data in ranges class variable
        self.lidar_readings_length = len(self.ranges)       # number of lidar readings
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
        pass
        
    def process_scan(self):
        
        index2angle = lambda r: r/(self.lidar_readings_length/360) # converts the index number to corresponding angle
        
        # get useful values
        # self.front_range = self.ranges[500]
        # self.right_range = self.ranges[250]
        # self.left_range = self.ranges[750]
        # self.back_range = self.ranges[0]
        # self.robot_right_side = self.ranges[0:500]
        # self.robot_left_side = self.ranges[500:1000]
                
        np_ranges = np.array(self.ranges)                   # converts ranges to numpy array
        abs_np_reading_jumps = np.abs(np.diff(np_ranges))   # absolute values of the reading jumps of each consecutive value
        condition = abs_np_reading_jumps > 0.1              # if reading jump is more than 10 cm, it passes the condition
        big_reading_jumps = np.where(condition)[0]          # extracts index of reading jumps that pass the condition 
        self.continuous_readings = [np_ranges[:big_reading_jumps[0]]] # creates array of first readings section until first big reading jump 
        
        for current, next in zip(big_reading_jumps, big_reading_jumps[1:]): # loops through all big reading jumps indexes
            self.continuous_readings.append(np_ranges[1:][current:next])    # appends consecutive readings, np_ranges[1:] means use every reading but the 0th, due to the nature of the diff() function
                                                                            
        self.continuous_readings.append(np_ranges[1:][big_reading_jumps[-1]:]) # appends the last readings section from last big reading
                                                                               # jump to end of array
        self.obstacle = [] # creates empty obstacle array
        
        
        for i, reading in enumerate(self.continuous_readings):  # loops through each continuous section AND each reading in that section
                                                                # in continuous_readings array
            eval_reading = []                                   # creates empty reading array
            
            if i == 0:                   # if only part of the dock corresponds to the first continuous section
                print("extension commenced")
                pre_angle = big_reading_jumps[0] + (self.lidar_readings_length - big_reading_jumps[-1]) # adds the indexes of the first continuous section and the last to obtain angle between the distance of the dock edges and the robot
                eval_reading = reading.tolist()                                 # converts array to list
                eval_reading.extend(np_ranges[1:][big_reading_jumps[-1]:])      # extends the first continuous section with the last
                self.stop_robot() 
            elif i == len(self.continuous_readings)-1:                          # if only part of the dock corresponds to the last continuous section
                print("last extension")
                pre_angle = self.lidar_readings_length - big_reading_jumps[-1]  # indexes between the last big jump and the end of array to obtain angle
                eval_reading = np_ranges[:big_reading_jumps[0]].tolist()        # get first continuous section until first big jump in a list
                eval_reading.extend(reading.tolist())                           # extend last continuous section with the first
                self.rotate("left")
            else:                          # the entire dock is somewhere in between of the array
                print("normal execution") 
                eval_reading = reading # no need to manipulate the continuous section
                pre_angle = big_reading_jumps[i] - big_reading_jumps[i - 1] # difference of indexes between big jumps to obtain angle
                if index2angle(big_reading_jumps[i -1]) > 350: # if the angle where last big reading jump (end of the dock) is meets condition
                # if index2angle(big_reading_jumps[i - 1]) > 355 and index2angle(big_reading_jumps[i -1]) < 5: 
                    self.stop_robot()
                else:
                    self.rotate("left")                
            
            try:
                b = eval_reading[0]             # first value of the current continuous section
                a = eval_reading[-1]            # last value of the current continuous section. They make a triangle with robot
                angle = index2angle(pre_angle)  # angle between a and b
                c = math.sqrt(math.pow(a,2) + math.pow(b,2) - 2 * a * b * math.cos(math.radians(angle))) # cosine law to find continuous section length
                # print("angle:{}, a: {}, b: {}, c: {}".format(angle, a, b, c))
                if c > 0.27 and c < 0.33:       # if c is similar to the length of the dock
                    # print("checking c condition")
                    if b < 2.0:                 # if the first value of the current continuous section is closer than 2m
                        print(big_reading_jumps[i], c, angle, index2angle(big_reading_jumps[i - 1]), index2angle(big_reading_jumps[i]))
                        self.obstacle = eval_reading.copy() # save continous section as obstacle (dock)
                        break
                    else:   
                        print("obstacle is far")
            except IndexError:
                pass
                
        # print("dock: {}, c: {}".format(np.array(self.obstacle), c))        

def main(args=None):
    rclpy.init(args=args)
    
    try:
        dock_detector = DockDetector()                      # class object
        
        executor = MultiThreadedExecutor(num_threads=2)     # create multi-threaded executor with number of callback functions
        executor.add_node(dock_detector)                    # add the class object to the executor
        
        try:
            executor.spin()
        finally:
            executor.shutdown()
            dock_detector.destroy_node()
    
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    main()


