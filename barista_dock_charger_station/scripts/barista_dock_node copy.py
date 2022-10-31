#! /usr/bin/env python3

import math
import rclpy
import numpy as np
from time import sleep, time
from rclpy.node import Node
from statistics import mean
# from rclpy.service import Service
from math import degrees, radians
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import ReliabilityPolicy, QoSProfile
from rclpy.callback_groups import ReentrantCallbackGroup
from barista_dock_charger_station.srv import DockChargerStation


class DockDetector(Node):

    def __init__(self):
        super().__init__('dock_detector')
        
        # define variables
        self.orientation_type = None
        self.lidar_readings_length = None
        self.ranges = []
        self.front_range = 0.0
        self.index2angle = lambda r: r/(self.lidar_readings_length/360) # converts the index number to corresponding angle

        
        # declare parameters
        self.robot_name = "barista_1"
        self.declare_parameter('robot_name', "barista_1")
        
        
        # create callback group so they don't get blocked
        self.group1 = ReentrantCallbackGroup()
        
        # service server object
        self.dock_charger_server_name = self.robot_name + "/dock_charger_station"
        self._service_server = self.create_service(DockChargerStation, 
                                                   self.dock_charger_server_name, 
                                                   self.server_callback, 
                                                   callback_group=self.group1)
        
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
        
        # velocity command
        self.cmd = Twist()
        
        
    def server_callback(self, request, response):
        
        robot_oriented = False
        while not robot_oriented:
            self.process_scan()
            self.dock_right_edge_angle = self.index2angle(self.dock_right_edge_ix)
            self.dock_left_edge_angle = self.index2angle(self.dock_left_edge_ix)
            self.dock_center_angle = self.index2angle(self.dock_center_ix)
            if len(self.obstacle):
                print(self.dock_left_edge_angle, self.dock_center_angle, self.dock_right_edge_angle)
                if self.dock_center_angle > 181:
                    self.rotate("left")
                elif self.dock_center_angle < 179:
                    self.rotate("right")
                else:
                    self.stop_robot()
                    robot_oriented = True
                
            else:
                self.rotate("right")
                print("dock not found, rotating to try and find it...")
        return response
    
    
        #     self.process_scan()
            

        #     if len(self.obstacle):
        #         print (self.orientation_type)
        #         if self.orientation_type == 0:
        #             print("STOOOOOOOOOOOOOOOOOOOOOOOOOOOP")
        #             self.stop_robot()
        #             robot_oriented = True
        #         else:
        #             self.rotate("left")                 
        #     else:
        #         self.rotate("left")
        #         print("no obstacle found")
        # return response
        
        
        
        
    def listener_callback(self, msg):
        # length of ranges is 720 for simulation, 1000 for rplidar a1, 726 for Hokuyo URG-04LX-UG01 and
        # front of robot varies from lidar to lidar
        self.ranges = msg.ranges                            # store data in ranges class variable
        self.lidar_readings_length = len(self.ranges)       # number of lidar readings
        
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
        
        
    def process_scan(self):
        
        
        # get useful values
        self.extension_commenced = None
        self.normal_execution = None
        # self.front_range = self.ranges[500]
        # self.right_range = self.ranges[250]
        # self.left_range = self.ranges[750]
        # self.back_range = self.ranges[0]
        # self.robot_right_side = self.ranges[0:500]
        # self.robot_left_side = self.ranges[500:1000]
        
        np_ranges = np.array(self.ranges)                   # converts ranges to numpy array
        abs_np_reading_jumps = np.abs(np.diff(np_ranges))   # absolute values of the reading jumps of each consecutive value
        condition = abs_np_reading_jumps > 0.1              # if reading jump is more than 10 cm, it passes the condition
        self.big_reading_jumps = np.where(condition)[0]          # extracts index of reading jumps that pass the condition 
        self.continuous_readings = [np_ranges[:self.big_reading_jumps[0]]] # creates array of first readings section until first big reading jump 
        
        for current, next in zip(self.big_reading_jumps, self.big_reading_jumps[1:]): # loops through all big reading jumps indexes
            self.continuous_readings.append(np_ranges[1:][current:next])    # appends consecutive readings, np_ranges[1:] means use every reading but the 0th, due to the nature of the diff() function
                                                                            
        self.continuous_readings.append(np_ranges[1:][self.big_reading_jumps[-1]:]) # appends the last readings section from last big reading
                                                                               # jump to end of array
        self.obstacle = [] # creates empty obstacle array
        
        orientation_type = None
        for i, reading in enumerate(self.continuous_readings):  # loops through each continuous section AND each reading in that section
                                                                # in continuous_readings array
            eval_reading = []                                   # creates empty reading array
            
            if i == 0:                   # if only part of the dock corresponds to the first continuous section
                orientation_type = 0
                # print("extension commenced")
                self.extension_commenced = True
                pre_angle = self.big_reading_jumps[0] + (self.lidar_readings_length - self.big_reading_jumps[-1]) # adds the indexes of the first continuous section and the last to obtain angle between the distance of the dock edges and the robot
                eval_reading = reading.tolist()                                 # converts array to list
                eval_reading.extend(np_ranges[1:][self.big_reading_jumps[-1]:])      # extends the first continuous section with the last
            elif i == len(self.continuous_readings)-1:                          # if only part of the dock corresponds to the last continuous section
                orientation_type = 1
                # print("last extension")
                pre_angle = self.lidar_readings_length - self.big_reading_jumps[-1]  # indexes between the last big jump and the end of array to obtain angle
                eval_reading = np_ranges[:self.big_reading_jumps[0]].tolist()        # get first continuous section until first big jump in a list
                eval_reading.extend(reading.tolist())                           # extend last continuous section with the first
            else:                          # the entire dock is somewhere in between of the array
                orientation_type = 2
                # print("normal execution") 
                self.normal_execution = True
                eval_reading = reading # no need to manipulate the continuous section
                pre_angle = self.big_reading_jumps[i] - self.big_reading_jumps[i - 1] # difference of indexes between big jumps to obtain angle
                # if self.index2angle(self.big_reading_jumps[i -1]) > 350: # if the angle where last big reading jump (end of the dock) is meets condition
                # if index2angle(self.big_reading_jumps[i - 1]) > 355 and index2angle(self.big_reading_jumps[i -1]) < 5: 
             
            
            try:
                b = eval_reading[0]             # first value of the current continuous section
                a = eval_reading[-1]            # last value of the current continuous section. They make a triangle with robot
                angle = self.index2angle(pre_angle)  # angle between a and b
                c = math.sqrt(math.pow(a,2) + math.pow(b,2) - 2 * a * b * math.cos(math.radians(angle))) # cosine law to find continuous section length
                # print("angle:{}, a: {}, b: {}, c: {}".format(angle, a, b, c))
                if c > 0.27 and c < 0.33:       # if c is similar to the length of the dock
                    # print("checking c condition")
                    if b < 2.0:                 # if the first value of the current continuous section is closer than 2m
                        # print(self.big_reading_jumps[i], c, angle, self.index2angle(self.big_reading_jumps[i - 1]), self.index2angle(self.big_reading_jumps[i]))
                        self.orientation_type = orientation_type
                        self.obstacle = eval_reading.copy() # save continous section as obstacle (dock)
                        self.dock_right_edge_ix = self.big_reading_jumps[i - 1]
                        self.dock_left_edge_ix = self.big_reading_jumps[i]
                        self.dock_center_ix = self.dock_right_edge_ix + (self.dock_left_edge_ix - self.dock_right_edge_ix)/2  
                        break
                    else:   
                        print("obstacle is far")
            except IndexError:
                pass
            
        
            
                
        # print("dock: {}, c: {}".format(np.array(self.obstacle), c))
        # return orientation_type   
        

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


