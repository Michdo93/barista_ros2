#! /usr/bin/env python3

import math
import rclpy
import argparse
import numpy as np
from cmath import asin
from turtle import forward
from rclpy.node import Node
from statistics import mean
from time import sleep, time
from math import degrees, radians
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, BatteryState
from geometry_msgs.msg import PoseWithCovariance
from geometry_msgs.msg import TwistWithCovariance
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import ReliabilityPolicy, QoSProfile
from rclpy.callback_groups import ReentrantCallbackGroup
from barista_dock_charger_station.srv import DockChargerStation
from barista_dock_charger_station.msg import FleetDockStatus


class Controller:
    def __init__(self, P=0.0, D=0.0, set_point=0):
        self.Kp = P
        self.Kd = D
        self.set_point = set_point # reference (desired value)
        self.previous_error = 0

    def update(self, current_value):
        # calculate P_term and D_term
        error = self.set_point - current_value
        P_term = self.Kp * error
        D_term = self.Kd * (error - self.previous_error)
        self.previous_error = error
        return P_term + D_term

    def setPoint(self, set_point):
        self.set_point = set_point
        self.previous_error = 0
    
    def setPD(self, P=0.0, D=0.0):
        self.Kp = P
        self.Kd = D


class DockDetector(Node):

    def __init__(self, fov, robot_name, a_P, a_D, l_P, l_D):
        super().__init__('dock_detector')
        
        # define variables
        self.fov = fov
        self.ranges = []
        self.dock_width = 0.30 # dock width in meters
<<<<<<< HEAD
        self.dock_width_th = 0.05 # detected dock width tolerance in meters
        self.max_dock_dist = 2.0 # maximum dock detected distance
        self.lidar_to_center = 0.103
=======
        self.dock_width_th = 0.03 # detected dock width tolerance in meters
        self.max_dock_dist = 1.6 # maximum dock detected distance
        self.lidar_to_center = 0.08
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
        self.orientation_type = None
        self.lidar_readings_length = None
        self.obstacle = []
        self.mean_dock_ranges = None
        self.angular_controller = Controller(P=a_P, D=a_D) # setpoint 90 degrees
        self.linear_controller = Controller(P=l_P, D=l_D)
        
        # Converts the index number to corresponding angle
        self.index2angle = lambda r: r/(self.lidar_readings_length/self.fov)
        self.index2angle_rad = lambda range_list: [math.radians(self.index2angle(r)) for r in range_list]
        
        
        # declare parameters
        self.robot_name = robot_name
        self.declare_parameter('robot_name', robot_name)
                
        
        # create callback group so they don't get blocked
        self.group1 = ReentrantCallbackGroup()
        self.group2 = ReentrantCallbackGroup()
        
        # service server object
        self.dock_charger_server_name = self.robot_name + "/dock_charger_station"
        self._service_server = self.create_service(DockChargerStation, 
                                                   self.dock_charger_server_name, 
                                                   self.server_callback, 
                                                   callback_group=self.group1)
        
        # lidar subscriber, with callback part of group1
        self.laser_subscription = self.create_subscription(
            LaserScan,
            '{}/scan'.format(robot_name),
            self.scan_callback,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
            callback_group=self.group1
        )
        self.laser_subscription  # prevent unused variable warning
        
        self.odom_subscription = self.create_subscription(
            Odometry,
            '{}/odom'.format(robot_name),
            self.odom_callback,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
            callback_group=self.group1
        )
        self.odom_subscription  # prevent unused variable warning
        
        self.battery_subscription = self.create_subscription(
            BatteryState,
            '{}/battery_state'.format(robot_name),
            self.battery_state_callback,
            QoSProfile(
                depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            ),
            callback_group=self.group1
        )
        
        # velocity publisher
        self.publisher = self.create_publisher(Twist, '{}/cmd_vel'.format(robot_name), 10)
        
        self.docked_publisher_ = self.create_publisher(FleetDockStatus, '{}/docked_status'.format(robot_name), 10)
        
        # velocity command
        self.cmd = Twist()
        
        
    def server_callback(self, request, response):
<<<<<<< HEAD
        angle_th = 3 # angle tolerance (in degrees)
        front_lidar_angle = self.fov / 2
        docked = False
        centered = False
        robot_oriented = False
        while not robot_oriented:
            self.process_scan()
            if len(self.obstacle):
                # print(self.dock_left_edge_angle, self.dock_center_angle, self.dock_right_edge_angle)
                # print(self.dock_center_angle, front_lidar_angle + angle_th)
                if self.dock_center_angle > (front_lidar_angle + angle_th):
                    self.rotate("left")
                elif self.dock_center_angle < (front_lidar_angle - angle_th):
                    self.rotate("right")
                else:
                    self.stop_robot()
                    robot_oriented = True
                    centered = abs(self.alpha - self.beta) < 5 # 5 degree tolerance
                    # print(self.alpha, self.beta, self.alpha - self.beta)
                    print("oriented")
            else:
                self.rotate("right")
                print("dock not found, rotating to try and find it...")
                
        if not centered:
            parallel = False
            while not parallel:
                self.process_scan()
                if len(self.obstacle):
                    left_edge = abs(self.dock_left_edge_angle - front_lidar_angle)
                    # print(left_edge, self.dock_right_edge_angle, self.alpha, self.beta)
                    if left_edge + 1 < self.beta:
                        print("ROTATIIIIING LEFT")
                        self.rotate("left")
                    elif left_edge -1 > self.beta:
                        self.rotate("right")
                        print("ROTATIIIIIIING RIGHT")
=======
        if request.dock_mode:
            angle_th = 2 # angle tolerance (in degrees)
            front_lidar_angle = self.fov / 2
            docked = False
            centered = False
            robot_oriented = False
            self.mean_dock_ranges = None
            self.obstacle = []
            while not robot_oriented:
                self.process_scan()
                if len(self.obstacle):
                    print("1: dock center angle: ", self.dock_center_angle)
                    if self.dock_center_angle > (front_lidar_angle + angle_th):
                        self.rotate("left", w=0.2)
                    elif self.dock_center_angle < (front_lidar_angle - angle_th):
                        self.rotate("left", w=0.2)
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
                    else:
                        self.stop_robot()
                        robot_oriented = True
                        # centered = abs(self.alpha - self.beta) < 4 
                        centered = (abs(abs(self.dock_center_angle - self.dock_left_edge_angle) - abs(self.dock_center_angle - self.dock_right_edge_angle)) <= 10) & (self.alpha < 90) & (self.beta < 90)
                        print("oriented, centered: {}".format(centered))
                        # if not centered:
                        #     response.success = True
                        #     return response
                    
                else:
<<<<<<< HEAD
                    print("no dock found")
            
            # Caminar paralelo al cuakcargador y girar 90 grados
            go_forward = self.beta < self.alpha
            aligned = False
            while not aligned:
                self.process_scan()
                
=======
                    self.rotate("left", w=0.2)
                    print("dock NOT found, rotating to try and find it...")
                    
            if not centered:
                parallel = False
                direction = None
                while not parallel:
                    self.process_scan()
                    if len(self.obstacle):
                        theta = front_lidar_angle - self.dock_left_edge_angle 
                        if direction is None:
                            if theta + 1 < self.beta:
                                print("ROTATIIIIING LEFT")
                                print(theta, self.beta)
                                direction = "left"
                            elif theta - 1  > self.beta:
                                print("ROTATIIIIIIING RIGHT")
                                print(theta, self.beta)
                                direction = "right"

                        print(theta, self.beta)
                        if (theta + 1 < self.beta) or (theta - 1  > self.beta):
                            self.rotate(direction, w=0.10)
                            print("ROTATIIIIIIING   " + direction)
                        else:
                            self.stop_robot()
                            print("ROBOT IS NOW PARALELL")
                            parallel = True
                        
                    else:
                        print("no obstacle detected while paralleling")
                        direction = None
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
                
                go_forward = self.beta < self.alpha
                print(self.beta, self.alpha, go_forward)
                aligned = False
                while not aligned:
                    self.process_scan()
                    
                    if len(self.obstacle):
                        # if self.dock_center_angle < 89 or self.dock_center_angle > 91:
                        print("omega: {}".format(math.degrees(self.omega)))
                        # if (abs(math.degrees(self.omega) - 90) >= 2) or (abs(self.dock_center_angle-(90)) >= 2):
                        if (abs(math.degrees(self.omega) - 90) >= 2):
                        # if abs(self.a - self.b) >= 0.03:
                            print("centering to dock...")
                            if go_forward:
                                self.forward()
                            else:
                                self.backward()
                        else:
                            odom_initial = self.odom_pose.pose.position.x
                            while abs(self.odom_pose.pose.position.x - odom_initial) < self.lidar_to_center:
                                self.forward()
                            self.stop_robot()
                            aligned = True
                    else:
                        print("no obstacle, not doing last part")
                
                while not centered:
                    self.process_scan()
                    print("2: dock center angle: ", self.dock_center_angle)
                    centered = self.dock_center_angle > 179
                    if not centered:
                        self.rotate("right", w=0.2)
                    elif self.dock_center_angle > 181:
                        self.rotate("left", w=0.2)
                    else:
<<<<<<< HEAD
                        odom_initial = self.odom_pose.pose.position.x
                        while abs(self.odom_pose.pose.position.x - odom_initial) < self.lidar_to_center:
                            self.forward()
                        self.stop_robot()
                        aligned = True
                else:
                    print("no obstacle, not doing last part")
            
            while not centered:
                self.process_scan()
                print("dock center angle: " + self.dock_center_angle)
                centered = self.dock_center_angle > 179
                if not centered:
                    self.rotate("right", w=0.2)
                else:
                    self.stop_robot()
=======
                        self.stop_robot()
                        print("CENTERED")
                
            else:
                print("CENTERED")
                
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
            
            print("LAST PART")
            while not docked:
                # self.process_scan()
                
                perform_control = True
                # Set linear controller setpoint
                initial_odom = self.odom_pose.pose.position.x
                goal_odom = None
                self.linear_controller.setPoint(goal_odom)
                # Set angular controller setpoint
                th_setpoint = 2
                setpoint = front_lidar_angle
                self.angular_controller.setPoint(math.radians(setpoint))
                
                # while (self.front_range > 0.16):
                while perform_control:
                    self.process_scan()
                    # theta = self.dock_left_edge_angle - front_lidar_angle
                    # omega = math.radians( 180 - self.beta - theta ) # controller's input
                    control_variable = math.radians(self.dock_center_angle)
                    # CONTROLLER APPROACH
                    w = self.angular_controller.update(control_variable) # Get angular velocity
                    # while abs(w) > 1:
                    #     w /= 10.0
                    # Get linear velocity
                    # xvel = self.linear_controller.update(self.odom_pose.pose.position.x)
                    print(math.degrees(control_variable), -w)
                    perform_control = (self.front_range > 0.12) or (math.degrees(control_variable) > setpoint+th_setpoint) or (math.degrees(control_variable) < setpoint - th_setpoint)
                    # Move according to the controller
                    self.rotate(direction=None, w=-w, x=0.1)
                    
                    # MANUAL APPROACH
                    # self.forward()
                    # if self.dock_center_angle > 181:
                    #     self.rotate("left", w=0.3)
                    # else:
                    #     self.forward()
                self.stop_robot()
                docked = True
            print("DOCKED!")
                
                
                
                
            response.success = True
            return response   
        else:
<<<<<<< HEAD
            print("CENTERED")
            
        
        print("LAST PART")
        while not docked:
            self.process_scan()
            if self.front_range > 0.2:
                self.forward()
                print(self.dock_center_angle)
                if self.dock_center_angle > 180:
                    self.rotate("left", w=0.2)
=======
            self.backward()
            sleep(6)
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
            self.stop_robot()
            response.success = True
            return response
             
        
    def scan_callback(self, msg):
        # length of ranges is 720 for simulation, 1000 for rplidar a1, 726 for Hokuyo URG-04LX-UG01 and
        # front of robot varies from lidar to lidar
        self.ranges = msg.ranges                            # store data in ranges class variable
        self.lidar_readings_length = len(self.ranges)       # number of lidar readings
        self.front_range_ix = int(self.lidar_readings_length/2)
        self.front_range = self.ranges[self.front_range_ix]
<<<<<<< HEAD
        self.process_scan()
        
=======
        self.right_side_ix = int(self.lidar_readings_length/4)
        self.right_side = self.ranges[self.right_side_ix]
        # self.process_scan()
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
        
    def odom_callback(self, msg):
        self.odom_pose = msg.pose
        self.odom_twist = msg.twist
        
    def battery_state_callback(self, msg):
        power_supply_status = msg.power_supply_status
        docked_msg = FleetDockStatus()
        if (power_supply_status == 1) or (power_supply_status == 4):
            docked_msg.fleet_dock_status_array = True
            self.docked_publisher_.publish(docked_msg)
        else:
            docked_msg.fleet_dock_status_array = False
            self.docked_publisher_.publish(docked_msg)
        
    def rotate(self, direction, w=0.5, x=0.0):
        if direction == "left":
            self.cmd.angular.z = w
            self.cmd.linear.x = x
        elif direction == "right":
            self.cmd.angular.z = -w
            self.cmd.linear.x = x
        elif direction is None:
            self.cmd.angular.z = w
            self.cmd.linear.x = x
        self.publisher.publish(self.cmd)
        
    def stop_robot(self):
        self.cmd.angular.z = 0.0
        self.cmd.linear.x = 0.0
        self.publisher.publish(self.cmd)
        
    def forward(self):
        self.cmd.linear.x = 0.1
        self.cmd.angular.z = 0.0
        self.publisher.publish(self.cmd)
        
    def backward(self):
<<<<<<< HEAD
        self.cmd.linear.x = -0.1
=======
        self.cmd.linear.x = -0.05
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
        self.cmd.angular.z = 0.0
        self.publisher.publish(self.cmd)
        
    def process_scan(self): 
<<<<<<< HEAD
        np_ranges = np.array(self.ranges)                   # converts ranges to numpy array
        np_ranges = np.nan_to_num(np_ranges, nan=9999)
=======
        np_ranges = np.array(self.ranges)          
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
        abs_np_reading_jumps = np.abs(np.diff(np_ranges))   # absolute values of the reading jumps of each consecutive value
        condition = abs_np_reading_jumps > 0.20             # if reading jump is more than 17 cm, it passes the condition
        self.big_reading_jumps = np.where(condition)[0]          # extracts index of reading jumps that pass the condition 
<<<<<<< HEAD
        self.continuous_readings = [np_ranges[:self.big_reading_jumps[0]]] # creates array of first readings section until first big reading jump 

=======
        
        self.continuous_readings = [np_ranges[:self.big_reading_jumps[0]]] # creates array of first readings section until first big reading jump   
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
        for current, next in zip(self.big_reading_jumps, self.big_reading_jumps[1:]): # loops through all big reading jumps indexes
            self.continuous_readings.append(np_ranges[1:][current:next])    # appends consecutive readings, np_ranges[1:] means use every reading but the 0th, due to the nature of the diff() function
        self.continuous_readings.append(np_ranges[1:][self.big_reading_jumps[-1]:]) # appends the last readings section from last big reading
                                                                               # jump to end of array
        # self.obstacle = [] # creates empty obstacle array
        orientation_type = None
        for i, reading in enumerate(self.continuous_readings):  # loops through each continuous section AND each reading in that section
                                                                # in continuous_readings array
            eval_reading = []                                   # creates empty reading array
            
            if i == 0:                   # if only part of the dock corresponds to the first continuous section
                orientation_type = 0
                # print("extension commenced")
                pre_angle = self.big_reading_jumps[0] + (self.lidar_readings_length - self.big_reading_jumps[-1]) # adds the indexes of the first continuous section and the last to obtain angle between the distance of the dock edges and the robot
                eval_reading = reading.tolist()                                 # converts array to list
                if self.fov == 360:
                    eval_reading.extend(np_ranges[1:][self.big_reading_jumps[-1]:])      # extends the first continuous section with the last
            elif i == len(self.continuous_readings)-1:                          # if only part of the dock corresponds to the last continuous section
                orientation_type = 1
                # print("last extension")
                pre_angle = self.lidar_readings_length - self.big_reading_jumps[-1]  # indexes between the last big jump and the end of array to obtain angle
                if self.fov == 360:
                    eval_reading = np_ranges[:self.big_reading_jumps[0]].tolist()        # get first continuous section until first big jump in a list
                    eval_reading.extend(reading.tolist())                           # extend last continuous section with the first
                else:
                    eval_reading = reading.tolist()
            else:                          # the entire dock is somewhere in between of the array
                orientation_type = 2
                # print("normal execution") 
                eval_reading = reading # no need to manipulate the continuous section
                pre_angle = self.big_reading_jumps[i] - self.big_reading_jumps[i - 1] # difference of indexes between big jumps to obtain angle
 
            
            try:
                self.b = eval_reading[0]             # first value of the current continuous section
                self.a = eval_reading[-1]            # last value of the current continuous section. They make a triangle with robot
                gamma = self.index2angle(pre_angle)  # angle between a and b
                c = math.sqrt(math.pow(self.a,2) + math.pow(self.b,2) - 2 * self.a * self.b * math.cos(math.radians(gamma))) # cosine law to find continuous section length
                if c > (self.dock_width-self.dock_width_th) and c < (self.dock_width+self.dock_width_th):       # if c is similar to the length of the dock
<<<<<<< HEAD
                    if b < self.max_dock_dist:                 # if the first value of the current continuous section is closer than 2m
                        # print(self.big_reading_jumps[i], c, angle, self.index2angle(self.big_reading_jumps[i - 1]), self.index2angle(self.big_reading_jumps[i]))
                        self.orientation_type = orientation_type
                        self.obstacle = eval_reading.copy() # save continous section as obstacle (dock)
                        dock_right_edge_ix = self.big_reading_jumps[i - 1]
                        dock_left_edge_ix = self.big_reading_jumps[i]
                        dock_center_ix = dock_right_edge_ix + (dock_left_edge_ix - dock_right_edge_ix)/2  
                        break
                    else:   
                        break
                   
            except IndexError:
                pass
        
        if len(self.obstacle):
            self.dock_right_edge_angle = self.index2angle(dock_right_edge_ix)
            self.dock_left_edge_angle = self.index2angle(dock_left_edge_ix)
            self.dock_center_angle = self.index2angle(dock_center_ix)
            print(self.dock_center_ix)
            print(self.dock_center_angle)
            self.alpha = math.degrees( math.asin(a * math.sin(math.radians(gamma)) / c))  # law of sines
            self.beta = 180 - self.alpha - gamma
        else:
            pass
        
=======
                    if self.b < self.max_dock_dist:                 # if the first value of the current continuous section is closer than 2m
                        if self.mean_dock_ranges is None:
                            self.mean_dock_ranges = np.nanmean(eval_reading)
                        if np.abs(np.nanmean(eval_reading) - self.mean_dock_ranges) < 0.1:
                              
                            self.obstacle = eval_reading.copy() # save continous section as obstacle (dock)
                            self.mean_dock_ranges = np.nanmean(eval_reading)
                            self.orientation_type = orientation_type
                            
                                
                            # print("mean ranges: ", np.nanmean(self.obstacle), len(self.obstacle), self.big_reading_jumps[i-1])
                            dock_right_edge_ix = self.big_reading_jumps[i-1]
                            dock_left_edge_ix = self.big_reading_jumps[i]
                            # dock_center_ix = dock_right_edge_ix + (dock_left_edge_ix - dock_right_edge_ix)/2
                            dock_center_ix = np.where(self.obstacle == np.nanmin(self.obstacle))[0][0] + dock_right_edge_ix
                            self.dock_right_edge_angle = self.index2angle(dock_right_edge_ix)
                            self.dock_left_edge_angle = self.index2angle(dock_left_edge_ix)
                            self.dock_center_angle = self.index2angle(dock_center_ix)
                            # print(self.dock_center_angle)
                            self.alpha = math.degrees( math.acos((math.pow(self.b,2) + math.pow(c,2) - math.pow(self.a,2)) / (2*self.b*c)) )
                            # self.alpha = math.degrees( math.asin((self.a/c) * math.sin(math.radians(gamma))))  # law of sines
                            self.beta = 180 - self.alpha - gamma
                            
                            # obtain omega
                            d = math.sqrt( math.pow(self.a,2) + math.pow(self.dock_width/2,2) - self.a*self.dock_width*math.cos(math.radians(self.beta)) )
                            self.omega = math.asin( (self.a/d) * math.sin(math.radians(self.beta)) )
                            print(len(self.obstacle), self.dock_center_angle)
                            break
                        else:
                            # print("there is a different obstacle in the range:  ", np.nanmean(eval_reading), self.big_reading_jumps[i-1])
                            pass
                    else:
                
                           
                        pass
            except IndexError:
                pass
            
       
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e

def main(args=None, parser_args=None):
    rclpy.init(args=args)
    
    try:
        dock_detector = DockDetector(parser_args.fov, parser_args.robot_name, parser_args.a_P, parser_args.a_D, parser_args.l_P, parser_args.l_D)   # class object
        
        executor = MultiThreadedExecutor(num_threads=3)     # create multi-threaded executor with number of callback functions
        executor.add_node(dock_detector)                    # add the class object to the executor
        
        try:
            executor.spin()
        finally:
            executor.shutdown()
            dock_detector.destroy_node()
    
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Dock node')
<<<<<<< HEAD
    parser.add_argument('-robot_name', help='Robot name', default='barista_1')
    parser.add_argument('-fov', type=float, help='Laser field of vision', default=255)
=======
    parser.add_argument('-robot_name', help='Robot name', default='barista_2')
    parser.add_argument('-fov', type=float, help='Laser field of vision', default=360)
    parser.add_argument('-a_P', type=float, help='angular controller proportional term', default=0.9)
    parser.add_argument('-a_D', type=float, help='angular controller derivative term', default=0.05)
    parser.add_argument('-l_P', type=float, help='linear controller proportional term', default=0.9)
    parser.add_argument('-l_D', type=float, help='linear controller derivative term', default=0.05)
>>>>>>> 4aebda261dcbf149a656c9909fec0f522f98103e
    args = parser.parse_args()
    main(args=None, parser_args=args)


