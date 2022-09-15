#! /usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy, QoSProfile

from barista_dock_charger_station.srv import DockChargerStation
from gazebo_msgs.srv  import SetEntityState
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Pose


class Service(Node):

    def __init__(self):
        # Here we have the class constructor

        # call the class constructor to initialize the node as service_stop
        super().__init__('dock_charger_station_node')
        # create the service server object
        self.srv = self.create_service(DockChargerStation, 'dock_charger_station', self.docker_charger_station_clb)
        
        # Start subscriber for the models in gazebo state info
        self.model_states_topic_name = '/gazebo/model_states'
        self.model_states = ModelStates()
        self.subscriber= self.create_subscription(
            ModelStates,
            self.model_states_topic_name,
            self.model_states_callback,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE))
        
        
        # We cerate a service client for teleporting any gazebo model
        self.set_entity_srv_name = '/gazebo/set_entity_state'
        self.client = self.create_client(SetEntityState, self.set_entity_srv_name)
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("service "+self.set_entity_srv_name+"not available, waiting again...")
        
    def model_states_callback(self, msg):
        self.model_states = msg
        self.get_logger().debug('I receive: "%s"' % str(self.model_states))


    def calculate_distance_between_two_poses(self, pose_1, pose_2):
        p1 = pose_1.position
        p2 = pose_2.position

        delta2_x = math.pow(p2.x - p1.x,2)
        delta2_y = math.pow(p2.y - p1.y,2)

        distance = math.sqrt(delta2_x + delta2_y)
        return distance

    
    def get_closest_charging_station_to_robot(self,robot_name, distance_limit):
        """
        It seraches for the closest charging station pose that is withing the range of the infrared
        If charging station found, the result_info=charging_station_X
        """
        robot_result, robot_pose = self.get_pose_model(model_name=robot_name)
        if robot_result:
            # We search for all the charging stations and their poses
            charging_station_dict = self.get_all_charging_station_data()
            min_dist = distance_limit
            min_dist_pose = Pose()
            found_min = False
            result_info = "No charger found within the distance of "+str(distance_limit)
            for charging_station_name, charging_station_pose in charging_station_dict.items():
                distance = self.calculate_distance_between_two_poses(robot_pose, charging_station_pose)
                self.get_logger().info("Distance to "+str(charging_station_name)+" == "+str(distance))
                if distance < min_dist:
                    self.get_logger().info("Its a minimum...")
                    min_dist = distance
                    min_dist_pose = charging_station_pose
                    found_min = True
                    result_info = charging_station_name
            
            pose = min_dist_pose
            result = found_min


        else:
            result_info = "Robot "+str(robot_name)+" not found"
            result = False
            pose = Pose()

        return result_info, result, pose


    def get_all_charging_station_data(self):
        """
        We get all the models poses  that have as name `charging_station_X`
        """
        names_array = self.model_states.name
        charging_station_dict = {}
        for i in range(len(names_array)):
            if "charging_station_" in names_array[i]:
                pose = self.model_states.pose[i]
                charging_station_dict[names_array[i]] = pose
        
        return charging_station_dict

    def get_pose_model(self, model_name):

        names_array = self.model_states.name

        index = -1

        if model_name in names_array:
            index = names_array.index(model_name)

        success = False
        pose = Pose()
        if index != -1:
            pose = self.model_states.pose[index]
            self.get_logger().info("Model "+model_name+" pose found ="+str(pose))
            success = True
        else:
            pass

        return success, pose

    def teleport_robot(self,robot_name, pose, teleport_frame="world"):
        """
        It teleports the given gazebo model to the given pose
        rosservice call /gazebo/set_model_state '{model_state: { model_name: MODEL+NAME, pose: { position: { x: 0, y: 0 ,z: 0 }, orientation: {x: 0, y: 0, z: 0, w: 0 } }, twist: { linear: {x: 0.0 , y: 0 ,z: 0 } , angular: { x: 0.0 , y: 0 , z: 0.0 } } , reference_frame: world } }'
        ros2 service call /gazebo/set_entity_state gazebo_msgs/srv/SetEntityState 
        """

        request_obj = SetEntityState.Request()
        request_obj.state.name = robot_name
        request_obj.state.pose = pose

        request_obj.state.reference_frame = teleport_frame

        self.future = self.client.call_async(request_obj)

        response_obj = SetEntityState.Response()

        if self.future.done():
            try:
                response_obj = self.future.result()
            except Exception as e:
                # Display the message on the console
                self.get_logger().info(
                    "Service "+self.set_entity_srv_name+"call failed ==>"+str(e))
            else:
                # Display the message on the console
                self.get_logger().info(
                    'the robot was teleported to ==>'+str(pose) )


        return response_obj.success

    
    def dock_nearest_station(self, robot_name, distance_limit=0.5):

        charging_station_name = "charging_station_1"
        get_pose_result, dock_pose = self.get_pose_model(model_name=charging_station_name)

        # We look for the closest station
        result_info, get_pose_result, dock_pose = self.get_closest_charging_station_to_robot(robot_name, distance_limit=distance_limit)

        if get_pose_result:
            result = self.teleport_robot(robot_name=robot_name, pose=dock_pose)
        else:
            self.get_logger().error(result_info)
            result = False

        return result

    def undock_current_station(self, robot_name, distance_limit=0.5, undock_rear_distance=0.35):
        
        charging_station_name = "charging_station_1"
        get_pose_result, dock_pose = self.get_pose_model(model_name=charging_station_name)

        # We look for the closest station
        result_info, get_pose_result, dock_pose = self.get_closest_charging_station_to_robot(robot_name, distance_limit=distance_limit)

        # We place it in front of it
        teleport_frame = result_info
        if get_pose_result:
            dock_pose = Pose()
            dock_pose.position.x = -1.0*undock_rear_distance
            result = self.teleport_robot(robot_name="barista_1", pose=dock_pose, teleport_frame=teleport_frame)
        else:
            self.get_logger().error(result_info)
            result = False

        return result

    def docker_charger_station_clb(self, request, response):
        
        
        robot_name="barista_1"

        if request.dock_mode:
            
            self.get_logger().info('Starting Dummy Dock to Charging Station')
            response.success = self.dock_nearest_station(robot_name=robot_name)
            self.get_logger().info('Starting Dummy Dock to Charging Station...DONE')

        else :
            self.get_logger().info('Starting Dummy UNdock to Charging Station')
            response.success = self.undock_current_station(robot_name=robot_name)
            self.get_logger().info('Starting Dummy UNdock to Charging Station...DONE')

                
        # return the response parameter
        return response


def main(args=None):
    # initialize the ROS communication
    rclpy.init(args=args)
    # declare the node constructor  
    service = Service()
    # pause the program execution, waits for a request to kill the node (ctrl+c)
    rclpy.spin(service)
    # shutdown the ROS communication
    rclpy.shutdown()


if __name__ == '__main__':
    main()