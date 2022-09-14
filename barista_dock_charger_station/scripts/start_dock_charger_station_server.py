#! /usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy, QoSProfile

from barista_dock_charger_station.srv import DockChargerStation


class Service(Node):

    def __init__(self):
        # Here we have the class constructor

        # call the class constructor to initialize the node as service_stop
        super().__init__('dock_charger_station_node')
        # create the service server object
        self.srv = self.create_service(DockChargerStation, 'dock_charger_station', self.docker_charger_station_clb)

    
    def dock_nearest_station(self):
        return True

    def undock_current_station(self):
        return True

    def docker_charger_station_clb(self, request, response):
        
        
        if request.dock_mode:
            
            self.get_logger().info('Starting Dummy Dock to Charging Station')
            response.success = self.dock_nearest_station()
            self.get_logger().info('Starting Dummy Dock to Charging Station...DONE')

        else :
            self.get_logger().info('Starting Dummy UNdock to Charging Station')
            response.success = self.undock_current_station()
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