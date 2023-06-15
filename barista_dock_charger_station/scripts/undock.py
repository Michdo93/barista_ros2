#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionClient
from irobot_create_msgs.action import Undock

def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('undock_client')

    # Create an action client
    action_client = ActionClient(node, Undock, 'barista_1/undock')

    # Wait for the action server to become available
    node.get_logger().info('Waiting for action server...')
    action_client.wait_for_server()

    # Create a goal message
    goal_msg = Undock.Goal()

    # Send the goal to the action server
    future = action_client.send_goal_async(goal_msg)

    # Wait for the result
    rclpy.spin_until_future_complete(node, future)
    result = future.result()

    # Process the result
    if result:
        node.get_logger().info('Undock action succeeded.')
    else:
        node.get_logger().info('Undock action failed.')

    # Cleanup and shutdown the node
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

