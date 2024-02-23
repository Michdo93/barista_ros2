import rclpy
from rclpy.action import ActionServer, ActionClient
from rclpy.node import Node

from irobot_create_msgs.action import Dock, Undock

class DockUndockActionServer(Node):
    
    def __init__(self):
        ns = 'cleaner_2'  # change this to the required namespace
        super().__init__('dock_undock_action_server')
        self.dock_action_server = ActionServer(
            self,
            Dock,
            ns + '/dock_',
            self.execute_dock_callback)
        self.undock_action_server = ActionServer(
            self,
            Undock,
            ns + '/undock_',
            self.execute_undock_callback)
        self.dock_action_client = ActionClient(self, Dock, ns + '/dock')
        self.undock_action_client = ActionClient(self, Undock, ns + '/undock')

    def execute_dock_callback(self, goal_handle):
        self.get_logger().info('Executing dock goal...')

        # Create a goal
        goal_msg = Dock.Goal()

        # Send the goal
        self.dock_action_client.send_goal_async(goal_msg)

        # Immediately return success
        goal_handle.succeed()
        result = Dock.Result()
        result.is_docked = True
        self.get_logger().info('Returning Result...')
        return result
        exit

    def execute_undock_callback(self, goal_handle):
        self.get_logger().info('Executing undock goal...')
        
        # Create a goal
        goal_msg = Undock.Goal()

        # Send the goal
        self.undock_action_client.send_goal_async(goal_msg)

        # Immediately return success
        goal_handle.succeed()
        result = Undock.Result()
        result.is_docked = True
        self.get_logger().info('Returning Result...')
        return result
        exit

def main(args=None):
    rclpy.init(args=args)

    dock_undock_action_server = DockUndockActionServer()

    rclpy.spin(dock_undock_action_server)

    dock_undock_action_server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

