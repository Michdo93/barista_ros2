#!/usr/bin/python3
import rclpy
from rclpy.node import Node

from rcl_interfaces.msg import Log


class CPUAnalyzer(Node):
    def __init__(self):
        super().__init__('cpu_analyzer')
        self.subscription = self.create_subscription(
            Log,
            '/rosout',
            self.message_callback,
            10
        )

    def message_callback(self, msg):
        if 'CPU usage' in msg.msg:
            #self.get_logger().info("CPU message received")
            cpu_mean = self.extract_cpu_mean(msg.msg)
            if cpu_mean is not None:
                self.get_logger().info("Mean CPU Usage: %.2f" % cpu_mean)
                if cpu_mean > 85:
                    self.get_logger().info("CPU IS NEAR ITS MAX: %.2f" % cpu_mean)

    @staticmethod
    def extract_cpu_mean(cpu_info):
        print("Processing string...")
        cpu_mean_index = cpu_info.find("mean ")
        if cpu_mean_index != -1:
            cpu_mean_start = cpu_mean_index + 5
            cpu_mean_end = cpu_info.find(" ", cpu_mean_start)
            if cpu_mean_end != -1:
                cpu_mean_str = cpu_info[cpu_mean_start:cpu_mean_end]
                try:
                    cpu_mean = float(cpu_mean_str)
                    return cpu_mean
                except ValueError:
                    pass
        return None



def main(args=None):
    rclpy.init(args=args)

    cpu_analyzer = CPUAnalyzer()

    try:
        rclpy.spin(cpu_analyzer)
    except KeyboardInterrupt:
        pass

    cpu_analyzer.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()


