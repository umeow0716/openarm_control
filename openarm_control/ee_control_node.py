import rclpy

from rclpy.node import Node

class EEControlNode(Node):
    def __init__(self):
        super().__init__('ee_control_node')
        
        
def main():
    rclpy.init()
    node = EEControlNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()