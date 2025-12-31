import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class CircleNode(Node):
    def __init__(self):
        super().__init__('circle_node')

        # 파라미터 선언
        self.declare_parameter('target_speed', 0.1)

        # 파라미터 읽기
        self.speed = self.get_parameter('target_speed').value

        # 안전 상한 (이중 보호)
        self.speed = min(self.speed, 2.5)

        self.get_logger().info(f'Target speed set to {self.speed}')

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        msg = Twist()
        msg.linear.x = self.speed
        msg.angular.z = 0.5
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = CircleNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
