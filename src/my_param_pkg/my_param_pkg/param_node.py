# param_node.py
import rclpy
from rclpy.node import Node


class ParamNode(Node):
    def __init__(self):
        super().__init__('param_test_node')

        # launch에서 넘어오는 파라미터들
        self.declare_parameter('target_speed', 0.1)
        self.declare_parameter('robot_name', 'turtle_A')
        self.declare_parameter('robot_color', 'blue')
        self.declare_parameter('max_velocity', 0.25)
        self.declare_parameter('sensor_range', 3.5)

        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):
        speed = self.get_parameter('target_speed').value
        name = self.get_parameter('robot_name').value
        color = self.get_parameter('robot_color').value
        max_velocity = self.get_parameter('max_velocity').value
        sensor_range = self.get_parameter('sensor_range').value

        self.get_logger().info(
            f'[{name}] 현재 속도 설정: {speed:.2f} m/s | '
            f'로봇 색깔: [{color}] | '
            f'최대 속도 제한: {max_velocity:.2f} m/s | '
            f'센서 범위: {sensor_range:.1f} m'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ParamNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
