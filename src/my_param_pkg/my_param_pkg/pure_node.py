import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from rcl_interfaces.msg import SetParametersResult
from math import atan2, sqrt, pi


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit_node')

        # -----------------------------
        # goal 파라미터
        # -----------------------------
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.add_on_set_parameters_callback(self.parameter_callback)

        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value
        self.goal_received = False

        # -----------------------------
        # Pure Pursuit 파라미터
        # -----------------------------
        self.linear_velocity = 0.2
        self.goal_tolerance = 0.1
        self.angular_kp = 1.5

        self.path = []
        self.current_waypoint_index = 0

        # -----------------------------
        # 장애물 회피 파라미터
        # -----------------------------
        self.obstacle_distance_threshold = 0.4
        self.obstacle_detected = False
        self.avoid_direction = 0.0   # +좌 / -우

        # -----------------------------
        # ROS 통신
        # -----------------------------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            10
        )

        # -----------------------------
        # 로봇 상태
        # -----------------------------
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.is_localized = False

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Pure Pursuit Started")

    # -----------------------------
    # 파라미터 콜백
    # -----------------------------
    def parameter_callback(self, params):
        prev_x, prev_y = self.goal_x, self.goal_y

        for p in params:
            if p.name == 'goal_x':
                self.goal_x = p.value
            elif p.name == 'goal_y':
                self.goal_y = p.value

        if self.goal_x != prev_x or self.goal_y != prev_y:
            self.path = [[self.goal_x, self.goal_y]]
            self.current_waypoint_index = 0
            self.goal_received = True
            self.get_logger().info(
                f"New Goal: x={self.goal_x}, y={self.goal_y}"
            )

        return SetParametersResult(successful=True)

    # -----------------------------
    # AMCL pose 콜백
    # -----------------------------
    def pose_callback(self, msg):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation
        self.current_yaw = atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

        self.is_localized = True

    # -----------------------------
    # LiDAR 콜백 (좌/우 공간 비교)
    # -----------------------------
    def lidar_callback(self, msg):
        front = []
        left = []
        right = []

        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment

            if not (msg.range_min < r < msg.range_max):
                continue

            if -30 * pi / 180 < angle < 30 * pi / 180:
                front.append(r)
            elif 30 * pi / 180 <= angle < 90 * pi / 180:
                left.append(r)
            elif -90 * pi / 180 < angle <= -30 * pi / 180:
                right.append(r)

        if front and min(front) < self.obstacle_distance_threshold:
            left_min = min(left) if left else float('inf')
            right_min = min(right) if right else float('inf')

            self.obstacle_detected = True
            self.avoid_direction = 0.6 if left_min > right_min else -0.6
        else:
            # ✅ 회피 종료 시 반드시 초기화
            self.obstacle_detected = False
            self.avoid_direction = 0.0

    # -----------------------------
    # 제어 루프
    # -----------------------------
    def control_loop(self):
        if not self.is_localized:
            return

        if not self.goal_received:
            self.stop_robot()
            return

        # ===== 장애물 회피 (제자리 회전 유지) =====
        if self.obstacle_detected:
            cmd = Twist()
            cmd.linear.x = 0.0          # ✅ 제자리 회전
            cmd.angular.z = self.avoid_direction
            self.cmd_pub.publish(cmd)
            return

        # ===== Pure Pursuit =====
        goal_x, goal_y = self.path[self.current_waypoint_index]
        dx = goal_x - self.current_x
        dy = goal_y - self.current_y
        distance = sqrt(dx * dx + dy * dy)

        if distance < self.goal_tolerance:
            self.get_logger().info("Goal Reached")
            self.stop_robot()
            self.goal_received = False
            return

        target_angle = atan2(dy, dx)
        alpha = target_angle - self.current_yaw

        while alpha > pi:
            alpha -= 2 * pi
        while alpha < -pi:
            alpha += 2 * pi

        angular_z = self.angular_kp * alpha
        angular_z = max(min(angular_z, 1.0), -1.0)

        cmd = Twist()
        cmd.linear.x = self.linear_velocity
        cmd.angular.z = angular_z
        self.cmd_pub.publish(cmd)

    # -----------------------------
    # 정지
    # -----------------------------
    def stop_robot(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()





# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
# from sensor_msgs.msg import LaserScan
# from rcl_interfaces.msg import SetParametersResult
# from math import atan2, sqrt, sin, pi


# class PurePursuit(Node):
#     def __init__(self):
#         super().__init__('pure_pursuit_node')

#         # -----------------------------
#         # goal 파라미터
#         # -----------------------------
#         self.declare_parameter('goal_x', 0.0)
#         self.declare_parameter('goal_y', 0.0)
#         self.add_on_set_parameters_callback(self.parameter_callback)

#         self.goal_x = self.get_parameter('goal_x').value
#         self.goal_y = self.get_parameter('goal_y').value
#         self.goal_received = False

#         # -----------------------------
#         # Pure Pursuit 파라미터
#         # -----------------------------
#         self.linear_velocity = 0.2
#         self.goal_tolerance = 0.1

#         self.path = []
#         self.current_waypoint_index = 0

#         # -----------------------------
#         # 장애물 회피 파라미터
#         # -----------------------------
#         self.obstacle_distance_threshold = 0.4  # m
#         self.obstacle_detected = False
#         self.avoid_direction = 0.0  # +: 좌회전, -: 우회전

#         # -----------------------------
#         # ROS 통신
#         # -----------------------------
#         self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

#         self.pose_sub = self.create_subscription(
#             PoseWithCovarianceStamped,
#             '/amcl_pose',
#             self.pose_callback,
#             10
#         )

#         self.scan_sub = self.create_subscription(
#             LaserScan,
#             '/scan',
#             self.lidar_callback,
#             10
#         )

#         # -----------------------------
#         # 로봇 상태
#         # -----------------------------
#         self.current_x = 0.0
#         self.current_y = 0.0
#         self.current_yaw = 0.0
#         self.is_localized = False

#         self.timer = self.create_timer(0.1, self.control_loop)

#         self.get_logger().info("Pure Pursuit Started | Waiting for AMCL + Goal")

#     # -----------------------------
#     # 파라미터 콜백
#     # -----------------------------
#     def parameter_callback(self, params):
#         prev_x, prev_y = self.goal_x, self.goal_y

#         for p in params:
#             if p.name == 'goal_x':
#                 self.goal_x = p.value
#             elif p.name == 'goal_y':
#                 self.goal_y = p.value

#         if self.goal_x != prev_x or self.goal_y != prev_y:
#             self.path = [[self.goal_x, self.goal_y]]
#             self.current_waypoint_index = 0
#             self.goal_received = True
#             self.get_logger().info(
#                 f"New Goal Received: x={self.goal_x}, y={self.goal_y}"
#             )

#         return SetParametersResult(successful=True)

#     # -----------------------------
#     # AMCL pose 콜백
#     # -----------------------------
#     def pose_callback(self, msg):
#         self.current_x = msg.pose.pose.position.x
#         self.current_y = msg.pose.pose.position.y

#         q = msg.pose.pose.orientation
#         self.current_yaw = atan2(
#             2.0 * (q.w * q.z + q.x * q.y),
#             1.0 - 2.0 * (q.y * q.y + q.z * q.z)
#         )

#         self.is_localized = True

#     # -----------------------------
#     # LiDAR 콜백 (좌/우 비교)
#     # -----------------------------
#     def lidar_callback(self, msg):
#         front = []
#         left = []
#         right = []

#         for i, r in enumerate(msg.ranges):
#             angle = msg.angle_min + i * msg.angle_increment

#             if not (msg.range_min < r < msg.range_max):
#                 continue

#             # 전방
#             if -30 * pi / 180 < angle < 30 * pi / 180:
#                 front.append(r)
#             # 좌측
#             elif 30 * pi / 180 <= angle < 90 * pi / 180:
#                 left.append(r)
#             # 우측
#             elif -90 * pi / 180 < angle <= -30 * pi / 180:
#                 right.append(r)

#         if front and min(front) < self.obstacle_distance_threshold:
#             self.obstacle_detected = True

#             left_min = min(left) if left else float('inf')
#             right_min = min(right) if right else float('inf')

#             # 더 넓은 쪽으로 회피
#             if left_min > right_min:
#                 self.avoid_direction = +0.6   # 좌회전
#             else:
#                 self.avoid_direction = -0.6   # 우회전
#         else:
#             self.obstacle_detected = False

#     # -----------------------------
#     # 제어 루프
#     # -----------------------------
#     def control_loop(self):
#         if not self.is_localized:
#             return

#         if not self.goal_received:
#             self.stop_robot()
#             return

#         # ===== 장애물 회피 =====
#         if self.obstacle_detected:
#             cmd = Twist()
#             cmd.linear.x = 0.0
#             cmd.angular.z = self.avoid_direction
#             self.cmd_pub.publish(cmd)
#             return

#         # ===== Pure Pursuit =====
#         goal_x, goal_y = self.path[self.current_waypoint_index]
#         dx = goal_x - self.current_x
#         dy = goal_y - self.current_y
#         distance = sqrt(dx * dx + dy * dy)

#         if distance < self.goal_tolerance:
#             self.get_logger().info("Goal Reached!")
#             self.stop_robot()
#             self.goal_received = False
#             return

#         target_angle = atan2(dy, dx)
#         alpha = target_angle - self.current_yaw

#         if alpha > pi:
#             alpha -= 2 * pi
#         elif alpha < -pi:
#             alpha += 2 * pi

#         angular_z = self.linear_velocity * (2.0 * sin(alpha)) / distance
#         angular_z = max(min(angular_z, 1.0), -1.0)

#         cmd = Twist()
#         cmd.linear.x = self.linear_velocity
#         cmd.angular.z = angular_z
#         self.cmd_pub.publish(cmd)

#     # -----------------------------
#     # 정지
#     # -----------------------------
#     def stop_robot(self):
#         self.cmd_pub.publish(Twist())


# def main(args=None):
#     rclpy.init(args=args)
#     node = PurePursuit()
#     try:
#         rclpy.spin(node)
#     except KeyboardInterrupt:
#         pass
#     finally:
#         node.stop_robot()
#         node.destroy_node()
#         rclpy.shutdown()


# if __name__ == '__main__':
#     main()










