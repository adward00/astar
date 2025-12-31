import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from math import atan2

class PoseGoalListener(Node):
    def __init__(self):
        super().__init__('step2_pose_goal')
        
        self.current_pose = [0.0, 0.0] # 현재 위치
        self.current_yaw = 0.0 # 현재 각도
        self.goal_pose = [0.0, 0.0] # 목적지 

        self.sub_pose = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10
        )
        
        self.sub_goal = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            10
        )

    def pose_callback(self, msg):
        # x, y 위치
        self.current_pose = [msg.pose.pose.position.x, msg.pose.pose.position.y]
        
        q = msg.pose.pose.orientation # 쿼터니언
        
        # 쿼터니언은 회전을 나타내는 4개 값의 묶음으로 로봇의 방향 정보
        # 다음은 쿼터니언을 회전 각도를 나타내는 yaw(angular.z) 값으로 변환하는 공식
        self.current_yaw = atan2(2.0*(q.w*q.z + q.x*q.y), 1.0-2.0*(q.y*q.y + q.z*q.z))
        
        self.get_logger().info(f"Current: {self.current_pose}, Yaw: {self.current_yaw:.2f}")

    def goal_callback(self, msg):
        self.goal_pose = [msg.pose.position.x, msg.pose.position.y]
        self.get_logger().info(f"New Goal: {self.goal_pose}")

def main(args=None):
    rclpy.init(args=args)
    node = PoseGoalListener()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()