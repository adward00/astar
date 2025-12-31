import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from cv_bridge import CvBridge

import cv2
import numpy as np
from math import pi


class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')

        # Publisher / Subscriber
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        self.scan_sub = self.create_subscription(
            LaserScan,
            '/scan',
            self.lidar_callback,
            10
        )

        self.bridge = CvBridge()

        # ===== 제어 파라미터 =====
        self.linear_speed = 0.05
        self.angular_gain = 0.004

        # ===== 장애물 파라미터 =====
        self.obstacle_distance = 0.35   # m
        self.obstacle_detected = False
        self.avoid_turn = 0.0

        self.get_logger().info('Line Follower + Obstacle Avoidance Started')

    # =================================================
    # LiDAR 장애물 감지 (우선)
    # =================================================
    def lidar_callback(self, msg):
        front = []
        left = []
        right = []

        for i, r in enumerate(msg.ranges):
            angle = msg.angle_min + i * msg.angle_increment

            if not (msg.range_min < r < msg.range_max):
                continue

            # 전방 ±30°
            if -30 * pi / 180 < angle < 30 * pi / 180:
                front.append(r)
            # 좌측
            elif 30 * pi / 180 <= angle < 90 * pi / 180:
                left.append(r)
            # 우측
            elif -90 * pi / 180 < angle <= -30 * pi / 180:
                right.append(r)

        if front and min(front) < self.obstacle_distance:
            self.obstacle_detected = True

            left_min = min(left) if left else float('inf')
            right_min = min(right) if right else float('inf')

            # 더 넓은 쪽으로 회피
            if left_min > right_min:
                self.avoid_turn = +0.6   # 좌회전
            else:
                self.avoid_turn = -0.6   # 우회전
        else:
            self.obstacle_detected = False

    # =================================================
    # 카메라 라인 트레이싱
    # =================================================
    def image_callback(self, msg):
        # ❗ 장애물 있으면 카메라 제어 무시
        if self.obstacle_detected:
            cmd = Twist()
            cmd.linear.x = 0.0
            cmd.angular.z = self.avoid_turn
            self.cmd_pub.publish(cmd)
            return

        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        h, w, _ = frame.shape

        # ROI (아래쪽 얇게)
        roi = frame[int(h * 0.75):int(h * 0.9), 0:w]
        hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)

        # ===== 흰선 =====
        white_mask = cv2.inRange(
            hsv,
            np.array([0, 0, 200]),
            np.array([180, 40, 255])
        )

        # ===== 노란선 =====
        yellow_mask = cv2.inRange(
            hsv,
            np.array([15, 80, 80]),
            np.array([35, 255, 255])
        )

        cx_white = self.find_line_center(white_mask, 'right')
        cx_yellow = self.find_line_center(yellow_mask, 'left')

        cmd = Twist()

        if cx_white is not None and cx_yellow is not None:
            center_x = (cx_white + cx_yellow) // 2
        elif cx_white is not None:
            center_x = cx_white - 100
        elif cx_yellow is not None:
            center_x = cx_yellow + 100
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            return

        error = center_x - (w // 2)

        cmd.linear.x = self.linear_speed
        cmd.angular.z = -error * self.angular_gain
        self.cmd_pub.publish(cmd)

    # =================================================
    # 선 중심 계산
    # =================================================
    def find_line_center(self, mask, side):
        contours, _ = cv2.findContours(
            mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )

        if not contours:
            return None

        h, w = mask.shape
        candidates = []

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < 300:
                continue

            M = cv2.moments(cnt)
            if M['m00'] == 0:
                continue

            cx = int(M['m10'] / M['m00'])

            if side == 'left' and cx < w // 2:
                candidates.append((area, cx))
            elif side == 'right' and cx > w // 2:
                candidates.append((area, cx))

        if not candidates:
            return None

        candidates.sort(reverse=True)
        return candidates[0][1]


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
