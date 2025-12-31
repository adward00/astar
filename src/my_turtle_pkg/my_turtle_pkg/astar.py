import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from sensor_msgs.msg import Image
from math import atan2, sqrt, sin, cos, pi
import heapq
import numpy as np
import cv2
from cv_bridge import CvBridge
from ultralytics import YOLO

# =========================
# A* Node
# =========================
class NodeAStar:
    def __init__(self, parent=None, position=None):
        self.parent = parent
        self.position = position
        self.g = 0
        self.h = 0
        self.f = 0

    def __eq__(self, other):
        return self.position == other.position

    def __lt__(self, other):
        return self.f < other.f


class IntegratedNavigation(Node):
    def __init__(self):
        super().__init__('integrated_navigation')

        # ===== Navigation Params =====
        self.lookahead_dist = 0.5
        self.linear_vel = 0.1
        self.stop_tolerance = 0.15
        self.safety_margin = 3

        # ===== Emergency Stop =====
        self.emergency_stop = False
        self.phone_detected = False

        # ===== Map =====
        self.map_data = None
        self.map_resolution = 0.05
        self.map_origin = [0.0, 0.0]
        self.map_width = 0
        self.map_height = 0

        # ===== Pose =====
        self.current_pose = None
        self.current_yaw = 0.0

        # ===== Path =====
        self.global_path = []
        self.path_index = 0

        # ===== ROS I/O =====
        self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.pub_path = self.create_publisher(Path, '/planned_path', 10)

        self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)
        self.create_subscription(Image, '/image_raw', self.image_callback, 10)

        # ===== YOLO =====
        self.bridge = CvBridge()
        self.yolo_model = YOLO(
            "/home/teamone/ros2_waffle_pi/src/my_first_pack/last.pt"
        )

        # ===== Timer =====
        self.timer = self.create_timer(0.3, self.control_loop)

        self.get_logger().info("Integrated Navigation + Camera Monitor READY")

    # =========================
    # MAP / POSE
    # =========================
    def map_callback(self, msg):
        self.map_resolution = msg.info.resolution
        self.map_width = msg.info.width
        self.map_height = msg.info.height
        self.map_origin = [
            msg.info.origin.position.x,
            msg.info.origin.position.y
        ]
        self.map_data = np.array(msg.data).reshape(
            (self.map_height, self.map_width)
        )

    def pose_callback(self, msg):
        self.current_pose = [
            msg.pose.pose.position.x,
            msg.pose.pose.position.y
        ]
        q = msg.pose.pose.orientation
        self.current_yaw = atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )

    # =========================
    # YOLO + CAMERA CALLBACK
    # =========================
    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        results = self.yolo_model(frame, conf=0.9, verbose=False)

        detected = False
        for r in results:
            if r.boxes is None:
                continue
            for box in r.boxes:
                cls_id = int(box.cls[0])
                if cls_id == 0:  # smartphone
                    detected = True

                    # 바운딩 박스 시각화
                    x1, y1, x2, y2 = map(int, box.xyxy[0])
                    cv2.rectangle(frame, (x1, y1), (x2, y2),
                                  (0, 0, 255), 2)
                    cv2.putText(
                        frame,
                        "smartphone",
                        (x1, y1 - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.7,
                        (0, 0, 255),
                        2
                    )

        # ===== 영상 출력 =====
        cv2.imshow("Robot Camera View", frame)
        cv2.waitKey(30)
        # ===== Emergency Stop =====
        if detected and not self.emergency_stop:
            self.emergency_stop = True
            self.phone_detected = True
            self.get_logger().warn("EMERGENCY STOP: smartphone DETECTED")
            self.stop_robot()

        if not detected and self.phone_detected:
            self.emergency_stop = False
            self.phone_detected = False
            self.get_logger().info("smartphone disappeared: Resume navigation")

    # =========================
    # GOAL CALLBACK
    # =========================
    def goal_callback(self, msg):
        if self.map_data is None or self.current_pose is None:
            return

        start = self.world_to_grid(self.current_pose)
        goal = self.world_to_grid(
            [msg.pose.position.x, msg.pose.position.y]
        )

        path = self.run_astar(start, goal)
        if path:
            self.global_path = [self.grid_to_world(p) for p in path]
            self.path_index = 0
            self.publish_path_viz()

    # =========================
    # SAFETY CHECK
    # =========================
    def check_safety(self, y, x):
        for r in range(y - self.safety_margin, y + self.safety_margin + 1):
            for c in range(x - self.safety_margin, x + self.safety_margin + 1):
                if 0 <= r < self.map_height and 0 <= c < self.map_width:
                    if self.map_data[r][c] != 0:
                        return False
        return True

    # =========================
    # A*
    # =========================
    def run_astar(self, start, end):
        open_list = []
        heapq.heappush(open_list, NodeAStar(None, start))
        visited = set()

        moves = [
            (0, 1), (0, -1), (1, 0), (-1, 0),
            (1, 1), (1, -1), (-1, 1), (-1, -1)
        ]

        while open_list:
            cur = heapq.heappop(open_list)
            if cur.position in visited:
                continue
            visited.add(cur.position)

            if cur.position == end:
                path = []
                while cur:
                    path.append(cur.position)
                    cur = cur.parent
                return path[::-1]

            for m in moves:
                ny, nx = cur.position[0] + m[0], cur.position[1] + m[1]

                if not (0 <= ny < self.map_height and 0 <= nx < self.map_width):
                    continue
                if self.map_data[ny][nx] != 0:
                    continue
                if not self.check_safety(ny, nx):
                    continue

                n = NodeAStar(cur, (ny, nx))
                n.g = cur.g + 1
                n.h = sqrt((ny - end[0]) ** 2 + (nx - end[1]) ** 2)
                n.f = n.g + n.h
                heapq.heappush(open_list, n)

        return None

    # =========================
    # CONTROL LOOP
    # =========================
    def control_loop(self):
        if self.emergency_stop:
            self.stop_robot()
            return

        if not self.global_path or self.current_pose is None:
            return

        final = self.global_path[-1]
        dist = sqrt(
            (final[0] - self.current_pose[0]) ** 2 +
            (final[1] - self.current_pose[1]) ** 2
        )

        if dist < self.stop_tolerance:
            self.global_path = []
            self.stop_robot()
            return

        target_x, target_y = final
        for i in range(self.path_index, len(self.global_path)):
            p = self.global_path[i]
            d = sqrt(
                (p[0] - self.current_pose[0]) ** 2 +
                (p[1] - self.current_pose[1]) ** 2
            )
            if d >= self.lookahead_dist:
                target_x, target_y = p
                self.path_index = i
                break

        dx = target_x - self.current_pose[0]
        dy = target_y - self.current_pose[1]
        alpha = atan2(dy, dx) - self.current_yaw

        if alpha > pi:
            alpha -= 2 * pi
        if alpha < -pi:
            alpha += 2 * pi

        cmd = Twist()
        cmd.linear.x = self.linear_vel
        cmd.angular.z = self.linear_vel * (2 * sin(alpha)) / self.lookahead_dist
        cmd.angular.z = max(min(cmd.angular.z, 1.0), -1.0)

        self.pub_cmd.publish(cmd)

    # =========================
    def world_to_grid(self, w):
        return (
            int((w[1] - self.map_origin[1]) / self.map_resolution),
            int((w[0] - self.map_origin[0]) / self.map_resolution)
        )

    def grid_to_world(self, g):
        return [
            g[1] * self.map_resolution + self.map_origin[0],
            g[0] * self.map_resolution + self.map_origin[1]
        ]

    def publish_path_viz(self):
        msg = Path()
        msg.header.frame_id = 'map'
        for p in self.global_path:
            ps = PoseStamped()
            ps.pose.position.x = p[0]
            ps.pose.position.y = p[1]
            msg.poses.append(ps)
        self.pub_path.publish(msg)

    def stop_robot(self):
        self.pub_cmd.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = IntegratedNavigation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()




# import rclpy
# from rclpy.node import Node
# from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
# from nav_msgs.msg import OccupancyGrid, Path
# from math import pow, atan2, sqrt, sin, cos, pi
# import heapq
# import numpy as np

# class NodeAStar:
#     def __init__(self, parent=None, position=None):
#         self.parent = parent
#         self.position = position
#         self.g = 0
#         self.h = 0
#         self.f = 0
#     def __eq__(self, other): return self.position == other.position
#     def __lt__(self, other): return self.f < other.f

# class IntegratedNavigation(Node):
#     def __init__(self):
#         super().__init__('integrated_navigation')

#         # 여기가 바로 당신들이 수정할 파라미터
#         self.lookahead_dist = 0.5  # 전방 주시 거리 : 멀리 보냐, 가까이 보냐에 따른 차이 발생함
#         self.linear_vel = 0.1      # 이동 속도 : 느리냐, 빠르냐에 따른 차이 발생함
#         self.stop_tolerance = 0.1 # 도착 인정 거리 : 가까우면 멈추냐, 멀어도 멈추냐에 따른 차이 발생함
        
#         # 장애물에 부딪히지 않기 위한 안전거리 (x칸)
#         self.safety_margin = 3

#         self.map_data = None
#         self.map_resolution = 0.05
#         self.map_origin = [0.0, 0.0]
#         self.map_width = 0
#         self.map_height = 0
        
#         self.current_pose = None
#         self.current_yaw = 0.0
#         self.global_path = [] 
#         self.path_index = 0

#         self.pub_cmd = self.create_publisher(Twist, '/cmd_vel', 10)
#         self.pub_path = self.create_publisher(Path, '/planned_path', 10)

#         self.sub_map = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
#         self.sub_pose = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
#         self.sub_goal = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, 10)

#         # 이 주기를 바꾸는 것도 주행 퍼포먼스에 영향을 줄 수 있음 
#         self.timer = self.create_timer(0.2, self.control_loop)
#         self.get_logger().info("Let's Run!")

#     def map_callback(self, msg):
#         self.map_resolution = msg.info.resolution
#         self.map_width = msg.info.width
#         self.map_height = msg.info.height
#         self.map_origin = [msg.info.origin.position.x, msg.info.origin.position.y]
#         self.map_data = np.array(msg.data).reshape((self.map_height, self.map_width))

#     def pose_callback(self, msg):
#         self.current_pose = [msg.pose.pose.position.x, msg.pose.pose.position.y]
#         q = msg.pose.pose.orientation
#         self.current_yaw = atan2(2.0*(q.w*q.z + q.x*q.y), 1.0-2.0*(q.y*q.y + q.z*q.z))

#     def goal_callback(self, msg):
#         if self.map_data is None or self.current_pose is None: return

#         goal_pose = [msg.pose.position.x, msg.pose.position.y]
#         start_grid = self.world_to_grid(self.current_pose)
#         goal_grid = self.world_to_grid(goal_pose)
        
#         self.get_logger().info("Calculating Path...")
#         path_grid = self.run_astar(start_grid, goal_grid)
        
#         if path_grid:
#             self.global_path = [self.grid_to_world(p) for p in path_grid]
#             self.path_index = 0
#             self.publish_path_viz()
#             self.get_logger().info("Path Found! Go!")
#         else:
#             self.get_logger().warn("No Path Found.")


#     def check_safety(self, y, x) :
#         margin = self.safety_margin

#         for r in range(y - margin, y + margin + 1):
#             for c in range(x - margin, x + margin + 1):
#                 if 0 <= r < self.map_height and 0 <= c < self.map_width:
#                     if self.map_data[r][c] != 0: # 0이 아닌 게 장애물 
#                         return False
#         return True

#     def run_astar(self, start, end):
#         if not (0 <= start[0] < self.map_height and 0 <= start[1] < self.map_width): return None
#         if not (0 <= end[0] < self.map_height and 0 <= end[1] < self.map_width): return None

#         start_node = NodeAStar(None, start)
#         end_node = NodeAStar(None, end)
#         open_list = []
#         heapq.heappush(open_list, start_node)
#         visited = set()
#         moves = [(0,1), (0,-1), (1,0), (-1,0), (1,1), (1,-1), (-1,1), (-1,-1)]

#         while open_list:
#             current_node = heapq.heappop(open_list)
#             if current_node.position in visited: continue
#             visited.add(current_node.position)

#             if current_node.position == end_node.position:
#                 path = []
#                 current = current_node
#                 while current:
#                     path.append(current.position)
#                     current = current.parent
#                 return path[::-1]

#             for move in moves:
#                 ny, nx = current_node.position[0] + move[0], current_node.position[1] + move[1]
#                 if not (0 <= ny < self.map_height and 0 <= nx < self.map_width): continue
#                 if self.map_data[ny][nx] != 0: continue
                
#                 if not self.check_safety(ny, nx) : continue
                
#                 new_node = NodeAStar(current_node, (ny, nx))
#                 new_node.g = current_node.g + 1
#                 new_node.h = sqrt((ny - end[0])**2 + (nx - end[1])**2)
#                 new_node.f = new_node.g + new_node.h
#                 heapq.heappush(open_list, new_node)
#         return None

#     # 경로는 에이스타가 구해줬다는 가정 하에, 나는 이동만 하면 돼! 
#     def control_loop(self):
#         if not self.global_path: return

#         final_goal = self.global_path[-1] # 목적지 
        
#         # 목적지까지 가기 위해 계산해 본 거리 
#         dist_to_final = sqrt((final_goal[0]-self.current_pose[0])**2 + (final_goal[1]-self.current_pose[1])**2)

#         if dist_to_final < self.stop_tolerance:
#             self.global_path = []
#             self.stop_robot()
#             return

#         # 도착 지점의 좌표 
#         target_x, target_y = final_goal
        
#         # 경로가 점 10개짜리 경로라고 쳐봐.... 
#         # 그러면 10번의 인덱싱을 할 수 있는거야! 
#         for i in range(self.path_index, len(self.global_path)):
#             px, py = self.global_path[i]
#             dist = sqrt((px - self.current_pose[0])**2 + (py - self.current_pose[1])**2)
#             # 내가 주시하는 거리보다 조금 먼 정도의 목적지를 설정 
#             if dist >= self.lookahead_dist:
#                 target_x, target_y = px, py # 적절한 타겟으로 갱신!
#                 self.path_index = i
#                 break

#         # 새로 갱신한 현실적인 목적지까지의 거리 기반으로 계산 
#         dx = target_x - self.current_pose[0]
#         dy = target_y - self.current_pose[1]
#         alpha = atan2(dy, dx) - self.current_yaw
        
#         if alpha > pi: alpha -= 2*pi
#         elif alpha < -pi: alpha += 2*pi
        
#         angular_velocity = self.linear_vel * (2.0 * sin(alpha)) / self.lookahead_dist

#         cmd = Twist()
#         cmd.linear.x = self.linear_vel
#         cmd.angular.z = angular_velocity
        
#         if cmd.angular.z > 1.0: cmd.angular.z = 1.0
#         if cmd.angular.z < -1.0: cmd.angular.z = -1.0
        
#         self.pub_cmd.publish(cmd)
#     def world_to_grid(self, world):
#         return (int((world[1]-self.map_origin[1])/self.map_resolution), int((world[0]-self.map_origin[0])/self.map_resolution))

#     def grid_to_world(self, grid):
#         return [(grid[1]*self.map_resolution)+self.map_origin[0], (grid[0]*self.map_resolution)+self.map_origin[1]]

#     def publish_path_viz(self):
#         msg = Path()
#         msg.header.frame_id = 'map'
#         for p in self.global_path:
#             ps = PoseStamped()
#             ps.pose.position.x, ps.pose.position.y = p[0], p[1]
#             msg.poses.append(ps)
#         self.pub_path.publish(msg)

#     def stop_robot(self):
#         self.pub_cmd.publish(Twist())

# def main(args=None):
#     rclpy.init(args=args)
#     node = IntegratedNavigation()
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





