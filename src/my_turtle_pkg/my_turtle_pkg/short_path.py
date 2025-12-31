import heapq
from math import sqrt, atan2, sin, pi
import math

# 경로상의 한 점을 의미하는 클래스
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

def run_astar(map_data, start, end, width, height):
    # 시작위치와 끝위치가 지도 안에 있지 않을 경우에는 None 반환하고 끝내!
    if not (0 <= start[0] < height and 0 <= start[1] < width): return None
    if not (0 <= end[0] < height and 0 <= end[1] < width): return None

    start_node = NodeAStar(None, start)
    end_node = NodeAStar(None, end)
    
    open_list = []
    heapq.heappush(open_list, start_node) # 가지 않은 길에 시작 위치 추가하고 시~작!
    visited = set() # 중복을 허용하지 않는 컬렉터 

    moves = [(0,1), (0,-1), (1,0), (-1,0), (1,1), (1,-1), (-1,1), (-1,-1)]

    while open_list:
        current_node = heapq.heappop(open_list)
        visited.add(current_node.position)

        # 만약 도착한 상태라면 지나온 길을 쭉 조회하고파 
        if current_node.position == end_node.position:
            path = []
            current = current_node
            while current:
                path.append(current.position)
                current = current.parent
            return path[::-1] # 리스트 역순 조회 
	
        for move in moves:
            ny, nx = current_node.position[0] + move[0], current_node.position[1] + move[1]
            
            if not (0 <= ny < height and 0 <= nx < width):
                continue
            
            if map_data[ny][nx] != 0:
                continue
            
            if (ny, nx) in visited:
                continue

            new_node = NodeAStar(current_node, (ny, nx))
            new_node.g = current_node.g + 1
            new_node.h = math.sqrt((ny - end[0])**2 + (nx - end[1])**2)
            new_node.f = new_node.g + new_node.h
            
            heapq.heappush(open_list, new_node)
            
    return None
    
# 만들어진 경로를 따라 로봇을 제어하는 부분
def calculate_velocity(current_pose, current_yaw, target_point, linear_vel):
    dx = target_point[0] - current_pose[0]
    dy = target_point[1] - current_pose[1]
    
    distance = sqrt(dx**2 + dy**2)
    
    target_angle = atan2(dy, dx)
    alpha = target_angle - current_yaw
    
    if alpha > pi: alpha -= 2 * pi
    elif alpha < -pi: alpha += 2 * pi
    
    angular_vel = linear_vel * (2.0 * sin(alpha)) / distance
    
    return angular_vel

