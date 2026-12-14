import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid, Path
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, QoSDurabilityPolicy
import math
import numpy as np
import heapq
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import tf_transformations
from icecream import ic

ic.disable()

expansion_size_x = 12
expansion_size_y = 12

def costmap(data, width, height, resolution):
    data = np.array(data).reshape(height, width)
    wall = np.where(data == 100)
    for i in range(-expansion_size_x, expansion_size_x + 1):
        for j in range(-expansion_size_y, expansion_size_y + 1):
            if i == 0 and j == 0:
                continue
            x = wall[0] + i
            y = wall[1] + j
            x = np.clip(x, 0, height - 1)
            y = np.clip(y, 0, width - 1)
            data[x, y] = 100
    data = data * resolution
    return data

def euler_from_quaternion(x, y, z, w):
    t0 = +2.0 * (w * x + y * z)
    t1 = +1.0 - 2.0 * (x * x + y * y)
    roll_x = math.atan2(t0, t1)
    t2 = +2.0 * (w * y - z * x)
    t2 = +1.0 if t2 > +1.0 else t2
    t2 = -1.0 if t2 < -1.0 else t2
    pitch_y = math.asin(t2)
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)
    return yaw_z

class Nav2501HNode(Node):
    def __init__(self):
        super().__init__('a_star')
        self.get_logger().info('a_star node Started')

        self.subs_map = self.create_subscription(OccupancyGrid, '/map', self.OccGrid_callback, QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL))
        self.subs_goalpose = self.create_subscription(PoseStamped, '/goal_pose', self.Goal_Pose_callback, QoSProfile(depth=10))

        self.declare_parameter('base_frame', 'base_link')

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.publisher_visual_path = self.create_publisher(Path, '/path', 10)
        self.base_frame_id = self.get_parameter('base_frame').value

        # self.pubtimer = self.create_timer(1, self.publishPath)

        self.goal_x = [None]
        self.goal_y = [None]
        # Orientation of the last /goal_pose, put on the path's final pose so the
        # position controller can turn to it once it arrives
        self.goal_orientation = None

        self.x = 0
        self.y = 0
        self.yaw = 0

        self.map_ready = False

    def OccGrid_callback(self, msg):
        self.resolution = msg.info.resolution
        self.originX = msg.info.origin.position.x
        self.originY = msg.info.origin.position.y
        self.width = msg.info.width
        self.height = msg.info.height
        self.map_data = msg.data
        self.map_ready = True
        self.get_logger().info('Map received...')

    def Goal_Pose_callback(self, msg):
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame='map',
                source_frame=self.base_frame_id,
                time=Time()  
            )

            t = transform.transform.translation
            r = transform.transform.rotation

            quat = [r.x, r.y, r.z, r.w]

            _, _, yaw = tf_transformations.euler_from_quaternion(quat)

            self.x = t.x
            self.y = t.y
            self.yaw = yaw

        except Exception as e:
            ic("Not available")
            self.get_logger().warn(f"Transform not available: {e}")


        self.goal_x[0] = (msg.pose.position.x)
        self.goal_y[0] = (msg.pose.position.y)
        self.goal_orientation = msg.pose.orientation
        # wp_ans = input("more way points (y/n): ")
        # if wp_ans.lower() == 'n': 
        if self.map_ready:
            self.get_map()
            ic("map made")
            self.publishPath()
        else:
            self.get_logger().warn('Map not received yet.')
        

    def publishPath(self):
        path = Path()
        path.header.frame_id = "map"
        poses = []
        try:
            for coord in self.path_coords:
                pose = PoseStamped()
                pose.pose.position.x = coord[0]
                pose.pose.position.y = coord[1]
                poses.append(pose)            
            if poses and self.goal_orientation is not None:
                poses[-1].pose.orientation = self.goal_orientation
            path.poses = poses
            self.publisher_visual_path.publish(path)
            if poses:
                self.get_logger().info(f'path published... [first pose = {path.poses[0]}]')
        except AttributeError as e:
            self.get_logger().warn(f'no path to publish yet... [DUE TO] : [{e}]')
            self.publisher_visual_path.publish(path)
            


    def get_map(self):
        data = costmap(self.map_data, self.width, self.height, self.resolution)

        column = int((self.x - self.originX) / self.resolution)
        row = int((self.y - self.originY) / self.resolution)

        data[row][column] = 0
        data[data < 0] = 1
        data[data > 5] = 1

        # rows, cols = data.shape

        # fig, self.ax = plt.subplots(figsize=(8, 8), dpi=100)
        # self.ax.grid(True)
        # plt.ion()
        # plt.show()

        # for i in range(0, rows, 5):
        #     for j in range(0, cols, 5):
        #         if data[i][j] == 1:
        #             self.ax.plot(j, i, 's', color='black', markersize=1)
        #         else:
        #             self.ax.plot(j, i, 's', color='white', markersize=1)

        # self.ax.plot(column, row, 'o')
        ic(data, row, column)
        self.build_path(data, row, column)

    def distance(self, a, b):
        return np.linalg.norm(np.array(a) - np.array(b))

    def astar(self, array, start, goal):
        neighbors = [(0,1),(0,-1),(1,0),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)]
        close_set = set()
        came_from = {}
        gscore = {start: 0}
        fscore = {start: self.distance(start, goal)}
        oheap = [(fscore[start], start)]

        while oheap:
            current = heapq.heappop(oheap)[1]
            if current == goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                return path[::-1]
            close_set.add(current)
            for i, j in neighbors:
                neighbor = (current[0] + i, current[1] + j)
                if 0 <= neighbor[0] < array.shape[0] and 0 <= neighbor[1] < array.shape[1]:
                    if array[neighbor[0]][neighbor[1]] == 1:
                        continue
                    tentative_g_score = gscore[current] + self.distance(current, neighbor)
                    if neighbor in close_set and tentative_g_score >= gscore.get(neighbor, float('inf')):
                        continue
                    if tentative_g_score < gscore.get(neighbor, float('inf')) or neighbor not in [i[1] for i in oheap]:
                        came_from[neighbor] = current
                        gscore[neighbor] = tentative_g_score
                        fscore[neighbor] = tentative_g_score + self.distance(neighbor, goal)
                        heapq.heappush(oheap, (fscore[neighbor], neighbor))
        return []

    def build_path(self, data, row, column):
        for i in range(len(self.goal_x)):
            goal = (self.goal_x[i], self.goal_y[i])
            columnH = int((goal[0] - self.originX) / self.resolution)
            rowH = int((goal[1] - self.originY) / self.resolution)

            # self.ax.plot(columnH, rowH, 'x')

            path = self.astar(data, (row, column), (rowH, columnH))
            if not path:
                ic("Fking failed")
                self.get_logger().warn('No path found to goal, publishing an empty path.')
                # Drop the previous plan: otherwise publishPath() sends the old
                # path again and the robot drives it towards the old goal.
                self.path_coords = []
                break

            # y, x = zip(*path)
            # self.ax.plot(x, y, '.', markersize=1)

            self.path_coords = [(px * self.resolution + self.originX, py * self.resolution + self.originY) for py, px in path]
            # self.get_logger().info(f"Path: {self.path_coords}")

            # self.ax.set_aspect('equal')
            # plt.gcf().canvas.draw()
            # plt.pause(1)

            row, column = rowH, columnH

def main(args=None):
    rclpy.init(args=args)
    node = Nav2501HNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()