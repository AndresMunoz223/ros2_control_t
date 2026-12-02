from icecream import ic
import numpy as np

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from rclpy.executors import MultiThreadedExecutor


ic.disable()

class GoalPoseSelector(Node):
    def __init__(self):
        super().__init__('selector_node')
        
        self.motor_speed_subscriber = self.create_subscription(PoseStamped, '/goal_poses', self.goal_pose_cb, 10)
        self.stop_sub = self.create_subscription(Bool, '/stop_signal', self.stop_cb, 10)
        self.cyclic_operation_sub = self.create_subscription(Bool, '/cyclic_flag', self.cyclic_cb, 10)
        self.pose_flag_sub = self.create_subscription(Bool, '/pose_controller_flag', self.controller_cb, 10)
        
        self.goal_pose_pub = self.create_publisher(PoseStamped,'/goal_pose', 10)
        self.current_pose_pub = self.create_publisher(Odometry, "/amr_position", 10)
        
        
        self.multi_pose_publisher = self.create_timer(0.5, self.pose_timer_cb)
        
        self.goal_pose_array = []
        self.current_exec_state = True
        
        #! cyclic necessary variables
        self.cyclic_flag = False
        self.cyclic_counts = 0 
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self.get_transform)
        
    def cyclic_cb(self, msg : Bool):
        self.cyclic_flag = msg.data
        
    def stop_cb(self, msg : Bool):
        if msg.data == True:
            self.cyclic_flag = False
            self.current_exec_state = True
            self.goal_pose_array = []
                
        
    def pose_timer_cb(self):
        ic(self.cyclic_flag)
        if self.cyclic_flag is False:
            if self.current_exec_state is False and len(self.goal_pose_array) != 0:
                self.goal_pose_pub.publish(self.goal_pose_array[len(self.goal_pose_array) - 1])
                self.goal_pose_array.pop()
                self.current_exec_state = True
        else:
            if self.current_exec_state is False and len(self.goal_pose_array) != 0:
                ic(len(self.goal_pose_array))
                self.cyclic_counts += 1
                self.goal_pose_pub.publish(self.goal_pose_array[len(self.goal_pose_array) - self.cyclic_counts])
                self.current_exec_state = True
                if self.cyclic_counts == len(self.goal_pose_array): #* Restart the pose cycle.
                    self.cyclic_counts = 0
        
        
    def goal_pose_cb(self, msg : PoseStamped):
        if len(self.goal_pose_array) == 0:
            self.goal_pose_array.insert(0, msg)
            self.current_exec_state = False
            # ic(msg)
        else:
            self.goal_pose_array.insert(0, msg)
            # ic(msg)


    def controller_cb(self, msg : Bool):
        if self.current_exec_state == True:
            self.current_exec_state = msg.data
            ic(self.current_exec_state)     
            # ic("recieve controller cry")   
            # ic(self.goal_pose_array)

    def get_transform(self):
        try:
            # ic("tried")
            transform = self.tf_buffer.lookup_transform(
                target_frame='map',
                source_frame='base_link',
                time=Time()  
            )

        except Exception as e:
            # self.get_logger().warn(f"Transform not available: {e}")
            return
        
        msg = Odometry()            
        msg.pose.pose.position.x = transform.transform.translation.x
        msg.pose.pose.position.y = transform.transform.translation.y
        msg.pose.pose.position.z = transform.transform.translation.z
        msg.pose.pose.orientation = transform.transform.rotation
        self.current_pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GoalPoseSelector()
    
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    executor.spin()
    
    node.destroy_node()
    rclpy.shutdown()