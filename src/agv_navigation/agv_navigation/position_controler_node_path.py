import numpy as np
from icecream import ic
from agv_navigation.helper_functs.dpid import DPID

from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import tf_transformations

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Bool
import asyncio

import time

from rclpy.executors import MultiThreadedExecutor

# ic.disable()

class MovileMean:
    def __init__(self,initial_value : float):
        self.values = [initial_value]

        window_size = 2
        for ii in range(window_size - 1):
            self.values.append(0.)
        
    def get_value(self, value):
        self.values.insert(0,value)
        self.values.pop()
    
        return np.mean(self.values)     

def quaternion_to_euler(orientation):
    x = orientation.x
    y = orientation.y
    z = orientation.z
    w = orientation.w

    # Roll (x-axis rotation)
    sinr_cosp = 2 * (w * x + y * z)
    cosr_cosp = 1 - 2 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = np.sign(sinp) * np.pi / 2  # Use 90 degrees if out of range
    else:
        pitch = np.arcsin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2 * (w * z + x * y)
    cosy_cosp = 1 - 2 * (y * y + z * z)
    yaw = np.arctan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw

class PositionController(Node):
    def __init__(self):
        super().__init__('position_controller')

        self.path_subs = self.create_subscription(
            Path,
            '/path',
            self.path_callback,
            10)

        #! Publishers & Subs -------------------------------------------        
        # agv_forward_controller subscribes to an unstamped Twist here
        self.vel_cmd_pub = self.create_publisher(Twist, '/agv/cmd_vel', 10)
        self.pose_flag_pub = self.create_publisher(Bool, 'pose_controller_flag', 10)
        self.control_action_pose_pub = self.create_publisher(PoseStamped, 'control_vector',10)
        self.enable_sub = self.create_subscription(Bool,"/system_enable", self.enable_cb, 10)
        self.stop_sub = self.create_subscription(Bool, '/stop_signal', self.stop_cb, 10)

        #! Timers -----------------------------------------------
        self.control_law_dt = 0.1  # Control law execution time
        self.timer_control_law = self.create_timer(0.1, self.control_law)
        self.timer_point_pursuit = self.create_timer(0.3, self.point_pursuit)

        #! Odometry related variables
        self.enable_ = False
        self.enable_cycles_ = 0
        
        self.current_position = None
        self.current_orientation = None
        self.goal_position = None
        self.waypoints = None
        self.pose_controller_flag = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self.get_transform)

        # Lookahead
        self.i = 0
        self.LD = 0.2
        self.current_index = 0
        self.pose_flag = 0

        #* Linear constants, al no tener aún una respuesta las obtuve por el significado fisico:
        kp_lin = 0.9#? 0.4 m/s por cada m
        ki_lin = 0.0001/10 #? 0.1 m/s por cada m cada segundo, quiero respuesta sobreamortiguada
        kd_lin = 0.0 #  ? No soy hombre derivada

        #* Angular constants, lo mismo que la anterior
        kp_yaw = 1.0 #? 0.4 rad/s por cada
        ki_yaw = 0.0001/10 #? 0.1 rad/s por cada rad cada segundo
        kd_yaw = 0.0 #? No soy hombre derivada

        #! PID Controllers for position control
        self.PID_x = DPID(Kp=kp_lin, Ki=ki_lin, Kd=kd_lin, Ts=self.control_law_dt, Umax=0.2,Umin=-0.2)
        self.PID_y = DPID(Kp=kp_lin, Ki=ki_lin, Kd=kd_lin, Ts=self.control_law_dt, Umax=0.2,Umin=-0.2)
        self.PID_yaw = DPID(Kp=kp_yaw, Ki=ki_yaw, Kd=kd_yaw, Ts=self.control_law_dt, Umax=0.3,Umin=-0.3)
        
        #! Comment for later
        self.enable_ = True
        # self.x_action_mean = MovileMean(0.)
        # self.y_action_mean = MovileMean(0.)
        # self.angle_action_mean = MovileMean(0.)
        

    def stop_cb(self, msg : Bool):
        if msg.data == True:
            self.current_position = None
            self.current_orientation = None
            self.goal_position = None
            self.waypoints = None

    def enable_cb(self, msg : Bool):
        self.enable_ = msg.data
        ic(self.enable_)
        if self.enable_ == False:
            self.enable_cycles_ += 1
            # self.PID_x.flush()
            # self.PID_y.flush()
            # self.PID_yaw.flush()

    def get_transform(self):
        try:
            # ic("tried")
            transform = self.tf_buffer.lookup_transform(
                target_frame='map',
                source_frame='base_link',
                time=Time()  
            )

            t = transform.transform.translation
            r = transform.transform.rotation

            quat = [r.x, r.y, r.z, r.w]

            _, _, self.current_orientation = tf_transformations.euler_from_quaternion(quat)

            self.current_position = np.array([[t.x],
                                                [t.y]])

        except Exception as e:
            pass
            # self.get_logger().warn(f"Transform not available: {e}")

    def control_law(self):
        # ic(self.current_position, self.current_orientation, self.goal_position)
        
        if self.current_position is None or self.current_orientation is None or self.goal_position is None or self.enable_ is False or self.pose_controller_flag is None:
            msg = Twist()
            
            if self.enable_cycles_ == 0:
                return
            
            msg.linear.x = 0.
            msg.linear.y = 0.
            msg.angular.z = 0.    
            self.vel_cmd_pub.publish(msg)
            return
        
        # ic("looped")
        x_error = self.goal_position.x - self.current_position[0][0]
        y_error = self.goal_position.y - self.current_position[1][0]
        
        ic(x_error,y_error)

        goal_vec_orientation = [np.sin(self.goal_orientation), np.cos(self.goal_orientation)]
        current_vec_orientation = [np.sin(self.current_orientation), np.cos(self.current_orientation)]

        theta_error_arc = np.arccos(goal_vec_orientation[0]*current_vec_orientation[0] + goal_vec_orientation[1]*current_vec_orientation[1])/np.pi
        theta_error_sign = np.sign(np.cos(self.current_orientation)*goal_vec_orientation[0] - np.sin(self.current_orientation)*goal_vec_orientation[1])

        # theta_error = self.goal_orientation - self.current_orientation

        theta_error_arc = theta_error_arc * theta_error_sign

        # ic(theta_error_arc, self.goal_orientation, self.current_orientation)

        
        

        v_x = self.PID_x.get_value(x_error)
        v_y = self.PID_y.get_value(y_error)
        v_theta = self.PID_yaw.get_value(theta_error_arc)
        
        ic(v_x,v_y,v_theta)
    
        v_x = np.cos(-self.current_orientation)*v_x - np.sin(-self.current_orientation)*v_y
        v_y = np.sin(-self.current_orientation)*v_x + np.cos(-self.current_orientation)*v_y
        # Compute control outputs

        # Create and publish Twist message
        msg = Twist()
        
        # v_x = self.x_action_mean.get_value(v_x)
        # v_y = self.y_action_mean.get_value(v_y)
        # v_theta = self.angle_action_mean.get_value(v_theta)
        
        
        
        msg.linear.x = v_x
        msg.linear.y = v_y
        msg.angular.z = v_theta
        if (np.abs(x_error) > 0.08 or np.abs(y_error) > 0.08):
            self.vel_cmd_pub.publish(msg)
        else:

            msg.linear.x = 0.
            msg.linear.y = 0.
            msg.angular.z = 0.    
            self.vel_cmd_pub.publish(msg)
              

            if self.pose_controller_flag is not None and len(self.waypoints) - 1 - self.current_index < 20: # In the begining this shludn't fail
                self.pose_controller_flag = None
          
                initial_time_ = time.time()
                
                #! Consider the path terminated
                
                msg = Bool()
                msg.data = False
                self.pose_flag_pub.publish(msg)

                self.i = 0
                self.current_index = 0
                ic(self.i, self.current_index)
        
                ic("GOT TO THE END")



            # self.current_position = None
            # self.current_orientation = None
            # self.goal_position = None
            # self.waypoints = None 
                        
            # self.PID_x.flush() #* Kill controllers
            # self.PID_y.flush()
            # self.PID_yaw.flush()


    def point_pursuit(self):
        if self.current_position is not None and self.current_orientation is not None and self.waypoints is not None and self.enable_ is True and self.pose_controller_flag is not None:
            goal = None
            self.i = 0
            for point in self.waypoints:    
                dx = point.pose.position.x - self.current_position[0][0]
                dy = point.pose.position.y - self.current_position[1][0]
                dist = np.sqrt(dx**2 + dy**2)
                self.i += 1.

                if dist >= self.LD and dist <= self.LD + 0.4 and self.i > self.current_index:
                    self.goal_position = point.pose.position
                    goal = point.pose.position
                    self.goal_orientation = 0.
                    # break

                if dist < self.LD:
                    if self.current_index < self.i:
                        self.current_index = self.i
                    
                    


            # if self.current_index == len(self.waypoints):
            #     return
            #     self.waypoints = None
            #     self.current_index = 0
            #     # ic("GOT TO THE END")
                                
            #     msg = Twist() #* Stop the vehicle
            #     msg.header.frame_id = 'base_link'
            #     msg.header.stamp = self.get_clock().now().to_msg()
            #     msg.linear.x = 0.
            #     msg.linear.y = 0.x|x
            #     msg.angular.z = 0.    
            #     self.vel_cmd_pub.publish(msg)
            #     # self.current_position = None
            #     # self.current_orientation = None
            #     # self.goal_position = None
            #     # self.waypoints = None 
                
            #     msg = Bool()
            #     msg.data = False
            #     self.pose_flag_pub.publish(msg)
                
            #     self.PID_x.flush() #* Kill controllers
            #     self.PID_y.flush()
            #     self.PID_yaw.flush()
            #     i = 0
                # asyncio.sleep(1.)
                # self.goal_position = None


            if goal is None:
                self.get_logger().info("No goal found within lookahead distance, default to the next pose")
                ic("No goal found within lookahead distance.")
                ic(self.i)
                
                #! This shouldn't be a problem
                # msg = Twist() #* Stop the vehicle
                # msg.header.frame_id = 'base_link'
                # msg.header.stamp = self.get_clock().now().to_msg()
                
                
                # msg.linear.x = 0.
                # msg.linear.y = 0.
                # msg.angular.z = 0.    
                # self.vel_cmd_pub.publish(msg)
                
                # #! This shouldn't be a problem
                # msg = Bool()
                # msg.data = False
                # self.pose_flag_pub.publish(msg)
                
                # self.current_position = None
                # self.current_orientation = None
                # self.goal_position = None
                # self.waypoints = None   
                
                # #! This shouldn't be a problem
                # self.PID_x.flush() #* Kill controllers
                # self.PID_y.flush()
                # self.PID_yaw.flush()
                # self.current_index = 0
                # i = 0
                return
            

    def path_callback(self, msg):
        ic("recieved path")
        self.i = 0
        self.current_index = 0
        self.waypoints = msg.poses
        self.pose_controller_flag = True

        
def main(args=None):
    rclpy.init(args=args)
    position = PositionController()
    
    rclpy.spin(position)
    # executor = MultiThreadedExecutor(num_threads=3)
    # executor.add_node(position)
    # executor.spin()
    position.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()