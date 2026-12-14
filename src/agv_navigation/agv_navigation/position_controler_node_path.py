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
from control_msgs.msg import MultiDOFStateStamped, SingleDOFState
import asyncio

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
        # PID internals for logging / tuning, recorded by agv_logging
        self.state_pub = self.create_publisher(MultiDOFStateStamped, '~/controller_state', 10)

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
        self.LD = 0.3
        self.current_index = 0
        self.pose_flag = 0

        #* Linear constants, al no tener aún una respuesta las obtuve por el significado fisico:
        kp_lin = 1.5#? 0.4 m/s por cada m
        ki_lin = 0.0001/10 #? 0.1 m/s por cada m cada segundo, quiero respuesta sobreamortiguada
        kd_lin = 0.0 #  ? No soy hombre derivada

        #* Angular constants, lo mismo que la anterior. The yaw error is now in
        #* rad; it used to be rad / pi, so the gains are divided by pi to keep
        #* exactly the same behaviour as before.
        kp_yaw = 1.5 / np.pi #? 0.4 rad/s por cada
        ki_yaw = 0.0001/10 / np.pi #? 0.1 rad/s por cada rad cada segundo
        kd_yaw = 0.0 #? No soy hombre derivada

        self.max_lin_speed = 0.28   # [m/s], norm of the map-frame velocity
        self.max_yaw_rate = 0.3    # [rad/s]
        self.strafe_gain = 1.2
        self.pos_tolerance = 0.04  # [m]
        self.yaw_tolerance = 0.04  # [rad], ~3 deg

        #! PID Controllers for position control
        self.PID_x = DPID(Kp=kp_lin, Ki=ki_lin, Kd=kd_lin, Ts=self.control_law_dt)
        self.PID_y = DPID(Kp=kp_lin, Ki=ki_lin, Kd=kd_lin, Ts=self.control_law_dt)
        self.PID_yaw = DPID(Kp=kp_yaw, Ki=ki_yaw, Kd=kd_yaw, Ts=self.control_law_dt,
                            Umax=self.max_yaw_rate, Umin=-self.max_yaw_rate)

        #! Heading targets: while travelling the robot keeps the heading it had
        #! when the path arrived; once at the end it turns to the goal heading,
        #! carried by the orientation of the path's last pose (set by gbfs_node
        #! from /goal_pose).
        self.travel_heading = None
        self.final_heading = 0.
        self.aligning = False
        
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
            self.aligning = False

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
        
        if self.travel_heading is None:
            self.travel_heading = self.current_orientation

        # ic("looped")
        x_error = self.goal_position.x - self.current_position[0][0]
        y_error = self.goal_position.y - self.current_position[1][0]

        ic(x_error,y_error)

        #! Heading: hold the start heading while travelling, goal heading once arrived
        yaw_ref = self.final_heading if self.aligning else self.travel_heading
        yaw_error = np.arctan2(np.sin(yaw_ref - self.current_orientation),
                               np.cos(yaw_ref - self.current_orientation))  # [rad], (-pi, pi]

        v_x = self.PID_x.get_value(x_error)
        v_y = self.PID_y.get_value(y_error)
        v_theta = self.PID_yaw.get_value(yaw_error)

        ic(v_x,v_y,v_theta)
        self.publish_state(x_error, y_error, yaw_ref, yaw_error, v_x, v_y, v_theta)

        #! Limit the speed as a vector, so the direction to the target is kept
        speed = np.hypot(v_x, v_y)
        if speed > self.max_lin_speed:
            v_x *= self.max_lin_speed / speed
            v_y *= self.max_lin_speed / speed

        #! map -> base_link: rotate by -yaw. Both components come from the
        #! map-frame values, so keep those until both are computed.
        c = np.cos(self.current_orientation)
        s = np.sin(self.current_orientation)
        v_body_x = c * v_x + s * v_y
        v_body_y = -s * v_x + c * v_y

        in_position = np.abs(x_error) <= self.pos_tolerance and np.abs(y_error) <= self.pos_tolerance
        at_path_end = len(self.waypoints) - 1 - self.current_index < 20

        msg = Twist()

        if not self.aligning:
            if not in_position:
                msg.linear.x = v_body_x
                msg.linear.y = v_body_y * self.strafe_gain
                msg.angular.z = v_theta
            elif at_path_end:
                #! Reached the end position: from now on, turn to the goal heading
                self.aligning = True
                self.goal_position = self.waypoints[-1].pose.position
                ic("IN POSITION, ALIGNING")
            #! else: lookahead target reached mid-path, wait for point_pursuit
            self.vel_cmd_pub.publish(msg)
            return

        #! Aligning: rotate to the goal heading, correcting position only if the
        #! robot drifted out of tolerance while turning
        if not in_position:
            msg.linear.x = v_body_x
            msg.linear.y = v_body_y * self.strafe_gain
        if np.abs(yaw_error) > self.yaw_tolerance:
            msg.angular.z = v_theta
        if np.abs(yaw_error) > self.yaw_tolerance or not in_position:
            self.vel_cmd_pub.publish(msg)
            return

        #! In position and heading: consider the path terminated
        self.vel_cmd_pub.publish(Twist())
        self.pose_controller_flag = None
        self.aligning = False

        msg = Bool()
        msg.data = False
        self.pose_flag_pub.publish(msg)

        self.i = 0
        self.current_index = 0
        ic(self.i, self.current_index)

        ic("GOT TO THE END")


    def publish_state(self, x_error, y_error, yaw_ref, yaw_error, u_x, u_y, u_yaw):

        msg = MultiDOFStateStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        n_waypoints = float(len(self.waypoints)) if self.waypoints is not None else 0.
        rows = (
            ('x', self.goal_position.x, self.current_position[0][0], x_error, u_x),
            ('y', self.goal_position.y, self.current_position[1][0], y_error, u_y),
            ('yaw', yaw_ref, self.current_orientation, yaw_error, u_yaw),
            ('path_index', n_waypoints, self.current_index, n_waypoints - self.current_index,
             1. if self.aligning else 0.),
        )
        for name, reference, feedback, error, output in rows:
            dof = SingleDOFState()
            dof.name = name
            dof.reference = float(reference)
            dof.feedback = float(feedback)
            dof.error = float(error)
            dof.output = float(output)
            dof.time_step = float(self.control_law_dt)
            msg.dof_states.append(dof)
        self.state_pub.publish(msg)

    def point_pursuit(self):
        #! While aligning the target is pinned to the last waypoint
        if self.aligning:
            return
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
                    # break

                if dist < self.LD:
                    if self.current_index < self.i:
                        self.current_index = self.i
                    
                    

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
        self.aligning = False

        if len(msg.poses) == 0:
            #! gbfs_node publishes an empty path when it found none: nothing to
            #! follow. Report the goal as finished so goal_pose_selector moves on
            #! to the next one instead of waiting forever.
            self.get_logger().warn("Received an empty path (no plan to that goal), skipping it")
            self.waypoints = None
            self.goal_position = None
            self.pose_controller_flag = None
            self.vel_cmd_pub.publish(Twist())
            done = Bool()
            done.data = False
            self.pose_flag_pub.publish(done)
            return

        self.waypoints = msg.poses
        self.pose_controller_flag = True

        #! Hold the current heading on the way, turn to the goal heading at the end
        self.travel_heading = self.current_orientation   # None -> taken on the first control cycle
        self.final_heading = quaternion_to_euler(msg.poses[-1].pose.orientation)[2]

        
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