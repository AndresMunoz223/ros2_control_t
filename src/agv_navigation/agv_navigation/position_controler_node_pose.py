import numpy as np
from icecream import ic
from agv_navigation.helper_functs.dpid import DPID
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
import tf_transformations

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

        #! Subscribers-----------------------------------------
        self.goal_pose_subscriber = self.create_subscription(
            PoseStamped,
            'goal_pose',
            self.goal_pose_callback,
            10)

        #! Publishers -------------------------------------------        
        self.vel_cmd_pub = self.create_publisher(Twist, '/agv/cmd_vel', 10)
        self.control_action_pose_pub = self.create_publisher(PoseStamped, 'control_vector',10)



        #! Timers -----------------------------------------------
        self.control_law_dt = 0.15  # Control law execution time
        self.timer_control_law = self.create_timer(0.1, self.control_law)

        #! Odometry related variables
        self.current_position = None
        self.current_orientation = None
        self.goal_position = None

        #* Linear constants, al no tener aún una respuesta las obtuve por el significado fisico:
        kp_lin = 0.5#? 0.4 m/s por cada m
        ki_lin = 0.0001/10 #? 0.1 m/s por cada m cada segundo, quiero respuesta sobreamortiguada
        kd_lin = 0.0 #  ? No soy hombre derivada

        #* Angular constants, lo mismo que la anterior
        kp_yaw = 0.01 #? 0.4 rad/s por cada
        ki_yaw = 0.0001/10 #? 0.1 rad/s por cada rad cada segundo
        kd_yaw = 0.0 #? No soy hombre derivada

        #! Listerning for transforms
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self.get_transform)
        self.current_pose_map_b = None

        #! PID Controllers for position control
        self.PID_x = DPID(Kp=kp_lin, Ki=ki_lin, Kd=kd_lin, Ts=self.control_law_dt, Umax=1.,Umin=-1.)
        self.PID_y = DPID(Kp=kp_lin, Ki=ki_lin, Kd=kd_lin, Ts=self.control_law_dt, Umax=1.,Umin=-1.)
        self.PID_yaw = DPID(Kp=kp_yaw, Ki=ki_yaw, Kd=kd_yaw, Ts=self.control_law_dt, Umax=0.1,Umin=-0.1)


    def get_transform(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                target_frame='map',
                source_frame='base_link',
                time=Time()  
            )

            t = transform.transform.translation
            r = transform.transform.rotation

            quat = [r.x, r.y, r.z, r.w]

            _, _, self.current_orientation = tf_transformations.euler_from_quaternion(quat)

            self.current_pose_map_b = np.array([[t.x],
                                                [t.y]])

        except Exception as e:
            self.get_logger().warn(f"Transform not available: {e}")


    def control_law(self):
        # ic("Tried")
        if  self.current_orientation is not None and self.goal_position is not None and self.current_pose_map_b is not None:
            x_error = self.goal_position.x - self.current_pose_map_b[0][0]
            y_error = self.goal_position.y - self.current_pose_map_b[1][0]

            goal_vec_orientation = [np.sin(self.goal_orientation), np.cos(self.goal_orientation)]
            current_vec_orientation = [np.sin(self.current_orientation), np.cos(self.current_orientation)]

            theta_error_arc = np.arccos(goal_vec_orientation[0]*current_vec_orientation[0] + goal_vec_orientation[1]*current_vec_orientation[1])/np.pi
            theta_error_sign = np.sign(np.cos(self.current_orientation)*goal_vec_orientation[0] - np.sin(self.current_orientation)*goal_vec_orientation[1])

            # theta_error = self.goal_orientation - self.current_orientation

            theta_error_arc = theta_error_arc * theta_error_sign

            ic(theta_error_arc, self.goal_orientation, self.current_orientation)

            v_x = self.PID_x.get_value(x_error)
            v_y = self.PID_y.get_value(y_error)
            v_theta = self.PID_yaw.get_value(theta_error_arc)
        
            v_x = np.cos(-self.current_orientation)*v_x - np.sin(-self.current_orientation)*v_y
            v_y = np.sin(-self.current_orientation)*v_x + np.cos(-self.current_orientation)*v_y
            # Compute control outputs

            # Create and publish Twist message
            twist = Twist()
            twist.linear.x = v_x
            twist.linear.y = v_y
            twist.angular.z = v_theta*0.

            if (np.abs(x_error) > 0.05 or np.abs(y_error) > 0.05 or np.abs(theta_error_arc) > 0.1):
                self.vel_cmd_pub.publish(twist)
            else:
                self.goal_position = None


    def goal_pose_callback(self, msg):
        self.goal_position = msg.pose.position
        self.goal_orientation = quaternion_to_euler(msg.pose.orientation)[2]
        ic("Goal position: ", self.goal_position.x, self.goal_position.y)
        ic("Goal orientation (yaw): ", self.goal_orientation)


        
def main(args=None):
    rclpy.init(args=args)
    position = PositionController()
    rclpy.spin(position)
    position.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()