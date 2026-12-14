#ifndef AGV_FORWARD_CONTROLLER
#define AGV_FORWARD_CONTROLLER


// C related includes
#include <array>
#include <cmath>
#include <memory>
#include <chrono>
#include <cstdint>
#include <atomic>
#include <string>
#include <vector>

// All ros2-related stuff, mas que nada utils
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "control_msgs/msg/multi_dof_state_stamped.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "rclcpp/create_timer.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "realtime_tools/realtime_publisher.hpp"

//ros2 control relacionado
#include "controller_interface/controller_interface.hpp"


//Math utils
#include "eigen3/Eigen/Dense"
#include "eigen3/Eigen/Geometry"

// Just for making our lifes easier
using Twist = geometry_msgs::msg::Twist;
using Odometry = nav_msgs::msg::Odometry;
using TfMessage = tf2_msgs::msg::TFMessage;
using ControllerState = control_msgs::msg::MultiDOFStateStamped;

//! Creating a namespace for the controller :p
namespace agv_forward_controller{

    //! Body-frame velocity command, kept as one struct so the realtime loop
    //! always reads a consistent triplet instead of three racing members.
    struct TwistCommand{
        double u = 0.;      // linear.x  [m/s]
        double v = 0.;      // linear.y  [m/s]
        double yaw = 0.;    // angular.z [rad/s]
        uint64_t stamp_ms = 0;
    };

    class AgvForwardController : public controller_interface::ControllerInterface{

        public:

            AgvForwardController();

            controller_interface::CallbackReturn
            on_init() override;

            controller_interface::CallbackReturn
            on_configure(const rclcpp_lifecycle::State & previous_state) override;

            controller_interface::CallbackReturn
            on_activate(const rclcpp_lifecycle::State & previous_state) override;

            controller_interface::return_type
            update(const rclcpp::Time & time, const rclcpp::Duration & period) override;

            controller_interface::InterfaceConfiguration
            command_interface_configuration() const override;
            
            controller_interface::InterfaceConfiguration
            state_interface_configuration() const override;



        protected:

            //! Builds both kinematic maps out of the chassis parameters.
            void build_kinematic_maps();

            //! Integrates the measured wheel velocities into the odom pose and
            //! publishes /odom plus the odom -> base_link transform.
            void update_odometry(const rclcpp::Time & time, const rclcpp::Duration & period);

            //! Runs each wheel velocity through its own breakaway dead band
            //! (theta = motor_dead_time_) and first order lag (tau =
            //! motor_tau_accel_ or motor_tau_decel_), and returns the result.
            const Eigen::Matrix<double, 4, 1> &
            filter_wheel_velocities(const Eigen::Matrix<double, 4, 1> & wheel_vel_in, double dt);

            //! Publishes ~/controller_state for logging and model identification.
            //! One entry per wheel (named after the joint) and one per body axis
            //! (body_vx, body_vy, body_wz), all in rad/s or m/s:
            //!   reference     commanded speed, after the command watchdog
            //!   feedback      measured speed (body axes: measured wheels through the kinematics)
            //!   feedback_dot  measured wheel acceleration, finite difference (body axes: 0)
            //!   error         reference - feedback
            //!   output        motor model (dead band + lag) prediction from the
            //!                 reference; the odometry integrates it only in open loop
            //!   time_step     controller period [s]
            void publish_state(const rclcpp::Time & time, const rclcpp::Duration & period);

            std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
            std::vector<std::string> joint_names_;
            std::string interface_name_;
            rclcpp::Subscription<Twist>::SharedPtr twist_subs_;

            rclcpp::Publisher<Odometry>::SharedPtr odom_pub_;
            std::unique_ptr<realtime_tools::RealtimePublisher<Odometry>> rt_odom_pub_;

            rclcpp::Publisher<ControllerState>::SharedPtr state_pub_;
            std::unique_ptr<realtime_tools::RealtimePublisher<ControllerState>> rt_state_pub_;

            //! Chassis geometry. Defaults match agv_mecanum_hwi.xacro.urdf:
            //! wheel joints at x = +-0.285 m, y = +-0.34 m, wheel radius 0.1 m.
            double chassis_lx_ = 0.285;       // half the wheelbase (front <-> rear) [m]
            double chassis_ly_ = 0.34;        // half the track width (left <-> right) [m]
            double wheel_radius_ = 0.1;       // [m]

            //! Frames and odometry behaviour
            std::string odom_frame_id_ = "odom";
            std::string base_frame_id_ = "base_link";
            bool publish_odom_ = true;
            bool publish_odom_tf_ = true;
            bool open_loop_ = false;
            double cmd_timeout_ms_ = 700.;

            //! Motor model: first order lag run on each commanded wheel speed.
            //! Open loop odometry integrates its output; in closed loop the
            //! odometry uses the measured speeds and the model is only a
            //! prediction in ~/controller_state. Time constants in seconds, one
            //! per direction: the motors spool up slower than they coast down,
            //! so the lag is asymmetric. Picked per wheel and per cycle on
            //! whether that wheel's input is moving away from or towards zero.
            //! Set a constant to 0 to pass the wheel velocity straight through
            //! in that direction.
            double motor_tau_accel_ = 0.45;   // |w| rising, speeding up  [s]
            double motor_tau_decel_ = 0.2;    // |w| falling, stopping    [s]

            //! Breakaway dead band ahead of the lag: a wheel standing still does
            //! not move for theta seconds after it is first asked to, and only
            //! then starts ramping up with motor_tau_accel_. This is stiction,
            //! not a transport delay, so it costs nothing once the wheel is
            //! already turning. Seconds; set to 0 to start ramping at once.
            double motor_dead_time_ = 0.5;

            //! Below this wheel speed the wheel counts as standing still, which
            //! is what arms the dead band. Wide enough to swallow the noise on
            //! the measured velocity of a stopped wheel. [rad/s]
            double wheel_at_rest_tol_ = 0.05;

            Eigen::Matrix<double, 4, 3> world_vel_to_wheel_vel_map;
            Eigen::Matrix<double, 3, 4> wheel_vel_to_world_vel_map;
            Eigen::Matrix<double, 3, 1> world_vel_vector;
            Eigen::Matrix<double, 4, 1> wheel_vel_vector;
            Eigen::Matrix<double, 4, 1> wheel_vel_measured;

            //! Output of the per-motor first order filter, one state per wheel
            Eigen::Matrix<double, 4, 1> wheel_vel_filtered;

            //! Measured wheel speed one cycle back, for the acceleration in ~/controller_state
            Eigen::Matrix<double, 4, 1> wheel_vel_measured_prev;
            bool have_prev_measurement_ = false;

            //! How long each wheel has been asked to move while still standing
            //! still. Counts up to motor_dead_time_, then the wheel breaks away;
            //! re-armed once the command for that wheel returns to zero.
            std::array<double, 4> dead_time_elapsed_{{0., 0., 0., 0.}};

            realtime_tools::RealtimeBuffer<TwistCommand> cmd_buffer_;

            //! Integrated odometry state, in the odom frame
            double odom_x_ = 0.;
            double odom_y_ = 0.;
            double odom_yaw_ = 0.;

            std::chrono::steady_clock::time_point now;
            uint64_t now_ms;

    };

}

#endif
