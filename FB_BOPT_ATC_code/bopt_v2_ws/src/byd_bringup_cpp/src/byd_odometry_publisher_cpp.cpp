#include <cmath>
#include <chrono>
#include <string>
#include <vector>
#include <iostream>
#include <cstring>
#include <unistd.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"


double map_range(double value, double old_min, double old_max, double new_min, double new_max) {
    return (value - old_min) * (new_max - new_min) / (old_max - old_min) + new_min;
}


using namespace std::chrono_literals;

/* This example creates a subclass of Node and uses std::bind() to register a
* member function as a callback from the timer. */

class BydOdometryPublisher : public rclcpp::Node
{
  public:
    BydOdometryPublisher() : Node("byd_odometry_publisher"), count_(0)
    {
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
        qos.best_effort();
        // Set up publisher
        odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("byd_cpp_odometry", qos);
        wv_publisher = this->create_publisher<std_msgs::msg::Float64>("wheel_velocity", 10);

        // Set up timer
        timer_ = this->create_wall_timer(std::chrono::milliseconds(25), std::bind(&BydOdometryPublisher::timer_callback, this));

    }


  private:
    // Set initial odometry values
        double x = 0.0;
        double y = 0.0;
        double theta = 0.0;
        rclcpp::Time last_time_ = this->now();
        double last_distance_reading = 0.0;
        double drive_wheel_to_load_wheel = 1.36;
        double steering_angle = 0;
        double dx = 0;
        double current_distance;
        double linear_vel;
        double angular_vel;
        double wheel_velocity;
        bool can_setup_flag = false;
        int s, nbytes;
        struct sockaddr_can addr;
        struct ifreq ifr;
        struct can_frame frame;
        struct can_filter rfilter[1];
        // Add a member variable for previous raw distance
        uint16_t last_raw_distance = 0;  
        bool first_reading = true;

        
         
    void timer_callback()
    {
        if (can_setup_flag == false){

        // Open socket for CAN communication
        s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        strcpy(ifr.ifr_name, "can1");
        ioctl(s, SIOCGIFINDEX, &ifr);
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        bind(s, (struct sockaddr *)&addr, sizeof(addr));

        // Set up filter to read messages only from a particular ID (0x220)
        rfilter[0].can_id = 0x220;
        rfilter[0].can_mask = CAN_SFF_MASK;
        setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));
        can_setup_flag = true;
        }
        
        //Read steer and distance from CAN
        nbytes = read(s, &frame, sizeof(frame));

        if (nbytes > 0){

            // Combine data bytes 0 and 1 into a single number
            uint16_t distance_fine_pdo = static_cast<uint16_t>((frame.data[1] << 8) | frame.data[0]);

            std::cout << "distance_fine_pdo data: " << distance_fine_pdo << std::endl;

            uint16_t steer_angle_pdo = static_cast<uint16_t>((frame.data[7] << 8) | frame.data[6]);

            // std::cout << "steer_angle_pdo data: " << steer_angle_pdo << std::endl;

            // Convert the combined data to decimal and store it in a variable
            uint16_t distance_fine_pdo_dec = distance_fine_pdo;
            uint16_t steer_angle_pdo_dec = steer_angle_pdo;

            if (steer_angle_pdo_dec < 17000) {
            steering_angle = map_range(steer_angle_pdo_dec, 0, 16383, 0, 90);
            } else if (steer_angle_pdo_dec > 45000) {
            steering_angle = map_range(steer_angle_pdo_dec, 49152, 65535, -90, 0);
            }

            // if (distance_fine_pdo_dec < 32767) {
            // current_distance = distance_fine_pdo_dec / 100.0;
            // } else {
            // current_distance = (distance_fine_pdo_dec - 65535) / 100.0;
            // }

            steering_angle = steering_angle * 0.0174533; //    double radians = degrees * (M_PI / 180.0);

            // If this is the first reading, initialize our previous raw value
            if (first_reading) {
                last_raw_distance = distance_fine_pdo;
                // Also initialize current_distance if needed
                current_distance = static_cast<double>(distance_fine_pdo) / 100.0;
                first_reading = false;
            }
            
            // Compute the raw difference
            int delta_raw = static_cast<int>(distance_fine_pdo) - static_cast<int>(last_raw_distance);
            // If the absolute difference is too large, correct for wrap-around
            const int threshold = 32768;  // half of 65536
            if (delta_raw > threshold) {
                delta_raw -= 65536;
            } else if (delta_raw < -threshold) {
                delta_raw += 65536;
            }
            
            // Convert raw difference to distance change (assuming sensor gives centimeters)
            double delta_distance = static_cast<double>(delta_raw) / 100.0;
            // Update current distance by integrating the incremental change
            current_distance += delta_distance;

            // Save current raw distance for next iteration
            last_raw_distance = distance_fine_pdo;


            // std::cout << "steer_angle_pdo data: " << steering_angle << std::endl;
            dx = current_distance - last_distance_reading;
            // Calculate time since last measurement
            rclcpp::Time current_time = this->now();
            double dt = (current_time - last_time_).seconds();
            // RCLCPP_INFO(node->get_logger(), "The current dt is ", dt);

            wheel_velocity = dx/dt;
            // Publish the wheel_velocity
            auto message = std_msgs::msg::Float64();
            message.data = wheel_velocity;
            wv_publisher->publish(message); // Updated variable name
            linear_vel = wheel_velocity * std::cos(steering_angle);
            angular_vel = (wheel_velocity * std::sin(steering_angle))/drive_wheel_to_load_wheel;
            theta += angular_vel * dt ;

            x += linear_vel * dt * std::cos(theta);
            y += linear_vel * dt * std::sin(theta);

            // Create odometry message
            auto odometry_msg = std::make_shared<nav_msgs::msg::Odometry>();
            odometry_msg->header.stamp = current_time;
            odometry_msg->header.frame_id = "odom";
            odometry_msg->child_frame_id = "load_wheel_base_link";
            odometry_msg->pose.pose.position.x = x;
            odometry_msg->pose.pose.position.y = y;
            odometry_msg->pose.pose.position.z = 0.0;
            odometry_msg->pose.pose.orientation.x = 0.0;
            odometry_msg->pose.pose.orientation.y = 0.0;
            odometry_msg->pose.pose.orientation.z = std::sin(theta / 2.0);
            odometry_msg->pose.pose.orientation.w = std::cos(theta / 2.0);
            odometry_msg->twist.twist.linear.x = linear_vel;
            odometry_msg->twist.twist.angular.z = angular_vel;
            // Add covariance to pose
            for (int i = 0; i < 6; ++i) {
                odometry_msg->pose.covariance[i*6+i] = 0.01;
            }

            // Add covariance to twist
            for (int i = 0; i < 6; ++i) {
                odometry_msg->twist.covariance[i*6+i] = 0.01;
            }
            
            // Publish odometry message
            odometry_publisher_->publish(*odometry_msg);
            // Save current time for next measurement
            last_time_ = current_time;
            last_distance_reading = current_distance;
        }
    }
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wv_publisher;
    size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<BydOdometryPublisher>());
  rclcpp::shutdown();
  return 0;
}

// #include <cmath>
// #include <chrono>
// #include <string>
// #include <vector>
// #include <iostream>
// #include <cstring>
// #include <unistd.h>
// #include <net/if.h>
// #include <sys/ioctl.h>
// #include <sys/socket.h>
// #include <fcntl.h>                // For non-blocking I/O
// #include <linux/can.h>
// #include <linux/can/raw.h>

// #include "rclcpp/rclcpp.hpp"
// #include "std_msgs/msg/string.hpp"
// #include "std_msgs/msg/float64_multi_array.hpp"
// #include "std_msgs/msg/float64.hpp"
// #include "std_msgs/msg/int32_multi_array.hpp"

// #include "nav_msgs/msg/odometry.hpp"
// #include "geometry_msgs/msg/transform_stamped.hpp"
// #include "geometry_msgs/msg/point.hpp"
// #include "geometry_msgs/msg/quaternion.hpp"
// #include "geometry_msgs/msg/twist.hpp"
// #include "tf2_ros/transform_broadcaster.h"
// #include "geometry_msgs/msg/pose_stamped.hpp"


// double map_range(double value, double old_min, double old_max, double new_min, double new_max) {
//     return (value - old_min) * (new_max - new_min) / (old_max - old_min) + new_min;
// }

// using namespace std::chrono_literals;

// class BydOdometryPublisher : public rclcpp::Node
// {
// public:
//     BydOdometryPublisher() : Node("byd_odometry_publisher"), count_(0)
//     {
//         auto qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
//         qos.best_effort();

//         odometry_publisher_ = this->create_publisher<nav_msgs::msg::Odometry>("byd_cpp_odometry", qos);
//         wv_publisher_ = this->create_publisher<std_msgs::msg::Float64>("wheel_velocity", 10);

//         // Timer at 50ms (20 Hz)
//         timer_ = this->create_wall_timer(
//             std::chrono::milliseconds(25), 
//             std::bind(&BydOdometryPublisher::timer_callback, this)
//         );

//         // Initialize last valid message time
//         last_valid_msg_time_ = this->now();
//         RCLCPP_INFO(this->get_logger(), "BydOdometryPublisher node started.");
//     }

// private:
//     // Odometry and geometry
//     double x_ = 0.0;
//     double y_ = 0.0;
//     double theta_ = 0.0;

//     // For time/distance calculations
//     rclcpp::Time last_time_ = this->now();
//     double last_distance_ = 0.0;
//     double drive_wheel_to_load_wheel_ = 1.36;
//     double steering_angle_ = 0.0;
//     double current_distance_ = 0.0;
//     bool can_setup_flag_ = false;

//     // Socket handles
//     int s_, nbytes_;
//     struct sockaddr_can addr_;
//     struct ifreq ifr_;
//     struct can_frame frame_;
//     struct can_filter rfilter_[1];

//     // Keep track of raw distance to detect wrap and compute delta
//     uint16_t last_raw_distance_ = 0;
//     bool first_reading_ = true;

//     // E-Stop related
//     rclcpp::Time last_valid_msg_time_;
//     bool estop_active_ = false; 
//     const double estop_timeout_sec_ = 3.0;  // 3-second timeout
//     double distance_offset_ = 0.0;          // offset for distance if device resets to 0

//     // ROS publishers and timer
//     rclcpp::TimerBase::SharedPtr timer_;
//     rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_publisher_;
//     rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wv_publisher_;
//     size_t count_;

//     void timer_callback()
//     {
//         // 1) Setup CAN socket if not already done.
//         if (!can_setup_flag_) {
//             s_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
//             strcpy(ifr_.ifr_name, "can1");
//             ioctl(s_, SIOCGIFINDEX, &ifr_);
//             addr_.can_family = AF_CAN;
//             addr_.can_ifindex = ifr_.ifr_ifindex;
//             bind(s_, (struct sockaddr *)&addr_, sizeof(addr_));
            
//             // Set socket to non-blocking mode.
//             int flags = fcntl(s_, F_GETFL, 0);
//             fcntl(s_, F_SETFL, flags | O_NONBLOCK);
            
//             rfilter_[0].can_id = 0x220;
//             rfilter_[0].can_mask = CAN_SFF_MASK;
//             setsockopt(s_, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter_, sizeof(rfilter_));
//             can_setup_flag_ = true;
//             RCLCPP_INFO(this->get_logger(), "CAN socket initialized on interface can1 in non-blocking mode.");
//         }

//         rclcpp::Time current_time = this->now();
//         double time_since_last_msg = (current_time - last_valid_msg_time_).seconds();
//         RCLCPP_DEBUG(this->get_logger(), "Time since last valid CAN message: %.2f seconds", time_since_last_msg);

//         // 2) Check if 3 seconds have elapsed since last valid CAN msg.
//         if (time_since_last_msg > estop_timeout_sec_) {
//             if (!estop_active_) {
//                 RCLCPP_WARN(this->get_logger(), "No CAN message received for %.2f seconds. Engaging E-Stop.", time_since_last_msg);
//             }
//             estop_active_ = true;
//             // Do not process/publish odometry when E-Stop is active.
//         }

//         // 3) Attempt to read from CAN.
//         nbytes_ = read(s_, &frame_, sizeof(frame_));
//         if (nbytes_ > 0) {
//             RCLCPP_DEBUG(this->get_logger(), "Received CAN frame with %d bytes.", nbytes_);
//             // Update the time of the last valid message.
//             last_valid_msg_time_ = current_time;

//             // If coming out of E-Stop, adjust offset.
//             if (estop_active_) {
//                 uint16_t new_raw_distance = static_cast<uint16_t>((frame_.data[1] << 8) | frame_.data[0]);
//                 distance_offset_ = (last_distance_) - (static_cast<double>(new_raw_distance) / 100.0);
//                 RCLCPP_INFO(this->get_logger(), "E-Stop released. Adjusting distance offset to %.2f", distance_offset_);
//                 estop_active_ = false;
//                 first_reading_ = true;
//             }

//             // Process and publish odometry if not in E-Stop.
//             if (!estop_active_) {
//                 parse_and_publish_odometry(current_time);
//             }
//         }
//         else {
//             RCLCPP_DEBUG(this->get_logger(), "No CAN frame received in this cycle.");
//         }
//     }

//     void parse_and_publish_odometry(const rclcpp::Time& current_time)
//     {
//         // Extract distance and steering angle from the CAN frame.
//         uint16_t distance_fine_pdo = static_cast<uint16_t>((frame_.data[1] << 8) | frame_.data[0]);
//         uint16_t steer_angle_pdo = static_cast<uint16_t>((frame_.data[7] << 8) | frame_.data[6]);
//         RCLCPP_DEBUG(this->get_logger(), "Raw CAN data - Distance: %u, Steer: %u", distance_fine_pdo, steer_angle_pdo);

//         // Convert steering angle.
//         double temp_steer_degs = 0.0;
//         if (steer_angle_pdo < 17000) {
//             temp_steer_degs = map_range(steer_angle_pdo, 0, 16383, 0, 90);
//         } else if (steer_angle_pdo > 45000) {
//             temp_steer_degs = map_range(steer_angle_pdo, 49152, 65535, -90, 0);
//         }
//         steering_angle_ = temp_steer_degs * (M_PI / 180.0); // convert degrees to radians

//         // For the first reading since startup or after an E-Stop.
//         if (first_reading_) {
//             last_raw_distance_ = distance_fine_pdo;
//             current_distance_ = (static_cast<double>(distance_fine_pdo) / 100.0) + distance_offset_;
//             first_reading_ = false;
//             last_time_ = current_time;
//             RCLCPP_INFO(this->get_logger(), "First reading: current_distance set to %.2f", current_distance_);
//             publish_odometry(0.0, 0.0); // publish with zero velocity initially
//             return;
//         }

//         // Compute difference while handling wrap-around.
//         int delta_raw = static_cast<int>(distance_fine_pdo) - static_cast<int>(last_raw_distance_);
//         const int threshold = 32768;  // half of 65536
//         if (delta_raw > threshold) {
//             delta_raw -= 65536;
//         } else if (delta_raw < -threshold) {
//             delta_raw += 65536;
//         }
//         double delta_distance = static_cast<double>(delta_raw) / 100.0;
//         current_distance_ += delta_distance;
//         RCLCPP_DEBUG(this->get_logger(), "Delta distance: %.2f, current_distance: %.2f", delta_distance, current_distance_);

//         // Update last raw distance.
//         last_raw_distance_ = distance_fine_pdo;

//         // Calculate time delta.
//         double dt = (current_time - last_time_).seconds();
//         double wheel_velocity = delta_distance / dt;
//         RCLCPP_DEBUG(this->get_logger(), "dt: %.3f sec, wheel_velocity: %.2f", dt, wheel_velocity);

//         // Publish wheel velocity.
//         auto wheel_vel_msg = std_msgs::msg::Float64();
//         wheel_vel_msg.data = wheel_velocity;
//         wv_publisher_->publish(wheel_vel_msg);

//         // Calculate odometry using an Ackermann-like model.
//         double linear_vel = wheel_velocity * std::cos(steering_angle_);
//         double angular_vel = (wheel_velocity * std::sin(steering_angle_)) / drive_wheel_to_load_wheel_;
//         theta_ += angular_vel * dt;
//         x_ += linear_vel * dt * std::cos(theta_);
//         y_ += linear_vel * dt * std::sin(theta_);
//         RCLCPP_DEBUG(this->get_logger(), "Updated pose: (%.2f, %.2f, %.2f)", x_, y_, theta_);

//         // Publish odometry.
//         publish_odometry(linear_vel, angular_vel);

//         // Update for next iteration.
//         last_time_ = current_time;
//         last_distance_ = current_distance_;
//     }

//     void publish_odometry(double linear_vel, double angular_vel)
//     {
//         auto odometry_msg = std::make_shared<nav_msgs::msg::Odometry>();
//         odometry_msg->header.stamp = this->now();
//         odometry_msg->header.frame_id = "odom";
//         odometry_msg->child_frame_id = "load_wheel_base_link";

//         odometry_msg->pose.pose.position.x = x_;
//         odometry_msg->pose.pose.position.y = y_;
//         odometry_msg->pose.pose.position.z = 0.0;
//         odometry_msg->pose.pose.orientation.x = 0.0;
//         odometry_msg->pose.pose.orientation.y = 0.0;
//         odometry_msg->pose.pose.orientation.z = std::sin(theta_ / 2.0);
//         odometry_msg->pose.pose.orientation.w = std::cos(theta_ / 2.0);

//         odometry_msg->twist.twist.linear.x = linear_vel;
//         odometry_msg->twist.twist.angular.z = angular_vel;

//         // Set covariances.
//         for (int i = 0; i < 6; ++i) {
//             odometry_msg->pose.covariance[i*6 + i] = 0.01;
//             odometry_msg->twist.covariance[i*6 + i] = 0.01;
//         }

//         odometry_publisher_->publish(*odometry_msg);
//         RCLCPP_INFO(this->get_logger(), "Published odometry: pos(%.2f, %.2f) heading: %.2f", x_, y_, theta_);
//     }
// };

// int main(int argc, char * argv[])
// {
//     rclcpp::init(argc, argv);
//     rclcpp::spin(std::make_shared<BydOdometryPublisher>());
//     rclcpp::shutdown();
//     return 0;
// }
