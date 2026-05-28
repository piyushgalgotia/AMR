#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"

class IMUNullifierNode : public rclcpp::Node
{
public:
    IMUNullifierNode() : Node("imu_nullifier"), in_zero_motion_state_(false)
    {
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("imu/modified_data", 10);
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "imu/data", 10, std::bind(&IMUNullifierNode::imu_callback, this, std::placeholders::_1));
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
        qos.best_effort();        
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "byd/byd_cpp_odometry", qos, std::bind(&IMUNullifierNode::odom_callback, this, std::placeholders::_1));
        last_known_orientation_ = std::make_shared<geometry_msgs::msg::Quaternion>();
    }

private:
    void imu_callback(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // RCLCPP_INFO(this->get_logger(), "Received IMU data: orientation(%f, %f, %f, %f)", 
        //             msg->orientation.x, msg->orientation.y, msg->orientation.z, msg->orientation.w);
        if (in_zero_motion_state_ && (this->now() - zero_motion_start_time_).seconds() > 5.0)
        {
            // Nullify the IMU data but keep last known orientation
            msg->angular_velocity.x = 0.0;
            msg->angular_velocity.y = 0.0;
            msg->angular_velocity.z = 0.0;

            msg->linear_acceleration.x = 0.0;
            msg->linear_acceleration.y = 0.0;
            msg->linear_acceleration.z = 0.0;

            msg->orientation = *last_known_orientation_;
        }
else
        {
            // Only update the last known orientation if the machine is in motion or within the 5-second timeout
            *last_known_orientation_ = msg->orientation;
        }
        imu_pub_->publish(*msg);
    }

    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        bool is_zero = velocities_are_zero(msg);
        if (is_zero)
        {
            if (!in_zero_motion_state_)
            {
                in_zero_motion_state_ = true;
                zero_motion_start_time_ = this->now();
            }
        }
        else
        {
            in_zero_motion_state_ = false;
        }
    }

    bool velocities_are_zero(const nav_msgs::msg::Odometry::SharedPtr& msg)
    {
        return std::abs(msg->twist.twist.linear.x) < 1e-6 &&
               std::abs(msg->twist.twist.linear.y) < 1e-6 &&
               std::abs(msg->twist.twist.linear.z) < 1e-6 &&
               std::abs(msg->twist.twist.angular.x) < 1e-6 &&
               std::abs(msg->twist.twist.angular.y) < 1e-6 &&
               std::abs(msg->twist.twist.angular.z) < 1e-6;
    }

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    geometry_msgs::msg::Quaternion::SharedPtr last_known_orientation_;
    rclcpp::Time zero_motion_start_time_;
    bool in_zero_motion_state_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<IMUNullifierNode>());
    rclcpp::shutdown();
    return 0;
}