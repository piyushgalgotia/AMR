#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/buffer.h"
#include "tf2/exceptions.h"
#include <chrono>

class CurrentPosePublisher : public rclcpp::Node {
public:
    CurrentPosePublisher() : Node("current_pose_publisher"), buffer_(this->get_clock()), listener_(buffer_) {
        rclcpp::QoS qos_settings(10);  // history depth
        qos_settings.best_effort();
        publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/current_pose", qos_settings);
        cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&CurrentPosePublisher::publishPose, this));
        last_time_ = this->now();
    }

private:
    void publishPose() {
        if (!buffer_.canTransform("map", "load_wheel_base_link", tf2::TimePointZero, tf2::durationFromSec(1.0))) {
            RCLCPP_WARN(this->get_logger(), "No transform available after waiting.");
            return;
        }

        geometry_msgs::msg::TransformStamped transformStamped;
        try {
            transformStamped = buffer_.lookupTransform("map", "load_wheel_base_link", tf2::TimePointZero);
        } catch (tf2::TransformException & ex) {
            RCLCPP_WARN(this->get_logger(), "%s", ex.what());
            return;
        }

        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = this->now();
        pose.header.frame_id = "map";
        pose.pose.position.x = transformStamped.transform.translation.x;
        pose.pose.position.y = transformStamped.transform.translation.y;
        pose.pose.position.z = transformStamped.transform.translation.z;
        pose.pose.orientation = transformStamped.transform.rotation;

        publisher_->publish(pose);

        last_time_ = this->now();

        if ((this->now() - last_time_).seconds() > 0.3) {
            geometry_msgs::msg::Twist stop_message;
            stop_message.linear.x = 0.0;
            stop_message.linear.y = 0.0;
            stop_message.linear.z = 0.0;
            stop_message.angular.x = 0.0;
            stop_message.angular.y = 0.0;
            stop_message.angular.z = 0.0;
            cmd_vel_publisher_->publish(stop_message);
        }
    }

    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr publisher_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Time last_time_;
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CurrentPosePublisher>());
    rclcpp::shutdown();
    return 0;
}
