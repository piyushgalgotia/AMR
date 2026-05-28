#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <deque>

class AverageSpeedNode : public rclcpp::Node {
public:
  AverageSpeedNode() : Node("average_speed_node") {
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos.best_effort();
    odom_subscriber_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/byd/byd_cpp_odometry", qos, std::bind(&AverageSpeedNode::odomCallback, this, std::placeholders::_1));
    average_speed_publisher_ =
        this->create_publisher<geometry_msgs::msg::Twist>("/byd/average_speed", 10);

    this->declare_parameter<int>("window_size", 10);
    window_size_ = static_cast<size_t>(this->get_parameter("window_size").as_int());

    // RCLCPP_INFO(this->get_logger(), "AverageSpeedNode initialized");
  }

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    // RCLCPP_INFO(this->get_logger(), "Received odom message");

    double linear_velocity = msg->twist.twist.linear.x;

    double angular_velocity = msg->twist.twist.angular.z;

    linear_velocities_.push_back(linear_velocity);
    // angular_velocities_.push_back(angular_velocity);

    if (linear_velocities_.size() > window_size_) {
      linear_velocities_.pop_front();
    }

    // if (angular_velocities_.size() > window_size_) {
    //   angular_velocities_.pop_front();
    // }

    double linear_sum = 0;
    for (const auto& v : linear_velocities_) {
      linear_sum += v;
    }

    // double angular_sum = 0;
    // for (const auto& a : angular_velocities_) {
    //   angular_sum += a;
    // }

    geometry_msgs::msg::Twist average_speed_msg;
    average_speed_msg.linear.x = linear_sum / linear_velocities_.size();
    average_speed_msg.angular.z = angular_velocity;

    average_speed_publisher_->publish(average_speed_msg);

    // RCLCPP_INFO(this->get_logger(), "Published average linear velocity: %f, average angular velocity: %f",
    //             average_speed_msg.linear.x, average_speed_msg.angular.z);
}

rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr average_speed_publisher_;
  std::deque<double> linear_velocities_;
  std::deque<double> angular_velocities_;
  size_t window_size_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<AverageSpeedNode>());
  rclcpp::shutdown();
  return 0;
}
