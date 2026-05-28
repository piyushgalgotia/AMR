#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

class PendulumPublisher : public rclcpp::Node
{
public:
    PendulumPublisher() : Node("pendulum_publisher")
    {
        publisher_ = this->create_publisher<std_msgs::msg::Float64>("pendulum_topic", 10);
        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&PendulumPublisher::publish_message, this));
    }

private:
   void publish_message()
{
    auto message = std_msgs::msg::Float64();
    message.data = rclcpp::Clock().now().seconds();  // Using the current time as the data
    publisher_->publish(message);
}

    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PendulumPublisher>());
    rclcpp::shutdown();
    return 0;
}
