#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

class PendulumSubscriber : public rclcpp::Node
{
public:
    PendulumSubscriber() : Node("pendulum_subscriber")
    {
        subscription_ = this->create_subscription<std_msgs::msg::Float64>(
            "pendulum_topic", 10,
            std::bind(&PendulumSubscriber::message_callback, this, std::placeholders::_1));
    }

private:
    void message_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
    double current_time = rclcpp::Clock().now().seconds();
    double latency = current_time - msg->data;  // Compute the latency
    RCLCPP_INFO(this->get_logger(), "Received data: %f, Latency: %f seconds", msg->data, latency);
}


    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PendulumSubscriber>());
    rclcpp::shutdown();
    return 0;
}
