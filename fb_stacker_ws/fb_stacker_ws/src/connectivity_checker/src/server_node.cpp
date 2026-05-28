#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

class ServerNode : public rclcpp::Node
{
public:
  ServerNode() : Node("server_node")
  {
    publisher_ = this->create_publisher<std_msgs::msg::String>("connectivity_check", 10);
    timer_ = this->create_wall_timer(std::chrono::milliseconds(200), std::bind(&ServerNode::publish_connectivity_check, this));
  }

private:
  void publish_connectivity_check()
  {
    auto message = std_msgs::msg::String();
    message.data = "connectivity_check";
    publisher_->publish(message);
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ServerNode>());
  rclcpp::shutdown();
  return 0;
}
