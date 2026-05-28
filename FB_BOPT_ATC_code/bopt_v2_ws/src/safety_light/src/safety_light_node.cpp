#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <cstdlib>
#include <iostream>
#include <cstdio>
#include <unistd.h>

class SafetyLightNode : public rclcpp::Node
{
public:
    SafetyLightNode() : Node("safety_light_node")
    {
        // Create a subscriber to listen to the 'safety_status' topic
        subscription_ = this->create_subscription<std_msgs::msg::String>(
            "safety_status", 10, std::bind(&SafetyLightNode::safety_status_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Safety Light Node has been started.");
    }

private:
    void safety_status_callback(const std_msgs::msg::String::SharedPtr msg)
    {
        // Check the message and send the appropriate CAN command
        if (msg->data == "safe") {
            //send_can_command("can1", "203#20"); //bosch
            send_can_command("can1", "203#48"); //banner
        } else if (msg->data == "warning") {
            //send_can_command("can1", "203#10"); //bosch
            send_can_command("can1", "203#20"); //banner
        } else if (msg->data == "danger") {
            //send_can_command("can1", "203#48"); //bosch
            send_can_command("can1", "203#10"); //banner
        } else {
            RCLCPP_WARN(this->get_logger(), "Unknown safety status: %s", msg->data.c_str());
        }
    }

    void send_can_command(const std::string& interface, const std::string& command)
    {
        // Construct the can_send command and execute it
        std::string cmd = "cansend " + interface + " " + command;
        int result = std::system(cmd.c_str());
        
        if (result == 0) {
            RCLCPP_INFO(this->get_logger(), "Successfully sent CAN command: %s", command.c_str());
        } else {
            RCLCPP_ERROR(this->get_logger(), "Failed to send CAN command: %s", command.c_str());
        }
    }

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SafetyLightNode>());
    rclcpp::shutdown();
    return 0;
}
