#include <chrono>
#include <cstring>
#include <mutex>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

#include <sys/ioctl.h>
#include <net/if.h>
#include <sys/socket.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>

using namespace std::chrono_literals;

class IndicatorControl : public rclcpp::Node
{
public:
    IndicatorControl()
    : Node("indicator_control"), can_socket_(-1), current_indicator_(0x00)
    {
        // Initialize CAN socket
        if (!init_can_socket("can0"))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to initialize CAN socket.");
            rclcpp::shutdown();
            return;
        }

        // Subscribe to /byd/average_speed topic
        subscription_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/byd/average_speed",
            10,
            std::bind(&IndicatorControl::twist_callback, this, std::placeholders::_1)
        );

        RCLCPP_INFO(this->get_logger(), "Indicator Control Node has been started.");
    }

    ~IndicatorControl()
    {
        stop_blinking();

        if (can_socket_ != -1)
        {
            close(can_socket_);
            RCLCPP_INFO(this->get_logger(), "CAN socket closed.");
        }
    }

private:
    // Member Variables
    int can_socket_;
    uint8_t current_indicator_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::mutex mutex_;

    // Initialize CAN Socket
    bool init_can_socket(const std::string &can_interface)
    {
        can_socket_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_socket_ < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to create CAN socket: %s", strerror(errno));
            return false;
        }

        struct ifreq ifr;
        std::strncpy(ifr.ifr_name, can_interface.c_str(), IFNAMSIZ - 1);
        ifr.ifr_name[IFNAMSIZ - 1] = '\0';

        if (ioctl(can_socket_, SIOCGIFINDEX, &ifr) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "ioctl failed: %s", strerror(errno));
            close(can_socket_);
            can_socket_ = -1;
            return false;
        }

        struct sockaddr_can addr;
        std::memset(&addr, 0, sizeof(addr));
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(can_socket_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to bind CAN socket: %s", strerror(errno));
            close(can_socket_);
            can_socket_ = -1;
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "CAN socket initialized on interface %s.", can_interface.c_str());
        return true;
    }

    // Callback for Twist messages
    void twist_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        uint8_t indicator_cmd = 0x00; // No indicator by default

        // Log the speed and angular velocity
        RCLCPP_INFO(this->get_logger(), "Received speed: %.2f, angular velocity: %.2f",
                    msg->linear.x, msg->angular.z);
        // Adjust the logic to include vehicle is completely stationary
        if (fabs(msg->linear.x) < 0.03 && fabs(msg->angular.z) < 0.05) {
            // Vehicle is considered stationary if both linear and angular velocities are below threshold
            indicator_cmd = 0x00; // No indicators should be on
        } else {
            if (msg->linear.x > 0.03)
            {
                if (msg->angular.z > 0.05)
                {
                    indicator_cmd = 0x02; // Left
                }
                else if (msg->angular.z < -0.05)
                {
                    indicator_cmd = 0x01; // Right
                }
            }
            else if (msg->linear.x < -0.03)
            {
                if (msg->angular.z > 0.05)
                {
                    indicator_cmd = 0x01; // Right
                }
                else if (msg->angular.z < -0.05)
                {
                    indicator_cmd = 0x02; // Left
                }
            }
            else
            {
                if (msg->angular.z > 0.05)
                {
                    indicator_cmd = 0x01; 
                }
                else if (msg->angular.z < -0.05)
                {
                    indicator_cmd = 0x02; 
                }
                else
                {
                    indicator_cmd = 0x00; // No indicator
                }
            }
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (indicator_cmd != current_indicator_)
        {
            current_indicator_ = indicator_cmd;
            update_blinking(indicator_cmd);
        }
    }

    // Manage the blinking timer based on the indicator command
    void update_blinking(uint8_t indicator_cmd)
    {
        if (indicator_cmd == 0x01 || indicator_cmd == 0x02)
        {
            // Start or keep the timer running
            if (!timer_)
            {
                // Create a timer that calls blink_indicator every 500 ms
                timer_ = this->create_wall_timer(
                    500ms,
                    std::bind(&IndicatorControl::blink_indicator, this)
                );
                RCLCPP_INFO(this->get_logger(), "Started blinking timer.");
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "Blinking timer already running. Updating indicator command.");
            }
        }
        else
        {
            // Stop blinking
            stop_blinking();
        }
    }

    void blink_indicator()
    {
        std::lock_guard<std::mutex> lock(mutex_);

        // Toggle indicator state
        static bool is_on = false; // Keeps track of whether the light is on or off

        uint8_t cmd = is_on ? current_indicator_ : 0x00; // Alternate between indicator command and OFF state
        is_on = !is_on; // Toggle state

        send_can_command(cmd);
    }


    // Stop the blinking timer
    void stop_blinking()
    {
        if (timer_)
        {
            timer_->cancel();
            timer_.reset();
            RCLCPP_INFO(this->get_logger(), "Stopped blinking timer.");
        }
        current_indicator_ = 0x00;
    }

    // Send a CAN frame with the indicator command
    void send_can_command(uint8_t cmd)
    {
        struct can_frame frame;
        std::memset(&frame, 0, sizeof(frame));

        frame.can_id = 0x203;
        frame.can_dlc = 8;
        frame.data[0] = cmd;
        // The remaining 7 bytes are already zero due to memset

        ssize_t bytes_sent = write(can_socket_, &frame, sizeof(frame));
        if (bytes_sent != sizeof(frame))
        {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to send complete CAN frame. Sent %zd bytes, expected %zu bytes.",
                         bytes_sent, sizeof(frame));
        }
        else
        {
            RCLCPP_INFO(this->get_logger(),
                        "Sent CAN frame: ID=0x%03X, Data=0x%02X",
                        frame.can_id, cmd);
        }
    }
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<IndicatorControl>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

