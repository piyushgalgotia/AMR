#include <iostream>
#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

using namespace std::chrono_literals;

class CanPublisher : public rclcpp::Node
{
public:
    CanPublisher() : Node("can_publisher"), can_socket_fd_(-1)
    {
        auto qos = rclcpp::QoS(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
        qos.best_effort();
        publisher_ = this->create_publisher<std_msgs::msg::String>("can_odot_data", qos);
        timer_ = this->create_wall_timer(30ms, std::bind(&CanPublisher::read_and_publish, this));

        // Set up the CAN communication
        can_socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_socket_fd_ < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Error opening CAN socket");
            return;
        }

        struct ifreq ifr;
        strcpy(ifr.ifr_name, "can1");
        ioctl(can_socket_fd_, SIOCGIFINDEX, &ifr);

        struct sockaddr_can addr;
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(can_socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Error binding CAN socket");
            return;
        }

        // Set up filter to read messages only from a particular ID (0x183)
        struct can_filter rfilter[1];
        rfilter[0].can_id = 0x183;
        rfilter[0].can_mask = CAN_SFF_MASK;
        setsockopt(can_socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));
    }

    ~CanPublisher()
    {
        if (can_socket_fd_ >= 0)
        {
            close(can_socket_fd_);
        }
    }

private:
    void read_and_publish()
    {
        struct can_frame frame;
        ssize_t nbytes = read(can_socket_fd_, &frame, sizeof(frame));

        if (nbytes > 0)
        {
            if (frame.can_id == 0x183)
            {
                std_msgs::msg::String msg;
                std::stringstream ss;

                for (int i = 0; i < frame.can_dlc; ++i)
                {
                    ss << std::hex << (int)frame.data[i] << " ";
                }

                msg.data = ss.str();
                publisher_->publish(msg);
            }
        }
    }

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    int can_socket_fd_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CanPublisher>());
    rclcpp::shutdown();
    return 0;
}
