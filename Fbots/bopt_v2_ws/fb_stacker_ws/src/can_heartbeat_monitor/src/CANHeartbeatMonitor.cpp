#include <chrono>
#include <cstring>
#include <iostream>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <fcntl.h>  // Include for fcntl and constants
#include "rclcpp/rclcpp.hpp"

class CANHeartbeatMonitor : public rclcpp::Node
{
public:
    CANHeartbeatMonitor() : Node("can_heartbeat_monitor"), count_(0) {

        timer_ = this->create_wall_timer(std::chrono::milliseconds(49), std::bind(&CANHeartbeatMonitor::timer_callback, this));
    }


private:
    bool can_setup_flag = false;
    int s, nbytes;
    struct sockaddr_can addr;
    struct ifreq ifr;
    struct can_frame frame;
    struct can_filter rfilter[1];


    void timer_callback() 
    {
        if (can_setup_flag == false){

        // Open socket for CAN communication
        s = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        strcpy(ifr.ifr_name, "can0");
        ioctl(s, SIOCGIFINDEX, &ifr);
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;
        bind(s, (struct sockaddr *)&addr, sizeof(addr));

        // Set up filter to read messages only from a particular ID (0x220)
        rfilter[0].can_id = 0x220;
        rfilter[0].can_mask = CAN_SFF_MASK;
        setsockopt(s, SOL_CAN_RAW, CAN_RAW_FILTER, &rfilter, sizeof(rfilter));
        int flags = fcntl(s, F_GETFL, 0);
        fcntl(s, F_SETFL, flags | O_NONBLOCK);
        can_setup_flag = true;
        }

        nbytes = read(s, &frame, sizeof(frame));
        // RCLCPP_INFO(this->get_logger(), "Read %d bytes from CAN socket", nbytes);
        // log_frame_data(frame);

        if (nbytes > 0) {
            // Process the received frame
            // RCLCPP_INFO(this->get_logger(), "Received CAN frame with ID: 0x%X", frame.can_id);

            // Here you can check for specific data within the frame to determine if it's a heartbeat
        } else {
            RCLCPP_WARN(this->get_logger(), "No CAN frame received");
            reset_can_network();
        }
    }

    void reset_can_network() {
        const char* script = "sudo /home/lenovo/bopt_ws/startup_scripts/can_init.sh";
        RCLCPP_INFO(this->get_logger(), "Resetting CAN network using script: %s", script);
        int result = std::system(script);
        if (result != 0) {
            RCLCPP_ERROR(this->get_logger(), "Failed to run script with error code: %d", result);
        }
    }

    void log_frame_data(const struct can_frame &frame) {
        std::stringstream ss;
        ss << std::hex << std::setfill('0');
        for (int i = 0; i < frame.can_dlc; ++i) {
            ss << std::setw(2) << static_cast<int>(frame.data[i]) << " ";
        }
        RCLCPP_INFO(this->get_logger(), "Frame Data: %s", ss.str().c_str());
    }


    size_t count_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CANHeartbeatMonitor>());
  rclcpp::shutdown();
  return 0;
}
