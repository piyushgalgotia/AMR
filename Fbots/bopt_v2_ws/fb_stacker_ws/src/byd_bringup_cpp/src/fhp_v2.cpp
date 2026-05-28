#include <iostream>
#include <chrono>
#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"

#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <fcntl.h>

#define TPDO_ID 0x383

struct HeightResult {
    float height;
    int32_t encoder;
};

//------------------------------------------------------------
// HEIGHT CALCULATION
//------------------------------------------------------------
// float calculate_height_from_tpdo(const struct can_frame &f,
//                                  float radius,
//                                  float pulses_per_rev)
// {
//     int32_t encoder =
//         (f.data[0]) |
//         (f.data[1] << 8) |
//         (f.data[2] << 16) |
//         (f.data[3] << 24);


//     float circumference = 2.0f * M_PI * radius;
//     float distance_per_pulse = circumference / pulses_per_rev;

//     float height = (-2 * encoder * distance_per_pulse);

//     return height, encoder;
// }

HeightResult calculate_height_from_tpdo(const struct can_frame &f,
                                        float radius,
                                        float pulses_per_rev)
{
    int32_t encoder =
        (f.data[0]) |
        (f.data[1] << 8) |
        (f.data[2] << 16) |
        (f.data[3] << 24);

    float circumference = 2.0f * M_PI * radius;
    float distance_per_pulse = circumference / pulses_per_rev;
    float height = -2.0f * encoder * distance_per_pulse;
    return {
        height,
        encoder
    };
}

//------------------------------------------------------------
// EVENT DRIVEN CAN TPDO READER WITH HEARTBEAT SUPPORT
//------------------------------------------------------------
class CanPublisher : public rclcpp::Node
{
public:
    CanPublisher() : Node("fork_height_reader"), can_socket_fd_(-1)
    {
        float_pub_ = this->create_publisher<std_msgs::msg::Float32>(
            "fork_height",
            rclcpp::SensorDataQoS()
        );

        setup_can_socket();

        RCLCPP_INFO(this->get_logger(),
                    "Event-driven CAN TPDO reader active (ID 0x%03X).", TPDO_ID);

        reader_thread_ = std::thread(&CanPublisher::reader_loop, this);
    }

    ~CanPublisher()
    {
        running_ = false;
        if (reader_thread_.joinable())
            reader_thread_.join();
        if (can_socket_fd_ >= 0)
            close(can_socket_fd_);
    }

private:

    //------------------------------------------------------------
    // CLASS MEMBERS FOR HEARTBEAT
    //------------------------------------------------------------
    std::atomic<float> last_height_{0.0f};
    std::atomic<bool> movement_detected_{false};

    double last_move_time_ = 0.0;
    double last_pub_time_ = 0.0;

    const double HEARTBEAT_PERIOD = 0.04;  // 40 ms → ~25 Hz
    const double MOVEMENT_TIMEOUT = 0.12;  // 120 ms: assume movement stopped


    //------------------------------------------------------------
    // SETUP CAN SOCKET
    //------------------------------------------------------------
    void setup_can_socket()
    {
        can_socket_fd_ = socket(PF_CAN, SOCK_RAW, CAN_RAW);
        if (can_socket_fd_ < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Error opening CAN socket");
            return;
        }

        struct ifreq ifr {};
        strcpy(ifr.ifr_name, "can0");

        if (ioctl(can_socket_fd_, SIOCGIFINDEX, &ifr) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "CAN interface 'can0' not found");
            return;
        }

        struct sockaddr_can addr {};
        addr.can_family = AF_CAN;
        addr.can_ifindex = ifr.ifr_ifindex;

        if (bind(can_socket_fd_, (struct sockaddr *)&addr, sizeof(addr)) < 0)
        {
            RCLCPP_ERROR(this->get_logger(), "Error binding CAN socket");
            return;
        }

        struct can_filter flt[1];
        flt[0].can_id   = TPDO_ID;
        flt[0].can_mask = CAN_SFF_MASK;

        setsockopt(can_socket_fd_, SOL_CAN_RAW, CAN_RAW_FILTER,
                   &flt, sizeof(flt));

        int flags = fcntl(can_socket_fd_, F_GETFL, 0);
        fcntl(can_socket_fd_, F_SETFL, flags | O_NONBLOCK);
    }

    //------------------------------------------------------------
    // READER LOOP WITH HEARTBEAT
    //------------------------------------------------------------
    void reader_loop()
    {
        struct can_frame f {};
        using namespace std::chrono;

        while (running_)
        {
            int nbytes = read(can_socket_fd_, &f, sizeof(f));

            auto now_wall = duration_cast<duration<double>>(
                                steady_clock::now().time_since_epoch()
                            ).count();

            if (nbytes > 0)
            {
                if ((f.can_id & CAN_SFF_MASK) == TPDO_ID && f.can_dlc >= 4)
                {
                    auto result = calculate_height_from_tpdo(f, 78.5f/2000.0f, 128.0f);

                    float height = result.height;
                    int32_t counter = result.encoder;


                    // Publish IMMEDIATELY on real TPDO
                    std_msgs::msg::Float32 msg;
                    msg.data = height;
                    float_pub_->publish(msg);

                    last_height_.store(height);
                    movement_detected_.store(true);

                    last_move_time_ = now_wall;
                    last_pub_time_  = now_wall;

                    RCLCPP_INFO(this->get_logger(),
                                "HEIGHT (TPDO) = %.4f m",
                                height);
                    RCLCPP_INFO(this->get_logger(), "Counter (TPDO) = %d", counter);
                }
            }

            // -----------------------------------------------
            // HEARTBEAT LOGIC
            // -----------------------------------------------
            double now = duration_cast<duration<double>>(
                            steady_clock::now().time_since_epoch()
                         ).count();

            // movement timeout
            if (movement_detected_.load() &&
                (now - last_move_time_) > MOVEMENT_TIMEOUT)
            {
                movement_detected_.store(false);
            }

            if (movement_detected_.load())
            {
                if ((now - last_pub_time_) >= HEARTBEAT_PERIOD)
                {
                    std_msgs::msg::Float32 heartbeat;
                    heartbeat.data = last_height_.load();
                    float_pub_->publish(heartbeat);

                    last_pub_time_ = now;
                }
            }

            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
    }

    //------------------------------------------------------------
    std::thread reader_thread_;
    std::atomic<bool> running_ = true;

    int can_socket_fd_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr float_pub_;
};


//------------------------------------------------------------
// MAIN
//------------------------------------------------------------
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CanPublisher>());
    rclcpp::shutdown();
    return 0;
}
