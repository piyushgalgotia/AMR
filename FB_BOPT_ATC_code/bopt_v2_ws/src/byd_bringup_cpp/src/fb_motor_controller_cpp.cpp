#include <cmath>
#include <iostream>
#include <memory>
#include <chrono>
#include <thread>
#include <stdexcept>
#include <string>
#include <vector>
#include <cstdint>
#include <ratio>
#include <unistd.h>
#include <net/if.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/ioctl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/float64.hpp"

class FbListener : public rclcpp::Node {
private:
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr vel_sub;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr steer_sub;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr state_sub;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub;
    double lin_velocity = 0.0;
    double ang_velocity = 0.0;
    double velocity = 0.0;
    double steering_angle = 0.0;
    std::string state = "Stop";

public:
    FbListener() : rclcpp::Node("fb_listener") {
        vel_sub = this->create_subscription<std_msgs::msg::Float64>("/velocity_remapped", 10, std::bind(&FbListener::velocity_callback, this, std::placeholders::_1));
        steer_sub = this->create_subscription<std_msgs::msg::Float64>("/steering_angle", 10, std::bind(&FbListener::steering_callback, this, std::placeholders::_1));
        state_sub = this->create_subscription<std_msgs::msg::String>("/state", 10, std::bind(&FbListener::state_callback, this, std::placeholders::_1));
        sub = this->create_subscription<geometry_msgs::msg::Twist>("/cmd_vel_remapped", 10, std::bind(&FbListener::listener_callback, this, std::placeholders::_1));
    }

    void listener_callback(const geometry_msgs::msg::Twist::SharedPtr msg) {
        lin_velocity = msg->linear.x;
        ang_velocity = msg->angular.z;
    }

    double get_lin_velocity() const {
        return lin_velocity;
    }

    double get_ang_velocity() const {
        return ang_velocity;
    }

    void velocity_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        velocity = msg->data;
    }

    void steering_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        steering_angle = msg->data;
    }

    void state_callback(const std_msgs::msg::String::SharedPtr msg) {
        state = msg->data;
    }

    double get_velocity() const {
        return velocity;
    }

    double get_steering_angle() const {
        return steering_angle;
    }

    std::string get_state() const {
        return state;
    }
};

int map_steering(double angle) {
    if (90 < angle && angle <= 180) {
        angle = (angle - 90) * (0 - 90) / (180 - 90) + 90;
    }
    if (-90 > angle && angle > -180) {
        angle = (angle - -180) * (0 - -90) / (-90 - -180) + -90;
        angle = -1 * (angle + 90);
    }
    if (90 >= angle && angle >= 0) {
        return static_cast<int>((angle / 90) * 16383);
    } else if (-90 <= angle && angle < 0) {
        return static_cast<int>(((angle + 90) / 90) * (65535 - 49152) + 49152);
    } else if (angle == -180.0) {
        return 0;
    }
    return 0;
}

std::vector<uint8_t> int_to_canopen(int i) {
    std::vector<uint8_t> data(4);
    data[0] = static_cast<uint8_t>(i & 0xFF);
    data[1] = static_cast<uint8_t>((i >> 8) & 0xFF);
    data[2] = static_cast<uint8_t>((i >> 16) & 0xFF);
    data[3] = static_cast<uint8_t>((i >> 24) & 0xFF);
    return data;
}

int can_socket_init(const std::string &ifname) {
    int s;
    struct sockaddr_can addr;
    struct ifreq ifr;

    if ((s = socket(PF_CAN, SOCK_RAW, CAN_RAW)) < 0) {
        perror("Socket");
        return -1;
    }

    strcpy(ifr.ifr_name, ifname.c_str());
    ioctl(s, SIOCGIFINDEX, &ifr);

    addr.can_family = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;

    if (bind(s, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        perror("Bind");
        return -1;
    }

    return s;
}

void send_can_frame(int socket, int can_id, const std::vector<uint8_t> &data) {
    struct can_frame frame;
    frame.can_id = can_id;
    frame.can_dlc = data.size();

    for (size_t i = 0; i < data.size(); ++i) {
        frame.data[i] = data[i];
    }

    if (write(socket, &frame, sizeof(struct can_frame)) != sizeof(struct can_frame)) {
        perror("Write");
    }
}

void send_one_traction(int traction, int can_socket) {
    std::vector<uint8_t> data = int_to_canopen(traction);
    data.insert(data.end(), {0, 0, 0, 1});
    send_can_frame(can_socket, 0x212, data);
}

void send_one_steering_angle(int mapped_steering_angle, int can_socket) {
    std::vector<uint8_t> data = {0, 0, 0, 0};
    std::vector<uint8_t> angle_data = int_to_canopen(mapped_steering_angle);
    data.insert(data.end(), angle_data.begin(), angle_data.end());
    send_can_frame(can_socket, 0x214, data);
}

double map_throttle(double throttle, double max_rpm) {
  if (throttle >= 0) {
  return (throttle / max_rpm) * 32767;
  }
  if (throttle < 0) {
  return 32768 + ((throttle + max_rpm) / (max_rpm)) * 32767;
  }
  return 0;
}

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    std::shared_ptr<FbListener> fb_listener = std::make_shared<FbListener>();
    double wheel_radius = 0.23 / 2;
    double max_rpm = 5000;
    double gear_ratio = 112.5 / 4.1; //26.8902395122; // 
    double drive_wheel_to_load_wheel = 1.36;


    int can_socket = can_socket_init("can1");
    if (can_socket < 0) {
        RCLCPP_FATAL(fb_listener->get_logger(), "Failed to initialize can1");
        return 1;
    }
    rclcpp::Rate rate(20); // 25 Hz



    while (rclcpp::ok()) {

        rclcpp::spin_some(fb_listener);
        std::string current_state = fb_listener->get_state();
        //fb-listener get interlock


        if (current_state == "Custom") {
            double wheel_velocity = fb_listener->get_velocity();
            double steering_angle = fb_listener->get_steering_angle();

            double rpm = (gear_ratio * wheel_velocity * 60) / (2 * M_PI * wheel_radius);
//            RCLCPP_INFO(fb_listener->get_logger(), "Wheel Velocity: %f", wheel_velocity);
  //          RCLCPP_INFO(fb_listener->get_logger(), "RPM: %f", rpm);

            int throttle_command = static_cast<int>(map_throttle(rpm, max_rpm));

            int steering_command = map_steering(steering_angle);

            send_one_steering_angle(steering_command, can_socket);
            // std::this_thread::sleep_for(std::chrono::milliseconds(500));
            send_one_traction(throttle_command, can_socket);

        } // else if (interlock on) {manual drive code}
        else if(current_state == "manual"){
//            rate.sleep();
            // continue;
        }
        else {
            double linvel = fb_listener->get_lin_velocity();
            double angvel = fb_listener->get_ang_velocity();

            double v = std::sqrt(linvel * linvel + drive_wheel_to_load_wheel * drive_wheel_to_load_wheel * angvel * angvel);

            double theta = std::atan2(drive_wheel_to_load_wheel * angvel, linvel) * 180 / M_PI;

            if (linvel >= 0) {
                v = v;
                theta = theta;
            } else {
                v = -v;
                theta = -theta;
            }

            double rpm = (gear_ratio * v * 60) / (2 * M_PI * wheel_radius);

            int throttle_command = static_cast<int>(map_throttle(rpm, max_rpm));

            int steering_command = map_steering(theta);

            send_one_steering_angle(steering_command, can_socket);

            send_one_traction(throttle_command, can_socket);
        }
        rate.sleep();
    }

    close(can_socket);
    rclcpp::shutdown();
    return 0;
}













