#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>
#include <cstring>
#include <stdexcept>
#include <iostream>

class MMapFile {
public:
    MMapFile(const char* path, size_t size)
        : size_(size)
    {
        fd_ = open(path, O_RDWR | O_CREAT | O_TRUNC, 0644);
        if (fd_ < 0) throw std::runtime_error("open failed");

        if (ftruncate(fd_, size_) != 0)
            throw std::runtime_error("ftruncate failed");

        data_ = mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
        if (data_ == MAP_FAILED)
            throw std::runtime_error("mmap failed");

        posix_madvise(data_, size_, POSIX_MADV_SEQUENTIAL);
    }

    void flush() {
        if (data_ && data_ != MAP_FAILED) {
            if (msync(data_, size_, MS_SYNC) != 0)
                throw std::runtime_error("msync failed");

            if (fsync(fd_) != 0)
                throw std::runtime_error("fsync failed");
        }
    }

    ~MMapFile() {
        try { flush(); } catch (...) {}
        if (data_ && data_ != MAP_FAILED) munmap(data_, size_);
        if (fd_ >= 0) close(fd_);
    }

    void* data() { return data_; }
    size_t size() const { return size_; }

private:
    int fd_;
    void* data_;
    size_t size_;
};


//---------------------------------------------
// FIXED FUNCTION SIGNATURE
//---------------------------------------------
void publish_initpose(
    const float* pose,
    rclcpp::Node::SharedPtr node,
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr publisher)
{
    geometry_msgs::msg::PoseWithCovarianceStamped msg;

    msg.header.stamp = node->now();
    msg.header.frame_id = "map";

    msg.pose.pose.position.x = pose[0];
    msg.pose.pose.position.y = pose[1];
    msg.pose.pose.orientation.z = pose[2];
    msg.pose.pose.orientation.w = pose[3];

    msg.pose.covariance[0] = 0.5 * 0.5;  // x
    msg.pose.covariance[7] = 0.5 * 0.5;  // y
    msg.pose.covariance[35] = 0.1 * 0.1; // yaw

    publisher->publish(msg);
    RCLCPP_INFO(node->get_logger(), "Published initial pose");
}



//---------------------------------------------
// main()
//---------------------------------------------
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    float pose[4] = {0};
    MMapFile file("out.bin", sizeof(pose));
    void* buf = file.data();

    auto node = std::make_shared<rclcpp::Node>("current_pose_recovery");

    auto initpose_pub = node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", 10);
    rclcpp::QoS qos_settings(10);  // history depth
        qos_settings.best_effort();
    auto cp_sub = node->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/current_pose", qos_settings,
        [&pose](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            pose[0] = msg->pose.position.x;
            pose[1] = msg->pose.position.y;
            pose[2] = msg->pose.orientation.z;
            pose[3] = msg->pose.orientation.w;
        });

    rclcpp::Rate rate(20);

    // Publish initial pose once
    publish_initpose(pose, node, initpose_pub);

    while (rclcpp::ok()) {
        rclcpp::spin_some(node);

        if (memcmp(buf, pose, sizeof(pose)) != 0) {
            memcpy(buf, pose, sizeof(pose));
            file.flush();
        }

        rate.sleep();
    }

    rclcpp::shutdown();
    return 0;
}
