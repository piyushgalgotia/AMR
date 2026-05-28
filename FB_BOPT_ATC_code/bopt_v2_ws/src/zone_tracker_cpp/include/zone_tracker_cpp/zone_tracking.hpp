#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <opencv2/opencv.hpp>
#include <cmath>
#include <vector>
#include <Eigen/Dense> // Eigen is useful for matrix operations like rotation
#include <rclcpp/duration.hpp>
#include <visualization_msgs/msg/marker.hpp>

class ZoneTracker : public rclcpp::Node
{
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr subscription_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr publisher_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_publisher_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;
    cv::Mat speedzone_map_;
    cv::Mat keepoutzone_map_;
    std::array<Eigen::Vector2d, 2> origins;
    std::array<double, 2> resolutions;
    std::vector<Eigen::Vector2d> local_corners;

    void wait_for_transform();
    double quaternion_to_yaw(const geometry_msgs::msg::Quaternion &quat);
    cv::Point convert_pose_to_map_coords(const Eigen::Vector2d &coord, double scale, double origin_x, double origin_y, int map_height);
    void transform_callback();
    void current_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
    void publish_marker(const std::vector<Eigen::Vector2d> &corners, const std::string &marker_ns, int id, const std::array<float, 3> &color);

public:
    ZoneTracker();
};
