#include "zone_tracker_cpp/zone_tracking.hpp"

#include <yaml-cpp/yaml.h>
#include <filesystem>


ZoneTracker::ZoneTracker() : Node("zone_tracker"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{

    this->declare_parameter<std::filesystem::path>("params", "");
    this->declare_parameter<bool>("use_current_pose", false);
    this->declare_parameter<double>("rate", 20.0);

    std::filesystem::path params_file = this->get_parameter("params").as_string();
    bool use_current_pose = this->get_parameter("use_current_pose").as_bool();
    double rate = this->get_parameter("rate").as_double();
    
    if (params_file.string().empty())
    {
        RCLCPP_ERROR(this->get_logger(), "No parameters file provided!");
        throw std::runtime_error("No parameters file provided");
    }
    YAML::Node params = YAML::LoadFile(params_file.string());
    std::filesystem::path keepout_zone_map_yaml_ = params_file.parent_path() / std::filesystem::path(params["keepout_zone_map_yaml"].as<std::string>());
    std::filesystem::path speed_zone_map_yaml_ = params_file.parent_path() / std::filesystem::path(params["speed_zone_map_yaml"].as<std::string>());
    std::vector<std::array<double, 2>> corners = params["vehicle_corners_anticlock"].as<std::vector<std::array<double, 2>>>();
    YAML::Node keepoutmap_config = YAML::LoadFile(keepout_zone_map_yaml_.string());
    YAML::Node speedmap_config = YAML::LoadFile(speed_zone_map_yaml_.string());
    resolutions[0] = keepoutmap_config["resolution"].as<double>();
    resolutions[1] = speedmap_config["resolution"].as<double>();
    origins[0] = Eigen::Vector2d(keepoutmap_config["origin"][0].as<double>(), keepoutmap_config["origin"][1].as<double>());
    origins[1] = Eigen::Vector2d(speedmap_config["origin"][0].as<double>(), speedmap_config["origin"][1].as<double>());

    for (const auto &corner : corners)
    {
        local_corners.push_back(Eigen::Vector2d(corner[0], corner[1]));
    }

    auto qos_profile = rclcpp::QoS(rclcpp::KeepLast(10)).best_effort();

    publisher_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/map/zones_status", qos_profile);
    marker_publisher_ = this->create_publisher<visualization_msgs::msg::Marker>("/map/zone_markers", qos_profile);

    cv::Mat sm = cv::imread(speed_zone_map_yaml_.parent_path() / std::filesystem::path(speedmap_config["image"].as<std::string>()), cv::IMREAD_GRAYSCALE);
    cv::Mat km = cv::imread(keepout_zone_map_yaml_.parent_path() / std::filesystem::path(keepoutmap_config["image"].as<std::string>()), cv::IMREAD_GRAYSCALE);
    
    if (sm.empty() or km.empty())
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to load zone maps!");
        throw std::runtime_error("Zone maps not found");
    }
    speedzone_map_ = sm;
    keepoutzone_map_ = km;

    if (use_current_pose)
    {
        subscription_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/current_pose", qos_profile, std::bind(&ZoneTracker::current_pose_callback, this, std::placeholders::_1));
    }
    else
    {
        wait_for_transform();
        auto timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0/rate),
        std::bind(&ZoneTracker::transform_callback, this));
    }

    
}

void ZoneTracker::wait_for_transform()
{
    RCLCPP_INFO(this->get_logger(), "Waiting for transform from 'map' to 'base_link'...");
    while (rclcpp::ok())
    {
        try
        {   RCLCPP_INFO(this->get_logger(), "calling");
            auto transform = tf_buffer_.lookupTransform("map", "base_link", rclcpp::Time(0),rclcpp::Duration::from_seconds(2.0));
            RCLCPP_INFO(this->get_logger(), "Transform from 'map' to 'base_link' is now available.");
            break;
        }
        catch (const tf2::LookupException &)
        {
            RCLCPP_WARN(this->get_logger(), "Transform not available yet. Waiting...");
            rclcpp::sleep_for(std::chrono::milliseconds(500));
        }
    }
}

double ZoneTracker::quaternion_to_yaw(const geometry_msgs::msg::Quaternion &quat)
{
    double siny_cosp = 2.0 * (quat.w * quat.z + quat.x * quat.y);
    double cosy_cosp = 1.0 - 2.0 * (quat.y * quat.y + quat.z * quat.z);
    return std::atan2(siny_cosp, cosy_cosp);
}

cv::Point ZoneTracker::convert_pose_to_map_coords(const Eigen::Vector2d &coord, double scale, double origin_x, double origin_y, int map_height)
{   
    double map_x = (coord.x() + origin_x) / scale;
    double map_y = map_height - (coord.y() - origin_y) / scale;
    return cv::Point(map_x, map_y);
}

void ZoneTracker::transform_callback()
{
    try
    {
        auto transform = tf_buffer_.lookupTransform("map", "base_link", rclcpp::Time(0),rclcpp::Duration::from_seconds(2.0));
        double x = transform.transform.translation.x;
        double y = transform.transform.translation.y;
        double yaw = quaternion_to_yaw(transform.transform.rotation);

        Eigen::Matrix2d rotation_matrix;
        rotation_matrix << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
        Eigen::Vector2d translation(x, y);

        std::vector<Eigen::Vector2d> map_corners;
        for (const auto &corner : local_corners)
        {
            map_corners.push_back(rotation_matrix * corner + translation);
        }
        // Publish markers
        publish_marker(map_corners, "keepout and speed zones", 0, {1.0, 0.0, 0.0});  // Red color for keepout zone
        
        std::vector<cv::Point> speed_map_points;
        std::vector<cv::Point> keepout_map_points;

        for (const auto &corner : map_corners)
        {
            speed_map_points.push_back(convert_pose_to_map_coords(corner, resolutions[1], origins[1].x(), origins[1].y(), speedzone_map_.rows));
            keepout_map_points.push_back(convert_pose_to_map_coords(corner, resolutions[0], origins[0].x(), origins[0].y(), keepoutzone_map_.rows));
        }



        cv::Mat keepout_mask = cv::Mat::zeros(keepoutzone_map_.size(), CV_8UC1);
        cv::Mat speed_mask = cv::Mat::zeros(keepoutzone_map_.size(), CV_8UC1);

        cv::fillPoly(keepout_mask, std::vector<std::vector<cv::Point>>{keepout_map_points}, cv::Scalar(255));
        cv::fillPoly(speed_mask, std::vector<std::vector<cv::Point>>{speed_map_points}, cv::Scalar(255));
        double minValK, minValS;
        cv::minMaxLoc(keepoutzone_map_, &minValK, nullptr, nullptr, nullptr, keepout_mask);
        cv::minMaxLoc(speedzone_map_, &minValS, nullptr, nullptr, nullptr, keepout_mask);
        auto message = std_msgs::msg::Float32MultiArray();
        message.data = {static_cast<float>(minValK/255.0), static_cast<float>(minValS/255.0)}; 
        publisher_->publish(message);
    }
    catch (const std::exception &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Could not transform 'map' to 'base_link': %s", ex.what());
    }
    
}

void ZoneTracker::current_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
    try
    {
        double x = msg.get()->pose.position.x;
        double y = msg.get()->pose.position.y;
        double yaw = quaternion_to_yaw(msg.get()->pose.orientation);

        Eigen::Matrix2d rotation_matrix;
        rotation_matrix << std::cos(yaw), -std::sin(yaw), std::sin(yaw), std::cos(yaw);
        Eigen::Vector2d translation(x, y);

        std::vector<Eigen::Vector2d> map_corners;
        for (const auto &corner : local_corners)
        {
            map_corners.push_back(rotation_matrix * corner + translation);
        }
        // Publish markers
        publish_marker(map_corners, "keepout and spped zones", 0, {1.0, 0.0, 0.0});  // Red color for keepout zone

        std::vector<cv::Point> speed_map_points;
        std::vector<cv::Point> keepout_map_points;
        for (const auto &corner : map_corners)
        {
            speed_map_points.push_back(convert_pose_to_map_coords(corner, resolutions[1], origins[1].x(), origins[1].y(), speedzone_map_.rows));
            keepout_map_points.push_back(convert_pose_to_map_coords(corner, resolutions[0], origins[0].x(), origins[0].y(), keepoutzone_map_.rows));
        }



        cv::Mat keepout_mask = cv::Mat::zeros(keepoutzone_map_.size(), CV_8UC1);
        cv::Mat speed_mask = cv::Mat::zeros(keepoutzone_map_.size(), CV_8UC1);

        cv::fillPoly(keepout_mask, std::vector<std::vector<cv::Point>>{keepout_map_points}, cv::Scalar(255));
        cv::fillPoly(speed_mask, std::vector<std::vector<cv::Point>>{speed_map_points}, cv::Scalar(255));
        // cv::imwrite("keepout_mask.pgm", keepout_mask);
        double minValK, minValS;
        cv::minMaxLoc(keepoutzone_map_, &minValK, nullptr, nullptr, nullptr, keepout_mask);
        cv::minMaxLoc(speedzone_map_, &minValS, nullptr, nullptr, nullptr, keepout_mask);
        // std::cout << "MinVals: (" << minValK << ", " << minValS << ')' << std::endl;
        auto message = std_msgs::msg::Float32MultiArray();
        message.data = {static_cast<float>(minValK/255.0), static_cast<float>(minValS/255.0)}; 
        publisher_->publish(message);
    }
    catch (const std::exception &ex)
    {
        RCLCPP_WARN(this->get_logger(), "Could not transform 'map' to 'base_link': %s", ex.what());
    }
    
}

void ZoneTracker::publish_marker(const std::vector<Eigen::Vector2d> &corners, const std::string &marker_ns, int id, const std::array<float, 3> &color)
{
    auto marker = visualization_msgs::msg::Marker();
    marker.header.frame_id = "map";
    marker.header.stamp = this->now();
    marker.ns = marker_ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = visualization_msgs::msg::Marker::ADD;

    // Convert cv::Points to geometry_msgs::msg::Point and add to marker
    for (const auto &corner : corners)
    {
        geometry_msgs::msg::Point geom_point;
        geom_point.x = corner.x();
        geom_point.y = corner.y();
        geom_point.z = 0.0;
        marker.points.push_back(geom_point);
    }

    // Close the polygon by adding the first point again
    marker.points.push_back(marker.points.front());

    // Set marker color (RGBA)
    marker.color.r = color[0];
    marker.color.g = color[1];
    marker.color.b = color[2];
    marker.color.a = 1.0;

    marker.scale.x = 0.1;  // Line width

    marker_publisher_->publish(marker);
}


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<ZoneTracker>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}

