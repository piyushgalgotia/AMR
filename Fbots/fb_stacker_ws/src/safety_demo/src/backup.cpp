#include <vector>
#include <string>
#include <map>
#include <memory>
#include <cmath>
#include <iostream>

#include <sqlite3.h>
#include "visualization_msgs/msg/marker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"

//============================
// Used Structures
//==========================
struct ZoneParameters {
    float a;
    float b;
    float i1;
    float i2;
    float o1;
    float o2;
};

struct Policy {
    int id;
    std::string field_type;
    std::string description;
    float max_speed;
    std::string direction;
    ZoneParameters warning_zone;
    ZoneParameters danger_zone;

    bool operator < (const Policy& pt) const
    {
        return max_speed < pt.max_speed;
    }
};

struct LiDARConfig {
    int lidar_id;
    std::string topic;
    std::string shape_type;
    float x_offset;
    float y_offset;
    float theta;
    float theta_N;
    std::string description;
};

//========================================
// Class Definition ( FieldDetector )
//=======================================

class FieldDetector : public rclcpp::Node
{
public:
    FieldDetector(const std::vector<std::string>& lidar_topics);
    ~FieldDetector();

    //==========================
    // Load configs and policies
    //========================
    void load_Policies();
    void load_LiDARConfigs();

    //=========================
    // utils
    //=======================
    Policy get_Current_Policy(float current_speed, const std::string& direction, int lidar_id);
    std::vector<std::pair<double, double>> define_field_polygon(const std::string& shape_type, const ZoneParameters& params, float theta, float x_offset_, float y_offset_);

    bool isPointInPolygon(const std::vector<std::pair<double, double>>& polygon, std::pair<double, double>);

    std::pair<double, double> polarToCartesian(double range, double angle);

    void check_for_status_in_all_lidars_and_perform_action();

    //=========================
    // Callbacks
    //=======================
    
    // lidar 
    void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg, std::string topic);

    // current velocity from odometry/filtered
    void get_current_velocity_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

    // Pickdrop switch
    void bopt_pickdrop_callback(const std_msgs::msg::String::SharedPtr msg);

    // Safety Switch
    void safety_turnoff_callback(const std_msgs::msg::String::SharedPtr msg);
    // void safety_turnon_callback(const std_msgs::msg::String::SharedPtr msg);

    //===========================================
    // Subscriber and Publishers ( Variables )
    //=========================================

    // Subscribers
    std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> lidar_subscriptions;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr current_velocity_subscriber;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_turnoff_subscriber;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bopt_pickdrop_subscriber;  // specific to bopt

    // Publishers
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_status_publisher;
    // rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher;

    // Flags and velocity 
    std::map<int, std::string> status_map;
    bool isSafetyTurnOff;
    bool pickdrop;

    geometry_msgs::msg::Twist current_velocity;
    std_msgs::msg::String status;

    // Database
    sqlite3* db;
    std::map<int, std::multiset<Policy>> policies;
    std::map<std::string, LiDARConfig> lidar_configs;

    Policy selected_policy_;  // Store the modified policy for LiDAR 1
};

//======================
// Constructor Call
//====================

FieldDetector::FieldDetector(const std::vector<std::string>& lidar_topics)
    : Node("lidar_listener"), isSafetyTurnOff(false), pickdrop(false)
{
    // RCLCPP_INFO(this->get_logger(), "Initializing FieldDetector node.");

    // Initialize configurations for lidars and load corresponding policies from database.
    int rc = sqlite3_open("/home/nvidia/safety_ws/src/ldlidar_stl_ros2/config/amr_policies_01.db", &db);

    if (rc) {
        RCLCPP_ERROR(this->get_logger(), "Can't open database 01: %s", sqlite3_errmsg(db));
        return;
    } else {
        // RCLCPP_INFO(this->get_logger(), "Opened database successfully");
    }

    load_Policies();
    // RCLCPP_INFO(this->get_logger(), "Policies loaded.");

    load_LiDARConfigs();
    // RCLCPP_INFO(this->get_logger(), "LiDAR configurations loaded.");


    // Doing the subscriptions.

    for (const auto& topic : lidar_topics) {
        // RCLCPP_INFO(this->get_logger(), "Subscribing to LiDAR topic: %s", topic.c_str());
        lidar_subscriptions.push_back(this->create_subscription<sensor_msgs::msg::LaserScan>(
            topic, 10, [this, topic](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
                lidar_callback(msg, topic);
            }));
    }

    current_velocity_subscriber = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", 10, std::bind(&FieldDetector::get_current_velocity_callback, this, std::placeholders::_1));
    
    bopt_pickdrop_subscriber = this->create_subscription<std_msgs::msg::String>(
        "/byd/safety", 10, std::bind(&FieldDetector::bopt_pickdrop_callback, this, std::placeholders::_1));

    safety_turnoff_subscriber = this->create_subscription<std_msgs::msg::String>(
        "safety_turnoff", 10, std::bind(&FieldDetector::safety_turnoff_callback, this, std::placeholders::_1));

    // Doing the publications.

    // velocity_publisher = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel_remapped", 10);

    safety_status_publisher = this->create_publisher<std_msgs::msg::String>("safety_status", 10);

    // RCLCPP_INFO(this->get_logger(), "FieldDetector node initialized.");
}

//=====================================================================
// Destructor to handle database closing ( if by mistake left open ).
//=====================================================================

FieldDetector::~FieldDetector() {
    // RCLCPP_INFO(this->get_logger(), "Destructor called");
    sqlite3_close(db);
}

//============================================
// Database loading function definitions.
//========================================


// Function Definition for Lidar Configuration loading.

void FieldDetector::load_LiDARConfigs() {
    // RCLCPP_INFO(this->get_logger(), "load_LidarConfigs called"); 

    sqlite3_stmt* stmt;
    const char* sql = "SELECT lidar_id, topic, shape_type, description FROM lidar";
    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to prepare statement: %s", sqlite3_errmsg(db));
        return;
    }

    while (sqlite3_step(stmt) == SQLITE_ROW) {
        LiDARConfig config;
        config.lidar_id = sqlite3_column_int(stmt, 0);
        config.topic = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
        config.shape_type = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 2));
        config.description = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 3));
        lidar_configs[config.topic] = config;

        RCLCPP_INFO(this->get_logger(), "Loaded LiDAR config: ID=%d, Topic=%s, Shape=%s, Description=%s",
                     config.lidar_id, config.topic.c_str(), config.shape_type.c_str(), config.description.c_str());
    }

    sqlite3_finalize(stmt);
}

// Function Definition for policy loading.

void FieldDetector::load_Policies() {
    // RCLCPP_INFO(this->get_logger(),"load_Policies called.");
    sqlite3_stmt* stmt;

    const char* sql = "SELECT p1.policy_id, p1.lidar_id, p1.description, p1.max_speed, p1.direction, "
                      "p1.a, p1.b, p1.i1, p1.i2, p1.o1, p1.o2, "
                      "p2.a AS a1, p2.b AS b1, p2.i1 AS i11, p2.i2 AS i21, p2.o1 AS o11, p2.o2 AS o21 "
                      "FROM policy AS p1 "
                      "INNER JOIN policy AS p2 "
                      "ON p1.max_speed = p2.max_speed "
                      "AND p1.direction = p2.direction "
                      "AND p1.lidar_id = p2.lidar_id " 
                      "WHERE p1.field_type = 'Warning' "
                      "AND p2.field_type = 'Danger'";

    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to prepare statement: %s", sqlite3_errmsg(db));
        return;
    }

    while (sqlite3_step(stmt) == SQLITE_ROW) {
        Policy policy;
        policy.id = sqlite3_column_int(stmt, 0);
        int lidar_id = sqlite3_column_int(stmt, 1);
        // policy.field_type = sqlite3_column_int(stmt, 2);
        policy.description = reinterpret_cast<const char*>(sqlite3_column_text(stmt,2));
        policy.max_speed = sqlite3_column_double(stmt, 3);
        policy.direction = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 4));

        // Warning Zone Parameters
        policy.warning_zone.a = sqlite3_column_double(stmt, 5) * 0.01;
        policy.warning_zone.b = sqlite3_column_double(stmt, 6) * 0.01;
        policy.warning_zone.i1 = sqlite3_column_double(stmt, 7) * 0.01;
        policy.warning_zone.i2 = sqlite3_column_double(stmt, 8) * 0.01;
        policy.warning_zone.o1 = sqlite3_column_double(stmt, 9) * 0.01;
        policy.warning_zone.o2 = sqlite3_column_double(stmt, 10) * 0.01;

        // Danger Zone Parameters
        policy.danger_zone.a = sqlite3_column_double(stmt, 11) * 0.01;
        policy.danger_zone.b = sqlite3_column_double(stmt, 12) * 0.01;
        policy.danger_zone.i1 = sqlite3_column_double(stmt, 13) * 0.01;
        policy.danger_zone.i2 = sqlite3_column_double(stmt, 14) * 0.01;
        policy.danger_zone.o1 = sqlite3_column_double(stmt, 15) * 0.01;
        policy.danger_zone.o2 = sqlite3_column_double(stmt, 16) * 0.01;

        policies[lidar_id].insert(policy);
        // RCLCPP_INFO(this->get_logger(),"Lidar is %d, policy is %d and o1 is (%f, %f)",lidar_id, policy.id, policy.warning_zone.o1, policy.danger_zone.o1);
        RCLCPP_INFO(this->get_logger(), "Loaded policy: ID=%d, LiDAR ID=%d, Description=%s, Max Speed=%.2f, Direction=%s, warning params: %f, %f, %f, %f, %f, %f, danger params: %f, %f, %f, %f, %f, %f",
                     policy.id, lidar_id, policy.description.c_str(), policy.max_speed, policy.direction.c_str(), policy.warning_zone.a, policy.warning_zone.b, policy.warning_zone.i1, policy.warning_zone.i2, policy.warning_zone.o1, policy.warning_zone.o2, policy.danger_zone.a, policy.danger_zone.b, policy.danger_zone.i1, policy.danger_zone.i2, policy.danger_zone.o1, policy.danger_zone.o2);
    }

    sqlite3_finalize(stmt);
}

// Function Definition for getting the Current velocity callback.

void FieldDetector::get_current_velocity_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    current_velocity = msg->twist.twist;
    // RCLCPP_INFO(this->get_logger(), "Current velocity updated: Linear=%.2f, Angular=%.2f",
                //  current_velocity.linear.x, current_velocity.angular.z);
} 

// Function Definition for Bopt Pickdrop Callback

void FieldDetector::bopt_pickdrop_callback(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data == "pickdrop") {
        // RCLCPP_INFO(this->get_logger(), "Pickdrop mode activated. Triggering small field zone for LiDAR 1.");
        pickdrop = true;

        // Select the specific small field zone from the database for LiDAR 1
        if (policies.find(1) != policies.end()) {
            auto& lidar_policies = policies[1];
            for (const auto& policy : lidar_policies) {
                // Look for a policy with a description that matches the pickdrop scenario
                if (policy.description == "Pickdrop Zone") {
                    // Store the modified policy in selected_policy_
                    selected_policy_ = policy;
                    break;
                }
            }
        }
    }
}

void FieldDetector::safety_turnoff_callback(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data == "TurnOff") {
        // RCLCPP_INFO(this->get_logger(), "Safety turn-off activated.");
        isSafetyTurnOff = true;
    } else {
        // RCLCPP_INFO(this->get_logger(), "Safety turn-off deactivated.");
        isSafetyTurnOff = false;
    }
}

// Lidar Callback function 

void FieldDetector::lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg, std::string topic)
{
    // RCLCPP_INFO(this->get_logger(), "LiDAR callback triggered for topic: %s", topic.c_str());

    if (lidar_configs.find(topic) == lidar_configs.end()) {
        RCLCPP_WARN(this->get_logger(), "No configuration found for LiDAR topic: %s", topic.c_str());
        return;
    }

    const auto& config = lidar_configs[topic];
    const auto& lidar_id = config.lidar_id;
    const auto& shape_type = config.shape_type;
    std::string direction = (current_velocity.linear.x + 1e-9 >= 0) ? "forward" : "reverse";

    RCLCPP_INFO(this->get_logger(), "direction is: %s", direction.c_str());


    Policy current_policy;

    // RCLCPP_INFO(this->get_logger(),"debug3.");

    // Ensure other LiDARs work as usual, and only LiDAR 1 uses pickdrop mode
    if (pickdrop && lidar_id == 1) {
        // Use the selected small field zone for LiDAR 1
        current_policy = selected_policy_;
        // RCLCPP_INFO(this->get_logger(), "Using pickdrop policy for LiDAR ID %d", lidar_id);
    } else {
        // Get the normal policy from the database
        current_policy = get_Current_Policy(std::abs(current_velocity.linear.x), direction, lidar_id);
        // RCLCPP_INFO(this->get_logger(), "Using normal policy for LiDAR ID %d", lidar_id);
    }

    // RCLCPP_INFO(this->get_logger(), "current policy id : %d", current_policy.id);

    int danger_zone_count = 0;
    int warning_zone_count = 0;

    if (current_policy.id != -1){

        // Define field polygons
        auto stop_safety = define_field_polygon(shape_type, current_policy.danger_zone, config.theta, config.x_offset, config.y_offset);
        auto slow_safety = define_field_polygon(shape_type, current_policy.warning_zone, config.theta, config.x_offset, config.y_offset);


        for (size_t i = 0; i < msg->ranges.size(); ++i)
        {
            double range = msg->ranges[i];
            if (range < msg->range_min || range > msg->range_max || range <= 0.15) continue;

            double angle = msg->angle_min + i * msg->angle_increment;
            std::pair<double, double> p = polarToCartesian(range, angle);

            if (!isSafetyTurnOff)
            {
                if (isPointInPolygon(stop_safety, p))
                {
                    danger_zone_count++;
                }
                else if (isPointInPolygon(slow_safety, p))
                {
                    warning_zone_count++;
                }
            }
        }
    } 



    // RCLCPP_INFO(this->get_logger(), "LiDAR ID %d - Danger Zone Count: %d, Warning Zone Count: %d",
                //  lidar_id, danger_zone_count, warning_zone_count);

    if (danger_zone_count >= 5) {
        RCLCPP_WARN(this->get_logger(), "LiDAR %s detected an obst  acle in the danger zone. Danger Zone Count: %d", topic.c_str(), danger_zone_count);
        status_map[lidar_id] = "danger zone";
    } else if (warning_zone_count >= 5) {
        RCLCPP_WARN(this->get_logger(), "LiDAR %s detected an obstacle in the warning zone. Warning Zone Count: %d", topic.c_str(), warning_zone_count);
        status_map[lidar_id] = "warning zone";
    } else {
        status_map[lidar_id] = "safe";
    }
    // RCLCPP_INFO(this->get_logger(),"debug7.");

    check_for_status_in_all_lidars_and_perform_action();

    // RCLCPP_INFO(this->get_logger(), "Publishing safety status: %s", status.data.c_str());
}

//============================
// Utils definitions
//========================

Policy FieldDetector::get_Current_Policy(float current_speed, const std::string& direction, int lidar_id) {
    // RCLCPP_INFO(this->get_logger(), "Getting current policy for LiDAR ID %d, Speed: %.2f, Direction: %s",
                //  lidar_id, current_speed, direction.c_str());

    const auto& lidar_policies = policies.at(lidar_id);
    for (const auto& policy : lidar_policies) {
        if (policy.max_speed >= current_speed && policy.direction == direction) {
            return policy;
        }
    }

     // No matching policy found, return a default Policy with id = -1
    Policy default_policy;
    default_policy.id = -1; // Indicates an invalid policy
    default_policy.max_speed = 0.0;
    default_policy.direction = "";
    default_policy.description = "Default Policy";
    // Initialize other fields as needed
    return default_policy;
}

// Field Polygon Generator function.

std::vector<std::pair<double, double>> FieldDetector::define_field_polygon(const std::string& shape_type, const ZoneParameters& params, float theta, float x_offset_, float y_offset_)

{
    std::vector<std::pair<double, double>> polygon;
    
    polygon.clear();

    // RCLCPP_INFO(this-> get_logger(), "shape type is : %s", shape_type.c_str());

    if (shape_type == "Rectangle")
    {
        // Define rectangle corners in local frame
        std::vector<std::pair<double, double>> points = {
            {-params.a / 2.0, -params.b / 2.0},
            { params.a / 2.0, -params.b / 2.0},
            { params.a / 2.0,  params.b / 2.0},
            {-params.a / 2.0,  params.b / 2.0},
            {-params.a / 2.0, -params.b / 2.0} // Closing the polygon
        };
        polygon = points;
    }
    else if (shape_type == "L-Shape")
    
    {
        // Define L-shaped polygon in local frame
        std::vector<std::pair<double, double>> points = {
            {0, 0},          // P1
            {params.i1, 0},       // P2
            {params.i1, params.o1},    // P3
            {-params.o2, params.o1},   // P4
            {-params.o2, -params.i2},  // P5
            {0, -params.i2},      // P6
            {0, 0}           // P7 (Closing the polygon)
        };

        polygon = points;
    }
    else if (shape_type == "Mirror L-Shape")
    {
        // Define Mirror L-shaped polygon in local frame
        std::vector<std::pair<double, double>> points = {
            {0, 0},             // P1
            {-params.i1, 0},         // P2
            {-params.i1, params.o1},      // P3
            {params.o2, params.o1},       // P4
            {params.o2, -params.i2},      // P5
            {0, -params.i2},         // P6
            {0, 0}              // P7 (Closing the polygon)
        };
        polygon = points;
    }
    else
    {
        RCLCPP_WARN(this->get_logger(), "Unknown field_type '%s'. Defaulting to rectangle.", shape_type.c_str());
        // Default to rectangle
        std::vector<std::pair<double, double>> points = {
            {-params.a / 2.0, -params.b / 2.0},
            { params.a / 2.0, -params.b / 2.0},
            { params.a / 2.0,  params.b / 2.0},
            {-params.a / 2.0,  params.b / 2.0},
            {-params.a / 2.0, -params.b / 2.0} // Closing the polygon
        };
        polygon = points;
    }

    std::vector<std::pair<double, double>> transformed_polygon;

    // Rotate and translate the polygon points

    transformed_polygon.clear();

    auto cos_theta = std::cos(theta);
    auto sin_theta = std::sin(theta);

    for(const auto & point : polygon)
    {
        double rotated_x = cos_theta * point.first - sin_theta * point.second + x_offset_;
        double rotated_y = sin_theta * point.first + cos_theta * point.second + y_offset_;
        transformed_polygon.emplace_back(rotated_x, rotated_y);
    }

    return transformed_polygon;
}

void FieldDetector::check_for_status_in_all_lidars_and_perform_action()
{
    bool any_danger = false;
    bool any_warning = false;

    for ( const auto& status : status_map) {
        // RCLCPP_INFO(this->get_logger(), "LiDAR ID %d status: %s", status.first, status.second.c_str());
        if (status.second == "danger zone") {
            any_danger = true;
            break;
        }
        if (status.second == "warning zone") {
            any_warning = true;
        }
    }

    if (any_danger) {
        //publish danger
        status.data = "danger";
        safety_status_publisher -> publish(status);
        RCLCPP_INFO(this->get_logger(), "Published safety status: danger");

    } else if (any_warning) {
        //publish warning
        status.data = "warning";
        safety_status_publisher -> publish(status);
        RCLCPP_INFO(this->get_logger(), "Published safety status: warning");
    } else {
        //publish safe
        status.data = "safe";
        safety_status_publisher -> publish(status);
        RCLCPP_INFO(this->get_logger(), "Published safety status: safe");
    }
}

// Fetch the Lidar Topics to make the subscriptions for lidars.

std::vector<std::string> getLidarTopics(sqlite3* db) {
    std::vector<std::string> topics;
    sqlite3_stmt* stmt;
    const char* sql = "SELECT topic FROM lidar";
    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to prepare statement: %s", sqlite3_errmsg(db));
        return topics;
    }

    while (sqlite3_step(stmt) == SQLITE_ROW) {
        std::string topic = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 0));
        topics.push_back(topic);
        // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Loaded LiDAR topic: %s", topic.c_str());
    }

    sqlite3_finalize(stmt);
    return topics;
}

std::pair<double, double> FieldDetector::polarToCartesian(double range, double angle) {
    std::pair<double, double> p;
    p.first = range * cos(angle);
    p.second = range * sin(angle);
    return p;
}

bool FieldDetector::isPointInPolygon(const std::vector<std::pair<double, double>>& transformed_polygon, std::pair<double, double> point)
{
    bool inside = false;
    size_t n = transformed_polygon.size();
    for (size_t i = 0, j = n - 1; i < n; j = i++)
    {
        double xi = transformed_polygon[i].first, yi = transformed_polygon[i].second;
        double xj = transformed_polygon[j].first, yj = transformed_polygon[j].second;

        bool intersect = ((yi > point.second) != (yj > point.second)) &&
                            (point.first < (xj - xi) * (point.second - yi) / ((yj - yi) + 1e-9) + xi); // Added epsilon to avoid division by zero
        if (intersect)
            inside = !inside;
    }
    return inside;
}

// Main Function

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    // RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Starting FieldDetector node.");

    sqlite3* db;
    int rc = sqlite3_open("/home/nvidia/safety_ws/src/ldlidar_stl_ros2/config/amr_policies_01.db", &db);
    if (rc) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Can't open database 00: %s", sqlite3_errmsg(db));
        return 1;
    }
    std::vector<std::string> lidar_topics = getLidarTopics(db);
    sqlite3_close(db);

    auto node = std::make_shared<FieldDetector>(lidar_topics);
    
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
