#include <vector>
#include <string>
#include <map>
#include <memory>
#include <cmath>
#include <iostream>
#include <set> // Added for std::multiset
#include <mutex> // Added for std::mutex

#include <sqlite3.h>
#include "visualization_msgs/msg/marker.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/float64.hpp"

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
    float angular_max_speed;
    std::string direction;
    std::string angular_direction;
    ZoneParameters warning_zone;
    ZoneParameters danger_zone;

    bool operator< (const Policy& pt) const
    {
        if (max_speed != pt.max_speed)
            return max_speed < pt.max_speed;
        if (angular_max_speed != pt.angular_max_speed)
            return angular_max_speed < pt.angular_max_speed;
        if (direction != pt.direction)
            return direction < pt.direction;
        return angular_direction < pt.angular_direction;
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
    // Utils
    //=======================
    Policy get_Current_Policy(float current_linear_speed, float current_angular_speed, const std::string& direction, const std::string& angular_direction, int lidar_id);
    
    #include <utility>  // for std::pair

    std::pair<Policy, Policy> get_Current_Policies(float current_linear_speed,
                                                float current_angular_speed,
                                                const std::string &direction,
                                                const std::string &angular_direction,
                                                int lidar_id);

    std::vector<std::pair<double, double>> define_field_polygon(const std::string& shape_type, const ZoneParameters& params, float theta, float theta_N, float x_offset_, float y_offset_);

    bool isPointInPolygon(const std::vector<std::pair<double, double>>& polygon, std::pair<double, double>);

    std::pair<double, double> polarToCartesian(double range, double angle);

    void check_for_status_in_all_lidars_and_perform_action();

    //=========================
    // Callbacks
    //=======================

    // LiDAR 
    void lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg, const std::string& topic);

    // Current velocity from odometry/filtered
    void get_current_velocity_callback(const nav_msgs::msg::Odometry::SharedPtr msg);

    // Pickdrop switch
    void bopt_pickdrop_callback(const std_msgs::msg::String::SharedPtr msg);

    // Safety Switch
    void safety_turnoff_callback(const std_msgs::msg::String::SharedPtr msg);

    //===========================================
    // Subscriber and Publishers ( Variables )
    //=========================================

    // Subscribers
    std::vector<rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr> lidar_subscriptions;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr current_velocity_subscriber;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr safety_turnoff_subscriber;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr bopt_pickdrop_subscriber;  // specific to bopt

    // Publishers
    std::map<std::string, rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr> marker_publishers; // Map topic to publisher

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_status_publisher;
    // rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_publisher;

    // Subscribers for the incoming velocity commands
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr velocity_subscriber_; // Corrected


    // Publishers for the remapped (modified) velocity commands
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_remapped_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr velocity_remapped_publisher_;

    // Callback functions
    void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
    void velocityCallback(const std_msgs::msg::Float64::SharedPtr msg);
    // Mutex for thread-safe access
    std::mutex velocity_mutex_;
    std::mutex selected_policy_mutex_;
    std::mutex pickdrop_mutex_;
    // Stored velocity commands
    geometry_msgs::msg::Twist current_cmd_vel_;
    std_msgs::msg::Float64 current_velocity_msg_;

    // Mutexes for thread-safe access
    std::mutex cmd_vel_mutex_;
    std::mutex velocity_msg_mutex_;
    void publish_modified_velocities();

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

    // Mutex for thread-safe access to status_map
    std::mutex status_map_mutex;
};

//======================
// Constructor Call
//======================

FieldDetector::FieldDetector(const std::vector<std::string>& lidar_topics)
    : Node("lidar_listener"), isSafetyTurnOff(false), pickdrop(false)
{
    // RCLCPP_INFO(this->get_logger(), "Initializing FieldDetector node.");

    // Initialize configurations for lidars and load corresponding policies from database.
    int rc = sqlite3_open("src/safety_demo/config/bopt_2000.db", &db);

    if (rc) {
        RCLCPP_ERROR(this->get_logger(), "Can't open database 01: %s", sqlite3_errmsg(db));
        return;
    } else {
        // RCLCPP_INFO(this->get_logger(), "Opened database successfully");
    }

    load_Policies();
    load_LiDARConfigs();

    // Initialize status_map with "safe" for all LiDARs
    for (const auto& [topic, config] : lidar_configs) {
        status_map[config.lidar_id] = "safe";
    }

    // Create separate publishers for each LiDAR
    for (const auto& [topic, config] : lidar_configs) {
        // Define unique topic names for visualization markers per LiDAR
        std::string marker_topic_warning = "visualization_marker_" + std::to_string(config.lidar_id) + "_warning";
        std::string marker_topic_danger = "visualization_marker_" + std::to_string(config.lidar_id) + "_danger";

        // Create publishers for warning and danger zones
        marker_publishers[marker_topic_warning] = this->create_publisher<visualization_msgs::msg::Marker>(marker_topic_warning, 10);
        marker_publishers[marker_topic_danger] = this->create_publisher<visualization_msgs::msg::Marker>(marker_topic_danger, 10);

        RCLCPP_INFO(this->get_logger(), "Created marker publishers for LiDAR ID %d on topics: %s, %s",
                    config.lidar_id, marker_topic_warning.c_str(), marker_topic_danger.c_str());
    }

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

    // **Removed single Marker Publisher**
    // marker_publisher = this->create_publisher<visualization_msgs::msg::Marker>("visualization_marker", 10);

    // RCLCPP_INFO(this->get_logger(), "FieldDetector node initialized.");
    // Create the cmd_vel subscriber
    cmd_vel_subscriber_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel",
        10,
        std::bind(&FieldDetector::cmdVelCallback, this, std::placeholders::_1)
    );

    // Create the cmd_vel_remapped publisher
    cmd_vel_remapped_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
        "/cmd_vel_remapped",
        10
    );

    // Subscribe to /velocity
    velocity_subscriber_ = this->create_subscription<std_msgs::msg::Float64>(
        "/velocity",
        10,
        std::bind(&FieldDetector::velocityCallback, this, std::placeholders::_1)
    );

    // Publisher for /velocity_remapped
    velocity_remapped_publisher_ = this->create_publisher<std_msgs::msg::Float64>(
        "/velocity_remapped",
        10
    );
    
    RCLCPP_INFO(this->get_logger(), "FieldDetector node initialized with velocity remapping.");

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
    const char* sql = "SELECT lidar_id, topic, shape_type, x_offset, y_offset, theta, theta_N, description FROM lidar";
    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to prepare statement: %s", sqlite3_errmsg(db));
        return;
    }

    while (sqlite3_step(stmt) == SQLITE_ROW) {
        LiDARConfig config;
        config.lidar_id     = sqlite3_column_int(stmt, 0);
        config.topic        = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 1));
        config.shape_type   = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 2));
        config.x_offset     = static_cast<float>(sqlite3_column_double(stmt, 3));
        config.y_offset     = static_cast<float>(sqlite3_column_double(stmt, 4));
        config.theta        = (static_cast<float>(sqlite3_column_double(stmt, 5)))* M_PI / 180.0;; // Conversion here
        config.theta_N      = static_cast<float>(sqlite3_column_double(stmt, 6));
        config.description  = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 7));

        lidar_configs[config.topic] = config;

        RCLCPP_INFO(this->get_logger(), 
            "Loaded LiDAR config: ID=%d, topic=%s, shape=%s, x_offset=%.2f, y_offset=%.2f, theta=%.2f, theta_N=%.2f, description=%s",
            config.lidar_id,
            config.topic.c_str(),
            config.shape_type.c_str(),
            config.x_offset,
            config.y_offset,
            config.theta,
            config.theta_N,
            config.description.c_str()
        );
    }

    sqlite3_finalize(stmt);
}



// Function Definition for policy loading.

void FieldDetector::load_Policies() {
    // RCLCPP_INFO(this->get_logger(),"load_Policies called.");
    sqlite3_stmt* stmt;

    

    const char* sql = "SELECT policy_id, lidar_id, field_type, description, max_speed, angular_max_speed, direction, angular_direction, a, b, i1, i2, o1, o2 FROM policy WHERE field_type IN ('Warning', 'Danger')";



    if (sqlite3_prepare_v2(db, sql, -1, &stmt, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(this->get_logger(), "Failed to prepare statement: %s", sqlite3_errmsg(db));
        return;
    }

    while (sqlite3_step(stmt) == SQLITE_ROW) {
    Policy policy;
    policy.id = sqlite3_column_int(stmt, 0);  // policy_id
    int lidar_id = sqlite3_column_int(stmt, 1); // lidar_id
   
    // Extract field_type, now at index 2.
    const char* rawFieldType = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 2));
    policy.field_type = rawFieldType ? rawFieldType : "";
   
    policy.description = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 3));
    policy.max_speed = sqlite3_column_double(stmt, 4);
    policy.angular_max_speed = sqlite3_column_double(stmt, 5);
    policy.direction = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 6));
    policy.angular_direction = reinterpret_cast<const char*>(sqlite3_column_text(stmt, 7));

    // The parameters for the zone.
    // For both Danger and Warning, we are reading the same numeric columns.
    // You need to decide how to store these based on field_type.
    double a = sqlite3_column_double(stmt, 8);
    double b = sqlite3_column_double(stmt, 9);
    double i1 = sqlite3_column_double(stmt, 10);
    double i2 = sqlite3_column_double(stmt, 11);
    double o1 = sqlite3_column_double(stmt, 12);
    double o2 = sqlite3_column_double(stmt, 13);
   
    // Multiply by 0.01 if needed.
    if (policy.field_type == "Danger") {
        policy.danger_zone.a = a * 0.01;
        policy.danger_zone.b = b * 0.01;
        policy.danger_zone.i1 = i1 * 0.01;
        policy.danger_zone.i2 = i2 * 0.01;
        policy.danger_zone.o1 = o1 * 0.01;
        policy.danger_zone.o2 = o2 * 0.01;
    }
    else if (policy.field_type == "Warning") {
        policy.warning_zone.a = a * 0.01;
        policy.warning_zone.b = b * 0.01;
        policy.warning_zone.i1 = i1 * 0.01;
        policy.warning_zone.i2 = i2 * 0.01;
        policy.warning_zone.o1 = o1 * 0.01;
        policy.warning_zone.o2 = o2 * 0.01;
    }
   
    policies[lidar_id].insert(policy);
    RCLCPP_INFO(this->get_logger(),
                "Loaded policy: ID=%d, LiDAR ID=%d, field_type=%s, max_speed=%.2f, angular_max_speed=%.2f, direction=%s, angular_direction=%s",
                policy.id, lidar_id, policy.field_type.c_str(), policy.max_speed, policy.angular_max_speed,
                policy.direction.c_str(), policy.angular_direction.c_str());
    }


    sqlite3_finalize(stmt);
}


// Function Definition for Bopt Pickdrop Callback

void FieldDetector::bopt_pickdrop_callback(const std_msgs::msg::String::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(selected_policy_mutex_);
    std::lock_guard<std::mutex> lock_pickdrop(pickdrop_mutex_);

    if (msg->data == "pickdrop") {
        pickdrop = true;
        RCLCPP_INFO(this->get_logger(), "Pickdrop mode activated.");

        // Select the specific small field zone from the database for LiDAR 3
        if (policies.find(3) != policies.end()) {
            auto& lidar_policies = policies[3];
            bool policy_found = false;
            for (const auto& policy : lidar_policies) {
                if (policy.description == "Pickdrop Zone") {
                    selected_policy_ = policy;
                    policy_found = true;
                    RCLCPP_INFO(this->get_logger(), "Selected Pickdrop Policy ID: %d for LiDAR 3", policy.id);
                    break;
                }
            }
            if (!policy_found) {
                RCLCPP_WARN(this->get_logger(), "Pickdrop Zone policy not found for LiDAR 3.");
            }
        } else {
            RCLCPP_WARN(this->get_logger(), "No policies found for LiDAR ID 3.");
        }

    } else if (msg->data == "normal") {
        if (pickdrop) {
            pickdrop = false;
            selected_policy_ = Policy(); // Reset to default
            RCLCPP_WARN(this->get_logger(), "Pickdrop mode deactivated. Returning to normal operation.");
        } else {
            RCLCPP_WARN(this->get_logger(), "Received 'normal' message, but pickdrop mode was not active.");
        }
    } else {
        RCLCPP_WARN(this->get_logger(), "Received unknown message on /byd/safety: '%s'", msg->data.c_str());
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

// //callback for getting velocity from odometry
// void FieldDetector::get_current_velocity_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
//     current_velocity = msg->twist.twist;
    
//     // RCLCPP_INFO(this->get_logger(), "Current velocity updated: Linear=%.2f, Angular=%.2f",
//                 //  current_velocity.linear.x, current_velocity.angular.z);
// } 

// Utility function to round to two decimal places
inline float roundToTwoDecimals(float value) {
    return std::round(value * 100.0f) / 100.0f;
}

void FieldDetector::get_current_velocity_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(velocity_mutex_);

    // Round linear velocities
    current_velocity.linear.x = roundToTwoDecimals(msg->twist.twist.linear.x);
    current_velocity.linear.y = roundToTwoDecimals(msg->twist.twist.linear.y);
    current_velocity.linear.z = roundToTwoDecimals(msg->twist.twist.linear.z);

    // Round angular velocities
    current_velocity.angular.x = roundToTwoDecimals(msg->twist.twist.angular.x);
    current_velocity.angular.y = roundToTwoDecimals(msg->twist.twist.angular.y);
    current_velocity.angular.z = roundToTwoDecimals(msg->twist.twist.angular.z);

    // Optional: Log the rounded velocities for debugging
    RCLCPP_DEBUG(this->get_logger(), "Rounded Current Velocity Updated: "
                                     "Linear -> x: %.2f, y: %.2f, z: %.2f | "
                                     "Angular -> x: %.2f, y: %.2f, z: %.2f",
                                     current_velocity.linear.x,
                                     current_velocity.linear.y,
                                     current_velocity.linear.z,
                                     current_velocity.angular.x,
                                     current_velocity.angular.y,
                                     current_velocity.angular.z);
}


// Callback for /cmd_vel
void FieldDetector::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(cmd_vel_mutex_);
    current_cmd_vel_ = *msg;     
}

// Callback for /velocity
void FieldDetector::velocityCallback(const std_msgs::msg::Float64::SharedPtr msg)
{
    std::lock_guard<std::mutex> lock(velocity_msg_mutex_);
    current_velocity_msg_ = *msg;   
}

// Function to modify and publish velocities based on current status
void FieldDetector::publish_modified_velocities()
{
    // Lock both mutexes to safely access the current velocities
    std::lock_guard<std::mutex> lock1(cmd_vel_mutex_);
    std::lock_guard<std::mutex> lock2(velocity_msg_mutex_);

    auto output_cmd_vel = std::make_shared<geometry_msgs::msg::Twist>(current_cmd_vel_);
    auto output_velocity = std::make_shared<std_msgs::msg::Float64>(current_velocity_msg_);

    std::string current_safety_status;
    {
        std::lock_guard<std::mutex> lock(status_map_mutex);
        current_safety_status = status.data;
    }

    if (isSafetyTurnOff) {
        // Publish unmodified velocities
        cmd_vel_remapped_publisher_->publish(*output_cmd_vel);
        velocity_remapped_publisher_->publish(*output_velocity);
        return;
    }

    if (current_safety_status == "danger") {
        // Zero out all velocities
        output_cmd_vel->linear.x = 0.0;
        output_cmd_vel->linear.y = 0.0;
        output_cmd_vel->linear.z = 0.0;
        output_cmd_vel->angular.x = 0.0;
        output_cmd_vel->angular.y = 0.0;
        output_cmd_vel->angular.z = 0.0;

        output_velocity->data = 0.0;
    }
    else if (current_safety_status == "warning") {
        // Reduce velocities to one-third
        output_cmd_vel->linear.x *= (1.0 / 3.0);
        output_cmd_vel->linear.y *= (1.0 / 3.0);
        output_cmd_vel->linear.z *= (1.0 / 3.0);
        output_cmd_vel->angular.x *= (1.0 / 3.0);
        output_cmd_vel->angular.y *= (1.0 / 3.0);
        output_cmd_vel->angular.z *= (1.0 / 3.0);

        output_velocity->data *= (1.0 / 3.0);
    }

    // Publish the modified velocities
    cmd_vel_remapped_publisher_->publish(*output_cmd_vel);
    velocity_remapped_publisher_->publish(*output_velocity);
}

// Lidar Callback function 
void FieldDetector::lidar_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg, const std::string &topic)
{
    if (lidar_configs.find(topic) == lidar_configs.end()) {
        RCLCPP_WARN(this->get_logger(), "No configuration found for LiDAR topic: %s", topic.c_str());
        return;
    }

    const auto &config = lidar_configs[topic];
    int lidar_id = config.lidar_id;
    const auto &shape_type = config.shape_type;

    // RCLCPP_INFO(this->get_logger(), "Processing LiDAR ID %d - Topic: %s", lidar_id, topic.c_str());
    // RCLCPP_INFO(this->get_logger(), "VL : %f, VA: %f.", current_velocity.linear.x, current_velocity.angular.z);

    // Determine driving directions based on current velocity
    std::string direction = (current_velocity.linear.x + std::numeric_limits<double>::epsilon() >= 0) ? "Forward" : "Reverse";
    std::string angular_direction = (current_velocity.angular.z + std::numeric_limits<double>::epsilon() >= 0) ? "Counter-Clockwise" : "Clockwise";
    // RCLCPP_INFO(this->get_logger(), "Determined Direction: %s, Angular Direction: %s", direction.c_str(), angular_direction.c_str());
    // Retrieve both policies: one for danger and one for warning.
    auto [danger_policy, warning_policy] = get_Current_Policies(std::abs(current_velocity.linear.x),
                                                                std::abs(current_velocity.angular.z),
                                                                direction,
                                                                angular_direction,
                                                                lidar_id);

    // Safely access pickdrop and selected_policy_
    bool current_pickdrop;
    Policy current_selected_policy;

    {
        std::lock_guard<std::mutex> lock_pickdrop(pickdrop_mutex_);
        std::lock_guard<std::mutex> lock_policy(selected_policy_mutex_);
        current_pickdrop = pickdrop;
        current_selected_policy = selected_policy_;
    }

    // Override policies if pickdrop is active and this is LiDAR 3
    if (current_pickdrop && lidar_id == 3 && current_selected_policy.id != -1) {
        danger_policy = current_selected_policy;
        warning_policy = current_selected_policy; 
        RCLCPP_INFO(this->get_logger(), "Applying Pickdrop Policy ID: %d for LiDAR 3", current_selected_policy.id);
    }


    // Counters for obstacles detected in each zone.
    int danger_zone_count = 0;
    int warning_zone_count = 0;

    // Create polygons if valid policies were returned.
    std::vector<std::pair<double, double>> danger_polygon;
    std::vector<std::pair<double, double>> warning_polygon;
    if (danger_policy.id != -1) {
        // Define danger polygon using danger_policy parameters.
        danger_polygon = define_field_polygon(shape_type, danger_policy.danger_zone, config.theta, config.theta_N ,config.x_offset, config.y_offset);
    }
    if (warning_policy.id != -1) {
        // Define warning polygon using warning_policy parameters.
        warning_polygon = define_field_polygon(shape_type, warning_policy.warning_zone, config.theta, config.theta_N,  config.x_offset, config.y_offset);
    }

    // Process each LiDAR measurement
    for (size_t i = 0; i < msg->ranges.size(); ++i)
    {
        double range = msg->ranges[i];
        if (range < msg->range_min || range > msg->range_max || range <= 0.05)
            continue;

        double angle = msg->angle_min + i * msg->angle_increment;
        std::pair<double, double> p = polarToCartesian(range, angle);

        if (!isSafetyTurnOff)
        {
            // Check for danger zone if the polygon is valid
            if (!danger_polygon.empty() && isPointInPolygon(danger_polygon, p)) {
                danger_zone_count++;
                // Once a point is in danger zone, you might want to skip counting it for warning zone.
                continue;
            }
            // Check for warning zone if not already in danger zone
            if (!warning_polygon.empty() && isPointInPolygon(warning_polygon, p)) {
                warning_zone_count++;
            }
        }
    }

    {
        std::lock_guard<std::mutex> lock(status_map_mutex);
        if (danger_zone_count >= 5) {
            RCLCPP_WARN(this->get_logger(), "LiDAR %s detected an obstacle in the danger zone. Count: %d", topic.c_str(), danger_zone_count);
            status_map[lidar_id] = "danger zone";
        }
        else if (warning_zone_count >= 5) {
            RCLCPP_WARN(this->get_logger(), "LiDAR %s detected an obstacle in the warning zone. Count: %d", topic.c_str(), warning_zone_count);
            status_map[lidar_id] = "warning zone";
        }
        else {
            status_map[lidar_id] = "safe";
            RCLCPP_DEBUG(this->get_logger(), "LiDAR %s is safe. Danger Count: %d, Warning Count: %d", topic.c_str(), danger_zone_count, warning_zone_count);
        }
    }

    // Publish visualization markers if polygons exist
    // Here, we create two markers: one for danger and one for warning zone.
    // Determine marker topic names based on LiDAR ID.
    std::string marker_topic_danger = "visualization_marker_" + std::to_string(lidar_id) + "_danger";
    std::string marker_topic_warning = "visualization_marker_" + std::to_string(lidar_id) + "_warning";

    auto it_danger = marker_publishers.find(marker_topic_danger);
    auto it_warning = marker_publishers.find(marker_topic_warning);

    if (it_danger != marker_publishers.end() && !danger_polygon.empty()) {
        auto &danger_publisher = it_danger->second;
        visualization_msgs::msg::Marker danger_marker;
        danger_marker.header.frame_id = "base_link";
        danger_marker.header.stamp = this->get_clock()->now();
        danger_marker.ns = "danger_zone";
        danger_marker.id = lidar_id;
        danger_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        danger_marker.action = visualization_msgs::msg::Marker::ADD;
        danger_marker.pose.orientation.w = 1.0;
        danger_marker.scale.x = 0.05; // Line width

        // Red color for danger
        danger_marker.color.r = 1.0;
        danger_marker.color.g = 0.0;
        danger_marker.color.b = 0.0;
        danger_marker.color.a = 0.5;

        // Populate marker points from danger polygon.
        for (const auto &point : danger_polygon) {
            geometry_msgs::msg::Point p;
            p.x = point.first;
            p.y = point.second;
            p.z = 0.0;
            danger_marker.points.push_back(p);
        }
        // Close the polygon if needed
        if (!danger_polygon.empty()) {
            geometry_msgs::msg::Point p;
            p.x = danger_polygon[0].first;
            p.y = danger_polygon[0].second;
            p.z = 0.0;
            danger_marker.points.push_back(p);
        }

        danger_publisher->publish(danger_marker);
    }

    if (it_warning != marker_publishers.end() && !warning_polygon.empty()) {
        auto &warning_publisher = it_warning->second;
        visualization_msgs::msg::Marker warning_marker;
        warning_marker.header.frame_id = "base_link";
        warning_marker.header.stamp = this->get_clock()->now();
        warning_marker.ns = "warning_zone";
        warning_marker.id = lidar_id;
        warning_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        warning_marker.action = visualization_msgs::msg::Marker::ADD;
        warning_marker.pose.orientation.w = 1.0;
        warning_marker.scale.x = 0.03; // Line width

        // Yellow color for warning
        warning_marker.color.r = 1.0;
        warning_marker.color.g = 1.0;
        warning_marker.color.b = 0.0;
        warning_marker.color.a = 0.5;

        // Populate marker points from warning polygon.
        for (const auto &point : warning_polygon) {
            geometry_msgs::msg::Point p;
            p.x = point.first;
            p.y = point.second;
            p.z = 0.0;
            warning_marker.points.push_back(p);
        }
        // Close the polygon if needed
        if (!warning_polygon.empty()) {
            geometry_msgs::msg::Point p;
            p.x = warning_polygon[0].first;
            p.y = warning_polygon[0].second;
            p.z = 0.0;
            warning_marker.points.push_back(p);
        }

        warning_publisher->publish(warning_marker);
    }
    
    // Check statuses across all LiDARs and perform any further action.
    check_for_status_in_all_lidars_and_perform_action();

}



//============================
// Utils definitions
//========================


// std::pair<Policy, Policy> FieldDetector::get_Current_Policies(
//     float current_linear_speed,
//     float current_angular_speed,
//     const std::string &direction,
//     const std::string &angular_direction,
//     int lidar_id)
// {
//     // Helper lambda that picks a single Policy for a given fieldType ("Danger" or "Warning")
//     auto pickPolicy = [&](const std::string &fieldType) -> Policy
//     {
//         Policy selected_policy;
//         selected_policy.id = -1;  // use -1 as “invalid” sentinel

//         // Ensure there is at least one policy for this LiDAR
//         if (policies.find(lidar_id) == policies.end() || policies.at(lidar_id).empty())
//         {
//             return selected_policy; // Return invalid policy
//         }

//         auto &lidar_policies = policies.at(lidar_id);

//         auto prev_policy_it = lidar_policies.end();

//         for (auto it = lidar_policies.begin(); it != lidar_policies.end(); ++it)
//         {
//             // Check if the policy matches the field type and direction
//             if (it->field_type == fieldType &&
//                 it->direction == direction)
//             {
                
//                 // Conditionally check angular_direction based on angular_max_speed
//                 bool angular_dir_match = true; // Default to true
//                 if (it->angular_max_speed != -1)
//                 {
//                     angular_dir_match = (it->angular_direction == angular_direction);
//                 }

//                 if (!angular_dir_match)
//                 {
//                     continue; // Skip this policy if angular_direction doesn't match
//                 }

//                 // Handle the "range" logic: current speed must be <= policy's max_speed
//                 // and > previous policy's max_speed if there is a previous policy.
//                 if (prev_policy_it == lidar_policies.end())
//                 {
//                     // First applicable policy
//                     if (current_linear_speed <= it->max_speed)
//                     {
//                         selected_policy = *it;
//                         break;
//                     }
//                 }
//                 else
//                 {
//                     // Subsequent policies
//                     if (current_linear_speed > prev_policy_it->max_speed &&
//                         current_linear_speed <= it->max_speed)
//                     {
//                         selected_policy = *it;
//                         break;
//                     }
//                 }

//                 // Update previous policy iterator
//                 prev_policy_it = it;
//             }
//         }

//         // Fallback: select the last applicable policy
//         if (selected_policy.id == -1)
//         {
//             if (prev_policy_it != lidar_policies.end())
//             {
//                 selected_policy = *prev_policy_it;
//                 RCLCPP_INFO(this->get_logger(), "Fallback: selected last applicable policy ID=%d, max_speed=%.2f", prev_policy_it->id, prev_policy_it->max_speed);
//             }
//             else
//             {
//                 // As a final fallback, use the last policy in the container if it exists.
//                 selected_policy = *lidar_policies.rbegin();
//             }
//         }

//         return selected_policy;
//     };

//     // Select policies for "Danger" and "Warning"
//     Policy danger_policy  = pickPolicy("Danger");
//     Policy warning_policy = pickPolicy("Warning");

//     // Debug logging
//     if (danger_policy.id != -1)
//     {
//         RCLCPP_DEBUG(this->get_logger(), "Selected Danger Policy: ID=%d, max_speed=%.2f, angular_max_speed=%.2f",
//                      danger_policy.id, danger_policy.max_speed, danger_policy.angular_max_speed);
//     }
//     else
//     {
//         RCLCPP_DEBUG(this->get_logger(), "No Danger Policy selected.");
//     }

//     if (warning_policy.id != -1)
//     {
//         RCLCPP_DEBUG(this->get_logger(), "Selected Warning Policy: ID=%d, max_speed=%.2f, angular_max_speed=%.2f",
//                      warning_policy.id, warning_policy.max_speed, warning_policy.angular_max_speed);
//     }
//     else
//     {
//         RCLCPP_DEBUG(this->get_logger(), "No Warning Policy selected.");
//     }

//     return std::make_pair(danger_policy, warning_policy);
// }

std::pair<Policy, Policy> FieldDetector::get_Current_Policies(
    float current_linear_speed,
    float current_angular_speed,
    const std::string &direction,
    const std::string &angular_direction,
    int lidar_id)
{
    // Helper lambda that picks a single Policy for a given fieldType ("Danger" or "Warning")
    auto pickPolicy = [&](const std::string &fieldType) -> Policy
    {
        Policy selected_policy;
        selected_policy.id = -1;  // use -1 as “invalid” sentinel

        // Ensure there is at least one policy for this LiDAR
        if (policies.find(lidar_id) == policies.end() || policies.at(lidar_id).empty())
        {
            return selected_policy; // Return invalid policy
        }

        const auto &lidar_policies = policies.at(lidar_id);

        // Collect all applicable policies matching criteria
        std::vector<Policy> applicable_policies;
        for (const auto &policy : lidar_policies)
        {
            if (policy.field_type == fieldType && policy.direction == direction)
            {
                // Check angular direction if required
                if (policy.angular_max_speed != -1 && policy.angular_direction != angular_direction)
                {
                    continue;
                }
                applicable_policies.push_back(policy);
            }
        }

        if (applicable_policies.empty())
        {
            return selected_policy;
        }

        // Sort applicable policies by max_speed in ascending order
        std::sort(applicable_policies.begin(), applicable_policies.end(),
                  [](const Policy &a, const Policy &b) { return a.max_speed < b.max_speed; });

        // Find the appropriate policy based on current_linear_speed
        const Policy* prev_policy = nullptr;
        for (const auto &policy : applicable_policies)
        {
            if (current_linear_speed <= policy.max_speed)
            {
                if (!prev_policy || current_linear_speed > prev_policy->max_speed)
                {
                    selected_policy = policy;
                    break;
                }
            }
            prev_policy = &policy;
        }

        // Fallback: select the last applicable policy if none found
        if (selected_policy.id == -1)
        {
            selected_policy = applicable_policies.back();
            RCLCPP_INFO(this->get_logger(), "Fallback: selected last applicable policy ID=%d, max_speed=%.2f",
                        selected_policy.id, selected_policy.max_speed);
        }

        return selected_policy;
    };

    // Select policies for "Danger" and "Warning"
    Policy danger_policy = pickPolicy("Danger");
    Policy warning_policy = pickPolicy("Warning");

    // Debug logging (unchanged)
    // ...

    return std::make_pair(danger_policy, warning_policy);
}



// Utility function to convert degrees to radians
inline double deg2rad(double degrees) {
    return degrees * M_PI / 180.0;
}


// Field Polygon Generator function.

std::vector<std::pair<double, double>> FieldDetector::define_field_polygon(const std::string& shape_type, const ZoneParameters& params, float theta, float theta_N, float x_offset_, float y_offset_)
{
    std::vector<std::pair<double, double>> polygon;
    
    polygon.clear();

    // RCLCPP_INFO(this-> get_logger(), "shape type is : %s", shape_type.c_str());
    double denom = std::cos(deg2rad(theta_N));

    if (shape_type == "Rectangle")
    {
        // Define rectangle corners in local frame
        std::vector<std::pair<double, double>> points = {
            {-params.a / 2.0, 0.0},
            {-params.a / 2.0, params.b/denom},
            { params.a / 2.0,  params.b/denom},
            { params.a / 2.0, 0.0},
            {-params.a / 2.0, 0.0} // Closing the polygon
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

    {
        std::lock_guard<std::mutex> lock(status_map_mutex);
        // RCLCPP_DEBUG(this->get_logger(), "Current status_map contents:");
        for (const auto& status_entry : status_map) {
            // RCLCPP_DEBUG(this->get_logger(), "LiDAR ID %d: %s", status_entry.first, status_entry.second.c_str());
            if (status_entry.second == "danger zone") {
                any_danger = true;
                break;
            }
            if (status_entry.second == "warning zone") {
                any_warning = true;
            }
        }
    }

    if (any_danger) {
        //publish danger
        status.data = "danger";
        safety_status_publisher->publish(status);
        RCLCPP_INFO(this->get_logger(), "Published safety status: danger");

    } else if (any_warning) {
        //publish warning
        status.data = "warning";
        safety_status_publisher->publish(status);
        RCLCPP_INFO(this->get_logger(), "Published safety status: warning");
    } else {
        //publish safe
        status.data = "safe";
        safety_status_publisher->publish(status);
        RCLCPP_INFO(this->get_logger(), "Published safety status: safe");
    }
    publish_modified_velocities();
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
    int rc = sqlite3_open("src/safety_demo/config/bopt_2000.db", &db);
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