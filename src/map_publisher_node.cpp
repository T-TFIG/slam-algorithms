#include "cartographer_reinvented/map_publisher_node.hpp"
#include "cartographer_reinvented/config.hpp"
#include "cartographer_reinvented/occupancy_grid.hpp"

#include <chrono>
#include <cmath>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

namespace cartographer_reinvented
{

MapPublisherNode::MapPublisherNode()
: rclcpp::Node("cartographer_map_publisher")
{
    std::string default_config =
        ament_index_cpp::get_package_share_directory("cartographer_reinvented") + "/config/cartographer.yaml";

    declare_parameter("config_path", default_config);
    declare_parameter("scan_topic", std::string("/scan"));
    declare_parameter("odom_topic", std::string("/odom"));
    declare_parameter("map_topic", std::string("/map"));
    declare_parameter("map_frame", std::string("map"));
    declare_parameter("odom_frame", std::string("odom"));
    declare_parameter("base_frame", std::string("base_footprint"));
    declare_parameter("corrected_pose_topic", std::string("/cartographer/corrected_pose"));
    declare_parameter("publish_rate", 1.0);

    std::string config_path = get_parameter("config_path").as_string();
    std::string scan_topic = get_parameter("scan_topic").as_string();
    std::string odom_topic = get_parameter("odom_topic").as_string();
    std::string map_topic = get_parameter("map_topic").as_string();
    map_frame_ = get_parameter("map_frame").as_string();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    std::string corrected_pose_topic = get_parameter("corrected_pose_topic").as_string();
    double publish_rate = get_parameter("publish_rate").as_double();

    SlamConfig config = load_config(config_path);
    submap_manager_ = std::make_unique<SubmapManager>(config);

    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic, rclcpp::SensorDataQoS(),
        std::bind(&MapPublisherNode::scan_callback, this, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic, rclcpp::QoS(10),
        std::bind(&MapPublisherNode::odom_callback, this, std::placeholders::_1));

    rclcpp::QoS map_qos(1);
    map_qos.transient_local();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(map_topic, map_qos);
    corrected_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>(corrected_pose_topic, rclcpp::QoS(10));

    auto period = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::duration<double>(1.0 / publish_rate));
    publish_timer_ = create_wall_timer(period, std::bind(&MapPublisherNode::publish_map, this));

    // Dynamic map->odom broadcaster: SubmapManager persists the scan-match
    // correction and updates it on every accepted scan, so this publishes the
    // *current* drift estimate each time — not a one-off identity transform.
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    publish_correction(now());

    RCLCPP_INFO(get_logger(), "cartographer_map_publisher started (scan: %s, odom: %s, map: %s)",
                scan_topic.c_str(), odom_topic.c_str(), map_topic.c_str());
}

void MapPublisherNode::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    latest_x_ = static_cast<float>(msg->pose.pose.position.x);
    latest_y_ = static_cast<float>(msg->pose.pose.position.y);
    latest_theta_ = static_cast<float>(tf2::getYaw(msg->pose.pose.orientation));
    has_odom_ = true;
}

bool MapPublisherNode::resolve_sensor_offset(const std::string & sensor_frame)
{
    if (has_sensor_offset_) return true;

    try
    {
        auto tf = tf_buffer_->lookupTransform(base_frame_, sensor_frame, tf2::TimePointZero);
        sensor_offset_x_ = static_cast<float>(tf.transform.translation.x);
        sensor_offset_y_ = static_cast<float>(tf.transform.translation.y);
        sensor_offset_theta_ = static_cast<float>(tf2::getYaw(tf.transform.rotation));
        has_sensor_offset_ = true;

        RCLCPP_INFO(get_logger(), "Resolved sensor offset %s -> %s: (%.3f, %.3f, %.3f rad)",
                    base_frame_.c_str(), sensor_frame.c_str(),
                    sensor_offset_x_, sensor_offset_y_, sensor_offset_theta_);
        return true;
    }
    catch (const tf2::TransformException & ex)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                              "Waiting for static transform %s -> %s: %s",
                              base_frame_.c_str(), sensor_frame.c_str(), ex.what());
        return false;
    }
}

void MapPublisherNode::scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
    if (!has_odom_)
    {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "No odometry received yet, skipping scan.");
        return;
    }

    if (!resolve_sensor_offset(msg->header.frame_id))
    {
        return;
    }

    auto points = OccupancyGrid::laser_to_cartesian(*msg);

    // points come out of laser_to_cartesian in the sensor's own frame; shift
    // them into base_frame_ using the fixed mounting offset before treating
    // them as if they were relative to the robot's origin — skipping this
    // was silently biasing every scan (and the pose correction fighting to
    // match it) by the sensor's mounting offset.
    float cos_off = std::cos(sensor_offset_theta_);
    float sin_off = std::sin(sensor_offset_theta_);
    for (auto & p : points)
    {
        float px = p.x();
        float py = p.y();
        p.x() = cos_off * px - sin_off * py + sensor_offset_x_;
        p.y() = sin_off * px + cos_off * py + sensor_offset_y_;
    }

    submap_manager_->add_scan(points, latest_x_, latest_y_, latest_theta_);
    publish_correction(msg->header.stamp);
}

void MapPublisherNode::publish_map()
{
    auto map_msg = submap_manager_->get_global_map(map_frame_, now());
    map_pub_->publish(map_msg);
}

void MapPublisherNode::publish_correction(const rclcpp::Time & stamp)
{
    float corr_x = 0.0f, corr_y = 0.0f, corr_theta = 0.0f;
    submap_manager_->get_map_to_odom_correction(corr_x, corr_y, corr_theta);

    tf2::Quaternion corr_q;
    corr_q.setRPY(0, 0, corr_theta);

    geometry_msgs::msg::TransformStamped map_to_odom;
    map_to_odom.header.stamp = stamp;
    map_to_odom.header.frame_id = map_frame_;
    map_to_odom.child_frame_id = odom_frame_;
    map_to_odom.transform.translation.x = corr_x;
    map_to_odom.transform.translation.y = corr_y;
    map_to_odom.transform.rotation = tf2::toMsg(corr_q);
    tf_broadcaster_->sendTransform(map_to_odom);

    float map_x = 0.0f, map_y = 0.0f, map_theta = 0.0f;
    submap_manager_->get_corrected_pose(map_x, map_y, map_theta);

    tf2::Quaternion pose_q;
    pose_q.setRPY(0, 0, map_theta);

    nav_msgs::msg::Odometry corrected_pose;
    corrected_pose.header.stamp = stamp;
    corrected_pose.header.frame_id = map_frame_;
    corrected_pose.child_frame_id = base_frame_;
    corrected_pose.pose.pose.position.x = map_x;
    corrected_pose.pose.pose.position.y = map_y;
    corrected_pose.pose.pose.orientation = tf2::toMsg(pose_q);
    corrected_pose_pub_->publish(corrected_pose);
}

}  // namespace cartographer_reinvented
