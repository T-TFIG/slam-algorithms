#ifndef CARTOGRAPHER_REINVENTED__MAP_PUBLISHER_NODE_HPP_
#define CARTOGRAPHER_REINVENTED__MAP_PUBLISHER_NODE_HPP_

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "cartographer_reinvented/submap_manager.hpp"

namespace cartographer_reinvented
{

class MapPublisherNode : public rclcpp::Node
{
public:
    MapPublisherNode();

private:
    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void publish_map();
    void publish_correction(const rclcpp::Time & stamp);
    bool resolve_sensor_offset(const std::string & sensor_frame);

    std::unique_ptr<SubmapManager> submap_manager_;

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr corrected_pose_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

    std::string map_frame_;
    std::string odom_frame_;
    std::string base_frame_;

    bool has_odom_ = false;
    float latest_x_ = 0.0f;
    float latest_y_ = 0.0f;
    float latest_theta_ = 0.0f;

    // fixed base_frame_ -> sensor_frame offset, resolved once via TF the
    // first time a scan arrives (robot_state_publisher needs a moment to
    // publish it), then cached since it never changes
    bool has_sensor_offset_ = false;
    float sensor_offset_x_ = 0.0f;
    float sensor_offset_y_ = 0.0f;
    float sensor_offset_theta_ = 0.0f;
};

}  // namespace cartographer_reinvented

#endif  // CARTOGRAPHER_REINVENTED__MAP_PUBLISHER_NODE_HPP_
