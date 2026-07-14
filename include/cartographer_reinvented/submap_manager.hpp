#ifndef CARTOGRAPHER_REINVENTED__SUBMAP_MANAGER_HPP_
#define CARTOGRAPHER_REINVENTED__SUBMAP_MANAGER_HPP_

#include "cartographer_reinvented/submap.hpp"
#include "cartographer_reinvented/config.hpp"
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <vector>
#include <memory>
#include <chrono>

namespace cartographer_reinvented
{

class SubmapManager
{
public:
    explicit SubmapManager(const SlamConfig & config);

    // called on every scan: inserts into the active submap,
    // creates a new one automatically when the active is full.
    // odom_x/odom_y/odom_theta is the raw (drifting) odometry pose — this
    // function composes it with the persisted map->odom correction, refines
    // it via scan matching, and folds a successful refinement back into that
    // persisted correction so drift is compensated cumulatively over time.
    void add_scan(const std::vector<Eigen::Vector2f> & points,
                  float odom_x, float odom_y, float odom_theta);

    // merges all submap grids into one global map for /map publishing
    nav_msgs::msg::OccupancyGrid get_global_map(const std::string & frame_id,
                                                  const rclcpp::Time & stamp) const;

    // for loop closure: access frozen submaps
    const std::vector<std::shared_ptr<Submap>> & submaps() const { return submaps_; }

    // submap freeze depend on the robot movement
    bool should_process_scan(float current_x, float current_y, float current_theta);

    // current best estimate of the robot's pose in the map frame
    void get_corrected_pose(float & x, float & y, float & theta) const;

    // persisted map -> odom drift correction (identity until the first
    // successful scan match)
    void get_map_to_odom_correction(float & x, float & y, float & theta) const;

private:
    std::vector<std::shared_ptr<Submap>> submaps_;

    int   width_;
    int   height_;
    float resolution_;
    int   max_scans_per_submap_;

    // dynamic threshold storage inherited from YAML.
    // max_allowed_drift_/max_allowed_angular_drift_ are rate limits
    // (m/s, rad/s) on how fast the persisted correction may change, not flat
    // per-update caps — that's what keeps it from jumping between scans.
    int min_scans_for_localization_;
    float max_allowed_drift_;
    float max_allowed_angular_drift_;
    float learning_rate_;
    int max_iterations_;
    int downsample_factor_;

    std::chrono::steady_clock::time_point last_update_time_;

    float last_inserted_x_ = 0.0f;
    float last_inserted_y_ = 0.0f;
    float last_inserted_theta_ = 0.0f;

    // persisted map -> odom correction, updated after each accepted scan match
    float correction_x_ = 0.0f;
    float correction_y_ = 0.0f;
    float correction_theta_ = 0.0f;

    // best current estimate of the robot's pose in the map frame
    float last_map_x_ = 0.0f;
    float last_map_y_ = 0.0f;
    float last_map_theta_ = 0.0f;
};

}  // namespace cartographer_reinvented

#endif  // CARTOGRAPHER_REINVENTED__SUBMAP_MANAGER_HPP_
