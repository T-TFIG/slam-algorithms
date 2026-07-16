#ifndef CARTOGRAPHER_REINVENTED__SUBMAP_MANAGER_HPP_
#define CARTOGRAPHER_REINVENTED__SUBMAP_MANAGER_HPP_

#include "cartographer_reinvented/submap.hpp"
#include "cartographer_reinvented/config.hpp"
#include "cartographer_reinvented/pose_graph.hpp"
#include "cartographer_reinvented/loop_closure_detector.hpp"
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

    // read-only access to the back-end pose graph (submap nodes + sequential
    // / loop-closure edges), e.g. for debugging or future visualization
    const PoseGraph & pose_graph() const { return pose_graph_; }

    // submap freeze depend on the robot movement
    bool should_process_scan(float current_x, float current_y, float current_theta);

    // current best estimate of the robot's pose in the map frame
    void get_corrected_pose(float & x, float & y, float & theta) const;

    // persisted map -> odom drift correction (identity until the first
    // successful scan match)
    void get_map_to_odom_correction(float & x, float & y, float & theta) const;

private:
    std::vector<std::shared_ptr<Submap>> submaps_;

    // Back-end: one pose-graph node per submap (submap_node_ids_[i] is the
    // graph node id for submaps_[i]), a sequential edge linking each new
    // submap to the previous one, and loop-closure edges added when
    // loop_closure_detector_ verifies a revisit. See pose_graph.hpp and the
    // plan doc for why a solved node pose is folded into correction_x_/y_/
    // theta_ (the live map->odom offset) rather than used to move a frozen
    // submap's already-rasterized pixels.
    PoseGraph pose_graph_;
    LoopClosureDetector loop_closure_detector_;
    std::vector<int> submap_node_ids_;

    // per-submap records for retroactive realignment (parallel to
    // submaps_): the pose-graph node pose at the moment each submap was
    // created, and the origin it was created with. After a pose-graph
    // optimization moves a node, the submap's origin is shifted by the
    // node's delta from its creation pose — translating the whole submap
    // rigidly (no pixel warping needed now that submaps have independent
    // origins). This is what heals doubled/thickened walls: previously a
    // loop closure corrected only the live pose, and every already-painted
    // submap kept its drift offset in the merged /map forever.
    struct SubmapAnchor { float node_x, node_y, origin_x, origin_y; };
    std::vector<SubmapAnchor> submap_anchors_;
    float sequential_information_;
    float loop_closure_information_;
    int   pose_graph_max_iterations_;

    int   width_;
    int   height_;
    float resolution_;
    int   max_scans_per_submap_;

    // published /map's own fixed frame — decoupled from submap size/origin,
    // computed once at construction so /map's total extent never changes as
    // a side effect of submaps shrinking/recentering on the robot
    int   global_map_width_;
    int   global_map_height_;
    float global_map_origin_x_;
    float global_map_origin_y_;
    float submap_rollover_distance_fraction_;

    // dynamic threshold storage inherited from YAML.
    // max_allowed_drift_/max_allowed_angular_drift_ are rate limits
    // (m/s, rad/s) on how fast the persisted correction may change, not flat
    // per-update caps — that's what keeps it from jumping between scans.
    int min_scans_for_localization_;
    float max_allowed_drift_;
    float max_allowed_angular_drift_;
    float heading_correction_tau_;
    float learning_rate_;
    int max_iterations_;
    int downsample_factor_;

    // correlative grid-search pre-step tunables, passed through to
    // OccupancyGrid::localization() — see occupancy_grid.cpp
    float correlative_linear_window_;
    float correlative_angular_window_;
    int   correlative_steps_;
    float correlative_trigger_threshold_;

    // min average match probability (OccupancyGrid::match_score) to accept a
    // scan-match refinement; below this the refinement is discarded for this
    // scan (falls back to the odometry+correction guess) instead of folding
    // a bad match — e.g. from a fast turn overwhelming the seed pose — into
    // the persisted correction and corrupting the map at insert time.
    float scan_match_score_threshold_;
    float pose_correction_score_threshold_;
    float pose_correction_full_trust_score_;

    // fast-turn protection (see config.hpp): above fast_turn_angular_rate_
    // the accept bar rises to fast_turn_score_threshold_, and scans that
    // can't be verified at all are skipped instead of blindly inserted
    float fast_turn_angular_rate_;
    float fast_turn_score_threshold_;

    // previous processed scan's raw odom heading, for measuring the
    // robot's actual angular rate between processed scans
    float prev_odom_theta_ = 0.0f;
    bool  has_prev_odom_theta_ = false;

    std::chrono::steady_clock::time_point last_update_time_;
    rclcpp::Clock throttle_clock_{RCL_STEADY_TIME};  // for RCLCPP_*_THROTTLE calls (SubmapManager isn't a Node, has no get_clock())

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
