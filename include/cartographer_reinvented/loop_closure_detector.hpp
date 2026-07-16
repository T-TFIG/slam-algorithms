#ifndef CARTOGRAPHER_REINVENTED__LOOP_CLOSURE_DETECTOR_HPP_
#define CARTOGRAPHER_REINVENTED__LOOP_CLOSURE_DETECTOR_HPP_

#include <memory>
#include <vector>
#include <eigen3/Eigen/Dense>

#include "cartographer_reinvented/submap.hpp"
#include "cartographer_reinvented/pose_graph.hpp"
#include "cartographer_reinvented/config.hpp"

namespace cartographer_reinvented
{

// Searches old, frozen, non-adjacent submaps for a revisit of the current
// scan, and verifies candidates with the existing scan matcher
// (OccupancyGrid::localization — reused as-is, not modified). This is the
// "loop closure" half of the back-end skeleton: on its own it only proposes
// a constraint; SubmapManager is what feeds it into the PoseGraph and folds
// the result back into the live pose (see submap_manager.cpp, and the plan
// doc's "non-goals" section for why frozen submap pixels are not retroactively
// moved).
class LoopClosureDetector
{
public:
    explicit LoopClosureDetector(const SlamConfig & config);

    // candidate_poses[i] must correspond to submaps[i] (the pose graph's
    // current node pose for that submap). current_submap_index is the index
    // of the submap that was *just* created (spawned at current_x/y/theta),
    // used only to skip submaps too close in time via min_index_gap_ — the
    // sequential edge already links those.
    //
    // On success, returns true and fills out_dx/out_dy/out_dtheta with the
    // verified pose of (current_x, current_y, current_theta) expressed in
    // the matched submap's frame, plus out_matched_index (an index into
    // `submaps`/`candidate_poses`).
    bool find_loop_closure(const std::vector<std::shared_ptr<Submap>> & submaps,
                            const std::vector<PoseGraphNode> & candidate_poses,
                            int current_submap_index,
                            float current_x, float current_y, float current_theta,
                            const std::vector<Eigen::Vector2f> & current_scan_points,
                            float & out_dx, float & out_dy, float & out_dtheta,
                            int & out_matched_index) const;

private:
    float search_radius_;
    int   min_index_gap_;
    float score_threshold_;
    float max_correction_dist_;
    float max_correction_angle_;
    int   max_iterations_;
    int   downsample_factor_;

    // correlative grid-search pre-step tunables, passed through to
    // OccupancyGrid::localization() — see occupancy_grid.cpp
    float correlative_linear_window_;
    float correlative_angular_window_;
    int   correlative_steps_;
    float correlative_trigger_threshold_;
};

}  // namespace cartographer_reinvented

#endif  // CARTOGRAPHER_REINVENTED__LOOP_CLOSURE_DETECTOR_HPP_
