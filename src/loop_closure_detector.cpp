#include "cartographer_reinvented/loop_closure_detector.hpp"
#include "cartographer_reinvented/pose2d.hpp"
#include <cmath>

namespace cartographer_reinvented
{

LoopClosureDetector::LoopClosureDetector(const SlamConfig & config)
: search_radius_(config.loop_closure_search_radius),
  min_index_gap_(config.loop_closure_min_index_gap),
  score_threshold_(config.loop_closure_score_threshold),
  max_correction_dist_(config.max_correction_dist),
  max_correction_angle_(config.max_correction_angle),
  max_iterations_(config.max_iters),
  downsample_factor_(config.downsample_factor),
  correlative_linear_window_(config.correlative_linear_window),
  correlative_angular_window_(config.correlative_angular_window),
  correlative_steps_(config.correlative_steps),
  correlative_trigger_threshold_(config.correlative_trigger_threshold)
{
}

bool LoopClosureDetector::find_loop_closure(
    const std::vector<std::shared_ptr<Submap>> & submaps,
    const std::vector<PoseGraphNode> & candidate_poses,
    int current_submap_index,
    float current_x, float current_y, float current_theta,
    const std::vector<Eigen::Vector2f> & current_scan_points,
    float & out_dx, float & out_dy, float & out_dtheta,
    int & out_matched_index) const
{
    if (current_scan_points.empty()) return false;

    for (size_t i = 0; i < submaps.size() && i < candidate_poses.size(); ++i)
    {
        if (std::abs(current_submap_index - static_cast<int>(i)) < min_index_gap_) continue;
        if (!submaps[i]->frozen()) continue;

        float dx0 = current_x - candidate_poses[i].x;
        float dy0 = current_y - candidate_poses[i].y;
        if (std::sqrt(dx0 * dx0 + dy0 * dy0) > search_radius_) continue;

        float mx = current_x;
        float my = current_y;
        float mtheta = current_theta;
        submaps[i]->grid().localization(current_scan_points, mx, my, mtheta,
                                         max_iterations_, 0.0f, downsample_factor_,
                                         correlative_linear_window_, correlative_angular_window_,
                                         correlative_steps_, correlative_trigger_threshold_);

        float cdx = mx - current_x;
        float cdy = my - current_y;
        float cdist = std::sqrt(cdx * cdx + cdy * cdy);
        float cangle = std::atan2(std::sin(mtheta - current_theta), std::cos(mtheta - current_theta));
        if (cdist > max_correction_dist_ || std::abs(cangle) > max_correction_angle_) continue;

        // Unlike the continuous mapping path, zero coverage here means
        // "never actually verified a revisit" — not evidence-neutral, so
        // it must be rejected rather than optimistically accepted.
        int in_bounds_count = 0;
        float score = submaps[i]->grid().match_score(current_scan_points, mx, my, mtheta, in_bounds_count);
        if (in_bounds_count == 0 || score < score_threshold_) continue;

        // Accept: express the verified pose (mx,my,mtheta) relative to
        // submap i's graph-frame pose, as the loop-closure edge measurement.
        Pose2D frame_i{candidate_poses[i].x, candidate_poses[i].y, candidate_poses[i].theta};
        Pose2D matched{mx, my, mtheta};
        Pose2D relative = compose(invert(frame_i), matched);

        out_dx = relative.x;
        out_dy = relative.y;
        out_dtheta = relative.theta;
        out_matched_index = static_cast<int>(i);
        return true;
    }

    return false;
}

}  // namespace cartographer_reinvented
