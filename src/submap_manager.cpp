#include "cartographer_reinvented/submap_manager.hpp"
#include <cmath>

namespace cartographer_reinvented
{

namespace
{
    // Minimal SE(2) pose composition/inversion, used to fold scan-match
    // corrections into a persisted map->odom offset instead of recomputing
    // (and discarding) a correction from scratch on every scan.
    struct Pose2D { float x; float y; float theta; };

    Pose2D compose(const Pose2D & a, const Pose2D & b)
    {
        float cos_a = std::cos(a.theta);
        float sin_a = std::sin(a.theta);

        return Pose2D{
            a.x + cos_a * b.x - sin_a * b.y,
            a.y + sin_a * b.x + cos_a * b.y,
            a.theta + b.theta
        };
    }

    Pose2D invert(const Pose2D & t)
    {
        float cos_t = std::cos(t.theta);
        float sin_t = std::sin(t.theta);

        return Pose2D{
            -(cos_t * t.x + sin_t * t.y),
            -(-sin_t * t.x + cos_t * t.y),
            -t.theta
        };
    }
}  // namespace

    SubmapManager::SubmapManager(const SlamConfig & config)
    : width_(config.width),
      height_(config.height),
      resolution_(config.resolution),
      max_scans_per_submap_(config.max_scans),
      min_scans_for_localization_(config.min_scans_local),
      max_allowed_drift_(config.max_drift),
      max_allowed_angular_drift_(config.max_angular_drift),
      learning_rate_(config.lr),
      max_iterations_(config.max_iters),
      downsample_factor_(config.downsample_factor)
    {
        float origin_x = -(width_ * resolution_) / 2.0f;
        float origin_y = -(height_ * resolution_) / 2.0f;

        submaps_.push_back(std::make_shared<Submap>(width_, height_, resolution_, origin_x, origin_y, max_scans_per_submap_));
        last_update_time_ = std::chrono::steady_clock::now();
    }

    void SubmapManager::add_scan(const std::vector<Eigen::Vector2f> & points, float odom_x, float odom_y, float odom_theta)
    {
        // GLobal motion suspend (incase robot hasn't moved enough to warrant a new scan)
        if (!should_process_scan(odom_x, odom_y, odom_theta))
        {
            return;
        }

        // rate-limit window for this update: how much real time has passed
        // since the correction last moved, so the bounds below scale with
        // elapsed time instead of being a flat per-call cap (which let the
        // correction jump by the same amount whether 50ms or 2s had passed)
        auto now_time = std::chrono::steady_clock::now();
        float dt = std::chrono::duration<float>(now_time - last_update_time_).count();
        last_update_time_ = now_time;

        // seed this scan's estimate with raw odometry corrected by the last
        // known map->odom offset, rather than starting fresh from raw odom
        // every time — that persisted correction is what lets us compensate
        // accumulated drift instead of only ever nudging the latest sample.
        Pose2D odom_pose{odom_x, odom_y, odom_theta};
        Pose2D correction{correction_x_, correction_y_, correction_theta_};
        Pose2D guess = compose(correction, odom_pose);

        float map_x = guess.x;
        float map_y = guess.y;
        float map_theta = guess.theta;

        std::shared_ptr<Submap> anchor_submap = nullptr;
        for (auto & submap : submaps_)
        {
            if (!submap->frozen())
            {
                anchor_submap = submap;
                break;
            }
        }

        const int MIN_SCANS_FOR_FREEZE = min_scans_for_localization_;

        if (anchor_submap != nullptr && anchor_submap->scan_count() >= MIN_SCANS_FOR_FREEZE)
        {
            anchor_submap->grid().localization(points, map_x, map_y, map_theta,
                                                max_iterations_, learning_rate_, downsample_factor_);

            float refine_dx = map_x - guess.x;
            float refine_dy = map_y - guess.y;
            float refine_dist = std::sqrt(refine_dx * refine_dx + refine_dy * refine_dy);
            float refine_dtheta = std::atan2(std::sin(map_theta - guess.theta),
                                              std::cos(map_theta - guess.theta));

            float max_dist_step = max_allowed_drift_ * dt;
            float max_theta_step = max_allowed_angular_drift_ * dt;

            // clamp (not reject) oversized refinements: rejecting outright
            // freezes the correction whenever odom drifts faster than the
            // budget — clamping keeps converging toward the scan-matcher's
            // answer at a bounded rate instead
            float scale = 1.0f;
            if (refine_dist > max_dist_step && refine_dist > 1e-6f)
            {
                scale = std::min(scale, max_dist_step / refine_dist);
            }
            if (std::abs(refine_dtheta) > max_theta_step && std::abs(refine_dtheta) > 1e-6f)
            {
                scale = std::min(scale, max_theta_step / std::abs(refine_dtheta));
            }

            map_x = guess.x + scale * refine_dx;
            map_y = guess.y + scale * refine_dy;
            map_theta = guess.theta + scale * refine_dtheta;

            // fold the (possibly clamped) refinement into the persisted
            // correction so the *next* scan's guess already accounts for it
            Pose2D refined{map_x, map_y, map_theta};
            Pose2D new_correction = compose(refined, invert(odom_pose));

            correction_x_ = new_correction.x;
            correction_y_ = new_correction.y;
            correction_theta_ = new_correction.theta;
        }
        else
        {
            RCLCPP_WARN(rclcpp::get_logger("SubmapManager"), "Not enough scans for localization, using odometry + last known correction.");
        }

        last_map_x_ = map_x;
        last_map_y_ = map_y;
        last_map_theta_ = map_theta;

        for (auto & submap : submaps_)
        {
            if (!submap->frozen())
            {
                submap->insert_scan(points, map_x, map_y, map_theta);
            }
        }

        auto & newest_submap = submaps_.back();
        if (newest_submap->scan_count() == max_scans_per_submap_ / 2)
        {
            float origin_x = -(width_ * resolution_) / 2.0f;
            float origin_y = -(height_ * resolution_) / 2.0f;

            submaps_.push_back(std::make_shared<Submap>(width_, height_, resolution_, origin_x, origin_y, max_scans_per_submap_));
        }

    }

    nav_msgs::msg::OccupancyGrid SubmapManager::get_global_map(const std::string & frame_id, const rclcpp::Time & stamp) const
    {
        nav_msgs::msg::OccupancyGrid global_map;

        if (submaps_.empty()) return global_map;

        // merge every submap cell-wise (log-odds sum) instead of publishing
        // only the newest one — a fresh submap holds just the latest scans,
        // so publishing it alone makes previously mapped structure vanish
        // each time a submap rolls over
        global_map = submaps_.back()->grid().to_ros_msg(frame_id, stamp);

        for (int cy = 0; cy < height_; ++cy)
        {
            for (int cx = 0; cx < width_; ++cx)
            {
                float log_odds_sum = 0.0f;
                bool known = false;

                for (const auto & submap : submaps_)
                {
                    float l = submap->grid().get_log_odds(cx, cy);
                    if (l != 0.0f)
                    {
                        known = true;
                        log_odds_sum += l;
                    }
                }

                int index = (cy * width_) + cx;
                if (!known)
                {
                    global_map.data[index] = -1;
                }
                else
                {
                    float prob = 1.0f / (1.0f + std::exp(-log_odds_sum));
                    global_map.data[index] = static_cast<int8_t>(std::round(prob * 100.0f));
                }
            }
        }

        return global_map;
    }

    void SubmapManager::get_corrected_pose(float & x, float & y, float & theta) const
    {
        x = last_map_x_;
        y = last_map_y_;
        theta = last_map_theta_;
    }

    void SubmapManager::get_map_to_odom_correction(float & x, float & y, float & theta) const
    {
        x = correction_x_;
        y = correction_y_;
        theta = correction_theta_;
    }

    bool SubmapManager::should_process_scan(float current_x, float current_y, float current_theta)
    {
        float dx = current_x - last_inserted_x_;
        float dy = current_y - last_inserted_y_;
        float dtheta = std::abs(current_theta - last_inserted_theta_);
        float distance = std::sqrt(dx*dx + dy*dy);

        if (distance >= 0.05f || dtheta >= 0.017f)
        {
            last_inserted_x_ = current_x;
            last_inserted_y_ = current_y;
            last_inserted_theta_ = current_theta;
            return true;
        }

        return false;
    }

}