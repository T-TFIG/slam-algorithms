#include "cartographer_reinvented/submap_manager.hpp"
#include "cartographer_reinvented/pose2d.hpp"
#include <geometry_msgs/msg/pose.hpp>
#include <cmath>

namespace cartographer_reinvented
{

    SubmapManager::SubmapManager(const SlamConfig & config)
    : loop_closure_detector_(config),
      sequential_information_(config.sequential_information),
      loop_closure_information_(config.loop_closure_information),
      pose_graph_max_iterations_(config.pose_graph_max_iterations),
      width_(config.width),
      height_(config.height),
      resolution_(config.resolution),
      max_scans_per_submap_(config.max_scans),
      global_map_width_(config.global_map_width),
      global_map_height_(config.global_map_height),
      submap_rollover_distance_fraction_(config.submap_rollover_distance_fraction),
      min_scans_for_localization_(config.min_scans_local),
      max_allowed_drift_(config.max_drift),
      max_allowed_angular_drift_(config.max_angular_drift),
      heading_correction_tau_(config.heading_correction_tau),
      learning_rate_(config.lr),
      max_iterations_(config.max_iters),
      downsample_factor_(config.downsample_factor),
      correlative_linear_window_(config.correlative_linear_window),
      correlative_angular_window_(config.correlative_angular_window),
      correlative_steps_(config.correlative_steps),
      correlative_trigger_threshold_(config.correlative_trigger_threshold),
      scan_match_score_threshold_(config.scan_match_score_threshold),
      pose_correction_score_threshold_(config.pose_correction_score_threshold),
      pose_correction_full_trust_score_(config.pose_correction_full_trust_score),
      fast_turn_angular_rate_(config.fast_turn_angular_rate),
      fast_turn_score_threshold_(config.fast_turn_score_threshold)
    {
        float origin_x = -(width_ * resolution_) / 2.0f;
        float origin_y = -(height_ * resolution_) / 2.0f;

        submaps_.push_back(std::make_shared<Submap>(width_, height_, resolution_, origin_x, origin_y, max_scans_per_submap_));
        last_update_time_ = std::chrono::steady_clock::now();

        // node 0: the anchor. Every later submap's node is chained off this one.
        submap_node_ids_.push_back(pose_graph_.add_node(0.0f, 0.0f, 0.0f));
        submap_anchors_.push_back({0.0f, 0.0f, origin_x, origin_y});

        // global map's own fixed frame — same world-origin-centered
        // convention as the first submap, but independently sized so the
        // published /map's extent stays fixed regardless of how small
        // submaps get or how far they later recenter on the robot
        global_map_origin_x_ = -(global_map_width_ * resolution_) / 2.0f;
        global_map_origin_y_ = -(global_map_height_ * resolution_) / 2.0f;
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

        // measured angular rate between processed scans, from raw odometry
        // heading — used to decide whether the robot is mid-fast-turn,
        // where odometry is at its least trustworthy (wheel slip) and the
        // insertion rules below get stricter
        float angular_rate = 0.0f;
        if (has_prev_odom_theta_ && dt > 1e-4f)
        {
            float dth = std::atan2(std::sin(odom_theta - prev_odom_theta_),
                                    std::cos(odom_theta - prev_odom_theta_));
            angular_rate = std::abs(dth) / dt;
        }
        prev_odom_theta_ = odom_theta;
        has_prev_odom_theta_ = true;
        bool fast_turn = angular_rate > fast_turn_angular_rate_;

        // seed this scan's estimate with raw odometry corrected by the last
        // known map->odom offset, rather than starting fresh from raw odom
        // every time — that persisted correction is what lets us compensate
        // accumulated drift instead of only ever nudging the latest sample.
        Pose2D odom_pose{odom_x, odom_y, odom_theta};

        // Heading anchor: leak the heading component of the persisted
        // correction back toward zero (i.e., toward the gyro-fused odometry
        // heading) with time constant heading_correction_tau_, while
        // preserving the robot's current mapped POSITION exactly. The scan
        // matcher's per-scan heading refinements are individually tiny but
        // integrate as a random walk (measured: 6 deg over one loop drive,
        // painting visibly bent walls, while the gyro stayed within
        // ~0.7 deg) — a rate limit can't stop a random walk of small
        // steps, but anchoring long-term heading to the gyro can. XY is
        // deliberately NOT leaked: encoders slip, so the matcher genuinely
        // owns position correction.
        if (heading_correction_tau_ > 1e-3f && std::abs(correction_theta_) > 1e-6f)
        {
            float decay = std::max(0.0f, 1.0f - dt / heading_correction_tau_);
            Pose2D c{correction_x_, correction_y_, correction_theta_};
            Pose2D p = compose(c, odom_pose);
            Pose2D p_decayed{p.x, p.y, correction_theta_ * decay + odom_theta};
            Pose2D c_decayed = compose(p_decayed, invert(odom_pose));
            correction_x_ = c_decayed.x;
            correction_y_ = c_decayed.y;
            correction_theta_ = c_decayed.theta;
        }

        Pose2D correction{correction_x_, correction_y_, correction_theta_};
        Pose2D guess = compose(correction, odom_pose);

        float map_x = guess.x;
        float map_y = guess.y;
        float map_theta = guess.theta;

        // Prefer the NEWEST non-frozen submap that already has enough scans
        // to match against, not just "the first non-frozen one" — with
        // recentering, the oldest active submap is centered on wherever the
        // robot was ~max_scans/2 scans ago, which can now be well behind or
        // beside it. Scanning newest-first and only accepting a candidate
        // once it has min_scans_for_localization_ scans keeps a brief
        // warm-up fallback to the older submap (avoiding a cold-start gap
        // right after rollover) while switching to the freshest, best-
        // centered window as soon as it has enough data.
        std::shared_ptr<Submap> anchor_submap = nullptr;
        for (auto it = submaps_.rbegin(); it != submaps_.rend(); ++it)
        {
            if ((*it)->frozen()) continue;
            if (anchor_submap == nullptr) anchor_submap = *it;
            if ((*it)->scan_count() >= min_scans_for_localization_)
            {
                anchor_submap = *it;
                break;
            }
        }

        const int MIN_SCANS_FOR_FREEZE = min_scans_for_localization_;

        // Whether this scan's pose is trustworthy enough to bake into the
        // map. Defaults true for the bootstrap case below (no submap has
        // enough scans yet to match against — there's nothing to verify
        // against, so odometry is the only option and has to be accepted).
        // Set false only when a match was actually attempted AND rejected —
        // that's a case where we know the pose is unverified, not just
        // unverifiable, and inserting anyway is exactly what was creating
        // phantom/duplicate walls during fast turns: the live displayed
        // pose still updates from odometry either way, but the map itself
        // should not be permanently written with an unverified pose.
        bool insert_this_scan = true;

        if (anchor_submap != nullptr && anchor_submap->scan_count() >= MIN_SCANS_FOR_FREEZE)
        {
            float matched_x = guess.x;
            float matched_y = guess.y;
            float matched_theta = guess.theta;
            anchor_submap->grid().localization(points, matched_x, matched_y, matched_theta,
                                                max_iterations_, learning_rate_, downsample_factor_,
                                                correlative_linear_window_, correlative_angular_window_,
                                                correlative_steps_, correlative_trigger_threshold_);

            // Gauss-Newton has no residual/confidence of its own — during a
            // fast turn the odometry seed can land far enough outside its
            // convergence basin that it locks onto a wrong local minimum
            // instead of failing. Left unchecked, that bad match still gets
            // folded (rate-limited) into the persisted correction below,
            // then insert_scan() bakes it into the map — after which every
            // future scan matches against a self-consistent but wrong map,
            // with no way to recover. Gate on match quality so a bad match
            // is discarded for this scan instead.
            int in_bounds_count = 0;
            float match_quality = anchor_submap->grid().match_score(points, matched_x, matched_y, matched_theta, in_bounds_count);

            // Log every score (not just rejections), throttled, so the
            // actual distribution of match quality during normal driving
            // vs. turns can be observed and used to calibrate
            // scan_match_score_threshold_ empirically instead of guessing.
            RCLCPP_INFO_THROTTLE(rclcpp::get_logger("SubmapManager"), throttle_clock_, 200,
                                  "match_quality=%.3f (threshold=%.2f, in_bounds=%d)",
                                  match_quality, scan_match_score_threshold_, in_bounds_count);

            // during a fast turn, raise the map-insertion bar: borderline
            // matches (which normally pass) painted at a few degrees of
            // heading error are exactly what thickens/smears walls
            float effective_insert_threshold = fast_turn ? fast_turn_score_threshold_ : scan_match_score_threshold_;

            if (in_bounds_count == 0)
            {
                // Nothing in this submap's window overlapped the current
                // scan at all — with a small, recentered submap this
                // happens whenever the nearest obstacle is farther than the
                // window's half-width (e.g. mid-aisle in open space), which
                // is common and NOT evidence of a bad pose. Treat the same
                // as the "not enough scans yet" bootstrap case: trust
                // odometry and insert as usual — UNLESS the robot is
                // mid-fast-turn: then the pose can't be verified AND
                // odometry is at its worst (rotation slip), so blindly
                // inserting is how open-area spins painted garbage into
                // the map. Skip; the area gets mapped on the next slow pass.
                if (fast_turn)
                {
                    insert_this_scan = false;
                }
            }
            else
            {
                // POSE gate (lenient, decoupled from the insert gate
                // below): fold the rate-limited refinement whenever the
                // match is at least plausible, even when it's too weak to
                // be trusted with writing the map. This decoupling is what
                // lets the pose recover after a fast turn — coupling them
                // (the old behavior) caused a measured death spiral: one
                // bad turn wedged the correction, every later match got
                // rejected (scores stayed 0.3-0.5 even with the robot
                // stationary), and the map never updated again.
                if (match_quality >= pose_correction_score_threshold_)
                {
                    // Kalman-gain-style confidence weighting (user-proposed):
                    // instead of a binary accept/reject cliff, the applied
                    // correction scales continuously with match confidence —
                    // gain 0 at the floor, 1 at full-trust score. A 0.85
                    // match steers with full authority, a 0.5 match only
                    // nudges. This is the K parameter idea: the score isn't a
                    // calibrated covariance (Gauss-Newton provides none), so
                    // this is a heuristic gain curve, not true Kalman math,
                    // but the structure — measurement trust proportional to
                    // confidence — is the same.
                    float trust_span = pose_correction_full_trust_score_ - pose_correction_score_threshold_;
                    float gain = 1.0f;
                    if (trust_span > 1e-6f)
                    {
                        gain = (match_quality - pose_correction_score_threshold_) / trust_span;
                        gain = std::min(1.0f, std::max(0.0f, gain));
                    }

                    float refine_dx = matched_x - guess.x;
                    float refine_dy = matched_y - guess.y;
                    float refine_dist = std::sqrt(refine_dx * refine_dx + refine_dy * refine_dy);
                    float refine_dtheta = std::atan2(std::sin(matched_theta - guess.theta),
                                                      std::cos(matched_theta - guess.theta));

                    float max_dist_step = max_allowed_drift_ * dt;
                    float max_theta_step = max_allowed_angular_drift_ * dt;

                    // clamp (not reject) oversized refinements: rejecting outright
                    // freezes the correction whenever odom drifts faster than the
                    // budget — clamping keeps converging toward the scan-matcher's
                    // answer at a bounded rate instead
                    float scale = gain;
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
                    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("SubmapManager"), throttle_clock_, 1000,
                                          "Match too poor even for pose correction (score %.2f < %.2f), keeping odometry guess.",
                                          match_quality, pose_correction_score_threshold_);
                }

                // INSERT gate (strict, independent): only high-confidence
                // matches may write the map — mediocre post-turn catch-up
                // matches keep refining the pose above but can no longer
                // paint smeared/doubled walls.
                if (match_quality < effective_insert_threshold)
                {
                    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("SubmapManager"), throttle_clock_, 1000,
                                          "Scan not inserted (score %.2f < %.2f%s); pose still tracked.",
                                          match_quality, effective_insert_threshold, fast_turn ? ", fast turn" : "");
                    insert_this_scan = false;
                }
            }
        }
        else
        {
            RCLCPP_WARN(rclcpp::get_logger("SubmapManager"), "Not enough scans for localization, using odometry + last known correction.");
            // bootstrap insertion is unavoidable in general (the map has to
            // start from somewhere), but not mid-fast-turn — those poses
            // are unverifiable AND at odometry's worst; wait for a slower
            // moment to lay down founding scans
            if (fast_turn)
            {
                insert_this_scan = false;
            }
        }

        last_map_x_ = map_x;
        last_map_y_ = map_y;
        last_map_theta_ = map_theta;

        if (insert_this_scan)
        {
            for (auto & submap : submaps_)
            {
                if (!submap->frozen())
                {
                    submap->insert_scan(points, map_x, map_y, map_theta);
                }
            }
        }

        auto & newest_submap = submaps_.back();

        // Rollover on EITHER scan count OR distance from the active
        // submap's own center, whichever comes first. Scan count alone
        // (the old trigger) assumes the robot can't outrun the submap's
        // physical footprint before accumulating max_scans_per_submap_/2
        // scans — true when submaps were a fixed 20x20m, false now that
        // they're a small, robot-following window: a submap that's too
        // small relative to how far the robot travels between scans would
        // otherwise get "outrun" well before the scan-count trigger fires,
        // silently dropping any lidar point that lands outside its bounds
        // for that whole stretch. Re-checking submaps_.back() is safe here
        // (not stale) because it's only read in this same call, before any
        // push_back below.
        float submap_center_x = newest_submap->grid().origin_x() + (width_ * resolution_) / 2.0f;
        float submap_center_y = newest_submap->grid().origin_y() + (height_ * resolution_) / 2.0f;
        float dx_from_center = map_x - submap_center_x;
        float dy_from_center = map_y - submap_center_y;
        float dist_from_center = std::sqrt(dx_from_center * dx_from_center + dy_from_center * dy_from_center);
        float rollover_distance = (width_ * resolution_) / 2.0f * submap_rollover_distance_fraction_;

        bool scan_count_trigger = newest_submap->scan_count() >= max_scans_per_submap_ / 2;
        bool distance_trigger = dist_from_center >= rollover_distance;

        if (scan_count_trigger || distance_trigger)
        {
            // recenter the new submap on the robot's current corrected pose
            // instead of always on world (0,0) — this is what makes a
            // submap a true local window that follows the robot, rather
            // than a repeated snapshot of the same fixed patch of world.
            // Without this, long-range/low-confidence lidar hits combined
            // with residual pose error get baked permanently into whatever
            // fixed window happened to be active, and once frozen that
            // error could never be corrected — only diluted by later
            // submaps summed on top in get_global_map().
            //
            // Snap to the shared resolution_ lattice (the same one world
            // (0,0) and every other submap's origin sits on) rather than
            // using map_x/map_y directly: an unsnapped float origin means
            // this submap's cells fall at a different sub-cell phase than
            // an overlapping submap's cells, so the same real wall gets
            // written to slightly different, adjacent cells in each —
            // blurring/doubling features wherever two submaps' footprints
            // overlap in get_global_map()'s merge. Snapping costs at most
            // half a cell (2.5cm) of recentering precision, which is
            // negligible next to the whole point of this change.
            float origin_x = std::round((map_x - (width_ * resolution_) / 2.0f) / resolution_) * resolution_;
            float origin_y = std::round((map_y - (height_ * resolution_) / 2.0f) / resolution_) * resolution_;

            submaps_.push_back(std::make_shared<Submap>(width_, height_, resolution_, origin_x, origin_y, max_scans_per_submap_));

            // Back-end: add a graph node for the new submap, chained to the
            // previous one by a sequential (odometry-derived) edge.
            int prev_node = submap_node_ids_.back();
            int new_node = pose_graph_.add_node(map_x, map_y, map_theta);
            submap_node_ids_.push_back(new_node);
            submap_anchors_.push_back({map_x, map_y, origin_x, origin_y});

            Pose2D prev_pose{pose_graph_.nodes()[prev_node].x,
                              pose_graph_.nodes()[prev_node].y,
                              pose_graph_.nodes()[prev_node].theta};
            Pose2D new_pose{map_x, map_y, map_theta};
            Pose2D relative = compose(invert(prev_pose), new_pose);
            pose_graph_.add_edge(prev_node, new_node, relative.x, relative.y, relative.theta,
                                  sequential_information_, false);

            // Attempt loop closure: does this scan match an old, frozen,
            // non-adjacent submap? If so, fold the pose graph's correction
            // into the live map->odom offset (a relocalization-style jump,
            // rate-limited exactly like the scan-matcher refinement above)
            // AND retroactively re-align every submap's origin to its
            // optimized node pose (translation-only; see submap_anchors_).
            float loop_dx, loop_dy, loop_dtheta;
            int matched_index;
            int new_submap_index = static_cast<int>(submaps_.size()) - 1;
            if (loop_closure_detector_.find_loop_closure(
                    submaps_, pose_graph_.nodes(), new_submap_index,
                    map_x, map_y, map_theta, points,
                    loop_dx, loop_dy, loop_dtheta, matched_index))
            {
                int matched_node = submap_node_ids_[matched_index];
                pose_graph_.add_edge(matched_node, new_node, loop_dx, loop_dy, loop_dtheta,
                                      loop_closure_information_, true);
                pose_graph_.optimize(pose_graph_max_iterations_);

                // Retroactive realignment: shift each submap's origin by
                // how far the optimizer moved its node since creation —
                // rigid translation of already-painted content, no pixel
                // warping needed since submaps carry independent origins.
                // Snapped to the shared resolution lattice (same reasoning
                // as at creation: unsnapped origins put overlapping submaps
                // at different sub-cell phases and blur the merge). This is
                // what heals doubled/thickened walls instead of leaving
                // every submap's drift offset baked into /map forever.
                for (size_t i = 0; i < submaps_.size() && i < submap_anchors_.size(); ++i)
                {
                    float node_x, node_y, node_theta;
                    pose_graph_.get_node_pose(submap_node_ids_[i], node_x, node_y, node_theta);

                    float shift_x = node_x - submap_anchors_[i].node_x;
                    float shift_y = node_y - submap_anchors_[i].node_y;

                    float new_origin_x = std::round((submap_anchors_[i].origin_x + shift_x) / resolution_) * resolution_;
                    float new_origin_y = std::round((submap_anchors_[i].origin_y + shift_y) / resolution_) * resolution_;
                    submaps_[i]->set_origin(new_origin_x, new_origin_y);
                }

                float graph_x, graph_y, graph_theta;
                pose_graph_.get_node_pose(new_node, graph_x, graph_y, graph_theta);

                float jump_dx = graph_x - map_x;
                float jump_dy = graph_y - map_y;
                float jump_dist = std::sqrt(jump_dx * jump_dx + jump_dy * jump_dy);
                float jump_dtheta = std::atan2(std::sin(graph_theta - map_theta),
                                                std::cos(graph_theta - map_theta));

                float max_dist_step = max_allowed_drift_ * dt;
                float max_theta_step = max_allowed_angular_drift_ * dt;
                float scale = 1.0f;
                if (jump_dist > max_dist_step && jump_dist > 1e-6f)
                {
                    scale = std::min(scale, max_dist_step / jump_dist);
                }
                if (std::abs(jump_dtheta) > max_theta_step && std::abs(jump_dtheta) > 1e-6f)
                {
                    scale = std::min(scale, max_theta_step / std::abs(jump_dtheta));
                }

                float corrected_x = map_x + scale * jump_dx;
                float corrected_y = map_y + scale * jump_dy;
                float corrected_theta = map_theta + scale * jump_dtheta;

                Pose2D corrected{corrected_x, corrected_y, corrected_theta};
                Pose2D new_correction = compose(corrected, invert(odom_pose));
                correction_x_ = new_correction.x;
                correction_y_ = new_correction.y;
                correction_theta_ = new_correction.theta;

                last_map_x_ = corrected_x;
                last_map_y_ = corrected_y;
                last_map_theta_ = corrected_theta;

                RCLCPP_INFO(rclcpp::get_logger("SubmapManager"),
                            "Loop closure: submap %d matched submap %d, pose correction (%.3f, %.3f, %.3f rad)",
                            new_submap_index, matched_index,
                            scale * jump_dx, scale * jump_dy, scale * jump_dtheta);
            }
        }

    }

    nav_msgs::msg::OccupancyGrid SubmapManager::get_global_map(const std::string & frame_id, const rclcpp::Time & stamp) const
    {
        nav_msgs::msg::OccupancyGrid global_map;

        if (submaps_.empty()) return global_map;

        // Build metadata from the global map's own fixed frame rather than
        // seeding from any one submap — submaps no longer share a
        // coordinate frame with each other now that they recenter on the
        // robot, so there's no single submap whose grid meta is "the" map.
        geometry_msgs::msg::Pose origin_pose;
        origin_pose.position.x = global_map_origin_x_;
        origin_pose.position.y = global_map_origin_y_;
        origin_pose.orientation.w = 1.0;

        global_map.header.frame_id = frame_id;
        global_map.header.stamp = stamp;
        global_map.info.resolution = resolution_;
        global_map.info.width = global_map_width_;
        global_map.info.height = global_map_height_;
        global_map.info.origin = origin_pose;
        global_map.data.resize(global_map_width_ * global_map_height_);

        // merge every submap cell-wise (log-odds sum) instead of publishing
        // only the newest one — a fresh submap holds just the latest scans,
        // so publishing it alone makes previously mapped structure vanish
        // each time a submap rolls over. Each submap now has its own origin,
        // so convert each global cell to world coordinates once, then ask
        // every submap for its own local cell index at that world point
        // (world_to_cell/get_log_odds are already per-instance and
        // bounds-safe — no shared-index assumption left).
        for (int cy = 0; cy < global_map_height_; ++cy)
        {
            for (int cx = 0; cx < global_map_width_; ++cx)
            {
                float wx = (static_cast<float>(cx) * resolution_) + global_map_origin_x_ + (resolution_ / 2.0f);
                float wy = (static_cast<float>(cy) * resolution_) + global_map_origin_y_ + (resolution_ / 2.0f);

                float log_odds_sum = 0.0f;
                bool known = false;

                for (const auto & submap : submaps_)
                {
                    int sub_cx = 0, sub_cy = 0;
                    submap->grid().world_to_cell(wx, wy, sub_cx, sub_cy);
                    float l = submap->grid().get_log_odds(sub_cx, sub_cy);
                    if (l != 0.0f)
                    {
                        known = true;
                        log_odds_sum += l;
                    }
                }

                int index = (cy * global_map_width_) + cx;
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