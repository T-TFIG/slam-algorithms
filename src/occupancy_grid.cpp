#include "cartographer_reinvented/occupancy_grid.hpp"

namespace cartographer_reinvented
{
    OccupancyGrid::OccupancyGrid(int width, int height, float resolution, float origin_x, float origin_y)
    : width_(width), height_(height), resolution_(resolution), origin_x_(origin_x), origin_y_(origin_y)
    {
        log_odds_.resize(width_ * height_, 0.0f);
    }

    OccupancyGrid::OccupancyGrid(const SlamConfig & config)
    : width_(config.width), height_(config.height), resolution_(config.resolution),
      origin_x_(-(config.width * config.resolution) / 2.0f),
      origin_y_(-(config.height * config.resolution) / 2.0f)
    {
        log_odds_.resize(width_ * height_, 0.0f);
    }


    std::vector<Eigen::Vector2f> OccupancyGrid::laser_to_cartesian(const sensor_msgs::msg::LaserScan & scan)
    {
        double angle_min = scan.angle_min;
        double angle_max = scan.angle_max;
        double angle_increment = scan.angle_increment;
        double range_min = scan.range_min;
        double range_max = scan.range_max;

        int number_of_point = scan.ranges.size();

        std::vector<Eigen::Vector2f> cartesian_space;

        for (int i = 0; i < number_of_point; i++)
        {
            double curr_scan_ranges = scan.ranges[i];

            if (curr_scan_ranges >= range_min && 
                curr_scan_ranges <= range_max &&
                !std::isnan(curr_scan_ranges) &&
                !std::isinf(curr_scan_ranges))
            {
                double curr_angle = angle_min + (i * angle_increment);
                Eigen::Vector2f cur_cartesian(curr_scan_ranges * std::cos(curr_angle), curr_scan_ranges * std::sin(curr_angle));
                cartesian_space.push_back(cur_cartesian);
            }
        
        }   

        return cartesian_space;
        
    }


    void OccupancyGrid::world_to_cell(float wx, float wy, int & cx, int & cy) const
    {
        cx = static_cast<int>((wx - origin_x()) / resolution());
        cy = static_cast<int>((wy - origin_y()) / resolution());
    }


    void OccupancyGrid::cell_to_world(int cx, int cy, float & wx, float & wy) const
    {
        wx = (static_cast<float>(cx) * resolution()) + origin_x() + (resolution()/2);
        wy = (static_cast<float>(cy) * resolution()) + origin_y() + (resolution()/2);
    }

    bool OccupancyGrid::in_bounds(int cx, int cy) const
    {
        if (cx < 0 || cx >= width() || cy < 0 || cy >= height())
        {
            return false; 
        }
        
        return true; 
    }

    
    float OccupancyGrid::get_log_odds(int cx, int cy) const
    {
        if(!in_bounds(cx, cy))
        {
            return 0.0f;
        }

        int index = (cy * width_) + cx;

        return log_odds_[index];
    }

    float OccupancyGrid::get_probability(int cx, int cy) const
    {
        float L = get_log_odds(cx, cy);

        return 1.0f/(1.0f + std::exp(-L));
    }

    void OccupancyGrid::update_hit(int cx, int cy)
    {
        if (!in_bounds(cx, cy))
        {
            return;
        }

        float L = get_log_odds(cx, cy);
        float L_new = std::min(L + L_OCC, L_MAX);

        int index = (cy * width_) + cx;
        log_odds_[index] = L_new;
    }

    void OccupancyGrid::update_free(int cx, int cy)
    {
        if (!in_bounds(cx, cy))
        {
            return;
        }

        float L = get_log_odds(cx, cy);
        float L_new = std::max(L + L_FREE, L_MIN);

        int index = (cy * width_) + cx;
        log_odds_[index] = L_new;

    }

    // One level of Hector-style Gauss-Newton scan-to-map matching against `grid`.
    // Minimises sum_i (1 - M(S_i(xi)))^2 where M is the interpolated occupancy
    // probability and S_i(xi) maps a scan point into the map at pose xi=(x,y,th).
    // Unlike fixed-step gradient descent, GN uses the local curvature (H) to take
    // a properly-scaled step, so it converges in a handful of iterations instead
    // of crawling — this is what makes the correction actually track the robot.
    static void gauss_newton_level(const OccupancyGrid & grid,
                                   const std::vector<Eigen::Vector2f> & points,
                                   float & robot_x, float & robot_y, float & robot_theta,
                                   int max_iterations)
    {
        for (int iter = 0; iter < max_iterations; ++iter)
        {
            float cos_theta = std::cos(robot_theta);
            float sin_theta = std::sin(robot_theta);

            Eigen::Matrix3f H = Eigen::Matrix3f::Zero();
            Eigen::Vector3f b = Eigen::Vector3f::Zero();

            for (const auto & p_local : points)
            {
                float wx = (p_local.x() * cos_theta) - (p_local.y() * sin_theta) + robot_x;
                float wy = (p_local.x() * sin_theta) + (p_local.y() * cos_theta) + robot_y;

                float M = grid.interpolate(wx, wy);
                Eigen::Vector2f grad = grid.gradient(wx, wy);

                // dS/dtheta for this point
                float dwx_dtheta = -p_local.x() * sin_theta - p_local.y() * cos_theta;
                float dwy_dtheta =  p_local.x() * cos_theta - p_local.y() * sin_theta;

                // J = dM/dxi  (1x3): [dM/dx, dM/dy, dM/dtheta]
                Eigen::Vector3f J;
                J(0) = grad.x();
                J(1) = grad.y();
                J(2) = grad.x() * dwx_dtheta + grad.y() * dwy_dtheta;

                float residual = 1.0f - M;   // want M -> 1 on occupied cells
                H += J * J.transpose();
                b += J * residual;
            }

            // Levenberg-style damping keeps H invertible when the scan is
            // geometrically degenerate (e.g. a single flat wall gives no
            // information along it) instead of producing a wild step.
            H += 1e-3f * Eigen::Matrix3f::Identity();

            Eigen::Vector3f delta = H.ldlt().solve(b);
            if (!delta.allFinite()) break;

            robot_x     += delta(0);
            robot_y     += delta(1);
            robot_theta += delta(2);

            // converged: further iterations won't move the pose meaningfully
            if (delta.head<2>().norm() < 1e-4f && std::abs(delta(2)) < 1e-4f) break;
        }

        robot_theta = std::atan2(std::sin(robot_theta), std::cos(robot_theta));
    }

    // Correlative (grid-search) pre-step: before Gauss-Newton refines from
    // wherever it's seeded, exhaustively score a window of candidate poses
    // around the seed against `grid` (reusing match_score(), already used
    // elsewhere for accept/reject decisions) and jump to whichever one
    // scores best. This is what actually fixes convergence to a wrong local
    // minimum when the seed is far enough off (confirmed this session: fast
    // rotation pushes match quality down to 0.03-0.5) — Gauss-Newton alone
    // only ever walks downhill from its start point and has no way to
    // recover from a bad seed on its own. Deliberately NOT true
    // branch-and-bound (no upper-bound pruning of the search tree) — a
    // plain exhaustive sweep over a modest, shrinking window at each
    // pyramid level, simpler to verify and sufficient at this project's
    // scale (small local submaps, scans gated by movement, not every raw
    // lidar tick).
    static void correlative_search(const OccupancyGrid & grid,
                                    const std::vector<Eigen::Vector2f> & points,
                                    float & robot_x, float & robot_y, float & robot_theta,
                                    float linear_window, float angular_window, int steps)
    {
        if (points.empty() || steps <= 0) return;

        // seed itself is the baseline candidate — a swept candidate only
        // replaces it if it has real coverage AND strictly beats this
        // score, so the search can never land on something worse than the
        // seed. match_score()'s 0.0f zero-coverage sentinel is unambiguous
        // (get_probability()'s logistic form can never itself produce
        // exactly 0.0f), so a zero-coverage candidate can never win here.
        int best_in_bounds = 0;
        float best_score = grid.match_score(points, robot_x, robot_y, robot_theta, best_in_bounds);
        float best_x = robot_x, best_y = robot_y, best_theta = robot_theta;

        float lin_step = (steps > 1) ? (2.0f * linear_window / static_cast<float>(steps - 1)) : 0.0f;
        float ang_step = (steps > 1) ? (2.0f * angular_window / static_cast<float>(steps - 1)) : 0.0f;
        int half = steps / 2;

        for (int ix = -half; ix <= half; ++ix)
        {
            for (int iy = -half; iy <= half; ++iy)
            {
                for (int ith = -half; ith <= half; ++ith)
                {
                    if (ix == 0 && iy == 0 && ith == 0) continue;  // already have the seed's own score

                    float cand_x = robot_x + static_cast<float>(ix) * lin_step;
                    float cand_y = robot_y + static_cast<float>(iy) * lin_step;
                    float cand_theta = robot_theta + static_cast<float>(ith) * ang_step;

                    int cand_in_bounds = 0;
                    float cand_score = grid.match_score(points, cand_x, cand_y, cand_theta, cand_in_bounds);

                    if (cand_in_bounds > 0 && cand_score > best_score)
                    {
                        best_score = cand_score;
                        best_x = cand_x;
                        best_y = cand_y;
                        best_theta = cand_theta;
                    }
                }
            }
        }

        robot_x = best_x;
        robot_y = best_y;
        robot_theta = best_theta;
    }

    void OccupancyGrid::localization(const std::vector<Eigen::Vector2f> & points,
                                      float & robot_x, float & robot_y, float & robot_theta,
                                      int max_iterations, float /*learning_rate*/, int downsample_factor,
                                      float correlative_linear_window, float correlative_angular_window,
                                      int correlative_steps, float correlative_trigger_threshold) const
    {
        if (points.empty()) return;

        float seed_x = robot_x, seed_y = robot_y, seed_theta = robot_theta;

        // Attempt 1: plain coarse-to-fine Gauss-Newton, exactly as before
        // this feature existed — no candidate search at all. This is the
        // fast path and stays completely untouched for the common case
        // where odometry is already good.
        for (int factor = std::max(downsample_factor, 1); factor >= 1; factor /= 2)
        {
            if (factor == 1)
            {
                gauss_newton_level(*this, points, robot_x, robot_y, robot_theta, max_iterations);
                break;
            }
            OccupancyGrid coarse = downsample(factor);
            gauss_newton_level(coarse, points, robot_x, robot_y, robot_theta, max_iterations);
        }

        int gn_in_bounds = 0;
        float gn_score = match_score(points, robot_x, robot_y, robot_theta, gn_in_bounds);

        // If attempt 1 already looks solid (or there's nothing to verify
        // against at all), stop here — this is the common case and must
        // stay exactly as fast/behaved as plain Gauss-Newton always was.
        if (gn_in_bounds == 0 || gn_score >= correlative_trigger_threshold) return;

        // Attempt 2 (recovery only): attempt 1 scored badly, meaning the
        // seed was likely outside Gauss-Newton's basin (e.g. a fast turn).
        // Search a window of candidates around the ORIGINAL seed — not
        // around attempt 1's already-bad result — then re-run the same
        // coarse-to-fine Gauss-Newton from whichever candidate scores best
        // at each level.
        //
        // This is NOT run unconditionally before Gauss-Newton (an earlier
        // version of this code did that and made things measurably worse:
        // the coarse pyramid levels are max-pooled/dilated, so a position
        // that's actually wrong can score deceptively well against the
        // blurred coarse grid, dragging an already-good seed away from the
        // truth before Gauss-Newton ever got a chance — and since each
        // finer level's window shrinks around whatever the previous level
        // picked, that mistake could never be undone). Gating this behind
        // "attempt 1 already failed" means the risky wide search only ever
        // runs when there's real evidence something needs recovering, and
        // the final full-resolution score comparison below (not the coarse
        // search's own internal ranking) is what decides whether to trust
        // its result.
        float recovered_x = seed_x, recovered_y = seed_y, recovered_theta = seed_theta;
        float window_scale = 1.0f;  // halved each level, tracked independently of
                                     // `factor` so this stays correct even if
                                     // downsample_factor isn't a clean power of 2
        for (int factor = std::max(downsample_factor, 1); factor >= 1; factor /= 2)
        {
            if (factor == 1)
            {
                gauss_newton_level(*this, points, recovered_x, recovered_y, recovered_theta, max_iterations);
                break;
            }
            OccupancyGrid coarse = downsample(factor);
            correlative_search(coarse, points, recovered_x, recovered_y, recovered_theta,
                                correlative_linear_window * window_scale,
                                correlative_angular_window * window_scale,
                                correlative_steps);
            gauss_newton_level(coarse, points, recovered_x, recovered_y, recovered_theta, max_iterations);
            window_scale *= 0.5f;
        }

        // Only keep the recovery attempt if it PROVABLY beats attempt 1 on
        // the full-resolution grid — never trust the coarse search's own
        // ranking as ground truth. If it doesn't help, fall back to
        // attempt 1's result rather than something worse.
        int recovered_in_bounds = 0;
        float recovered_score = match_score(points, recovered_x, recovered_y, recovered_theta, recovered_in_bounds);

        if (recovered_in_bounds > 0 && recovered_score > gn_score)
        {
            robot_x = recovered_x;
            robot_y = recovered_y;
            robot_theta = recovered_theta;
        }
        // else: robot_x/y/theta already hold attempt 1's result, untouched.
    }

    float OccupancyGrid::insert_scan(const std::vector<Eigen::Vector2f> & points, float robot_x, float robot_y, float robot_theta)
    {

        int robot_cx = 0, robot_cy = 0;
        world_to_cell(robot_x, robot_y, robot_cx, robot_cy);

        float cos_theta = std::cos(robot_theta);
        float sin_theta = std::sin(robot_theta);

        float total_map_change = 0.0f;
        int valid_points_count = 0;

        for (const auto & p_local : points)
        {
            float wx = (p_local.x() * cos_theta) - (p_local.y() * sin_theta) + robot_x;
            float wy = (p_local.x() * sin_theta) + (p_local.y() * cos_theta) + robot_y;

            int hit_cx = 0, hit_cy = 0;
            world_to_cell(wx, wy, hit_cx, hit_cy);

            if (in_bounds(hit_cx, hit_cy))
            {
                float current_log_odds = get_log_odds(hit_cx, hit_cy);

                float next_log_odds = std::min(current_log_odds + L_OCC, L_MAX);
                float cell_delta = std::abs(next_log_odds - current_log_odds);

                total_map_change += cell_delta;
                valid_points_count++;
            }

            bresenham(robot_cx, robot_cy, hit_cx, hit_cy);
            update_hit(hit_cx, hit_cy);
        }

        if (valid_points_count == 0) return 0.0f;
        return total_map_change / static_cast<float>(valid_points_count);
        
    }

    void OccupancyGrid::bresenham(int x0, int y0, int x1, int y1)
    {
        int dx = std::abs(x1 - x0);
        int dy = std::abs(y1 - y0);

        int sx = (x0 < x1) ? 1 : -1;
        int sy = (y0 < y1) ? 1 : -1;

        int err = dx - dy;

        while (true)
        {
            if (x0 == x1 && y0 == y1)
            {
                break;
            }

            update_free(x0, y0);

            int e2 = 2 * err;

            if (e2 > -dy)
            {
                err -= dy;
                x0 += sx;
            }

            if (e2 < dx)
            {
                err += dx;
                y0 += sy;
            }   
        }
    }

    nav_msgs::msg::OccupancyGrid OccupancyGrid::to_ros_msg(const std::string & frame_id, const rclcpp::Time & stamp) const
    {
        nav_msgs::msg::OccupancyGrid msg;
        geometry_msgs::msg::Pose msg_pose;
        
        // origin pose
        msg_pose.position.x = origin_x();
        msg_pose.position.y = origin_y();
        msg_pose.orientation.w = 1.0;

        // header
        msg.header.frame_id = frame_id;
        msg.header.stamp = stamp;

        // information
        msg.info.resolution = resolution();
        msg.info.width = width();
        msg.info.height = height();
        msg.info.origin = msg_pose;

        // data
        msg.data.resize(width() * height());

        for (int cy = 0; cy < height(); ++cy)
        {
            for (int cx = 0; cx < width(); ++cx)
            {
                int index = (cy * width()) + cx;

                float log_odd_val = get_log_odds(cx, cy);

                if (log_odd_val == 0.0f)
                {
                    msg.data[index] = -1;
                }
                else
                {
                    float prob = get_probability(cx, cy);

                    msg.data[index] = static_cast<int8_t>(std::round(prob * 100.0f));
                }
                
            }
            
        }

        return msg;
        
    }

    float OccupancyGrid::interpolate(float wx, float wy) const
    {
        float x_grid = (wx - origin_x())/resolution();
        float y_grid = (wy - origin_y())/resolution();

        int x0 = static_cast<int>(std::floor(x_grid));
        int y0 = static_cast<int>(std::floor(y_grid));
        int x1 = x0 + 1;
        int y1 = y0 + 1;

        if (!in_bounds(x0, y0) || !in_bounds(x0, y1) 
        || !in_bounds(x1, y0) || !in_bounds(x1, y1))
        {
            return 0.5f;
        }

        float delta_x = x_grid - static_cast<float>(x0);
        float delta_y = y_grid - static_cast<float>(y0);

        float p00 = get_probability(x0, y0);
        float p01 = get_probability(x0, y1);
        float p10 = get_probability(x1, y0);
        float p11 = get_probability(x1, y1);

        float interpolated_prob = (1.0f - delta_x) * (1.0f - delta_y) * p00 +
                                  delta_x * (1.0f - delta_y) * p10 + 
                                  (1.0f - delta_x) * delta_y * p01 + 
                                  delta_x * delta_y * p11;

        return interpolated_prob;
    }


    float OccupancyGrid::match_score(const std::vector<Eigen::Vector2f> & points,
                                      float robot_x, float robot_y, float robot_theta,
                                      int & out_in_bounds_count) const
    {
        out_in_bounds_count = 0;
        if (points.empty()) return 0.0f;

        float cos_t = std::cos(robot_theta);
        float sin_t = std::sin(robot_theta);

        // Only average over points that actually land inside this grid's
        // own window — interpolate() returns exactly 0.5f ("unknown") for
        // anything out of bounds, so including out-of-bounds points here
        // silently drags the average toward 0.5 regardless of how good the
        // alignment actually is. That's harmless when a submap covers the
        // whole lidar range, but with a small, recentered submap and a
        // long-range lidar, most of a scan's points fall outside the
        // window by simple geometry — averaging them in made this score
        // structurally incapable of exceeding a normal threshold almost
        // ever, independent of match quality (confirmed empirically: scores
        // were landing at ~0.500 across nearly every scan).
        float sum = 0.0f;
        int in_bounds_count = 0;
        for (const auto & p : points)
        {
            float wx = (p.x() * cos_t) - (p.y() * sin_t) + robot_x;
            float wy = (p.x() * sin_t) + (p.y() * cos_t) + robot_y;

            int cx = 0, cy = 0;
            world_to_cell(wx, wy, cx, cy);
            if (!in_bounds(cx, cy)) continue;

            sum += interpolate(wx, wy);
            ++in_bounds_count;
        }

        out_in_bounds_count = in_bounds_count;
        if (in_bounds_count == 0) return 0.0f;  // nothing in this grid's window to verify against
        return sum / static_cast<float>(in_bounds_count);
    }

    Eigen::Vector2f OccupancyGrid::gradient(float wx, float wy) const
    {
        float step = resolution_;

        float active_x_plus = interpolate(wx + step, wy);
        float active_x_minus = interpolate(wx - step, wy);
        float active_y_plus = interpolate(wx, wy + step);
        float active_y_minus = interpolate(wx, wy - step);

        float grad_x = (active_x_plus - active_x_minus) / (2.0f * step);
        float grad_y = (active_y_plus - active_y_minus) / (2.0f * step);

        return Eigen::Vector2f(grad_x, grad_y);
    }


    OccupancyGrid OccupancyGrid::downsample(int factor) const
    {
        int new_width = width_ / factor;
        int new_height = height_ / factor;
        float new_resolution = resolution_ * factor;

        OccupancyGrid down_sampling(new_width, new_height, new_resolution, origin_x_, origin_y_);
        down_sampling.log_odds_.resize(new_width * new_height, L_MIN);

        for (int new_cy = 0; new_cy < new_height; ++new_cy)
        {
            for (int new_cx = 0; new_cx < new_width; ++new_cx)
            {
                float max_log_odds = L_MIN;

                for (int dy = 0; dy < factor; ++dy)
                {
                    for (int dx = 0; dx < factor; ++dx)
                    {
                        int old_cx = (new_cx * factor) + dx;
                        int old_cy = (new_cy * factor) + dy;

                        if (in_bounds(old_cx, old_cy))
                        {
                            max_log_odds = std::max(max_log_odds, get_log_odds(old_cx, old_cy));
                        }
                    }
                    
                }

                int new_index = (new_cy * new_width) + new_cx;
                down_sampling.log_odds_[new_index] = max_log_odds;
             
            }
            
        }

        return down_sampling;
    }





    // ดูเรื่อง bilinear interpolate ด้วย 
    // กับ bresenham
    // แล้วก็ gredient ว่ามาจากอะไร












}