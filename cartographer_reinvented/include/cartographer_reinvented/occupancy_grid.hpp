#ifndef CARTOGRAPHER_REINVENTED__OCCUPANCY_GRID_HPP_
#define CARTOGRAPHER_REINVENTED__OCCUPANCY_GRID_HPP_

#include <vector>
#include <cmath>
#include <eigen3/Eigen/Dense>
#include <numbers>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include "cartographer_reinvented/config.hpp"

namespace cartographer_reinvented
{

class OccupancyGrid
{
public:
    // ── constructor ───────────────────────────────────────────────────────────
    OccupancyGrid(int width, int height, float resolution,
                  float origin_x, float origin_y);
    explicit OccupancyGrid(const SlamConfig & config);

    // ── scan preprocessing ────────────────────────────────────────────────────
    // converts raw LaserScan (polar) into clean Cartesian points in robot frame
    // returns: vector of (x,y) points, invalid rays already filtered out
    static std::vector<Eigen::Vector2f> laser_to_cartesian(
        const sensor_msgs::msg::LaserScan & scan);

    // ── coordinate conversion ─────────────────────────────────────────────────
    void world_to_cell(float wx, float wy, int & cx, int & cy) const;
    void cell_to_world(int cx, int cy, float & wx, float & wy) const;
    bool in_bounds(int cx, int cy) const;

    // ── cell read ─────────────────────────────────────────────────────────────
    float get_log_odds(int cx, int cy) const;
    float get_probability(int cx, int cy) const;   // converts L → P(occ)

    // ── log-odds update ───────────────────────────────────────────────────────
    void update_hit(int cx, int cy);
    void update_free(int cx, int cy);

    // ── main update entry point ───────────────────────────────────────────────
    // takes clean Cartesian points + robot pose, runs Bresenham, updates grid
    float insert_scan(const std::vector<Eigen::Vector2f> & points,
                     float robot_x, float robot_y, float robot_theta);

    // ── scan matcher support  (Stage 2 — Gauss-Newton) ───────────────────────
    float interpolate(float wx, float wy) const;
    Eigen::Vector2f gradient(float wx, float wy) const;

    // how well `points`, transformed by (robot_x, robot_y, robot_theta), sit
    // on already-occupied cells of this grid — average interpolated
    // occupancy probability over the scan. Not a real covariance (there's no
    // residual/confidence out of Gauss-Newton), just a cheap sanity check
    // used to accept/reject a match result: shared by the continuous
    // scan-matching path (submap_manager.cpp) and loop closure verification
    // (loop_closure_detector.cpp), which used to duplicate this logic.
    // Averages only over points that land inside THIS grid's own window —
    // out_in_bounds_count reports how many that was, so a caller can tell
    // "verified and looks wrong" (low score, some coverage) apart from
    // "nothing in this window to compare against" (zero coverage, score
    // forced to 0.0f) — those need different treatment: the former is
    // real evidence of a bad match, the latter is simply the submap being
    // smaller than the current scan's range and isn't evidence of anything.
    float match_score(const std::vector<Eigen::Vector2f> & points,
                       float robot_x, float robot_y, float robot_theta,
                       int & out_in_bounds_count) const;

    // ── coarse-to-fine pyramid support ────────────────────────────────────────
    // max-pooled, coarser-resolution copy of this grid, used both by the
    // correlative search and Gauss-Newton pyramid inside localization().
    OccupancyGrid downsample(int factor) const;

    // localization lidar odometry. Runs plain coarse-to-fine Gauss-Newton
    // first (unchanged fast path). Only if that result's own match_score
    // comes back below correlative_trigger_threshold does it attempt
    // recovery: a correlative grid search (see correlative_search() in
    // occupancy_grid.cpp) around the ORIGINAL seed at each pyramid level,
    // re-run through Gauss-Newton, and kept only if it provably scores
    // better than the first attempt on the full-resolution grid. This
    // fallback-only structure (search only as recovery, and only trusted
    // after a final score comparison) is deliberate — running the search
    // unconditionally before Gauss-Newton was tried and made things worse:
    // the coarse pyramid levels are max-pooled/dilated, so a wrong position
    // can score deceptively well there and drag an already-good seed off
    // course. correlative_linear_window/correlative_angular_window are the
    // coarsest level's half-widths (halved at each finer level);
    // correlative_steps is candidates per axis per level.
    void localization(const std::vector<Eigen::Vector2f> & points,
                       float & robot_x, float & robot_y, float & robot_theta,
                       int max_iterations, float learning_rate, int downsample_factor,
                       float correlative_linear_window, float correlative_angular_window,
                       int correlative_steps, float correlative_trigger_threshold) const;

    // ── ROS output ────────────────────────────────────────────────────────────
    nav_msgs::msg::OccupancyGrid to_ros_msg(const std::string & frame_id,
                                             const rclcpp::Time & stamp) const;

    int   width()      const { return width_; }
    int   height()     const { return height_; }
    float resolution() const { return resolution_; }
    float origin_x()   const { return origin_x_; }
    float origin_y()   const { return origin_y_; }

    // translate this grid's frame without touching pixel data — every
    // world<->cell conversion goes through origin_x_/origin_y_, so moving
    // the origin relocates the whole submap rigidly. Used by the back-end
    // to retroactively re-align frozen submaps after a pose-graph
    // optimization (translation only; rotation would need resampling).
    void set_origin(float ox, float oy) { origin_x_ = ox; origin_y_ = oy; }

private:
    std::vector<float> log_odds_;   
    int   width_;
    int   height_;
    float resolution_;              // metres per cell
    float origin_x_;               // world X coordinate of cell (0,0)
    float origin_y_;               // world Y coordinate of cell (0,0)

    // sensor model constants — tune L_OCC and L_FREE for your environment.
    // Deliberately asymmetric (hits count ~4x more than misses), matching
    // real Cartographer's gentle-miss model: a thin obstacle gets only ~1
    // hit per sweep while rays pass *around* it carving free space every
    // sweep, so symmetric-ish weights (-0.4 here previously) let repeated
    // misses erase small-but-real structure ("dots" walls) faster than
    // hits could ever defend it — especially since the published map sums
    // log-odds across submaps, so fresh carving in the active submap
    // cancels a frozen submap's evidence too.
    static constexpr float L_OCC  =  0.85f;
    static constexpr float L_FREE = -0.20f;
    static constexpr float L_MIN  = -3.5f;
    static constexpr float L_MAX  =  3.5f;

    // internal helper called by insert_scan
    void bresenham(int x0, int y0, int x1, int y1);

};

}  // namespace cartographer_reinvented

#endif  // CARTOGRAPHER_REINVENTED__OCCUPANCY_GRID_HPP_
