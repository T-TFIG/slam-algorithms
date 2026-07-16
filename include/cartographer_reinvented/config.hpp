#pragma once

#include <string>
#include <iostream>
#include <yaml-cpp/yaml.h>

namespace cartographer_reinvented
{
    struct SlamConfig
    {
        // submap parameters
        int width;
        int height;
        float resolution;
        int max_scans;
        int min_scans_local;

        // published /map size — decoupled from submap size so the total
        // published extent doesn't change as submaps shrink/recenter
        int global_map_width;
        int global_map_height;

        // fraction of the submap's half-width at which a new submap is
        // spawned early (distance-based rollover), so the robot can't
        // outrun a small submap's footprint before the scan-count trigger
        // would otherwise fire
        float submap_rollover_distance_fraction;

        // Localization parameters
        int max_iters;
        float lr;
        float max_drift;
        float max_angular_drift;

        // time constant (s) for leaking the heading component of the
        // map->odom correction back toward zero — i.e., anchoring long-term
        // heading to the gyro-fused odometry instead of the scan matcher.
        // Measured: the gyro's heading stays within ~0.7 deg through hard
        // maneuvers while the matcher's per-scan heading refinements
        // random-walk (integrated to 6 deg over one loop drive — the
        // "bent map" signature); rate limits can't stop a random walk of
        // small steps, but a slow leak to the gyro reference can.
        float heading_correction_tau;
        int downsample_factor;

        // correlative grid-search recovery step — only triggered when a
        // plain Gauss-Newton match's own score falls below
        // correlative_trigger_threshold, see occupancy_grid.cpp
        float correlative_linear_window;
        float correlative_angular_window;
        int   correlative_steps;
        float correlative_trigger_threshold;

        float scan_match_score_threshold;

        // Lenient gate for folding a scan-match refinement into the
        // persisted map->odom correction — deliberately LOWER than
        // scan_match_score_threshold (the map-insertion gate). Decoupling
        // these is what lets the pose recover after a fast turn: the
        // correction keeps converging from mediocre-but-plausible matches
        // while the map only accepts high-confidence scans. Coupling them
        // (the old behavior) caused a death spiral — one bad turn wedged
        // the correction, every subsequent match got rejected, and the map
        // never updated again.
        float pose_correction_score_threshold;

        // score at which a match earns FULL pose-correction gain. Between
        // pose_correction_score_threshold (gain 0) and this value, the
        // applied correction scales linearly with the match score — a
        // Kalman-gain-style continuous confidence weighting instead of the
        // old binary accept/reject cliff (user-proposed: score 0.85 → high
        // trust, 0.4 → low trust, weight the correction accordingly).
        float pose_correction_full_trust_score;

        // fast-turn protection: above this measured angular rate (rad/s,
        // from consecutive odom samples), scan insertion demands a stricter
        // match score, and scans that can't be verified at all (zero
        // coverage / bootstrap) are skipped entirely — odometry is at its
        // least trustworthy during fast rotation (wheel slip), which is
        // exactly when blind insertion smears walls
        float fast_turn_angular_rate;
        float fast_turn_score_threshold;

        // Back-end parameters (pose graph + loop closure)
        float sequential_information;
        float loop_closure_search_radius;
        int   loop_closure_min_index_gap;
        float loop_closure_score_threshold;
        float loop_closure_information;
        float max_correction_dist;
        float max_correction_angle;
        int   pose_graph_max_iterations;
    };


    inline SlamConfig load_config(const std::string & config_path)
    {
        SlamConfig config;

        try
        {
            YAML::Node config_node = YAML::LoadFile(config_path);

            config.width = config_node["submap_manager"]["width"].as<int>();
            config.height = config_node["submap_manager"]["height"].as<int>();
            config.resolution = config_node["submap_manager"]["resolution"].as<float>();
            config.max_scans = config_node["submap_manager"]["max_scans_per_submap"].as<int>();
            config.min_scans_local = config_node["submap_manager"]["min_scan_for_localization"].as<int>();
            config.global_map_width = config_node["submap_manager"]["global_map_width"].as<int>();
            config.global_map_height = config_node["submap_manager"]["global_map_height"].as<int>();
            config.submap_rollover_distance_fraction = config_node["submap_manager"]["submap_rollover_distance_fraction"].as<float>();

            config.max_iters = config_node["localization"]["max_iterations"].as<int>();
            config.lr = config_node["localization"]["learning_rate"].as<float>();
            config.max_drift = config_node["localization"]["max_allowed_drift"].as<float>();
            config.max_angular_drift = config_node["localization"]["max_allowed_angular_drift"].as<float>();
            config.heading_correction_tau = config_node["localization"]["heading_correction_tau"].as<float>();
            config.downsample_factor = config_node["localization"]["downsample_factor"].as<int>();
            config.correlative_linear_window = config_node["localization"]["correlative_linear_window"].as<float>();
            config.correlative_angular_window = config_node["localization"]["correlative_angular_window"].as<float>();
            config.correlative_steps = config_node["localization"]["correlative_steps"].as<int>();
            config.correlative_trigger_threshold = config_node["localization"]["correlative_trigger_threshold"].as<float>();
            config.scan_match_score_threshold = config_node["localization"]["scan_match_score_threshold"].as<float>();
            config.pose_correction_score_threshold = config_node["localization"]["pose_correction_score_threshold"].as<float>();
            config.pose_correction_full_trust_score = config_node["localization"]["pose_correction_full_trust_score"].as<float>();
            config.fast_turn_angular_rate = config_node["localization"]["fast_turn_angular_rate"].as<float>();
            config.fast_turn_score_threshold = config_node["localization"]["fast_turn_score_threshold"].as<float>();

            config.sequential_information = config_node["back_end"]["sequential_information"].as<float>();
            config.loop_closure_search_radius = config_node["back_end"]["loop_closure_search_radius"].as<float>();
            config.loop_closure_min_index_gap = config_node["back_end"]["loop_closure_min_index_gap"].as<int>();
            config.loop_closure_score_threshold = config_node["back_end"]["loop_closure_score_threshold"].as<float>();
            config.loop_closure_information = config_node["back_end"]["loop_closure_information"].as<float>();
            config.max_correction_dist = config_node["back_end"]["max_correction_dist"].as<float>();
            config.max_correction_angle = config_node["back_end"]["max_correction_angle"].as<float>();
            config.pose_graph_max_iterations = config_node["back_end"]["pose_graph_max_iterations"].as<int>();

        }
        catch (const std::exception & e)
        {
            std::cerr << "Error loading configuration: " << e.what() << std::endl;
            throw;
        }

        return config;
    }
}