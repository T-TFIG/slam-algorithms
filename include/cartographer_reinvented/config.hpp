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

        // Localization parameters
        int max_iters;
        float lr;
        float max_drift;
        float max_angular_drift;
        int downsample_factor;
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

            config.max_iters = config_node["localization"]["max_iterations"].as<int>();
            config.lr = config_node["localization"]["learning_rate"].as<float>();
            config.max_drift = config_node["localization"]["max_allowed_drift"].as<float>();
            config.max_angular_drift = config_node["localization"]["max_allowed_angular_drift"].as<float>();
            config.downsample_factor = config_node["localization"]["downsample_factor"].as<int>();

        }
        catch (const std::exception & e)
        {
            std::cerr << "Error loading configuration: " << e.what() << std::endl;
            throw;
        }

        return config;
    }
}