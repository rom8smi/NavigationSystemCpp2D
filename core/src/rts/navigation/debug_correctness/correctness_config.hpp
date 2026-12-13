#ifndef RTS_CORRECTNESS_CONFIG_HPP
#define RTS_CORRECTNESS_CONFIG_HPP

#include <string>

using namespace std;

namespace rts
{
    struct CorrectnessConfig
    {
        int time_series_sample_interval;
        int max_anomalies_per_category;
        int max_static_path_probes;
        int max_live_path_checks_per_scene;
        int sliding_window_steps;
        float sliver_min_angle_degrees;
        float duplicate_vertex_epsilon;
        float degenerate_area_epsilon;
        float arrival_distance_tolerance;
        float dense_crowd_density_threshold;
        string summary_file_name;
        string time_series_file_name;
        string anomalies_file_name;

        CorrectnessConfig();
        static CorrectnessConfig create_default();
    };
}

#endif
