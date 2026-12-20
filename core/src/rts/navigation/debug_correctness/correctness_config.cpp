#include "correctness_config.hpp"

namespace rts
{
    CorrectnessConfig::CorrectnessConfig()
    {
        time_series_sample_interval = 10;
        agent_analysis_step_interval = 1;
        nav_mesh_reanalysis_min_steps = 1;
        live_path_check_step_interval = 15;
        static_probes_on_rebuild = 0;
        max_anomalies_per_category = 20;
        max_static_path_probes = 64;
        max_live_path_checks_per_scene = 200;
        sliding_window_steps = 20;
        sliver_min_angle_degrees = 5.0f;
        duplicate_vertex_epsilon = 1e-4f;
        degenerate_area_epsilon = 1e-5f;
        arrival_distance_tolerance = 1.5f;
        dense_crowd_density_threshold = 0.35f;
        summary_file_name = "DebugNavigationCorrectnessSummary.json";
        time_series_file_name = "DebugNavigationCorrectnessTimeSeries.dat";
        anomalies_file_name = "DebugNavigationCorrectnessAnomalies.log";
    }

    CorrectnessConfig CorrectnessConfig::create_default()
    {
        CorrectnessConfig config;
        return config;
    }
}
