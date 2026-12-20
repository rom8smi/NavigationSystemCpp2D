#ifndef RTS_DEBUG_CORRECTNESS_NAVIGATION_SYSTEM_HPP
#define RTS_DEBUG_CORRECTNESS_NAVIGATION_SYSTEM_HPP

#include <string>
#include <vector>
#include "rts/navigation/navigation_system.hpp"
#include "rts/file/file.hpp"
#include "correctness_config.hpp"
#include "correctness_anomaly.hpp"
#include "correctness_scene_result.hpp"
#include "debug_correctness_nav_mesh.hpp"
#include "debug_correctness_pathfinding.hpp"
#include "debug_correctness_agents.hpp"

using namespace std;

namespace rts
{
    struct DebugCorrectnessNavigationSystem
    {
        CorrectnessConfig config;
        DebugCorrectnessPathfinding pathfinding_analyzer;
        DebugCorrectnessAgents agents_analyzer;
        CorrectnessSceneResult current_scene_result;
        vector<CorrectnessSceneResult> scene_results;
        vector<CorrectnessAnomaly> scene_anomalies;
        vector<CorrectnessAnomaly> all_top_anomalies;
        int last_observed_nav_mesh_build_count;
        int last_analyzed_nav_mesh_step;
        int last_step_number;
        File time_series_file;
        bool is_time_series_open;

        DebugCorrectnessNavigationSystem();
        void start(const CorrectnessConfig &p_config, int p_initial_nav_mesh_build_count);
        void on_scene_started(
            const string &scene_name,
            int scene_index,
            NavigationSystem &navigation_system);
        void reanalyze_nav_mesh_on_rebuild(NavigationSystem &navigation_system, int step);
        void after_step(
            NavigationSystem &navigation_system,
            int step,
            float delta);
        void on_scene_finished(NavigationSystem &navigation_system);
        void finish();
        static void trim_top_anomalies_by_category(
            vector<CorrectnessAnomaly> &source,
            int max_per_category,
            vector<CorrectnessAnomaly> &destination);
        static string escape_json_string(const string &input);
        void write_summary_json();
        void write_anomalies_log();
        void print_summary_table();
    };
}

#endif
