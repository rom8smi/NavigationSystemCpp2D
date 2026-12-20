#ifndef RTS_HEADLESS_SIMULATION_CONFIG_HPP
#define RTS_HEADLESS_SIMULATION_CONFIG_HPP

#include <cstdint>
#include <string>

using namespace std;

namespace rts
{
    struct HeadlessSimulationConfig
    {
        string config_file_path;
        string output_directory;
        string scene_name;
        int total_steps;
        float delta;
        bool use_fixed_seed;
        uint64_t seed;
        bool export_debug_agents_mover;
        int debug_agents_mover_interval;
        bool export_debug_nav_mesh;
        string measurement_mode;
        string crowd_solver;
        string nav_mesh_builder;
        int correctness_sample_interval;
        float report_interval_seconds;
        float cpu_budget;
        float max_wall_seconds;
        bool verbose_godot_prints;
        bool fail_on_constrained_edge_errors;
        string parity_summary_path;

        static HeadlessSimulationConfig create_default();
        static bool try_load_from_json_file(
            const string &file_path,
            HeadlessSimulationConfig &config,
            string &out_error);
        static bool try_parse_arguments(
            int argc,
            char **argv,
            HeadlessSimulationConfig &config,
            bool &out_show_help,
            string &out_error);
        static bool try_parse_int(const string &text, int &out_value);
        static bool try_parse_unsigned_long(const string &text, uint64_t &out_value);
        static bool try_parse_float(const string &text, float &out_value);
        static void print_help();
    };
}

#endif
