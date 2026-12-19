#include "headless_simulation_config.hpp"
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include "rts/file/json_document.hpp"
#include "rts/file/json_parser.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    HeadlessSimulationConfig HeadlessSimulationConfig::create_default()
    {
        HeadlessSimulationConfig config;
        config.config_file_path = "";
        config.output_directory = "outputs/latest";
        config.scene_name = "random_dynamic_obstacles";
        config.total_steps = 1000;
        config.delta = 1.0f / 60.0f;
        config.use_fixed_seed = true;
        config.seed = 12345;
        config.export_debug_agents_mover = true;
        config.debug_agents_mover_interval = 3;
        config.export_debug_nav_mesh = true;
        config.measurement_mode = "performance";
        config.crowd_solver = "hierarchical_groups";
        config.nav_mesh_builder = "tiled_fixed_point";
        config.correctness_sample_interval = 10;
        config.report_interval_seconds = 1.0f;
        config.cpu_budget = 1.0f;
        config.max_wall_seconds = 0.0f;
        config.verbose_godot_prints = false;
        config.fail_on_constrained_edge_errors = false;
        config.parity_summary_path = "";
        return config;
    }

    bool HeadlessSimulationConfig::try_parse_int(const string &text, int &out_value)
    {
        if (text.size() == 0)
        {
            return false;
        }
        char *end_pointer = nullptr;
        long parsed = strtol(text.c_str(), &end_pointer, 10);
        if (end_pointer == nullptr || *end_pointer != '\0')
        {
            return false;
        }
        out_value = static_cast<int>(parsed);
        return true;
    }

    bool HeadlessSimulationConfig::try_parse_unsigned_long(const string &text, uint64_t &out_value)
    {
        if (text.size() == 0)
        {
            return false;
        }
        char *end_pointer = nullptr;
        unsigned long long parsed = strtoull(text.c_str(), &end_pointer, 10);
        if (end_pointer == nullptr || *end_pointer != '\0')
        {
            return false;
        }
        out_value = static_cast<uint64_t>(parsed);
        return true;
    }

    bool HeadlessSimulationConfig::try_parse_float(const string &text, float &out_value)
    {
        if (text.size() == 0)
        {
            return false;
        }
        char *end_pointer = nullptr;
        float parsed = strtof(text.c_str(), &end_pointer);
        if (end_pointer == nullptr || *end_pointer != '\0')
        {
            return false;
        }
        out_value = parsed;
        return true;
    }

    bool HeadlessSimulationConfig::try_load_from_json_file(
        const string &file_path,
        HeadlessSimulationConfig &config,
        string &out_error)
    {
        ifstream stream(file_path, ios::in | ios::binary);
        if (!stream.is_open())
        {
            out_error = "Failed to open config JSON file: " + file_path;
            return false;
        }

        ostringstream buffer;
        buffer << stream.rdbuf();
        string json_text = buffer.str();

        JsonDocument document;
        string parse_error;
        if (!JsonParser::try_parse(json_text, document, parse_error))
        {
            out_error = "Failed to parse config JSON file " + file_path + ": " + parse_error;
            return false;
        }

        int root = document.root_index;
        string string_value;
        int integer_value = 0;
        float float_value = 0.0f;
        bool boolean_value = false;

        if (document.try_get_string(root, "output_directory", string_value))
        {
            config.output_directory = string_value;
        }
        if (document.try_get_string(root, "scene_name", string_value))
        {
            config.scene_name = string_value;
        }
        if (document.try_get_int(root, "total_steps", integer_value))
        {
            config.total_steps = integer_value;
        }
        if (document.try_get_float(root, "delta", float_value))
        {
            config.delta = float_value;
        }
        if (document.try_get_bool(root, "use_fixed_seed", boolean_value))
        {
            config.use_fixed_seed = boolean_value;
        }
        if (document.try_get_int(root, "seed", integer_value))
        {
            config.seed = static_cast<uint64_t>(integer_value);
        }
        if (document.try_get_bool(root, "export_debug_agents_mover", boolean_value))
        {
            config.export_debug_agents_mover = boolean_value;
        }
        if (document.try_get_int(root, "debug_agents_mover_interval", integer_value))
        {
            config.debug_agents_mover_interval = integer_value;
        }
        if (document.try_get_bool(root, "export_debug_nav_mesh", boolean_value))
        {
            config.export_debug_nav_mesh = boolean_value;
        }
        if (document.try_get_string(root, "measurement_mode", string_value))
        {
            config.measurement_mode = string_value;
        }
        if (document.try_get_string(root, "crowd_solver", string_value))
        {
            config.crowd_solver = string_value;
        }
        if (document.try_get_string(root, "nav_mesh_builder", string_value))
        {
            config.nav_mesh_builder = string_value;
        }
        if (document.try_get_int(root, "correctness_sample_interval", integer_value))
        {
            config.correctness_sample_interval = integer_value;
        }
        if (document.try_get_float(root, "report_interval_seconds", float_value))
        {
            config.report_interval_seconds = float_value;
        }
        if (document.try_get_float(root, "cpu_budget", float_value))
        {
            config.cpu_budget = float_value;
        }
        if (document.try_get_float(root, "max_wall_seconds", float_value))
        {
            config.max_wall_seconds = float_value;
        }
        if (document.try_get_bool(root, "verbose_godot_prints", boolean_value))
        {
            config.verbose_godot_prints = boolean_value;
        }
        if (document.try_get_bool(root, "fail_on_constrained_edge_errors", boolean_value))
        {
            config.fail_on_constrained_edge_errors = boolean_value;
        }
        if (document.try_get_string(root, "parity_summary_path", string_value))
        {
            config.parity_summary_path = string_value;
        }

        config.config_file_path = file_path;
        return true;
    }

    bool HeadlessSimulationConfig::try_parse_arguments(
        int argc,
        char **argv,
        HeadlessSimulationConfig &config,
        bool &out_show_help,
        string &out_error)
    {
        out_show_help = false;

        for (int index = 1; index < argc; index++)
        {
            string argument = argv[index];
            if (argument == "--help" || argument == "-h")
            {
                out_show_help = true;
                return true;
            }
            if (argument == "--config")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --config";
                    return false;
                }
                index++;
                string config_path = argv[index];
                if (!try_load_from_json_file(config_path, config, out_error))
                {
                    return false;
                }
            }
        }

        bool has_sim_seconds_override = false;
        float sim_seconds_override = 0.0f;

        for (int index = 1; index < argc; index++)
        {
            string argument = argv[index];
            if (argument == "--config")
            {
                index++;
            }
            else if (argument == "--output-dir")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --output-dir";
                    return false;
                }
                index++;
                config.output_directory = argv[index];
            }
            else if (argument == "--scene")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --scene";
                    return false;
                }
                index++;
                config.scene_name = argv[index];
            }
            else if (argument == "--steps")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --steps";
                    return false;
                }
                index++;
                if (!try_parse_int(argv[index], config.total_steps) || config.total_steps <= 0)
                {
                    out_error = "Invalid positive integer for --steps";
                    return false;
                }
                has_sim_seconds_override = false;
            }
            else if (argument == "--sim-seconds")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --sim-seconds";
                    return false;
                }
                index++;
                if (!try_parse_float(argv[index], sim_seconds_override) || sim_seconds_override <= 0.0f)
                {
                    out_error = "Invalid positive number for --sim-seconds";
                    return false;
                }
                has_sim_seconds_override = true;
            }
            else if (argument == "--delta")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --delta";
                    return false;
                }
                index++;
                if (!try_parse_float(argv[index], config.delta) || config.delta <= 0.0f)
                {
                    out_error = "Invalid positive number for --delta";
                    return false;
                }
            }
            else if (argument == "--seed")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --seed";
                    return false;
                }
                index++;
                if (!try_parse_unsigned_long(argv[index], config.seed))
                {
                    out_error = "Invalid unsigned integer for --seed";
                    return false;
                }
                config.use_fixed_seed = true;
            }
            else if (argument == "--no-fixed-seed")
            {
                config.use_fixed_seed = false;
            }
            else if (argument == "--debug-agents-mover")
            {
                config.export_debug_agents_mover = true;
            }
            else if (argument == "--no-debug-agents-mover")
            {
                config.export_debug_agents_mover = false;
            }
            else if (argument == "--debug-agents-mover-interval")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --debug-agents-mover-interval";
                    return false;
                }
                index++;
                if (!try_parse_int(argv[index], config.debug_agents_mover_interval) || config.debug_agents_mover_interval <= 0)
                {
                    out_error = "Invalid positive integer for --debug-agents-mover-interval";
                    return false;
                }
            }
            else if (argument == "--debug-nav-mesh")
            {
                config.export_debug_nav_mesh = true;
            }
            else if (argument == "--no-debug-nav-mesh")
            {
                config.export_debug_nav_mesh = false;
            }
            else if (argument == "--mode")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --mode";
                    return false;
                }
                index++;
                config.measurement_mode = argv[index];
            }
            else if (argument == "--crowd-solver")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --crowd-solver";
                    return false;
                }
                index++;
                config.crowd_solver = argv[index];
            }
            else if (argument == "--nav-mesh-builder")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --nav-mesh-builder";
                    return false;
                }
                index++;
                config.nav_mesh_builder = argv[index];
            }
            else if (argument == "--correctness-sample-interval")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --correctness-sample-interval";
                    return false;
                }
                index++;
                if (!try_parse_int(argv[index], config.correctness_sample_interval) || config.correctness_sample_interval <= 0)
                {
                    out_error = "Invalid positive integer for --correctness-sample-interval";
                    return false;
                }
            }
            else if (argument == "--report-interval")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --report-interval";
                    return false;
                }
                index++;
                if (!try_parse_float(argv[index], config.report_interval_seconds) || config.report_interval_seconds <= 0.0f)
                {
                    out_error = "Invalid positive number for --report-interval";
                    return false;
                }
            }
            else if (argument == "--cpu-budget")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --cpu-budget";
                    return false;
                }
                index++;
                if (!try_parse_float(argv[index], config.cpu_budget) || config.cpu_budget <= 0.0f || config.cpu_budget > 1.0f)
                {
                    out_error = "Invalid --cpu-budget (expected 0.05..1.0)";
                    return false;
                }
            }
            else if (argument == "--max-wall-seconds")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --max-wall-seconds";
                    return false;
                }
                index++;
                if (!try_parse_float(argv[index], config.max_wall_seconds) || config.max_wall_seconds < 0.0f)
                {
                    out_error = "Invalid non-negative number for --max-wall-seconds";
                    return false;
                }
            }
            else if (argument == "--verbose-godot-prints" || argument == "--verbose")
            {
                config.verbose_godot_prints = true;
            }
            else if (argument == "--fail-on-constrained-edge-errors")
            {
                config.fail_on_constrained_edge_errors = true;
            }
            else if (argument == "--parity-summary")
            {
                if (index + 1 >= argc)
                {
                    out_error = "Missing value for --parity-summary";
                    return false;
                }
                index++;
                config.parity_summary_path = argv[index];
            }
            else
            {
                out_error = "Unknown argument: " + argument;
                return false;
            }
        }

        if (has_sim_seconds_override)
        {
            config.total_steps = MathUtils::max(1, MathUtils::round_to_int(sim_seconds_override / config.delta));
        }

        if (config.cpu_budget < 0.05f)
        {
            config.cpu_budget = 0.05f;
        }
        if (config.cpu_budget > 1.0f)
        {
            config.cpu_budget = 1.0f;
        }
        if (config.debug_agents_mover_interval <= 0)
        {
            config.debug_agents_mover_interval = 1;
        }
        if (config.total_steps <= 0)
        {
            config.total_steps = 1;
        }
        if (config.correctness_sample_interval <= 0)
        {
            config.correctness_sample_interval = 1;
        }
        if (config.measurement_mode != "performance" &&
            config.measurement_mode != "correctness" &&
            config.measurement_mode != "none")
        {
            out_error = "Invalid --mode (expected performance, correctness, or none): " + config.measurement_mode;
            return false;
        }
        if (config.crowd_solver != "legacy" &&
            config.crowd_solver != "damped" &&
            config.crowd_solver != "pbd" &&
            config.crowd_solver != "hierarchical" &&
            config.crowd_solver != "hierarchical_groups" &&
            config.crowd_solver != "groups")
        {
            out_error = "Invalid --crowd-solver (expected legacy, damped, pbd, hierarchical, or hierarchical_groups): " + config.crowd_solver;
            return false;
        }
        if (config.nav_mesh_builder != "legacy" &&
            config.nav_mesh_builder != "fixed_point" &&
            config.nav_mesh_builder != "tiled_fixed_point")
        {
            out_error = "Invalid --nav-mesh-builder (expected legacy, fixed_point, or tiled_fixed_point): " + config.nav_mesh_builder;
            return false;
        }

        return true;
    }

    void HeadlessSimulationConfig::print_help()
    {
        printf("Usage: nav_headless [options]\n");
        printf("Options:\n");
        printf("  --config <path>                   Load JSON settings file first\n");
        printf("  --output-dir <path>               Directory where .dat and debug.log are written\n");
        printf("  --scene <name>                    Scene name or group (default: random_dynamic_obstacles)\n");
        printf("                                    Groups: all (12 benchmark), diagnostics (4), all_with_diagnostics (16), stress (2), showcase (6)\n");
        printf("                                    Benchmark: blocked_destination, blocked_destination_with_bridge,\n");
        printf("                                      central_passage, chained_obstacles, circles,\n");
        printf("                                      rectangle_spawners, rectangle_spawners_circle_obstacles,\n");
        printf("                                      rectangle_spawners_with_obstacles, random_dynamic_obstacles,\n");
        printf("                                      random_obstacles, random_rotated_obstacles, spiral\n");
        printf("                                    Diagnostics: head_on_pair, opposing_corridor,\n");
        printf("                                      building_detour, dense_crowd_crossing\n");
        printf("                                    Showcase: streaming_terrain, multi_pass_battlefield,\n");
        printf("                                      dynamic_town_and_gates, mixed_radius_rally,\n");
        printf("                                      large_scale_battlefield, maze\n");
        printf("                                    Stress: large_scale_10k, large_scale_20k\n");
        printf("  --mode <mode>                     Measurement mode: performance | correctness | none (default: performance)\n");
        printf("  --crowd-solver <solver>           Crowd solver: legacy | damped | pbd | hierarchical | hierarchical_groups (default: hierarchical_groups)\n");
        printf("  --nav-mesh-builder <builder>      NavMesh builder: legacy | fixed_point | tiled_fixed_point (default: tiled_fixed_point)\n");
        printf("  --correctness-sample-interval <N> Sample time-series every N steps in correctness mode (default: 10)\n");
        printf("  --steps <count>                   Number of simulation steps per scene (default: 1000)\n");
        printf("  --sim-seconds <seconds>           Simulated seconds per scene (converted using delta)\n");
        printf("  --delta <seconds>                 Fixed simulation delta per step (default: 0.01666667)\n");
        printf("  --seed <number>                   Fix time-based RNG seeds for deterministic runs\n");
        printf("  --no-fixed-seed                   Use wall-clock RNG seed\n");
        printf("  --debug-agents-mover              Enable DebugAgentsMover.dat export (default: on)\n");
        printf("  --no-debug-agents-mover           Disable DebugAgentsMover.dat export\n");
        printf("  --debug-agents-mover-interval <N> Sample every N steps for DebugAgentsMover (default: 3)\n");
        printf("  --debug-nav-mesh                  Enable DebugNavMeshCreate.dat export (default: on)\n");
        printf("  --no-debug-nav-mesh               Disable DebugNavMeshCreate.dat export\n");
        printf("  --report-interval <seconds>       Terminal progress interval in wall seconds (default: 1.0)\n");
        printf("  --cpu-budget <0.05..1.0>          Duty cycle cap to keep machine responsive (default: 1.0)\n");
        printf("  --max-wall-seconds <seconds>      Safety wall-clock limit (0 = unlimited)\n");
        printf("  --verbose-godot-prints            Print GodotUtils::print messages to stdout\n");
        printf("  --fail-on-constrained-edge-errors Exit non-zero when constrained-edge errors occur\n");
        printf("  --parity-summary <path>           Write JSON parity metrics per scene\n");
        printf("  --help, -h                        Show this help\n");
        fflush(stdout);
    }
}
