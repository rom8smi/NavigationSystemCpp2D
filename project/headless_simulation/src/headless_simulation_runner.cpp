#include "headless_simulation_runner.hpp"
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>
#include "rts/godot_wrapper/godot_utils.hpp"
#include "rts/math/random.hpp"
#include "rts/navigation/debug_performance/debug_performance_navigation_system.hpp"
#include "rts/navigation/debug_correctness/debug_correctness_navigation_system.hpp"
#include "rts/navigation/debug_correctness/debug_correctness_nav_mesh.hpp"
#include "rts/navigation/crowd_solver_mode.hpp"
#include "rts/navigation/nav_mesh_builder_mode.hpp"
#include "rts/navigation_demo/navigation_tests/navigation_tests_scene_indices.hpp"

#ifndef _WIN32
#include <sys/resource.h>
#endif

namespace rts
{
    volatile sig_atomic_t HeadlessSimulationRunner::stop_requested = 0;

    void HeadlessSimulationRunner::handle_signal(int signal_number)
    {
        stop_requested = 1;
    }

    void HeadlessSimulationRunner::install_signal_handlers()
    {
        stop_requested = 0;
        signal(SIGINT, handle_signal);
        signal(SIGTERM, handle_signal);
    }

    void HeadlessSimulationRunner::lower_process_priority()
    {
#ifndef _WIN32
        setpriority(PRIO_PROCESS, 0, 10);
#endif
    }

    double HeadlessSimulationRunner::get_peak_rss_megabytes()
    {
#ifndef _WIN32
        struct rusage usage;
        if (getrusage(RUSAGE_SELF, &usage) == 0)
        {
#ifdef __APPLE__
            return static_cast<double>(usage.ru_maxrss) / (1024.0 * 1024.0);
#else
            return static_cast<double>(usage.ru_maxrss) / 1024.0;
#endif
        }
#endif
        return 0.0;
    }

    bool HeadlessSimulationRunner::try_resolve_scene_indices(
        const string &scene_name,
        vector<int> &out_scene_indices,
        vector<string> &out_scene_names)
    {
        out_scene_indices.clear();
        out_scene_names.clear();

        const char *entry_names[] = {
            "blocked_destination",
            "blocked_destination_with_bridge",
            "central_passage",
            "chained_obstacles",
            "circles",
            "rectangle_spawners",
            "rectangle_spawners_circle_obstacles",
            "rectangle_spawners_with_obstacles",
            "random_dynamic_obstacles",
            "random_obstacles",
            "random_rotated_obstacles",
            "spiral",
            "manual_agent_controller",
            "paths_rendering",
            "head_on_pair",
            "opposing_corridor",
            "building_detour",
            "dense_crowd_crossing",
            "large_scale_10k",
            "large_scale_20k",
            "large_scale_dynamic_obstacles",
            "streaming_terrain",
            "multi_pass_battlefield",
            "dynamic_town_and_gates",
            "mixed_radius_rally",
            "large_scale_battlefield",
            "maze",
        };

        const int entry_indices[] = {
            NavigationTestsSceneIndices::BLOCKED_DESTINATION,
            NavigationTestsSceneIndices::BLOCKED_DESTINATION_WITH_BRIDGE,
            NavigationTestsSceneIndices::CENTRAL_PASSAGE,
            NavigationTestsSceneIndices::CHAINED_OBSTACLES,
            NavigationTestsSceneIndices::CIRCLES,
            NavigationTestsSceneIndices::RECTANGLE_SPAWNERS,
            NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_CIRCLE_OBSTACLES,
            NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_WITH_OBSTACLES,
            NavigationTestsSceneIndices::RANDOM_DYNAMIC_OBSTACLES,
            NavigationTestsSceneIndices::RANDOM_OBSTACLES,
            NavigationTestsSceneIndices::RANDOM_ROTATED_OBSTACLES,
            NavigationTestsSceneIndices::SPIRAL,
            NavigationTestsSceneIndices::MANUAL_AGENT_CONTROLLER,
            NavigationTestsSceneIndices::PATHS_RENDERING,
            NavigationTestsSceneIndices::HEAD_ON_PAIR,
            NavigationTestsSceneIndices::OPPOSING_CORRIDOR,
            NavigationTestsSceneIndices::BUILDING_DETOUR,
            NavigationTestsSceneIndices::DENSE_CROWD_CROSSING,
            NavigationTestsSceneIndices::LARGE_SCALE_10K,
            NavigationTestsSceneIndices::LARGE_SCALE_20K,
            NavigationTestsSceneIndices::LARGE_SCALE_DYNAMIC_OBSTACLES,
            NavigationTestsSceneIndices::STREAMING_TERRAIN,
            NavigationTestsSceneIndices::MULTI_PASS_BATTLEFIELD,
            NavigationTestsSceneIndices::DYNAMIC_TOWN_AND_GATES,
            NavigationTestsSceneIndices::MIXED_RADIUS_RALLY,
            NavigationTestsSceneIndices::LARGE_SCALE_BATTLEFIELD,
            NavigationTestsSceneIndices::MAZE,
        };

        int entry_count = sizeof(entry_names) / sizeof(entry_names[0]);
        int benchmark_count = 12;
        int diagnostics_start = 14;
        int diagnostics_end = 18;
        int stress_start = 18;
        int stress_end = 20;
        if (scene_name == "all")
        {
            for (int i = 0; i < benchmark_count; i++)
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
            }
            return true;
        }
        if (scene_name == "diagnostics")
        {
            for (int i = diagnostics_start; i < diagnostics_end; i++)
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
            }
            return true;
        }
        if (scene_name == "all_with_diagnostics")
        {
            for (int i = 0; i < benchmark_count; i++)
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
            }
            for (int i = diagnostics_start; i < diagnostics_end; i++)
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
            }
            return true;
        }
        if (scene_name == "stress")
        {
            for (int i = stress_start; i < stress_end; i++)
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
            }
            return true;
        }
        if (scene_name == "showcase")
        {
            for (int i = 21; i < entry_count; i++)
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
            }
            return true;
        }

        for (int i = 0; i < entry_count; i++)
        {
            if (scene_name == entry_names[i])
            {
                out_scene_indices.push_back(entry_indices[i]);
                out_scene_names.push_back(entry_names[i]);
                return true;
            }
        }

        return false;
    }

    int HeadlessSimulationRunner::run(const HeadlessSimulationConfig &config)
    {
        install_signal_handlers();
        lower_process_priority();

        vector<int> scene_indices;
        vector<string> scene_names;
        if (!try_resolve_scene_indices(config.scene_name, scene_indices, scene_names))
        {
            fprintf(stderr, "Unknown scene '%s'. Run with --help to see valid scene names.\n", config.scene_name.c_str());
            return 1;
        }

        error_code filesystem_error;
        filesystem::path absolute_output_directory = filesystem::absolute(config.output_directory, filesystem_error);
        filesystem::path absolute_parity_summary_path;
        if (config.parity_summary_path.size() > 0)
        {
            absolute_parity_summary_path = filesystem::absolute(config.parity_summary_path, filesystem_error);
        }
        filesystem::create_directories(absolute_output_directory, filesystem_error);
        if (filesystem_error)
        {
            fprintf(stderr, "Failed to create output directory: %s\n", absolute_output_directory.string().c_str());
            return 1;
        }

        GodotUtils::set_print_enabled(config.verbose_godot_prints);
        GodotUtils::reset_quit_requested();
        Random::set_fixed_time_seed(config.use_fixed_seed, config.seed);

        filesystem::current_path(absolute_output_directory, filesystem_error);
        if (filesystem_error)
        {
            fprintf(stderr, "Failed to switch working directory to output directory: %s\n", absolute_output_directory.string().c_str());
            return 1;
        }

        bool is_performance_mode = (config.measurement_mode == "performance");
        bool is_correctness_mode = (config.measurement_mode == "correctness");

        printf("=== NavigationSystemCpp2D Headless Simulation ===\n");
        if (config.config_file_path.size() > 0)
        {
            printf("Config          : %s\n", config.config_file_path.c_str());
        }
        printf("Output dir      : %s\n", absolute_output_directory.string().c_str());
        printf("Mode            : %s\n", config.measurement_mode.c_str());
        printf("Crowd solver    : %s\n", config.crowd_solver.c_str());
        printf("NavMesh builder : %s\n", config.nav_mesh_builder.c_str());
        printf("Scene           : %s (%zu scene%s)\n",
               config.scene_name.c_str(),
               scene_indices.size(),
               scene_indices.size() == 1 ? "" : "s");
        printf("Steps / Delta   : %d steps/scene @ %.6fs (%.2fs simulated/scene)\n",
               config.total_steps,
               config.delta,
               config.total_steps * config.delta);
        printf("RNG Seed        : %s\n",
               config.use_fixed_seed ? to_string(config.seed).c_str() : "wall-clock");
        if (is_performance_mode)
        {
            printf("Measurements    : DebugAgentsMover=%s (every %d), DebugNavMeshCreate=%s\n",
                   config.export_debug_agents_mover ? "ON" : "OFF",
                   config.debug_agents_mover_interval,
                   config.export_debug_nav_mesh ? "ON" : "OFF");
        }
        else if (is_correctness_mode)
        {
            printf("Measurements    : Correctness Diagnostics (time-series every %d steps)\n",
                   config.correctness_sample_interval);
        }
        else
        {
            printf("Measurements    : OFF\n");
        }
        printf("CPU budget      : %.0f%% | Progress interval: %.2fs\n",
               config.cpu_budget * 100.0f,
               config.report_interval_seconds);
        fflush(stdout);

        auto startup_begin = std::chrono::steady_clock::now();
        main_system = MainSystem(GodotWorld());
        main_system.is_headless = true;
        main_system.start();
        if (config.crowd_solver == "hierarchical_groups" || config.crowd_solver == "groups")
        {
            main_system.navigation_system.agentsMover.crowd_solver_mode = CrowdSolverMode::HIERARCHICAL_GROUPS;
        }
        else if (config.crowd_solver == "hierarchical")
        {
            main_system.navigation_system.agentsMover.crowd_solver_mode = CrowdSolverMode::HIERARCHICAL_FLOW;
        }
        else if (config.crowd_solver == "damped")
        {
            main_system.navigation_system.agentsMover.crowd_solver_mode = CrowdSolverMode::DAMPED_FORCE;
        }
        else if (config.crowd_solver == "pbd")
        {
            main_system.navigation_system.agentsMover.crowd_solver_mode = CrowdSolverMode::PBD_CPA;
        }
        else
        {
            main_system.navigation_system.agentsMover.crowd_solver_mode = CrowdSolverMode::LEGACY_FORCE;
        }
        if (config.nav_mesh_builder == "tiled_fixed_point")
        {
            main_system.navigation_system.navMesh.builder_mode = NavMeshBuilderMode::TILED_FIXED_POINT;
        }
        else if (config.nav_mesh_builder == "fixed_point")
        {
            main_system.navigation_system.navMesh.builder_mode = NavMeshBuilderMode::FIXED_POINT_GRID;
        }
        else
        {
            main_system.navigation_system.navMesh.builder_mode = NavMeshBuilderMode::LEGACY;
        }
        double startup_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - startup_begin).count();
        printf("Engine ready    : %.2f ms\n", startup_ms);
        fflush(stdout);

        int total_requested_steps = config.total_steps * static_cast<int>(scene_indices.size());

        DebugPerformanceNavigationSystem debug_performance_navigation_system;
        if (is_performance_mode)
        {
            debug_performance_navigation_system.start(
                config.export_debug_agents_mover,
                config.debug_agents_mover_interval,
                (total_requested_steps / config.debug_agents_mover_interval) + 2,
                config.export_debug_nav_mesh,
                main_system.navigation_system.nav_mesh_build_count);
        }

        DebugCorrectnessNavigationSystem debug_correctness_navigation_system;
        CorrectnessConfig correctness_config = CorrectnessConfig::create_default();
        if (is_correctness_mode)
        {
            correctness_config.time_series_sample_interval = config.correctness_sample_interval;
            debug_correctness_navigation_system.start(
                correctness_config,
                main_system.navigation_system.nav_mesh_build_count);
        }

        bool check_constrained_edges = config.parity_summary_path.size() > 0 || config.fail_on_constrained_edge_errors;
        int last_parity_nav_mesh_build_count = main_system.navigation_system.nav_mesh_build_count;

        ostringstream parity_json;
        if (config.parity_summary_path.size() > 0)
        {
            parity_json << std::fixed << std::setprecision(6);
            parity_json << "{\n";
            parity_json << "  \"engine\": \"cpp\",\n";
            parity_json << "  \"seed\": " << config.seed << ",\n";
            parity_json << "  \"delta\": " << config.delta << ",\n";
            parity_json << "  \"steps_per_scene\": " << config.total_steps << ",\n";
            parity_json << "  \"scenes\": [\n";
        }
        int total_failed_edges_constrained_tests = 0;

        auto simulation_begin = std::chrono::steady_clock::now();
        int completed_steps_total = 0;
        double total_tick_ms_sum = 0.0;
        double overall_tick_ms_max = 0.0;
        string termination_reason = "completed";

        size_t scenes_count = scene_indices.size();
        for (size_t s = 0; s < scenes_count; s++)
        {
            if (stop_requested != 0)
            {
                termination_reason = "signal";
                break;
            }
            if (GodotUtils::is_quit_requested())
            {
                termination_reason = "quit_requested";
                break;
            }

            int scene_failed_delta = 0;
            auto scene_load_begin = std::chrono::steady_clock::now();
            main_system.navigation_tests_system.set_scene_to_load(
                scene_indices[s],
                main_system.navigation_system,
                main_system.godot_world,
                main_system.multimeshes_system);
            double scene_load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - scene_load_begin).count();

            if (is_performance_mode)
            {
                debug_performance_navigation_system.observe_external_nav_mesh_build(
                    main_system.navigation_system,
                    "scene_load:" + scene_names[s]);
            }
            else if (is_correctness_mode)
            {
                debug_correctness_navigation_system.on_scene_started(
                    scene_names[s],
                    scene_indices[s],
                    main_system.navigation_system);
            }

            if (check_constrained_edges &&
                main_system.navigation_system.nav_mesh_build_count != last_parity_nav_mesh_build_count)
            {
                int builds_delta = main_system.navigation_system.nav_mesh_build_count - last_parity_nav_mesh_build_count;
                last_parity_nav_mesh_build_count = main_system.navigation_system.nav_mesh_build_count;
                scene_failed_delta += DebugCorrectnessNavMesh::count_failed_constrained_edges_for_incremental_builds(
                    main_system.navigation_system.navMesh,
                    main_system.navigation_system.obstacles,
                    main_system.navigation_system.paddedWorldBounds,
                    builds_delta);
            }

            printf("[Scene %zu/%zu: %s] loaded in %.2f ms | agents=%zu obstacles=%zu triangles=%zu\n",
                   s + 1,
                   scene_indices.size(),
                   scene_names[s].c_str(),
                   scene_load_ms,
                   main_system.navigation_system.agents.size(),
                   main_system.navigation_system.obstacles.size(),
                   (size_t)main_system.navigation_system.navMesh.GetActiveTrianglesCount());
            fflush(stdout);

            auto scene_sim_begin = std::chrono::steady_clock::now();
            auto last_report_time = scene_sim_begin;
            int scene_completed_steps = 0;
            int window_steps = 0;
            double window_tick_ms_sum = 0.0;
            double window_tick_ms_max = 0.0;
            double scene_tick_ms_sum = 0.0;
            double throttle_work_ms = 0.0;

            for (int step = 0; step < config.total_steps; step++)
            {
                if (stop_requested != 0)
                {
                    termination_reason = "signal";
                    break;
                }
                if (GodotUtils::is_quit_requested())
                {
                    termination_reason = "quit_requested";
                    break;
                }
                if (config.max_wall_seconds > 0.0f)
                {
                    double elapsed_wall_seconds = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - simulation_begin).count();
                    if (elapsed_wall_seconds >= static_cast<double>(config.max_wall_seconds))
                    {
                        termination_reason = "max_wall_seconds";
                        break;
                    }
                }

                auto tick_begin = std::chrono::steady_clock::now();
                if (is_performance_mode)
                {
                    main_system.godot_screen_system.update(main_system.godot_world);
                    debug_performance_navigation_system.update(main_system.navigation_system, config.delta);
                    main_system.navigation_tests_system.update(
                        main_system.navigation_system,
                        main_system.godot_world,
                        main_system.multimeshes_system,
                        config.delta);
                    main_system.mouse_motion.clear_wheel_delta();
                }
                else
                {
                    main_system.update(config.delta);
                }
                auto tick_end = std::chrono::steady_clock::now();

                double tick_ms = std::chrono::duration<double, std::milli>(tick_end - tick_begin).count();

                if (is_performance_mode)
                {
                    debug_performance_navigation_system.observe_external_nav_mesh_build(
                        main_system.navigation_system,
                        "dynamic_rebuild:" + scene_names[s]);
                }
                else if (is_correctness_mode)
                {
                    debug_correctness_navigation_system.after_step(
                        main_system.navigation_system,
                        step + 1,
                        config.delta);
                }

                if (check_constrained_edges &&
                    main_system.navigation_system.nav_mesh_build_count != last_parity_nav_mesh_build_count)
                {
                    last_parity_nav_mesh_build_count = main_system.navigation_system.nav_mesh_build_count;
                    scene_failed_delta += DebugCorrectnessNavMesh::count_failed_constrained_edges(
                        main_system.navigation_system.navMesh,
                        main_system.navigation_system.obstacles);
                }
                completed_steps_total++;
                scene_completed_steps++;
                window_steps++;
                window_tick_ms_sum += tick_ms;
                scene_tick_ms_sum += tick_ms;
                total_tick_ms_sum += tick_ms;
                if (tick_ms > window_tick_ms_max)
                {
                    window_tick_ms_max = tick_ms;
                }
                if (tick_ms > overall_tick_ms_max)
                {
                    overall_tick_ms_max = tick_ms;
                }

                double since_last_report = std::chrono::duration<double>(tick_end - last_report_time).count();
                if (since_last_report >= static_cast<double>(config.report_interval_seconds))
                {
                    double elapsed_wall = std::chrono::duration<double>(tick_end - scene_sim_begin).count();
                    double progress_percent = (100.0 * scene_completed_steps) / config.total_steps;
                    double simulated_seconds = scene_completed_steps * static_cast<double>(config.delta);
                    double speedup = elapsed_wall > 0.0001 ? (simulated_seconds / elapsed_wall) : 0.0;
                    double average_tick_ms = window_steps > 0 ? (window_tick_ms_sum / window_steps) : 0.0;

                    printf("  [%5.1f%%] step %d/%d | sim=%.1fs wall=%.1fs (%.2fx) | tick avg=%.2fms max=%.2fms | agents=%zu obstacles=%zu\n",
                           progress_percent,
                           scene_completed_steps,
                           config.total_steps,
                           simulated_seconds,
                           elapsed_wall,
                           speedup,
                           average_tick_ms,
                           window_tick_ms_max,
                           main_system.navigation_system.agents.size(),
                           main_system.navigation_system.obstacles.size());
                    fflush(stdout);

                    last_report_time = tick_end;
                    window_steps = 0;
                    window_tick_ms_sum = 0.0;
                    window_tick_ms_max = 0.0;
                }

                if (config.cpu_budget < 0.999f)
                {
                    throttle_work_ms += tick_ms;
                    if (throttle_work_ms >= 2.0)
                    {
                        double budget = static_cast<double>(config.cpu_budget);
                        double sleep_ms = throttle_work_ms * ((1.0 - budget) / budget);
                        if (sleep_ms < 0.5)
                        {
                            sleep_ms = 0.5;
                        }
                        if (sleep_ms > 50.0)
                        {
                            sleep_ms = 50.0;
                        }
                        std::this_thread::sleep_for(std::chrono::microseconds(static_cast<long long>(sleep_ms * 1000.0)));
                        throttle_work_ms = 0.0;
                    }
                }
            }

            double scene_avg_tick_ms = scene_completed_steps > 0 ? (scene_tick_ms_sum / scene_completed_steps) : 0.0;
            total_failed_edges_constrained_tests += scene_failed_delta;

            if (is_correctness_mode)
            {
                debug_correctness_navigation_system.on_scene_finished(main_system.navigation_system);
            }

            if (config.parity_summary_path.size() > 0)
            {
                int final_agents_count = main_system.navigation_system.agents.size();
                double position_sum_x = 0.0;
                double position_sum_y = 0.0;
                for (int ai = 0; ai < final_agents_count; ai++)
                {
                    position_sum_x += main_system.navigation_system.agentPositions[ai].x;
                    position_sum_y += main_system.navigation_system.agentPositions[ai].y;
                }

                if (s > 0)
                {
                    parity_json << ",\n";
                }
                parity_json << "    {\n";
                parity_json << "      \"scene\": \"" << scene_names[s] << "\",\n";
                parity_json << "      \"steps\": " << scene_completed_steps << ",\n";
                main_system.navigation_system.navMesh.EnsureLegacyDerivedArrays();
                parity_json << "      \"all_points_count\": " << main_system.navigation_system.navMesh.GetActivePointsCount() << ",\n";
                parity_json << "      \"all_triangles_count\": " << main_system.navigation_system.navMesh.GetActiveTrianglesCount() << ",\n";
                parity_json << "      \"walkable_triangles_count\": " << main_system.navigation_system.navMesh.GetActiveWalkableTrianglesCount() << ",\n";
                parity_json << "      \"all_edges_count\": " << main_system.navigation_system.navMesh.GetActiveEdgesCount() << ",\n";
                parity_json << "      \"obstacles_count\": " << main_system.navigation_system.obstacles.size() << ",\n";
                parity_json << "      \"agents_count\": " << final_agents_count << ",\n";
                parity_json << "      \"failed_edges_constrained_tests_count\": " << scene_failed_delta << ",\n";
                parity_json << "      \"position_sum_x\": " << position_sum_x << ",\n";
                parity_json << "      \"position_sum_y\": " << position_sum_y << ",\n";
                parity_json << "      \"sample_positions\": [";
                int sample_count = final_agents_count < 10 ? final_agents_count : 10;
                for (int ai = 0; ai < sample_count; ai++)
                {
                    if (ai > 0)
                    {
                        parity_json << ", ";
                    }
                    parity_json << "[" << main_system.navigation_system.agentPositions[ai].x << ", "
                                << main_system.navigation_system.agentPositions[ai].y << "]";
                }
                parity_json << "]\n";
                parity_json << "    }";
            }

            printf("  -> %s finished: %d/%d steps | avg_tick=%.3fms | final agents=%zu obstacles=%zu triangles=%zu | peak_rss=%.1fMB\n",
                   scene_names[s].c_str(),
                   scene_completed_steps,
                   config.total_steps,
                   scene_avg_tick_ms,
                   main_system.navigation_system.agents.size(),
                   main_system.navigation_system.obstacles.size(),
                   (size_t)main_system.navigation_system.navMesh.GetActiveTrianglesCount(),
                   get_peak_rss_megabytes());
            if (main_system.navigation_system.navMesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
            {
                printf("     tiled stats: dirty_tiles=%d walkability_only_tiles=%d reused_tiles=%d\n",
                       main_system.navigation_system.navMesh.tiled_fixed_point_builder.last_dirty_tiles_count,
                       main_system.navigation_system.navMesh.tiled_fixed_point_builder.last_walkability_only_tiles_count,
                       main_system.navigation_system.navMesh.tiled_fixed_point_builder.last_reused_tiles_count);
            }
            fflush(stdout);

            if (termination_reason != "completed")
            {
                break;
            }
        }

        if (is_performance_mode)
        {
            debug_performance_navigation_system.finish();
        }
        else if (is_correctness_mode)
        {
            debug_correctness_navigation_system.finish();
        }

        double total_wall_seconds = std::chrono::duration<double>(
            std::chrono::steady_clock::now() - simulation_begin).count();
        double total_simulated_seconds = completed_steps_total * static_cast<double>(config.delta);
        double average_tick_ms = completed_steps_total > 0 ? (total_tick_ms_sum / completed_steps_total) : 0.0;
        double overall_speedup = total_wall_seconds > 0.0001 ? (total_simulated_seconds / total_wall_seconds) : 0.0;

        printf("=== Simulation Finished (%s) ===\n", termination_reason.c_str());
        printf("Completed steps : %d / %d (%.2fs simulated)\n", completed_steps_total, total_requested_steps, total_simulated_seconds);
        printf("Wall time       : %.2fs (%.2fx realtime)\n", total_wall_seconds, overall_speedup);
        printf("Tick timing     : avg=%.3f ms | max=%.3f ms\n", average_tick_ms, overall_tick_ms_max);
        printf("Final state     : agents=%zu obstacles=%zu triangles=%zu\n",
               main_system.navigation_system.agents.size(),
               main_system.navigation_system.obstacles.size(),
               (size_t)main_system.navigation_system.navMesh.GetActiveTrianglesCount());
        printf("Peak RSS        : %.2f MB\n", get_peak_rss_megabytes());
        if (is_performance_mode && config.export_debug_agents_mover)
        {
            printf("Exported        : %s\n", (absolute_output_directory / "DebugAgentsMover.dat").string().c_str());
        }
        if (is_performance_mode && config.export_debug_nav_mesh)
        {
            printf("Exported        : %s\n", (absolute_output_directory / "DebugNavMeshCreate.dat").string().c_str());
        }
        if (is_correctness_mode)
        {
            printf("Exported        : %s\n", (absolute_output_directory / correctness_config.summary_file_name).string().c_str());
            printf("Exported        : %s\n", (absolute_output_directory / correctness_config.time_series_file_name).string().c_str());
            printf("Exported        : %s\n", (absolute_output_directory / correctness_config.anomalies_file_name).string().c_str());
        }
        printf("Log             : %s\n", (absolute_output_directory / "debug.log").string().c_str());
        fflush(stdout);

        if (config.parity_summary_path.size() > 0)
        {
            parity_json << "\n  ],\n";
            parity_json << "  \"total_failed_edges_constrained_tests_count\": " << total_failed_edges_constrained_tests << "\n";
            parity_json << "}\n";

            if (absolute_parity_summary_path.has_parent_path())
            {
                filesystem::create_directories(absolute_parity_summary_path.parent_path(), filesystem_error);
            }
            ofstream summary_out(absolute_parity_summary_path, ios::out | ios::trunc);
            if (!summary_out.is_open())
            {
                fprintf(stderr, "Failed to write parity summary: %s\n", absolute_parity_summary_path.string().c_str());
                return 1;
            }
            summary_out << parity_json.str();
            summary_out.close();
        }

        if (total_failed_edges_constrained_tests > 0)
        {
            fprintf(stderr, "Constrained edge warnings: %d missing constraint edges\n", total_failed_edges_constrained_tests);
            if (config.fail_on_constrained_edge_errors)
            {
                return 1;
            }
        }

        return 0;
    }
}
