#include "headless_simulation_runner.hpp"
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <thread>
#include "rts/godot_wrapper/godot_utils.hpp"
#include "rts/math/random.hpp"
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

    bool HeadlessSimulationRunner::try_resolve_scene_indices(
        const string &scene_name,
        vector<int> &out_scene_indices,
        vector<string> &out_scene_names)
    {
        out_scene_indices.clear();
        out_scene_names.clear();

        struct SceneEntry
        {
            const char *name;
            int index;
        };

        const SceneEntry entries[] = {
            {"blocked_destination", NavigationTestsSceneIndices::BLOCKED_DESTINATION},
            {"blocked_destination_with_bridge", NavigationTestsSceneIndices::BLOCKED_DESTINATION_WITH_BRIDGE},
            {"central_passage", NavigationTestsSceneIndices::CENTRAL_PASSAGE},
            {"chained_obstacles", NavigationTestsSceneIndices::CHAINED_OBSTACLES},
            {"circles", NavigationTestsSceneIndices::CIRCLES},
            {"rectangle_spawners", NavigationTestsSceneIndices::RECTANGLE_SPAWNERS},
            {"rectangle_spawners_circle_obstacles", NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_CIRCLE_OBSTACLES},
            {"rectangle_spawners_with_obstacles", NavigationTestsSceneIndices::RECTANGLE_SPAWNERS_WITH_OBSTACLES},
            {"random_dynamic_obstacles", NavigationTestsSceneIndices::RANDOM_DYNAMIC_OBSTACLES},
            {"random_obstacles", NavigationTestsSceneIndices::RANDOM_OBSTACLES},
            {"random_rotated_obstacles", NavigationTestsSceneIndices::RANDOM_ROTATED_OBSTACLES},
            {"spiral", NavigationTestsSceneIndices::SPIRAL},
        };

        int entry_count = sizeof(entries) / sizeof(entries[0]);
        if (scene_name == "all")
        {
            for (int i = 0; i < entry_count; i++)
            {
                out_scene_indices.push_back(entries[i].index);
                out_scene_names.push_back(entries[i].name);
            }
            return true;
        }

        for (int i = 0; i < entry_count; i++)
        {
            if (scene_name == entries[i].name)
            {
                out_scene_indices.push_back(entries[i].index);
                out_scene_names.push_back(entries[i].name);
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

        printf("=== NavigationSystemCpp2D Headless Simulation ===\n");
        if (config.config_file_path.size() > 0)
        {
            printf("Config          : %s\n", config.config_file_path.c_str());
        }
        printf("Output dir      : %s\n", absolute_output_directory.string().c_str());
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
        printf("Measurements    : DebugAgentsMover=%s (every %d), DebugNavMeshCreate=%s\n",
               config.export_debug_agents_mover ? "ON" : "OFF",
               config.debug_agents_mover_interval,
               config.export_debug_nav_mesh ? "ON" : "OFF");
        printf("CPU budget      : %.0f%% | Progress interval: %.2fs\n",
               config.cpu_budget * 100.0f,
               config.report_interval_seconds);
        fflush(stdout);

        auto startup_begin = std::chrono::steady_clock::now();
        main_system = MainSystem(GodotWorld());
        main_system.ready();
        double startup_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - startup_begin).count();
        printf("Engine ready    : %.2f ms\n", startup_ms);
        fflush(stdout);

        int total_requested_steps = config.total_steps * static_cast<int>(scene_indices.size());

        if (config.export_debug_agents_mover)
        {
            main_system.navigation_system.use_debug_agents_mover = true;
            main_system.navigation_system.debug_agents_mover.ready();
            main_system.navigation_system.debug_agents_mover.debug_count = config.debug_agents_mover_interval;
            main_system.navigation_system.debug_agents_mover.number_of_debug_steps_to_finish =
                (total_requested_steps / config.debug_agents_mover_interval) + 2;
        }
        else
        {
            main_system.navigation_system.use_debug_agents_mover = false;
        }

        if (config.export_debug_nav_mesh)
        {
            main_system.navigation_system.use_debug_nav_mesh = true;
#ifdef DEBUG_ENABLED
            main_system.navigation_system.debug_nav_mesh.ready(true);
#else
            main_system.navigation_system.debug_nav_mesh.ready(false);
#endif
        }
        else
        {
            main_system.navigation_system.use_debug_nav_mesh = false;
        }

        auto simulation_begin = std::chrono::steady_clock::now();
        int completed_steps_total = 0;
        double total_tick_ms_sum = 0.0;
        double overall_tick_ms_max = 0.0;
        string termination_reason = "completed";

        for (size_t s = 0; s < scene_indices.size(); s++)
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

            auto scene_load_begin = std::chrono::steady_clock::now();
            main_system.navigation_tests_system.set_scene_to_load(
                scene_indices[s],
                main_system.navigation_system,
                main_system.godot_world,
                main_system.multimeshes_system);
            double scene_load_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - scene_load_begin).count();

            printf("[Scene %zu/%zu: %s] loaded in %.2f ms | agents=%zu obstacles=%zu triangles=%zu\n",
                   s + 1,
                   scene_indices.size(),
                   scene_names[s].c_str(),
                   scene_load_ms,
                   main_system.navigation_system.agents.size(),
                   main_system.navigation_system.obstacles.size(),
                   main_system.navigation_system.navMesh.allTriangles.size());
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
                main_system.process(config.delta);
                auto tick_end = std::chrono::steady_clock::now();

                double tick_ms = std::chrono::duration<double, std::milli>(tick_end - tick_begin).count();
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
            printf("  -> %s finished: %d/%d steps | avg_tick=%.3fms | final agents=%zu obstacles=%zu triangles=%zu\n",
                   scene_names[s].c_str(),
                   scene_completed_steps,
                   config.total_steps,
                   scene_avg_tick_ms,
                   main_system.navigation_system.agents.size(),
                   main_system.navigation_system.obstacles.size(),
                   main_system.navigation_system.navMesh.allTriangles.size());
            fflush(stdout);

            if (termination_reason != "completed")
            {
                break;
            }
        }

        if (config.export_debug_agents_mover)
        {
            main_system.navigation_system.debug_agents_mover.file.close();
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
               main_system.navigation_system.navMesh.allTriangles.size());
        if (config.export_debug_agents_mover)
        {
            printf("Exported        : %s\n", (absolute_output_directory / "DebugAgentsMover.dat").string().c_str());
        }
        if (config.export_debug_nav_mesh)
        {
            printf("Exported        : %s\n", (absolute_output_directory / "DebugNavMeshCreate.dat").string().c_str());
        }
        printf("Log             : %s\n", (absolute_output_directory / "debug.log").string().c_str());
        fflush(stdout);

        return 0;
    }
}
