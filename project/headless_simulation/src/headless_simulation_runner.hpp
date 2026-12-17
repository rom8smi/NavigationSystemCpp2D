#ifndef RTS_HEADLESS_SIMULATION_RUNNER_HPP
#define RTS_HEADLESS_SIMULATION_RUNNER_HPP

#include <csignal>
#include <vector>
#include "headless_simulation_config.hpp"
#include "rts/main_system.hpp"

namespace rts
{
    struct HeadlessSimulationRunner
    {
        MainSystem main_system;

        static volatile sig_atomic_t stop_requested;
        static void handle_signal(int signal_number);
        static void install_signal_handlers();
        static void lower_process_priority();
        static double get_peak_rss_megabytes();
        static bool try_resolve_scene_indices(
            const string &scene_name,
            vector<int> &out_scene_indices,
            vector<string> &out_scene_names);
        int run(const HeadlessSimulationConfig &config);
    };
}

#endif
