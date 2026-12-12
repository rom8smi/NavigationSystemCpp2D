#include <cstdio>
#include "headless_simulation_config.hpp"
#include "headless_simulation_runner.hpp"

using namespace rts;

int main(int argc, char **argv)
{
    HeadlessSimulationConfig config = HeadlessSimulationConfig::create_default();
    bool show_help = false;
    string error;

    if (!HeadlessSimulationConfig::try_parse_arguments(argc, argv, config, show_help, error))
    {
        fprintf(stderr, "Argument error: %s\n", error.c_str());
        HeadlessSimulationConfig::print_help();
        return 1;
    }

    if (show_help)
    {
        HeadlessSimulationConfig::print_help();
        return 0;
    }

    HeadlessSimulationRunner runner;
    return runner.run(config);
}
