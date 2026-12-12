#include "rts/godot_wrapper/godot_utils.hpp"
#include <cstdio>

namespace rts
{
    bool GodotUtils::print_enabled = true;
    bool GodotUtils::quit_requested = false;

    void GodotUtils::set_print_enabled(bool enabled)
    {
        print_enabled = enabled;
    }

    bool GodotUtils::is_quit_requested()
    {
        return quit_requested;
    }

    void GodotUtils::reset_quit_requested()
    {
        quit_requested = false;
    }

    void GodotUtils::print(string message)
    {
        if (print_enabled)
        {
            printf("%s\n", message.c_str());
            fflush(stdout);
        }
    }

    void GodotUtils::print(int message)
    {
        if (print_enabled)
        {
            printf("%d\n", message);
            fflush(stdout);
        }
    }

    void GodotUtils::print(float message)
    {
        if (print_enabled)
        {
            printf("%f\n", message);
            fflush(stdout);
        }
    }

    void GodotUtils::quit()
    {
        quit_requested = true;
    }
}
