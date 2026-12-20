#include "profile_timer.hpp"

namespace rts
{
    ProfileTimer::ProfileTimer()
    {
        active = false;
        previous_ms = 0.0;
    }

    void ProfileTimer::begin(bool is_active)
    {
        active = is_active;
        previous_ms = 0.0;
        if (active)
        {
            start_time = std::chrono::high_resolution_clock::now();
        }
    }

    double ProfileTimer::elapsed_ms()
    {
        if (!active)
        {
            return 0.0;
        }
        return std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - start_time).count();
    }

    double ProfileTimer::lap_ms()
    {
        if (!active)
        {
            return 0.0;
        }
        double now_ms = elapsed_ms();
        double delta_ms = now_ms - previous_ms;
        previous_ms = now_ms;
        return delta_ms;
    }

    void ProfileTimer::record_lap_float(float &out_ms)
    {
        if (active)
        {
            out_ms = (float)lap_ms();
        }
    }

    void ProfileTimer::record_lap_double(double &out_ms)
    {
        if (active)
        {
            out_ms = lap_ms();
        }
    }

    void ProfileTimer::record_total_float(float &out_ms)
    {
        if (active)
        {
            out_ms = (float)elapsed_ms();
        }
    }

    void ProfileTimer::record_total_double(double &out_ms)
    {
        if (active)
        {
            out_ms = elapsed_ms();
        }
    }
}
