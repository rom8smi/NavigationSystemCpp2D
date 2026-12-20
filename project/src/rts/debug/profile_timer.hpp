#ifndef RTS_PROFILE_TIMER_HPP
#define RTS_PROFILE_TIMER_HPP

#include <chrono>

namespace rts
{
    struct ProfileTimer
    {
        bool active;
        std::chrono::high_resolution_clock::time_point start_time;
        double previous_ms;

        ProfileTimer();
        void begin(bool is_active);
        double elapsed_ms();
        double lap_ms();
        void record_lap_float(float &out_ms);
        void record_lap_double(double &out_ms);
        void record_total_float(float &out_ms);
        void record_total_double(double &out_ms);
    };
}

#endif
