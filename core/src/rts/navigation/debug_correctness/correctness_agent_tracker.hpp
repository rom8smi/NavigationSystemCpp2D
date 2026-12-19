#ifndef RTS_CORRECTNESS_AGENT_TRACKER_HPP
#define RTS_CORRECTNESS_AGENT_TRACKER_HPP

#include "rts/math/float2.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct CorrectnessAgentTracker
    {
        Float2 previous_position;
        Float2 previous_velocity;
        bool has_previous;
        Float2 previous_path_direction;
        float previous_lateral_speed;
        bool has_previous_forward_motion;
        int lateral_wobble_steps;
        bool arrived;
        int arrival_step;
        int previous_repath_failures;
        vector<Float2> window_positions;
        vector<Float2> window_velocities;
        int window_head;
        int window_count;
        int last_checked_waypoint_count;
        Float2 last_checked_destination;
        Float2 last_checked_first_waypoint;
        bool has_checked_path;
        int steps_tracked;
        int shaking_steps;
        int frozen_steps;
        int tracked_unit_index;
        Float2 tracked_destination;
        bool has_tracked_destination;
        bool in_corner_stuck;
        int corner_stuck_streak;
        int corner_stuck_start_step;
        Float2 corner_stuck_waypoint;
        bool corner_stuck_repath_observed;
        int unwalkable_cause;
        bool previous_had_path;
        bool premature_cancel_reported;
        int search_path_later_reachable_streak;

        CorrectnessAgentTracker();
    };
}

#endif
