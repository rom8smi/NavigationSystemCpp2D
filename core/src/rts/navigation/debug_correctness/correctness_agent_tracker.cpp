#include "correctness_agent_tracker.hpp"

namespace rts
{
    CorrectnessAgentTracker::CorrectnessAgentTracker()
    {
        previous_position = Float2(0.0f, 0.0f);
        previous_velocity = Float2(0.0f, 0.0f);
        has_previous = false;
        previous_path_direction = Float2(0.0f, 0.0f);
        previous_lateral_speed = 0.0f;
        has_previous_forward_motion = false;
        lateral_wobble_steps = 0;
        arrived = false;
        arrival_step = -1;
        previous_repath_failures = 0;
        window_head = 0;
        window_count = 0;
        last_checked_waypoint_count = 0;
        last_checked_destination = Float2(0.0f, 0.0f);
        last_checked_first_waypoint = Float2(0.0f, 0.0f);
        has_checked_path = false;
        steps_tracked = 0;
        shaking_steps = 0;
        frozen_steps = 0;
        tracked_unit_index = -1;
        tracked_destination = Float2(0.0f, 0.0f);
        has_tracked_destination = false;
        in_corner_stuck = false;
        corner_stuck_streak = 0;
        corner_stuck_start_step = -1;
        corner_stuck_waypoint = Float2(0.0f, 0.0f);
        corner_stuck_repath_observed = false;
        unwalkable_cause = 0;
        previous_had_path = false;
        premature_cancel_reported = false;
        search_path_later_reachable_streak = 0;
    }
}
