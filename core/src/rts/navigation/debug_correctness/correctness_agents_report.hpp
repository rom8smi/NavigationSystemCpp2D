#ifndef RTS_CORRECTNESS_AGENTS_REPORT_HPP
#define RTS_CORRECTNESS_AGENTS_REPORT_HPP

#include <cstdint>

namespace rts
{
    struct CorrectnessAgentsReport
    {
        int steps_observed;
        int max_dynamic_agents;
        int final_dynamic_agents;

        int64_t total_agent_step_samples;
        int64_t overlapping_pair_steps;
        int64_t severe_overlap_pair_steps;
        int64_t contact_onset_events;
        int64_t high_speed_impact_events;
        int64_t near_field_encounters;
        int64_t near_field_clean_passes;
        float penetration_ratio_mean;
        float penetration_ratio_p95;
        float penetration_ratio_max;
        float closing_speed_ratio_mean;
        float closing_speed_ratio_p95;
        float closing_speed_ratio_max;
        float overlap_agent_step_fraction;
        float severe_overlap_agent_step_fraction;
        float near_field_clean_pass_ratio;

        float direction_reversal_rate;
        int64_t forward_motion_samples;
        int64_t lateral_wobble_events;
        float lateral_wobble_rate;
        float angular_jitter_deg_mean;
        float angular_jitter_deg_p95;
        float displacement_efficiency_mean;
        float displacement_efficiency_p10;
        float shaking_agent_step_fraction;
        float frozen_agent_step_fraction;
        float dense_crowd_forward_progress_ratio;
        float arrival_fraction;
        float settled_fraction;
        int steps_to_50_percent_arrived;
        int steps_to_90_percent_arrived;
        int64_t repath_failure_triggers;

        int64_t agents_in_unwalkable_triangle_steps;
        int64_t agents_in_unwalkable_on_spawn_steps;
        int64_t agents_in_unwalkable_after_nav_mesh_change_steps;
        int64_t agents_in_unwalkable_wall_squeeze_steps;
        int64_t agents_outside_world_bounds_steps;

        int64_t corner_stuck_agent_steps;
        float corner_stuck_agent_step_fraction;
        int64_t corner_stuck_episodes;
        float corner_stuck_duration_mean_steps;
        int corner_stuck_duration_max_steps;
        int64_t corner_stuck_resolved_by_repath;

        int64_t premature_path_cancellation_events;
        int64_t search_path_later_reachable_steps;
        int64_t search_path_later_stuck_episodes;

        CorrectnessAgentsReport();
    };
}

#endif
