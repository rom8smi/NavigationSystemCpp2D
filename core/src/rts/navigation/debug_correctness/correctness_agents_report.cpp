#include "correctness_agents_report.hpp"

namespace rts
{
    CorrectnessAgentsReport::CorrectnessAgentsReport()
    {
        steps_observed = 0;
        max_dynamic_agents = 0;
        final_dynamic_agents = 0;
        total_agent_step_samples = 0;
        overlapping_pair_steps = 0;
        severe_overlap_pair_steps = 0;
        contact_onset_events = 0;
        high_speed_impact_events = 0;
        near_field_encounters = 0;
        near_field_clean_passes = 0;
        penetration_ratio_mean = 0.0f;
        penetration_ratio_p95 = 0.0f;
        penetration_ratio_max = 0.0f;
        closing_speed_ratio_mean = 0.0f;
        closing_speed_ratio_p95 = 0.0f;
        closing_speed_ratio_max = 0.0f;
        overlap_agent_step_fraction = 0.0f;
        severe_overlap_agent_step_fraction = 0.0f;
        near_field_clean_pass_ratio = 1.0f;
        direction_reversal_rate = 0.0f;
        forward_motion_samples = 0;
        lateral_wobble_events = 0;
        lateral_wobble_rate = 0.0f;
        angular_jitter_deg_mean = 0.0f;
        angular_jitter_deg_p95 = 0.0f;
        displacement_efficiency_mean = 1.0f;
        displacement_efficiency_p10 = 1.0f;
        shaking_agent_step_fraction = 0.0f;
        frozen_agent_step_fraction = 0.0f;
        dense_crowd_forward_progress_ratio = 1.0f;
        arrival_fraction = 0.0f;
        settled_fraction = 0.0f;
        steps_to_50_percent_arrived = -1;
        steps_to_90_percent_arrived = -1;
        repath_failure_triggers = 0;
        agents_in_unwalkable_triangle_steps = 0;
        agents_in_unwalkable_on_spawn_steps = 0;
        agents_in_unwalkable_after_nav_mesh_change_steps = 0;
        agents_in_unwalkable_wall_squeeze_steps = 0;
        agents_outside_world_bounds_steps = 0;
        corner_stuck_agent_steps = 0;
        corner_stuck_agent_step_fraction = 0.0f;
        corner_stuck_episodes = 0;
        corner_stuck_duration_mean_steps = 0.0f;
        corner_stuck_duration_max_steps = 0;
        corner_stuck_resolved_by_repath = 0;
        premature_path_cancellation_events = 0;
        search_path_later_reachable_steps = 0;
        search_path_later_stuck_episodes = 0;
    }
}
