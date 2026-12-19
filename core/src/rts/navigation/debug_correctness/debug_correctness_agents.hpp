#ifndef RTS_DEBUG_CORRECTNESS_AGENTS_HPP
#define RTS_DEBUG_CORRECTNESS_AGENTS_HPP

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include "rts/navigation/navigation_system.hpp"
#include "correctness_config.hpp"
#include "correctness_agent_tracker.hpp"
#include "correctness_agents_report.hpp"
#include "correctness_pathfinding_report.hpp"
#include "correctness_anomaly.hpp"
#include "correctness_step_snapshot.hpp"
#include "debug_correctness_pathfinding.hpp"

using namespace std;

namespace rts
{
    struct DebugCorrectnessAgents
    {
        vector<CorrectnessAgentTracker> trackers;
        unordered_map<uint64_t, uint8_t> active_pairs;

        float spatial_cell_size;
        float spatial_inverse_cell_size;
        int spatial_bucket_mask;
        vector<int> spatial_cell_heads;
        vector<int> spatial_touched_buckets;
        vector<int> spatial_agent_next;
        vector<int> spatial_agent_cell_x;
        vector<int> spatial_agent_cell_y;

        vector<uint8_t> step_agent_overlapped;
        vector<uint8_t> step_agent_severe_overlapped;

        int max_reservoir_samples;
        vector<float> penetration_samples;
        int64_t penetration_samples_seen;
        double penetration_sum;
        float penetration_max;

        vector<float> closing_speed_samples;
        int64_t closing_speed_samples_seen;
        double closing_speed_sum;
        float closing_speed_max;

        vector<float> angular_jitter_samples;
        int64_t angular_jitter_samples_seen;
        double angular_jitter_sum;

        vector<float> disp_efficiency_samples;
        int64_t disp_efficiency_samples_seen;
        double disp_efficiency_sum;

        int64_t total_agent_step_samples;
        int64_t overlapping_agent_steps;
        int64_t severe_overlapping_agent_steps;
        int64_t overlapping_pair_steps;
        int64_t severe_overlap_pair_steps;
        int64_t contact_onset_events;
        int64_t high_speed_impact_events;
        int64_t near_field_encounters;
        int64_t near_field_clean_passes;

        int64_t direction_motion_samples;
        int64_t direction_reversal_events;
        int64_t forward_motion_samples;
        int64_t lateral_wobble_events;
        int64_t window_active_samples;
        int64_t shaking_agent_steps;
        int64_t frozen_agent_steps;
        int64_t dense_crowd_samples;
        double dense_crowd_progress_sum;
        int64_t repath_failure_triggers;

        int last_sampled_nav_mesh_build_count;
        int64_t agents_in_unwalkable_triangle_steps;
        int64_t agents_in_unwalkable_on_spawn_steps;
        int64_t agents_in_unwalkable_after_nav_mesh_change_steps;
        int64_t agents_in_unwalkable_wall_squeeze_steps;
        int64_t agents_outside_world_bounds_steps;

        int64_t corner_stuck_agent_steps;
        int64_t corner_stuck_episodes;
        int64_t corner_stuck_duration_sum_steps;
        int corner_stuck_duration_max_steps;
        int64_t corner_stuck_resolved_by_repath;

        int64_t premature_path_cancellation_events;
        int64_t search_path_later_reachable_steps;
        int64_t search_path_later_stuck_episodes;

        int steps_observed;
        int max_dynamic_agents;
        int final_dynamic_agents;
        int steps_to_50_percent_arrived;
        int steps_to_90_percent_arrived;
        int live_paths_checked_this_scene;

        DebugCorrectnessAgents();
        void reset_scene();
        static void add_reservoir_sample(
            vector<float> &samples,
            int64_t &seen_count,
            int max_samples,
            float value);
        static int hash_cell(int cell_x, int cell_y, int bucket_mask);
        void build_spatial_hash(
            vector<Float2> &agent_positions,
            vector<Agent> &agents,
            vector<AgentType> &agent_types,
            float cell_size);
        bool has_settled_same_destination_neighbor(
            int agent_index,
            float agent_radius,
            Float2 position,
            Float2 destination,
            NavigationSystem &navigation_system);
        void close_corner_stuck_episode(
            int agent_index,
            const Agent &agent,
            Float2 pos,
            Float2 wp,
            int cur_repath_failures,
            int step,
            int step_stride,
            const string &scene_name,
            vector<CorrectnessAnomaly> &anomalies);
        void sample_step(
            NavigationSystem &navigation_system,
            DebugCorrectnessPathfinding &pathfinding_analyzer,
            const CorrectnessConfig &config,
            const string &scene_name,
            int step,
            int step_stride,
            float delta,
            CorrectnessPathfindingReport &pathfinding_report,
            vector<CorrectnessAnomaly> &anomalies,
            CorrectnessStepSnapshot &out_snapshot);
        void finalize_report(
            NavigationSystem &navigation_system,
            const CorrectnessConfig &config,
            const string &scene_name,
            int final_step,
            int step_stride,
            vector<CorrectnessAnomaly> &anomalies,
            CorrectnessAgentsReport &report);
    };
}

#endif
