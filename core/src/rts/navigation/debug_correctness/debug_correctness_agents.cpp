#include "debug_correctness_agents.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    DebugCorrectnessAgents::DebugCorrectnessAgents()
    {
        spatial_cell_size = 4.0f;
        spatial_inverse_cell_size = 0.25f;
        spatial_bucket_mask = 0;
        max_reservoir_samples = 50000;
        reset_scene();
    }

    void DebugCorrectnessAgents::reset_scene()
    {
        trackers.clear();
        active_pairs.clear();
        step_agent_overlapped.clear();
        step_agent_severe_overlapped.clear();

        penetration_samples.clear();
        penetration_samples_seen = 0;
        penetration_sum = 0.0;
        penetration_max = 0.0f;

        closing_speed_samples.clear();
        closing_speed_samples_seen = 0;
        closing_speed_sum = 0.0;
        closing_speed_max = 0.0f;

        angular_jitter_samples.clear();
        angular_jitter_samples_seen = 0;
        angular_jitter_sum = 0.0;

        disp_efficiency_samples.clear();
        disp_efficiency_samples_seen = 0;
        disp_efficiency_sum = 0.0;

        total_agent_step_samples = 0;
        overlapping_agent_steps = 0;
        severe_overlapping_agent_steps = 0;
        overlapping_pair_steps = 0;
        severe_overlap_pair_steps = 0;
        contact_onset_events = 0;
        high_speed_impact_events = 0;
        near_field_encounters = 0;
        near_field_clean_passes = 0;

        direction_motion_samples = 0;
        direction_reversal_events = 0;
        forward_motion_samples = 0;
        lateral_wobble_events = 0;
        window_active_samples = 0;
        shaking_agent_steps = 0;
        frozen_agent_steps = 0;
        dense_crowd_samples = 0;
        dense_crowd_progress_sum = 0.0;
        repath_failure_triggers = 0;

        last_sampled_nav_mesh_build_count = -1;
        agents_in_unwalkable_triangle_steps = 0;
        agents_in_unwalkable_on_spawn_steps = 0;
        agents_in_unwalkable_after_nav_mesh_change_steps = 0;
        agents_in_unwalkable_wall_squeeze_steps = 0;
        agents_outside_world_bounds_steps = 0;

        corner_stuck_agent_steps = 0;
        corner_stuck_episodes = 0;
        corner_stuck_duration_sum_steps = 0;
        corner_stuck_duration_max_steps = 0;
        corner_stuck_resolved_by_repath = 0;

        premature_path_cancellation_events = 0;
        search_path_later_reachable_steps = 0;
        search_path_later_stuck_episodes = 0;

        steps_observed = 0;
        max_dynamic_agents = 0;
        final_dynamic_agents = 0;
        steps_to_50_percent_arrived = -1;
        steps_to_90_percent_arrived = -1;
        live_paths_checked_this_scene = 0;
    }

    void DebugCorrectnessAgents::add_reservoir_sample(
        vector<float> &samples,
        int64_t &seen_count,
        int max_samples,
        float value)
    {
        if ((int)samples.size() < max_samples)
        {
            samples.push_back(value);
        }
        else if (max_samples > 0)
        {
            int slot = (int)(seen_count % (int64_t)max_samples);
            samples[slot] = value;
        }
        seen_count++;
    }

    int DebugCorrectnessAgents::hash_cell(int cell_x, int cell_y, int bucket_mask)
    {
        unsigned int h = ((unsigned int)cell_x * 73856093u) ^ ((unsigned int)cell_y * 19349663u);
        return (int)(h & (unsigned int)bucket_mask);
    }

    void DebugCorrectnessAgents::build_spatial_hash(
        vector<Float2> &agent_positions,
        vector<Agent> &agents,
        vector<AgentType> &agent_types,
        float cell_size)
    {
        int count = agent_positions.size();
        int types_count = agent_types.size();
        spatial_cell_size = cell_size > 0.5f ? cell_size : 1.0f;
        spatial_inverse_cell_size = 1.0f / spatial_cell_size;

        if (count < 2)
        {
            return;
        }

        const int max_buckets = 1 << 24;
        int target_minimum_buckets = count > (max_buckets / 2) ? max_buckets : count * 2;
        int target_buckets = 256;
        int power_steps = 0;
        while (target_buckets < target_minimum_buckets && target_buckets < max_buckets && power_steps < 32)
        {
            target_buckets = target_buckets * 2;
            power_steps++;
        }

        if ((int)spatial_cell_heads.size() < target_buckets)
        {
            spatial_cell_heads.resize(target_buckets);
            for (int i = 0; i < target_buckets; i++)
            {
                spatial_cell_heads[i] = -1;
            }
            spatial_touched_buckets.clear();
        }
        else
        {
            int touched_count = spatial_touched_buckets.size();
            for (int i = 0; i < touched_count; i++)
            {
                spatial_cell_heads[spatial_touched_buckets[i]] = -1;
            }
            spatial_touched_buckets.clear();
        }

        spatial_bucket_mask = (int)spatial_cell_heads.size() - 1;
        spatial_agent_next.resize(count);
        spatial_agent_cell_x.resize(count);
        spatial_agent_cell_y.resize(count);

        for (int i = 0; i < count; i++)
        {
            int type_i = agents[i].agentTypeIndex;
            bool skip_soft_static = (type_i >= 0 && type_i < types_count) &&
                                    agent_types[type_i].isStatic &&
                                    agent_types[type_i].softLocalAvoidance;
            if (!skip_soft_static)
            {
                int cell_x = MathUtils::floor(agent_positions[i].x * spatial_inverse_cell_size);
                int cell_y = MathUtils::floor(agent_positions[i].y * spatial_inverse_cell_size);
                spatial_agent_cell_x[i] = cell_x;
                spatial_agent_cell_y[i] = cell_y;

                int bucket = hash_cell(cell_x, cell_y, spatial_bucket_mask);
                if (spatial_cell_heads[bucket] == -1)
                {
                    spatial_touched_buckets.push_back(bucket);
                }
                spatial_agent_next[i] = spatial_cell_heads[bucket];
                spatial_cell_heads[bucket] = i;
            }
            else
            {
                spatial_agent_next[i] = -1;
                spatial_agent_cell_x[i] = 0;
                spatial_agent_cell_y[i] = 0;
            }
        }
    }

    bool DebugCorrectnessAgents::has_settled_same_destination_neighbor(
        int agent_index,
        float agent_radius,
        Float2 position,
        Float2 destination,
        NavigationSystem &navigation_system)
    {
        int agents_count = navigation_system.agents.size();
        if (agents_count < 2 || spatial_cell_heads.size() == 0)
        {
            return false;
        }
        if (agent_index < 0 || agent_index >= (int)spatial_agent_cell_x.size() || agent_index >= (int)spatial_agent_cell_y.size())
        {
            return false;
        }

        int types_count = navigation_system.agentTypes.size();
        int cell_x = spatial_agent_cell_x[agent_index];
        int cell_y = spatial_agent_cell_y[agent_index];

        for (int dx = -1; dx <= 1; dx++)
        {
            int target_cx = cell_x + dx;
            for (int dy = -1; dy <= 1; dy++)
            {
                int target_cy = cell_y + dy;
                int bucket = hash_cell(target_cx, target_cy, spatial_bucket_mask);
                int j = spatial_cell_heads[bucket];
                int chain_steps = 0;

                while (j != -1)
                {
                    if (chain_steps >= agents_count || j < 0 || j >= agents_count)
                    {
                        Debug::log("DebugCorrectnessAgents settled neighbor spatial grid chain limit reached");
                        break;
                    }
                    chain_steps++;
                    if (j != agent_index &&
                        spatial_agent_cell_x[j] == target_cx &&
                        spatial_agent_cell_y[j] == target_cy)
                    {
                        int type_j = navigation_system.agents[j].agentTypeIndex;
                        bool static_j = (type_j >= 0 && type_j < types_count) ? navigation_system.agentTypes[type_j].isStatic : true;
                        if (!static_j && !navigation_system.HasPath(j))
                        {
                            if ((navigation_system.agents[j].destination - destination).length_squared() <= 1.0f)
                            {
                                float radius_j = (type_j >= 0 && type_j < types_count) ? navigation_system.agentTypes[type_j].radius : 0.5f;
                                float max_neighbor_dist = 3.0f * (agent_radius + radius_j);
                                if ((navigation_system.agentPositions[j] - position).length_squared() <= max_neighbor_dist * max_neighbor_dist)
                                {
                                    return true;
                                }
                            }
                        }
                    }
                    j = spatial_agent_next[j];
                }
            }
        }

        return false;
    }

    void DebugCorrectnessAgents::close_corner_stuck_episode(
        int agent_index,
        const Agent &agent,
        Float2 pos,
        Float2 wp,
        int cur_repath_failures,
        int step,
        int step_stride,
        const string &scene_name,
        vector<CorrectnessAnomaly> &anomalies)
    {
        if (!trackers[agent_index].in_corner_stuck)
        {
            return;
        }

        int stride = step_stride > 0 ? step_stride : 1;
        int dur_steps = trackers[agent_index].corner_stuck_streak * stride;
        if (dur_steps >= 5)
        {
            corner_stuck_episodes++;
            corner_stuck_duration_sum_steps += dur_steps;
            if (dur_steps > corner_stuck_duration_max_steps)
            {
                corner_stuck_duration_max_steps = dur_steps;
            }

            bool repath_resolved = trackers[agent_index].corner_stuck_repath_observed ||
                                   (trackers[agent_index].previous_repath_failures >= 10 && cur_repath_failures == 0) ||
                                   (agent.currentWaypointIndex == 0 &&
                                    (wp - trackers[agent_index].corner_stuck_waypoint).length_squared() > 0.25f);
            if (repath_resolved)
            {
                corner_stuck_resolved_by_repath++;
            }

            CorrectnessAnomaly anomaly;
            anomaly.category = "agent_corner_stuck";
            anomaly.scene_name = scene_name;
            anomaly.step = step;
            anomaly.severity = (float)dur_steps;
            anomaly.detail = "agent=" + to_string(agent_index) +
                             " unit=" + to_string(agent.unitIndex) +
                             " duration_steps=" + to_string(dur_steps) +
                             " repath_resolved=" + to_string(repath_resolved ? 1 : 0) +
                             " repath_failures=" + to_string(cur_repath_failures) +
                             " density=" + to_string(agent.density) +
                             " pos=(" + to_string(pos.x) + "," + to_string(pos.y) +
                             ") wp=(" + to_string(trackers[agent_index].corner_stuck_waypoint.x) + "," +
                             to_string(trackers[agent_index].corner_stuck_waypoint.y) + ")";
            anomalies.push_back(anomaly);
        }

        trackers[agent_index].in_corner_stuck = false;
        trackers[agent_index].corner_stuck_streak = 0;
        trackers[agent_index].corner_stuck_start_step = -1;
        trackers[agent_index].corner_stuck_repath_observed = false;
    }

    void DebugCorrectnessAgents::sample_step(
        NavigationSystem &navigation_system,
        DebugCorrectnessPathfinding &pathfinding_analyzer,
        const CorrectnessConfig &config,
        const string &scene_name,
        int step,
        int step_stride,
        float delta,
        CorrectnessPathfindingReport &pathfinding_report,
        vector<CorrectnessAnomaly> &anomalies,
        CorrectnessStepSnapshot &out_snapshot)
    {
        steps_observed++;
        bool nav_mesh_changed_this_sample =
            (last_sampled_nav_mesh_build_count != -1 &&
             navigation_system.nav_mesh_build_count != last_sampled_nav_mesh_build_count);
        int agents_count = navigation_system.agents.size();
        int types_count = navigation_system.agentTypes.size();
        int window_cap = config.sliding_window_steps > 2 ? config.sliding_window_steps : 2;

        if ((int)trackers.size() != agents_count)
        {
            int previous_count = trackers.size();
            trackers.resize(agents_count);
            active_pairs.clear();
            if (agents_count > previous_count)
            {
                for (int i = previous_count; i < agents_count; i++)
                {
                    trackers[i] = CorrectnessAgentTracker();
                    trackers[i].tracked_unit_index = navigation_system.agents[i].unitIndex;
                    trackers[i].tracked_destination = navigation_system.agents[i].destination;
                    trackers[i].has_tracked_destination = true;
                    trackers[i].window_positions.resize(window_cap, Float2(0.0f, 0.0f));
                    trackers[i].window_velocities.resize(window_cap, Float2(0.0f, 0.0f));
                }
            }
            else if (agents_count < previous_count)
            {
                for (int i = 0; i < agents_count; i++)
                {
                    trackers[i].previous_had_path = false;
                    trackers[i].premature_cancel_reported = false;
                    trackers[i].search_path_later_reachable_streak = 0;
                }
            }
        }
        else
        {
            for (int i = 0; i < agents_count; i++)
            {
                if ((int)trackers[i].window_positions.size() != window_cap)
                {
                    trackers[i].window_positions.resize(window_cap, Float2(0.0f, 0.0f));
                    trackers[i].window_velocities.resize(window_cap, Float2(0.0f, 0.0f));
                    trackers[i].window_head = 0;
                    trackers[i].window_count = 0;
                }
            }
        }

        for (int i = 0; i < agents_count; i++)
        {
            int cur_unit_idx = navigation_system.agents[i].unitIndex;
            if (trackers[i].has_previous &&
                cur_unit_idx != -1 &&
                trackers[i].tracked_unit_index != -1 &&
                trackers[i].tracked_unit_index != cur_unit_idx)
            {
                close_corner_stuck_episode(
                    i,
                    navigation_system.agents[i],
                    navigation_system.agentPositions[i],
                    trackers[i].corner_stuck_waypoint,
                    navigation_system.agents[i].pathMovementFailuresCount,
                    step,
                    step_stride,
                    scene_name,
                    anomalies);
                trackers[i] = CorrectnessAgentTracker();
                trackers[i].tracked_unit_index = cur_unit_idx;
                trackers[i].tracked_destination = navigation_system.agents[i].destination;
                trackers[i].has_tracked_destination = true;
                trackers[i].window_positions.resize(window_cap, Float2(0.0f, 0.0f));
                trackers[i].window_velocities.resize(window_cap, Float2(0.0f, 0.0f));
            }
            else if (trackers[i].has_tracked_destination &&
                     (navigation_system.agents[i].destination - trackers[i].tracked_destination).length_squared() > 0.25f)
            {
                if (navigation_system.agents[i].followingPath || navigation_system.agents[i].destinationUpdateNeeded)
                {
                    close_corner_stuck_episode(
                        i,
                        navigation_system.agents[i],
                        navigation_system.agentPositions[i],
                        trackers[i].corner_stuck_waypoint,
                        navigation_system.agents[i].pathMovementFailuresCount,
                        step,
                        step_stride,
                        scene_name,
                        anomalies);
                    trackers[i].arrived = false;
                    trackers[i].has_previous_forward_motion = false;
                    trackers[i].lateral_wobble_steps = 0;
                    trackers[i].window_head = 0;
                    trackers[i].window_count = 0;
                }
                trackers[i].previous_had_path = false;
                trackers[i].premature_cancel_reported = false;
                trackers[i].search_path_later_reachable_streak = 0;
                trackers[i].tracked_destination = navigation_system.agents[i].destination;
            }
        }

        step_agent_overlapped.resize(agents_count);
        step_agent_severe_overlapped.resize(agents_count);
        for (int i = 0; i < agents_count; i++)
        {
            step_agent_overlapped[i] = 0;
            step_agent_severe_overlapped[i] = 0;
        }

        float max_any_radius = navigation_system.largestAgentRadius;
        for (int t = 0; t < types_count; t++)
        {
            if (navigation_system.agentTypes[t].radius > max_any_radius)
            {
                max_any_radius = navigation_system.agentTypes[t].radius;
            }
        }

        // Pairwise collision & near-field interaction analysis using 3x3 spatial hash
        double step_penetration_sum = 0.0;
        int step_overlap_pairs = 0;
        double step_closing_speed_sum = 0.0;
        int step_closing_events = 0;

        if (agents_count >= 2)
        {
            float cell_size = MathUtils::max(1.0f, 3.0f * (navigation_system.largestAgentRadius + max_any_radius));
            build_spatial_hash(navigation_system.agentPositions, navigation_system.agents, navigation_system.agentTypes, cell_size);

            for (int i = 0; i < agents_count; i++)
            {
                int type_i = navigation_system.agents[i].agentTypeIndex;
                bool static_i = (type_i >= 0 && type_i < types_count) ? navigation_system.agentTypes[type_i].isStatic : true;
                bool soft_i = (type_i >= 0 && type_i < types_count) ? navigation_system.agentTypes[type_i].softLocalAvoidance : false;
                if (!(static_i && soft_i))
                {
                float radius_i = (type_i >= 0 && type_i < types_count) ? navigation_system.agentTypes[type_i].radius : 0.5f;
                Float2 pos_i = navigation_system.agentPositions[i];
                Float2 vel_i = navigation_system.agents[i].finalVelocity;
                float speed_i = static_i ? 0.0f : navigation_system.agents[i].speed;

                int cell_x = spatial_agent_cell_x[i];
                int cell_y = spatial_agent_cell_y[i];

                for (int dx = -1; dx <= 1; dx++)
                {
                    int target_cx = cell_x + dx;
                    for (int dy = -1; dy <= 1; dy++)
                    {
                        int target_cy = cell_y + dy;
                        int bucket = hash_cell(target_cx, target_cy, spatial_bucket_mask);
                        int j = spatial_cell_heads[bucket];
                        int chain_steps = 0;

                        while (j != -1)
                        {
                            if (chain_steps >= agents_count || j < 0 || j >= agents_count)
                            {
                                Debug::log("DebugCorrectnessAgents spatial grid chain limit reached");
                                break;
                            }
                            chain_steps++;
                            if (j > i &&
                                spatial_agent_cell_x[j] == target_cx &&
                                spatial_agent_cell_y[j] == target_cy)
                            {
                                int type_j = navigation_system.agents[j].agentTypeIndex;
                                bool static_j = (type_j >= 0 && type_j < types_count) ? navigation_system.agentTypes[type_j].isStatic : true;
                                bool soft_j = (type_j >= 0 && type_j < types_count) ? navigation_system.agentTypes[type_j].softLocalAvoidance : false;
                                if ((!static_i || !static_j) && !(static_j && soft_j))
                                {
                                    float radius_j = (type_j >= 0 && type_j < types_count) ? navigation_system.agentTypes[type_j].radius : 0.5f;
                                    float radii_sum = radius_i + radius_j;
                                    float near_field_dist = 3.0f * radii_sum;
                                    Float2 rel = pos_i - navigation_system.agentPositions[j];
                                    float dist_sqr = rel.length_squared();

                                    if (dist_sqr < near_field_dist * near_field_dist)
                                    {
                                        float dist = MathUtils::sqrt(dist_sqr);
                                        Float2 normal = dist > 1e-5f ? Float2(rel.x / dist, rel.y / dist) : Float2(1.0f, 0.0f);
                                        Float2 vel_j = navigation_system.agents[j].finalVelocity;
                                        float speed_j = static_j ? 0.0f : navigation_system.agents[j].speed;
                                        float max_closing_step = (speed_i + speed_j) * delta;
                                        float closing_step = (vel_j - vel_i).dot(normal);
                                        float closing_ratio = max_closing_step > 1e-6f
                                                                  ? MathUtils::clamp(closing_step / max_closing_step, 0.0f, 1.5f)
                                                                  : 0.0f;

                                        uint64_t pair_key = ((uint64_t)i << 32) | (uint64_t)j;
                                        uint8_t prev_state = 0;
                                        unordered_map<uint64_t, uint8_t>::iterator it = active_pairs.find(pair_key);
                                        if (it != active_pairs.end())
                                        {
                                            prev_state = it->second;
                                        }

                                        bool is_overlapping = (dist < radii_sum);
                                        bool was_overlapping = (prev_state & 1) != 0;
                                        bool in_near_field = (prev_state & 2) != 0;
                                        bool had_overlap_in_near_field = (prev_state & 4) != 0;

                                        if (!in_near_field && closing_ratio > 0.1f)
                                        {
                                            in_near_field = true;
                                            near_field_encounters++;
                                        }

                                        if (is_overlapping)
                                        {
                                            if (in_near_field)
                                            {
                                                had_overlap_in_near_field = true;
                                            }
                                            float pen_ratio = (radii_sum - dist) / (radii_sum > 1e-5f ? radii_sum : 1.0f);
                                            overlapping_pair_steps++;
                                            step_overlap_pairs++;
                                            step_penetration_sum += pen_ratio;
                                            penetration_sum += pen_ratio;
                                            penetration_max = MathUtils::max(penetration_max, pen_ratio);
                                            add_reservoir_sample(penetration_samples, penetration_samples_seen, max_reservoir_samples, pen_ratio);

                                            if (!static_i)
                                            {
                                                step_agent_overlapped[i] = 1;
                                            }
                                            if (!static_j)
                                            {
                                                step_agent_overlapped[j] = 1;
                                            }

                                            if (pen_ratio > 0.25f)
                                            {
                                                severe_overlap_pair_steps++;
                                                if (!static_i)
                                                {
                                                    step_agent_severe_overlapped[i] = 1;
                                                }
                                                if (!static_j)
                                                {
                                                    step_agent_severe_overlapped[j] = 1;
                                                }
                                            }

                                            if (!was_overlapping)
                                            {
                                                contact_onset_events++;
                                                step_closing_events++;
                                                step_closing_speed_sum += closing_ratio;
                                                closing_speed_sum += closing_ratio;
                                                closing_speed_max = MathUtils::max(closing_speed_max, closing_ratio);
                                                add_reservoir_sample(closing_speed_samples, closing_speed_samples_seen, max_reservoir_samples, closing_ratio);

                                                if (closing_ratio >= 0.70f)
                                                {
                                                    high_speed_impact_events++;
                                                    CorrectnessAnomaly anomaly;
                                                    anomaly.category = "high_speed_collision";
                                                    anomaly.scene_name = scene_name;
                                                    anomaly.step = step;
                                                    anomaly.severity = closing_ratio + pen_ratio;
                                                    anomaly.detail = "agents=(" + to_string(i) + "," + to_string(j) +
                                                                     ") closing_ratio=" + to_string(closing_ratio) +
                                                                     " pen_ratio=" + to_string(pen_ratio) +
                                                                     " pos=(" + to_string(pos_i.x) + "," + to_string(pos_i.y) + ")";
                                                    anomalies.push_back(anomaly);
                                                }
                                            }
                                        }

                                        uint8_t new_state = 8;
                                        if (is_overlapping)
                                        {
                                            new_state |= 1;
                                        }
                                        if (in_near_field)
                                        {
                                            new_state |= 2;
                                        }
                                        if (had_overlap_in_near_field)
                                        {
                                            new_state |= 4;
                                        }
                                        active_pairs[pair_key] = new_state;
                                    }
                                }
                            }
                            j = spatial_agent_next[j];
                        }
                    }
                }
                }
            }

            // Expire pairs no longer within 3 * (r_a + r_b)
            unordered_map<uint64_t, uint8_t>::iterator it = active_pairs.begin();
            while (it != active_pairs.end())
            {
                if ((it->second & 8) == 0)
                {
                    if ((it->second & 2) != 0 && (it->second & 4) == 0)
                    {
                        near_field_clean_passes++;
                    }
                    it = active_pairs.erase(it);
                }
                else
                {
                    it->second = (uint8_t)(it->second & ~8);
                    it++;
                }
            }
        }

        // Per-agent motion, shaking, freeze, navmesh invariant, and live path checks
        int step_dynamic_agents = 0;
        int step_overlapped_agents = 0;
        int step_severe_overlapped_agents = 0;
        int step_shaking_agents = 0;
        int step_frozen_agents = 0;
        int step_active_window_agents = 0;
        int step_arrived_agents = 0;
        int step_unwalkable_agents = 0;
        int live_checks_this_step = 0;
        float rad_to_deg = 180.0f / MathUtils::PI;

        for (int i = 0; i < agents_count; i++)
        {
            int type_i = navigation_system.agents[i].agentTypeIndex;
            bool is_static = (type_i >= 0 && type_i < types_count) ? navigation_system.agentTypes[type_i].isStatic : true;

            if (!is_static)
            {
                step_dynamic_agents++;
                total_agent_step_samples++;

                if (step_agent_overlapped[i] != 0)
                {
                    overlapping_agent_steps++;
                    step_overlapped_agents++;
                }
                if (step_agent_severe_overlapped[i] != 0)
                {
                    severe_overlapping_agent_steps++;
                    step_severe_overlapped_agents++;
                }

                Float2 pos = navigation_system.agentPositions[i];
                Float2 vel = navigation_system.agents[i].finalVelocity;
                float expected_step_dist = navigation_system.agents[i].speed * delta;

                if (!navigation_system.navMesh.worldBounds.IsInside(pos))
                {
                    agents_outside_world_bounds_steps++;
                }
                if (navigation_system.navMesh.FindUnwalkableTriangleForPoint(pos) != -1)
                {
                    agents_in_unwalkable_triangle_steps++;
                    step_unwalkable_agents++;
                    if (trackers[i].unwalkable_cause == 0)
                    {
                        if (!trackers[i].has_previous)
                        {
                            trackers[i].unwalkable_cause = 1;
                        }
                        else if (nav_mesh_changed_this_sample)
                        {
                            trackers[i].unwalkable_cause = 2;
                        }
                        else
                        {
                            trackers[i].unwalkable_cause = 3;
                        }
                    }

                    if (trackers[i].unwalkable_cause == 1)
                    {
                        agents_in_unwalkable_on_spawn_steps++;
                    }
                    else if (trackers[i].unwalkable_cause == 2)
                    {
                        agents_in_unwalkable_after_nav_mesh_change_steps++;
                    }
                    else
                    {
                        agents_in_unwalkable_wall_squeeze_steps++;
                        CorrectnessAnomaly anomaly;
                        anomaly.category = "unwalkable_wall_squeeze";
                        anomaly.scene_name = scene_name;
                        anomaly.step = step;
                        anomaly.severity = 1.0f;
                        anomaly.detail = "agent=" + to_string(i) +
                                         " following=" + to_string(navigation_system.agents[i].followingPath ? 1 : 0) +
                                         " wall_steps=" + to_string(navigation_system.agents[i].wall_contact_steps) +
                                         " pos=(" + to_string(pos.x) + "," + to_string(pos.y) + ")";
                        anomalies.push_back(anomaly);
                    }
                }
                else
                {
                    trackers[i].unwalkable_cause = 0;
                }

                // Arrival detection
                Float2 to_dest = navigation_system.agents[i].destination - pos;
                float dist_to_dest = to_dest.length();
                if (!trackers[i].arrived)
                {
                    if (dist_to_dest <= config.arrival_distance_tolerance ||
                        (!navigation_system.agents[i].followingPath &&
                         !navigation_system.agents[i].destinationUpdateNeeded &&
                         !navigation_system.agents[i].searchPathLater &&
                         dist_to_dest <= config.arrival_distance_tolerance * 1.5f))
                    {
                        trackers[i].arrived = true;
                        trackers[i].arrival_step = step;
                    }
                }
                if (trackers[i].arrived)
                {
                    step_arrived_agents++;
                }

                bool has_path_now = navigation_system.HasPath(i);
                Float2 dest = navigation_system.agents[i].destination;
                float agent_radius = (type_i >= 0 && type_i < types_count) ? navigation_system.agentTypes[type_i].radius : 0.5f;
                float cancel_dist_thresh = MathUtils::max(config.arrival_distance_tolerance * 1.5f, 2.0f);
                float stride_f = (float)(step_stride > 0 ? step_stride : 1);
                float jump_limit = MathUtils::max(2.0f, expected_step_dist * stride_f * 3.0f);
                bool slot_jumped = trackers[i].has_previous &&
                                   ((pos - trackers[i].previous_position).length_squared() > jump_limit * jump_limit);

                if (trackers[i].has_previous &&
                    trackers[i].previous_had_path &&
                    !has_path_now &&
                    !trackers[i].premature_cancel_reported &&
                    !trackers[i].arrived &&
                    !slot_jumped &&
                    dist_to_dest > cancel_dist_thresh)
                {
                    if (!navigation_system.navMesh.IsDestinationUnreachableOrUnwalkable(pos, dest))
                    {
                        Float2 pulled_dest = dest;
                        if (dist_to_dest > 1e-4f)
                        {
                            float pull_dist = MathUtils::min(0.05f, dist_to_dest * 0.25f);
                            pulled_dest = dest - Float2(to_dest.x / dist_to_dest, to_dest.y / dist_to_dest) * pull_dist;
                        }
                        bool has_los_to_dest = navigation_system.navMesh.CanPointsBeReachedInStraightLine(pos, pulled_dest);
                        bool is_crowd_settled = has_los_to_dest &&
                                                has_settled_same_destination_neighbor(i, agent_radius, pos, dest, navigation_system);
                        if (!is_crowd_settled)
                        {
                            premature_path_cancellation_events++;
                            trackers[i].premature_cancel_reported = true;
                            if (anomalies.size() < 2000)
                            {
                                CorrectnessAnomaly anomaly;
                                anomaly.category = "agent_premature_path_cancel";
                                anomaly.scene_name = scene_name;
                                anomaly.step = step;
                                anomaly.severity = dist_to_dest;
                                anomaly.detail = "agent=" + to_string(i) +
                                                 " unit=" + to_string(navigation_system.agents[i].unitIndex) +
                                                 " dist=" + to_string(dist_to_dest) +
                                                 " pos=(" + to_string(pos.x) + "," + to_string(pos.y) +
                                                 ") dest=(" + to_string(dest.x) + "," + to_string(dest.y) + ")";
                                anomalies.push_back(anomaly);
                            }
                        }
                    }
                }

                if (navigation_system.agents[i].searchPathLater &&
                    !trackers[i].arrived &&
                    dist_to_dest > config.arrival_distance_tolerance)
                {
                    if (!navigation_system.navMesh.IsDestinationUnreachableOrUnwalkable(pos, dest))
                    {
                        search_path_later_reachable_steps++;
                        trackers[i].search_path_later_reachable_streak++;
                        if (trackers[i].search_path_later_reachable_streak == 5)
                        {
                            search_path_later_stuck_episodes++;
                            if (anomalies.size() < 2000)
                            {
                                CorrectnessAnomaly anomaly;
                                anomaly.category = "agent_search_path_later_stuck";
                                anomaly.scene_name = scene_name;
                                anomaly.step = step;
                                anomaly.severity = dist_to_dest;
                                anomaly.detail = "agent=" + to_string(i) +
                                                 " unit=" + to_string(navigation_system.agents[i].unitIndex) +
                                                 " dist=" + to_string(dist_to_dest) +
                                                 " pos=(" + to_string(pos.x) + "," + to_string(pos.y) +
                                                 ") dest=(" + to_string(dest.x) + "," + to_string(dest.y) + ")";
                                anomalies.push_back(anomaly);
                            }
                        }
                    }
                    else
                    {
                        trackers[i].search_path_later_reachable_streak = 0;
                    }
                }
                else
                {
                    trackers[i].search_path_later_reachable_streak = 0;
                }

                trackers[i].previous_had_path = has_path_now;
                if (has_path_now)
                {
                    trackers[i].premature_cancel_reported = false;
                }

                // Repath failure counter delta
                int cur_repath_failures = navigation_system.agents[i].pathMovementFailuresCount;
                if (cur_repath_failures > trackers[i].previous_repath_failures)
                {
                    repath_failure_triggers += (cur_repath_failures - trackers[i].previous_repath_failures);
                }

                // Area 5: Obstacle-corner snagging check (current waypoint LOS blocked + low forward progress)
                if (navigation_system.navMesh.worldBounds.IsInside(pos) &&
                    navigation_system.agents[i].followingPath &&
                    !trackers[i].arrived &&
                    navigation_system.agents[i].currentWaypointIndex >= 0 &&
                    navigation_system.agents[i].currentWaypointIndex < (int)navigation_system.agents[i].waypoints.size())
                {
                    Float2 wp = navigation_system.agents[i].waypoints[navigation_system.agents[i].currentWaypointIndex];
                    Float2 to_wp = wp - pos;
                    float dist_to_wp = to_wp.length();
                    float forward_toward_wp = dist_to_wp > 1e-4f
                                                  ? vel.dot(Float2(to_wp.x / dist_to_wp, to_wp.y / dist_to_wp))
                                                  : expected_step_dist;

                    if (trackers[i].in_corner_stuck &&
                        ((cur_repath_failures < trackers[i].previous_repath_failures && trackers[i].previous_repath_failures >= 5) ||
                         (wp - trackers[i].corner_stuck_waypoint).length_squared() > 0.25f))
                    {
                        trackers[i].corner_stuck_repath_observed = true;
                    }

                    bool candidate_for_los = dist_to_wp > 1.0f &&
                                             (forward_toward_wp < 0.35f * expected_step_dist ||
                                              cur_repath_failures > 0 ||
                                              trackers[i].in_corner_stuck);
                    bool currently_snagged = false;
                    if (candidate_for_los)
                    {
                        Float2 dir_to_wp = Float2(to_wp.x / dist_to_wp, to_wp.y / dist_to_wp);
                        Float2 wp_pulled = wp - dir_to_wp * 0.05f;
                        bool los_blocked = !navigation_system.navMesh.CanPointsBeReachedInStraightLine(pos, wp_pulled);
                        if (los_blocked && (forward_toward_wp < 0.45f * expected_step_dist || cur_repath_failures > 0))
                        {
                            currently_snagged = true;
                        }
                    }

                    if (currently_snagged)
                    {
                        corner_stuck_agent_steps++;
                        if (!trackers[i].in_corner_stuck)
                        {
                            trackers[i].in_corner_stuck = true;
                            trackers[i].corner_stuck_start_step = step;
                            trackers[i].corner_stuck_waypoint = wp;
                            trackers[i].corner_stuck_repath_observed = false;
                        }
                        trackers[i].corner_stuck_streak++;
                    }
                    else if (trackers[i].in_corner_stuck)
                    {
                        close_corner_stuck_episode(
                            i,
                            navigation_system.agents[i],
                            pos,
                            wp,
                            cur_repath_failures,
                            step,
                            step_stride,
                            scene_name,
                            anomalies);
                    }
                }
                else if (trackers[i].in_corner_stuck)
                {
                    close_corner_stuck_episode(
                        i,
                        navigation_system.agents[i],
                        pos,
                        navigation_system.agents[i].destination,
                        cur_repath_failures,
                        step,
                        step_stride,
                        scene_name,
                        anomalies);
                }

                trackers[i].previous_repath_failures = cur_repath_failures;

                // Live path suboptimality & boundary-detour check when path updates
                int live_interval = config.live_path_check_step_interval > 0 ? config.live_path_check_step_interval : 1;
                int wp_count = navigation_system.agents[i].waypoints.size();
                int current_wp_idx = navigation_system.agents[i].currentWaypointIndex;
                if (navigation_system.agents[i].followingPath &&
                    wp_count > 0 &&
                    current_wp_idx >= 0 &&
                    current_wp_idx < wp_count)
                {
                    Float2 first_wp = navigation_system.agents[i].waypoints[0];
                    bool changed = !trackers[i].has_checked_path ||
                                   trackers[i].last_checked_waypoint_count != wp_count ||
                                   (trackers[i].last_checked_destination - navigation_system.agents[i].destination).length_squared() > 1e-4f ||
                                   (trackers[i].last_checked_first_waypoint - first_wp).length_squared() > 1e-4f;
                    if (changed)
                    {
                        trackers[i].has_checked_path = true;
                        trackers[i].last_checked_waypoint_count = wp_count;
                        trackers[i].last_checked_destination = navigation_system.agents[i].destination;
                        trackers[i].last_checked_first_waypoint = first_wp;

                        vector<Float2> remaining_waypoints;
                        for (int k = current_wp_idx; k < wp_count; k++)
                        {
                            remaining_waypoints.push_back(navigation_system.agents[i].waypoints[k]);
                        }

                        if ((step == 1 || (step % live_interval) == 0) &&
                            live_checks_this_step < 4 &&
                            live_paths_checked_this_scene < config.max_live_path_checks_per_scene)
                        {
                            live_checks_this_step++;
                            live_paths_checked_this_scene++;

                            pathfinding_analyzer.evaluate_query(
                                pos,
                                navigation_system.agents[i].destination,
                                true,
                                i,
                                true,
                                remaining_waypoints,
                                navigation_system.navMesh,
                                navigation_system.nav_mesh_build_count,
                                config,
                                scene_name,
                                step,
                                pathfinding_report,
                                anomalies);
                        }
                        else
                        {
                            if (DebugCorrectnessPathfinding::has_boundary_detour_waypoint(
                                    pos,
                                    navigation_system.agents[i].destination,
                                    remaining_waypoints,
                                    navigation_system.navMesh))
                            {
                                pathfinding_report.boundary_detour_waypoints_count++;
                                if (anomalies.size() < 2000)
                                {
                                    CorrectnessAnomaly anomaly;
                                    anomaly.category = "path_boundary_detour";
                                    anomaly.scene_name = scene_name;
                                    anomaly.step = step;
                                    anomaly.severity = 8.0f;
                                    anomaly.detail = "live agent=" + to_string(i) +
                                                     " start=(" + to_string(pos.x) + "," + to_string(pos.y) +
                                                     ") target=(" + to_string(navigation_system.agents[i].destination.x) + "," + to_string(navigation_system.agents[i].destination.y) + ")";
                                    anomalies.push_back(anomaly);
                                }
                            }
                        }
                    }
                }

                // Step-to-step direction reversal & angular jitter (only while actively trying to move)
                if (navigation_system.agents[i].followingPath && !trackers[i].arrived && trackers[i].has_previous)
                {
                    float min_vel = 0.15f * expected_step_dist;
                    float cur_len = vel.length();
                    float prev_len = trackers[i].previous_velocity.length();
                    if (cur_len > min_vel && prev_len > min_vel)
                    {
                        direction_motion_samples++;
                        float dot_v = vel.dot(trackers[i].previous_velocity);
                        if (dot_v < 0.0f)
                        {
                            direction_reversal_events++;
                        }
                        float cross_v = MathUtils::abs(vel.cross(trackers[i].previous_velocity));
                        float angle_deg = MathUtils::atan2(cross_v, dot_v) * rad_to_deg;
                        angular_jitter_sum += angle_deg;
                        add_reservoir_sample(angular_jitter_samples, angular_jitter_samples_seen, max_reservoir_samples, angle_deg);
                    }

                    if (navigation_system.agents[i].density > config.dense_crowd_density_threshold &&
                        expected_step_dist > 1e-6f)
                    {
                        Float2 desired_dir = navigation_system.agents[i].pathVelocity;
                        if (desired_dir.length_squared() > 1e-6f)
                        {
                            dense_crowd_samples++;
                            float forward_progress = vel.dot(desired_dir.normalized()) / expected_step_dist;
                            dense_crowd_progress_sum += forward_progress;
                        }
                    }

                    bool recorded_forward_motion = false;
                    if (step_agent_overlapped[i] == 0 &&
                        wp_count > 0 &&
                        current_wp_idx >= 0 &&
                        current_wp_idx < wp_count &&
                        expected_step_dist > 1e-6f)
                    {
                        Float2 to_wp = navigation_system.agents[i].waypoints[current_wp_idx] - pos;
                        float to_wp_len = to_wp.length();
                        if (to_wp_len > 0.25f)
                        {
                            Float2 path_dir = to_wp / to_wp_len;
                            float forward_speed = vel.dot(path_dir);
                            if (forward_speed > 0.35f * expected_step_dist)
                            {
                                float lateral_speed = vel.cross(path_dir);
                                if (trackers[i].has_previous_forward_motion &&
                                    trackers[i].previous_path_direction.dot(path_dir) > 0.95f)
                                {
                                    forward_motion_samples++;
                                    float lat_thresh = 0.15f * expected_step_dist;
                                    if (MathUtils::abs(lateral_speed) > lat_thresh &&
                                        MathUtils::abs(trackers[i].previous_lateral_speed) > lat_thresh &&
                                        (lateral_speed * trackers[i].previous_lateral_speed) < 0.0f)
                                    {
                                        lateral_wobble_events++;
                                        trackers[i].lateral_wobble_steps++;
                                        if (trackers[i].lateral_wobble_steps == 3 && anomalies.size() < 2000)
                                        {
                                            CorrectnessAnomaly anomaly;
                                            anomaly.category = "agent_lateral_wobble";
                                            anomaly.scene_name = scene_name;
                                            anomaly.step = step;
                                            anomaly.severity = MathUtils::abs(lateral_speed) / expected_step_dist;
                                            anomaly.detail = "agent=" + to_string(i) +
                                                             " lat=" + to_string(lateral_speed) +
                                                             " prev_lat=" + to_string(trackers[i].previous_lateral_speed) +
                                                             " pos=(" + to_string(pos.x) + "," + to_string(pos.y) + ")";
                                            anomalies.push_back(anomaly);
                                        }
                                    }
                                }
                                trackers[i].previous_path_direction = path_dir;
                                trackers[i].previous_lateral_speed = lateral_speed;
                                trackers[i].has_previous_forward_motion = true;
                                recorded_forward_motion = true;
                            }
                        }
                    }
                    if (!recorded_forward_motion)
                    {
                        trackers[i].has_previous_forward_motion = false;
                    }
                }
                else
                {
                    trackers[i].has_previous_forward_motion = false;
                }

                trackers[i].previous_position = pos;
                trackers[i].previous_velocity = vel;
                trackers[i].has_previous = true;
                trackers[i].steps_tracked++;

                // Sliding window shaking vs frozen check
                int head = trackers[i].window_head;
                trackers[i].window_positions[head] = pos;
                trackers[i].window_velocities[head] = vel;
                trackers[i].window_head = (head + 1) % window_cap;
                if (trackers[i].window_count < window_cap)
                {
                    trackers[i].window_count++;
                }

                if (navigation_system.agents[i].followingPath &&
                    !trackers[i].arrived &&
                    trackers[i].window_count >= window_cap &&
                    expected_step_dist > 1e-6f)
                {
                    window_active_samples++;
                    step_active_window_agents++;

                    int oldest = trackers[i].window_head;
                    Float2 prev_w_pos = trackers[i].window_positions[oldest];
                    Float2 newest_w_pos = trackers[i].window_positions[(trackers[i].window_head + window_cap - 1) % window_cap];
                    float net_disp = (newest_w_pos - prev_w_pos).length();

                    float path_len = 0.0f;
                    int reversals_in_window = 0;
                    int reversal_pairs_in_window = 0;
                    float min_vel = 0.15f * expected_step_dist;

                    for (int k = 1; k < window_cap; k++)
                    {
                        int idx_prev = (oldest + k - 1) % window_cap;
                        int idx_curr = (oldest + k) % window_cap;
                        path_len += (trackers[i].window_positions[idx_curr] - trackers[i].window_positions[idx_prev]).length();

                        Float2 va = trackers[i].window_velocities[idx_prev];
                        Float2 vb = trackers[i].window_velocities[idx_curr];
                        if (va.length() > min_vel && vb.length() > min_vel)
                        {
                            reversal_pairs_in_window++;
                            if (va.dot(vb) < 0.0f)
                            {
                                reversals_in_window++;
                            }
                        }
                    }

                    int stride = step_stride > 0 ? step_stride : 1;
                    float expected_window_disp = (float)(window_cap - 1) * expected_step_dist * (float)stride;
                    float disp_eff = path_len > 1e-4f ? MathUtils::clamp(net_disp / path_len, 0.0f, 1.0f) : 1.0f;
                    if (path_len > 0.1f * expected_window_disp)
                    {
                        disp_efficiency_sum += disp_eff;
                        add_reservoir_sample(disp_efficiency_samples, disp_efficiency_samples_seen, max_reservoir_samples, disp_eff);
                    }

                    float rev_frac = reversal_pairs_in_window > 0
                                         ? (float)reversals_in_window / (float)reversal_pairs_in_window
                                         : 0.0f;

                    bool is_shaking = (path_len > 0.25f * expected_window_disp) &&
                                      (disp_eff < 0.35f || rev_frac > 0.25f);
                    bool is_frozen = (!is_shaking) &&
                                     (net_disp < 0.10f * expected_window_disp) &&
                                     (path_len < 0.25f * expected_window_disp);

                    if (is_shaking)
                    {
                        shaking_agent_steps++;
                        step_shaking_agents++;
                        trackers[i].shaking_steps++;
                        if (trackers[i].shaking_steps == window_cap)
                        {
                            CorrectnessAnomaly anomaly;
                            anomaly.category = "agent_shaking";
                            anomaly.scene_name = scene_name;
                            anomaly.step = step;
                            anomaly.severity = (1.0f - disp_eff) + rev_frac;
                            anomaly.detail = "agent=" + to_string(i) +
                                             " disp_eff=" + to_string(disp_eff) +
                                             " rev_frac=" + to_string(rev_frac) +
                                             " density=" + to_string(navigation_system.agents[i].density) +
                                             " pos=(" + to_string(pos.x) + "," + to_string(pos.y) + ")";
                            anomalies.push_back(anomaly);
                        }
                    }
                    else if (is_frozen)
                    {
                        frozen_agent_steps++;
                        step_frozen_agents++;
                        trackers[i].frozen_steps++;
                        if (trackers[i].frozen_steps == 2 * window_cap)
                        {
                            CorrectnessAnomaly anomaly;
                            anomaly.category = "agent_frozen";
                            anomaly.scene_name = scene_name;
                            anomaly.step = step;
                            anomaly.severity = 1.0f - (net_disp / (expected_window_disp > 1e-5f ? expected_window_disp : 1.0f));
                            anomaly.detail = "agent=" + to_string(i) +
                                             " net_disp=" + to_string(net_disp) +
                                             " expected=" + to_string(expected_window_disp) +
                                             " density=" + to_string(navigation_system.agents[i].density) +
                                             " pos=(" + to_string(pos.x) + "," + to_string(pos.y) + ")";
                            anomalies.push_back(anomaly);
                        }
                    }
                }
            }
        }

        if (step_dynamic_agents > max_dynamic_agents)
        {
            max_dynamic_agents = step_dynamic_agents;
        }
        final_dynamic_agents = step_dynamic_agents;

        float step_arrival_frac = step_dynamic_agents > 0
                                      ? (float)step_arrived_agents / (float)step_dynamic_agents
                                      : 0.0f;
        if (steps_to_50_percent_arrived == -1 && step_dynamic_agents > 0 && step_arrival_frac >= 0.50f)
        {
            steps_to_50_percent_arrived = step;
        }
        if (steps_to_90_percent_arrived == -1 && step_dynamic_agents > 0 && step_arrival_frac >= 0.90f)
        {
            steps_to_90_percent_arrived = step;
        }

        out_snapshot.dynamic_agents = step_dynamic_agents;
        out_snapshot.overlap_agent_fraction = step_dynamic_agents > 0 ? (float)step_overlapped_agents / (float)step_dynamic_agents : 0.0f;
        out_snapshot.severe_overlap_agent_fraction = step_dynamic_agents > 0 ? (float)step_severe_overlapped_agents / (float)step_dynamic_agents : 0.0f;
        out_snapshot.mean_penetration_ratio = step_overlap_pairs > 0 ? (float)(step_penetration_sum / (double)step_overlap_pairs) : 0.0f;
        out_snapshot.mean_closing_speed_ratio = step_closing_events > 0 ? (float)(step_closing_speed_sum / (double)step_closing_events) : 0.0f;
        out_snapshot.shaking_fraction = step_active_window_agents > 0 ? (float)step_shaking_agents / (float)step_active_window_agents : 0.0f;
        out_snapshot.frozen_fraction = step_active_window_agents > 0 ? (float)step_frozen_agents / (float)step_active_window_agents : 0.0f;
        out_snapshot.arrival_fraction = step_arrival_frac;
        out_snapshot.unwalkable_agents = step_unwalkable_agents;
        last_sampled_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
    }

    void DebugCorrectnessAgents::finalize_report(
        NavigationSystem &navigation_system,
        const CorrectnessConfig &config,
        const string &scene_name,
        int final_step,
        int step_stride,
        vector<CorrectnessAnomaly> &anomalies,
        CorrectnessAgentsReport &report)
    {
        int trackers_count = trackers.size();
        int nav_agents_count = navigation_system.agents.size();
        for (int i = 0; i < trackers_count; i++)
        {
            if (trackers[i].in_corner_stuck && i < nav_agents_count)
            {
                close_corner_stuck_episode(
                    i,
                    navigation_system.agents[i],
                    navigation_system.agentPositions[i],
                    trackers[i].corner_stuck_waypoint,
                    navigation_system.agents[i].pathMovementFailuresCount,
                    final_step,
                    step_stride,
                    scene_name,
                    anomalies);
            }
        }

        report = CorrectnessAgentsReport();
        report.steps_observed = steps_observed;
        report.max_dynamic_agents = max_dynamic_agents;
        report.final_dynamic_agents = final_dynamic_agents;

        report.total_agent_step_samples = total_agent_step_samples;
        report.overlapping_pair_steps = overlapping_pair_steps;
        report.severe_overlap_pair_steps = severe_overlap_pair_steps;
        report.contact_onset_events = contact_onset_events;
        report.high_speed_impact_events = high_speed_impact_events;
        report.near_field_encounters = near_field_encounters;
        report.near_field_clean_passes = near_field_clean_passes;

        report.penetration_ratio_mean = overlapping_pair_steps > 0 ? (float)(penetration_sum / (double)overlapping_pair_steps) : 0.0f;
        report.penetration_ratio_p95 = DebugCorrectnessPathfinding::compute_percentile(penetration_samples, 0.95f);
        report.penetration_ratio_max = penetration_max;

        report.closing_speed_ratio_mean = contact_onset_events > 0 ? (float)(closing_speed_sum / (double)contact_onset_events) : 0.0f;
        report.closing_speed_ratio_p95 = DebugCorrectnessPathfinding::compute_percentile(closing_speed_samples, 0.95f);
        report.closing_speed_ratio_max = closing_speed_max;

        report.overlap_agent_step_fraction = total_agent_step_samples > 0
                                                 ? (float)overlapping_agent_steps / (float)total_agent_step_samples
                                                 : 0.0f;
        report.severe_overlap_agent_step_fraction = total_agent_step_samples > 0
                                                        ? (float)severe_overlapping_agent_steps / (float)total_agent_step_samples
                                                        : 0.0f;
        report.near_field_clean_pass_ratio = near_field_encounters > 0
                                                 ? (float)near_field_clean_passes / (float)near_field_encounters
                                                 : 1.0f;

        report.direction_reversal_rate = direction_motion_samples > 0
                                             ? (float)direction_reversal_events / (float)direction_motion_samples
                                             : 0.0f;
        report.forward_motion_samples = forward_motion_samples;
        report.lateral_wobble_events = lateral_wobble_events;
        report.lateral_wobble_rate = forward_motion_samples > 0
                                         ? (float)lateral_wobble_events / (float)forward_motion_samples
                                         : 0.0f;
        report.angular_jitter_deg_mean = direction_motion_samples > 0
                                             ? (float)(angular_jitter_sum / (double)direction_motion_samples)
                                             : 0.0f;
        report.angular_jitter_deg_p95 = DebugCorrectnessPathfinding::compute_percentile(angular_jitter_samples, 0.95f);

        report.displacement_efficiency_mean = disp_efficiency_samples_seen > 0
                                                  ? (float)(disp_efficiency_sum / (double)disp_efficiency_samples_seen)
                                                  : 1.0f;
        report.displacement_efficiency_p10 = disp_efficiency_samples.size() > 0
                                                 ? DebugCorrectnessPathfinding::compute_percentile(disp_efficiency_samples, 0.10f)
                                                 : 1.0f;

        report.shaking_agent_step_fraction = window_active_samples > 0
                                                 ? (float)shaking_agent_steps / (float)window_active_samples
                                                 : 0.0f;
        report.frozen_agent_step_fraction = window_active_samples > 0
                                                ? (float)frozen_agent_steps / (float)window_active_samples
                                                : 0.0f;
        report.dense_crowd_forward_progress_ratio = dense_crowd_samples > 0
                                                        ? (float)(dense_crowd_progress_sum / (double)dense_crowd_samples)
                                                        : 1.0f;

        int agents_count = navigation_system.agents.size();
        int types_count = navigation_system.agentTypes.size();
        int dynamic_count = 0;
        int arrived_count = 0;
        int settled_count = 0;
        for (int i = 0; i < agents_count; i++)
        {
            int type_i = navigation_system.agents[i].agentTypeIndex;
            bool is_static = (type_i >= 0 && type_i < types_count) ? navigation_system.agentTypes[type_i].isStatic : true;
            if (!is_static)
            {
                dynamic_count++;
                bool tracker_arrived = (i < (int)trackers.size() && trackers[i].arrived);
                float dist = (navigation_system.agents[i].destination - navigation_system.agentPositions[i]).length();
                if (tracker_arrived || dist <= config.arrival_distance_tolerance)
                {
                    arrived_count++;
                }
                if (!navigation_system.agents[i].followingPath &&
                    !navigation_system.agents[i].destinationUpdateNeeded &&
                    !navigation_system.agents[i].searchPathLater)
                {
                    settled_count++;
                }
            }
        }

        report.arrival_fraction = dynamic_count > 0 ? (float)arrived_count / (float)dynamic_count : 0.0f;
        report.settled_fraction = dynamic_count > 0 ? (float)settled_count / (float)dynamic_count : 0.0f;
        report.steps_to_50_percent_arrived = steps_to_50_percent_arrived;
        report.steps_to_90_percent_arrived = steps_to_90_percent_arrived;
        report.repath_failure_triggers = repath_failure_triggers;
        report.agents_in_unwalkable_triangle_steps = agents_in_unwalkable_triangle_steps;
        report.agents_in_unwalkable_on_spawn_steps = agents_in_unwalkable_on_spawn_steps;
        report.agents_in_unwalkable_after_nav_mesh_change_steps = agents_in_unwalkable_after_nav_mesh_change_steps;
        report.agents_in_unwalkable_wall_squeeze_steps = agents_in_unwalkable_wall_squeeze_steps;
        report.agents_outside_world_bounds_steps = agents_outside_world_bounds_steps;

        report.corner_stuck_agent_steps = corner_stuck_agent_steps;
        report.corner_stuck_agent_step_fraction = total_agent_step_samples > 0
                                                      ? (float)corner_stuck_agent_steps / (float)total_agent_step_samples
                                                      : 0.0f;
        report.corner_stuck_episodes = corner_stuck_episodes;
        report.corner_stuck_duration_mean_steps = corner_stuck_episodes > 0
                                                      ? (float)corner_stuck_duration_sum_steps / (float)corner_stuck_episodes
                                                      : 0.0f;
        report.corner_stuck_duration_max_steps = corner_stuck_duration_max_steps;
        report.corner_stuck_resolved_by_repath = corner_stuck_resolved_by_repath;

        report.premature_path_cancellation_events = premature_path_cancellation_events;
        report.search_path_later_reachable_steps = search_path_later_reachable_steps;
        report.search_path_later_stuck_episodes = search_path_later_stuck_episodes;
    }
}
