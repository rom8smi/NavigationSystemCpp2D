#include "pbd_crowd_solver.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    PbdCrowdSolver::PbdCrowdSolver()
    {
        pbd_iterations = 3;
        pbd_hard_stiffness = 0.92f;
        pbd_soft_stiffness = 0.20f;
        pbd_opposing_slip = 0.28f;
        pbd_last_delta_time = 0.0f;
    }

    void PbdCrowdSolver::ResolvePbdPair(
        CrowdSpatialGrid &spatial_grid,
        int i,
        int j,
        float dt_scale,
        float soft_stiffness_dt,
        float hard_min_stiffness_dt,
        float hard_max_stiffness_dt,
        vector<Agent> &agents)
    {
        bool is_static_i = spatial_grid.grid_agent_is_static[i] != 0;
        bool is_static_j = spatial_grid.grid_agent_is_static[j] != 0;
        if (is_static_i && is_static_j)
        {
            return;
        }

        float diff_x = pbd_pred_x[i] - pbd_pred_x[j];
        float diff_y = pbd_pred_y[i] - pbd_pred_y[j];
        float dist_sqr = diff_x * diff_x + diff_y * diff_y;
        float radii_sum = spatial_grid.grid_agent_radius[i] + spatial_grid.grid_agent_radius[j];
        bool soft_pair = (spatial_grid.grid_agent_is_soft[i] != 0) || (spatial_grid.grid_agent_is_soft[j] != 0);
        bool moving_i = !is_static_i && pbd_agent_is_moving[i] != 0;
        bool moving_j = !is_static_j && pbd_agent_is_moving[j] != 0;

        float collect_dist = 1.12f * radii_sum;
        if (dist_sqr < collect_dist * collect_dist)
        {
            unsigned char pair_flags = 0;
            if (is_static_i)
            {
                pair_flags |= 1;
            }
            if (is_static_j)
            {
                pair_flags |= 2;
            }
            if (soft_pair)
            {
                pair_flags |= 4;
            }
            if (moving_i && !is_static_j && !moving_j)
            {
                pair_flags |= 8;
            }
            else if (moving_j && !is_static_i && !moving_i)
            {
                pair_flags |= 16;
            }
            pbd_pair_a.push_back(i);
            pbd_pair_b.push_back(j);
            pbd_pair_radii_sum.push_back(radii_sum);
            pbd_pair_flags.push_back(pair_flags);
        }

        if (dist_sqr < radii_sum * radii_sum)
        {
            float nx = 0.0f;
            float ny = 0.0f;
            float dist = 0.0f;
            if (dist_sqr < 1e-8f)
            {
                nx = 1.0f;
                ny = 0.0f;
            }
            else
            {
                dist = MathUtils::sqrt(dist_sqr);
                float inv_dist = 1.0f / dist;
                nx = diff_x * inv_dist;
                ny = diff_y * inv_dist;
            }

            float pen = radii_sum - dist;
            float overlap_ratio = pen / radii_sum;
            float w_i = is_static_i ? 0.0f : 1.0f;
            float w_j = is_static_j ? 0.0f : 1.0f;
            if (moving_i && !is_static_j && !moving_j)
            {
                float yield_weight = MathUtils::interpolate_clamped(overlap_ratio, 0.08f, 0.18f, 0.60f, 1.00f);
                w_i = yield_weight;
                w_j = 2.00f - yield_weight;
            }
            else if (moving_j && !is_static_i && !moving_i)
            {
                float yield_weight = MathUtils::interpolate_clamped(overlap_ratio, 0.08f, 0.18f, 0.60f, 1.00f);
                w_i = 2.00f - yield_weight;
                w_j = yield_weight;
            }
            float w_sum = w_i + w_j;
            float share_i = w_i / w_sum;
            float share_j = w_j / w_sum;

            float stiffness = soft_pair
                ? soft_stiffness_dt
                : MathUtils::interpolate_clamped(overlap_ratio, 0.06f, 0.24f, hard_min_stiffness_dt, hard_max_stiffness_dt);
            float push = pen * stiffness;

            bool has_path_dot = false;
            float path_dot = 0.0f;
            if (moving_i && moving_j)
            {
                has_path_dot = true;
                path_dot = agents[i].pathVelocity.x * agents[j].pathVelocity.x +
                           agents[i].pathVelocity.y * agents[j].pathVelocity.y;
            }
            bool same_direction_moving = has_path_dot && path_dot >= 0.2f;

            if (!is_static_i)
            {
                float push_i = push * share_i;
                pbd_corr_x[i] += nx * push_i;
                pbd_corr_y[i] += ny * push_i;
                pbd_overlap_count[i]++;
                if (is_static_j || moving_j)
                {
                    float block_weight_i = 1.0f;
                    if (same_direction_moving && pbd_wall_contact[j] == 0)
                    {
                        block_weight_i = 0.30f;
                    }
                    pbd_block_accum_x[i] += nx * (push_i * block_weight_i);
                    pbd_block_accum_y[i] += ny * (push_i * block_weight_i);
                }
                else if (moving_i && overlap_ratio > 0.12f)
                {
                    float idle_block_weight = MathUtils::interpolate_clamped(overlap_ratio, 0.12f, 0.22f, 0.0f, 1.0f);
                    pbd_block_accum_x[i] += nx * (push_i * idle_block_weight);
                    pbd_block_accum_y[i] += ny * (push_i * idle_block_weight);
                }
            }
            if (!is_static_j)
            {
                float push_j = push * share_j;
                pbd_corr_x[j] -= nx * push_j;
                pbd_corr_y[j] -= ny * push_j;
                pbd_overlap_count[j]++;
                if (is_static_i || moving_i)
                {
                    float block_weight_j = 1.0f;
                    if (same_direction_moving && pbd_wall_contact[i] == 0)
                    {
                        block_weight_j = 0.30f;
                    }
                    pbd_block_accum_x[j] -= nx * (push_j * block_weight_j);
                    pbd_block_accum_y[j] -= ny * (push_j * block_weight_j);
                }
                else if (moving_j && overlap_ratio > 0.12f)
                {
                    float idle_block_weight = MathUtils::interpolate_clamped(overlap_ratio, 0.12f, 0.22f, 0.0f, 1.0f);
                    pbd_block_accum_x[j] -= nx * (push_j * idle_block_weight);
                    pbd_block_accum_y[j] -= ny * (push_j * idle_block_weight);
                }
            }

            if (!soft_pair && !is_static_i && !is_static_j)
            {
                float slip_dt_ratio = dt_scale;
                if (moving_i && moving_j)
                {
                    Float2 path_dir_i = agents[i].pathVelocity;
                    if (path_dot < -0.2f)
                    {
                        Float2 right_i = Float2(path_dir_i.y, -path_dir_i.x);
                        float lateral = diff_x * right_i.x + diff_y * right_i.y;
                        float side_sign = 0.0f;
                        if (lateral > 0.05f * radii_sum)
                        {
                            side_sign = 1.0f;
                        }
                        else if (lateral < -0.05f * radii_sum)
                        {
                            side_sign = -1.0f;
                        }
                        else
                        {
                            side_sign = (((i + j) & 1) == 0) ? 1.0f : -1.0f;
                        }
                        float slip = pen * pbd_opposing_slip * slip_dt_ratio * side_sign;
                        pbd_corr_x[i] += right_i.x * (slip * share_i);
                        pbd_corr_y[i] += right_i.y * (slip * share_i);
                        pbd_corr_x[j] -= right_i.x * (slip * share_j);
                        pbd_corr_y[j] -= right_i.y * (slip * share_j);
                    }
                    else if (path_dot >= 0.2f)
                    {
                        float vel_i_sqr = spatial_grid.grid_agent_vel_x[i] * spatial_grid.grid_agent_vel_x[i] +
                                          spatial_grid.grid_agent_vel_y[i] * spatial_grid.grid_agent_vel_y[i];
                        float vel_j_sqr = spatial_grid.grid_agent_vel_x[j] * spatial_grid.grid_agent_vel_x[j] +
                                          spatial_grid.grid_agent_vel_y[j] * spatial_grid.grid_agent_vel_y[j];
                        bool stalled_i = vel_i_sqr < 0.09f * agents[i].speed * agents[i].speed;
                        bool stalled_j = vel_j_sqr < 0.09f * agents[j].speed * agents[j].speed;
                        if (stalled_i || stalled_j)
                        {
                            Float2 right_i = Float2(path_dir_i.y, -path_dir_i.x);
                            float lateral = diff_x * right_i.x + diff_y * right_i.y;
                            float side_sign = 0.0f;
                            if (lateral > 0.05f * radii_sum)
                            {
                                side_sign = 1.0f;
                            }
                            else if (lateral < -0.05f * radii_sum)
                            {
                                side_sign = -1.0f;
                            }
                            else
                            {
                                side_sign = (((i + j) & 1) == 0) ? 1.0f : -1.0f;
                            }
                            float slip = pen * (pbd_opposing_slip * 0.85f) * slip_dt_ratio * side_sign;
                            pbd_corr_x[i] += right_i.x * (slip * share_i);
                            pbd_corr_y[i] += right_i.y * (slip * share_i);
                            pbd_corr_x[j] -= right_i.x * (slip * share_j);
                            pbd_corr_y[j] -= right_i.y * (slip * share_j);
                        }
                    }
                }
                else if (moving_i != moving_j)
                {
                    int m = moving_i ? i : j;
                    int idle = moving_i ? j : i;
                    float diff_m_x = moving_i ? diff_x : -diff_x;
                    float diff_m_y = moving_i ? diff_y : -diff_y;
                    float share_m = moving_i ? share_i : share_j;
                    float share_idle = moving_i ? share_j : share_i;

                    int m_waypoints_count = agents[m].waypoints.size();
                    int idle_waypoints_count = agents[idle].waypoints.size();
                    if (!agents[m].destinationUpdateNeeded &&
                        m_waypoints_count > 0 &&
                        agents[m].currentWaypointIndex + 1 >= m_waypoints_count &&
                        idle_waypoints_count > 0 &&
                        !agents[idle].destinationUpdateNeeded &&
                        !agents[idle].searchPathLater &&
                        (agents[m].destination - agents[idle].destination).length_squared() <= 0.0625f)
                    {
                        float forward_dot = -(diff_m_x * agents[m].pathVelocity.x + diff_m_y * agents[m].pathVelocity.y);
                        if (forward_dot > 0.35f * dist)
                        {
                            pbd_blocked_by_arrived[m] = 1;
                        }
                    }

                    Float2 right_m = Float2(agents[m].pathVelocity.y, -agents[m].pathVelocity.x);
                    float lateral = diff_m_x * right_m.x + diff_m_y * right_m.y;
                    float side_sign = 0.0f;
                    if (lateral > 0.05f * radii_sum)
                    {
                        side_sign = 1.0f;
                    }
                    else if (lateral < -0.05f * radii_sum)
                    {
                        side_sign = -1.0f;
                    }
                    else
                    {
                        side_sign = (((i + j) & 1) == 0) ? 1.0f : -1.0f;
                    }
                    float slip = pen * (pbd_opposing_slip * 0.90f) * slip_dt_ratio * side_sign;
                    pbd_corr_x[m] += right_m.x * (slip * share_m);
                    pbd_corr_y[m] += right_m.y * (slip * share_m);
                    pbd_corr_x[idle] -= right_m.x * (slip * share_idle);
                    pbd_corr_y[idle] -= right_m.y * (slip * share_idle);
                }
            }
        }
    }

    void PbdCrowdSolver::CalculateVelocities(
        CrowdSpatialGrid &spatial_grid,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime,
        bool use_spatial_grid,
        bool force_walkable_check)
    {
        int substeps = 1;
        if (deltaTime > 0.022f)
        {
            float exact_substeps = deltaTime * 60.0f;
            substeps = MathUtils::floor(exact_substeps);
            if (exact_substeps > (float)substeps + 0.05f)
            {
                substeps++;
            }
            substeps = MathUtils::clamp(substeps, 2, 4);
        }

        float sub_delta_time = deltaTime / (float)substeps;
        for (int step = 0; step < substeps; step++)
        {
            bool step_force_walkable_check = (step == 0 && force_walkable_check);
            CalculateVelocitiesStep(
                spatial_grid,
                agents,
                agentPositions,
                agentTypes,
                navMesh,
                sub_delta_time,
                use_spatial_grid,
                step_force_walkable_check);
        }
    }

    void PbdCrowdSolver::CalculateVelocitiesStep(
        CrowdSpatialGrid &spatial_grid,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime,
        bool use_spatial_grid,
        bool force_walkable_check)
    {
        int agents_count = agents.size();
        float inverse_delta_time = deltaTime > 1e-6f ? (1.0f / deltaTime) : 0.0f;
        float prev_inverse_delta_time = pbd_last_delta_time > 1e-6f ? (1.0f / pbd_last_delta_time) : inverse_delta_time;
        spatial_grid.PopulateAgentGridCache(agents, agentTypes, prev_inverse_delta_time);
        float prev_dt_ratio = pbd_last_delta_time > 1e-6f ? MathUtils::clamp(deltaTime / pbd_last_delta_time, 0.25f, 4.0f) : 1.0f;

        float dt_scale = MathUtils::clamp(deltaTime * 60.0f, 0.20f, 1.40f);
        float soft_stiffness_dt = MathUtils::clamp(pbd_soft_stiffness * dt_scale, 0.04f, 0.90f);
        float hard_min_stiffness_dt = MathUtils::clamp(0.24f * dt_scale, 0.05f, 0.85f);
        float hard_max_stiffness_dt = MathUtils::clamp(pbd_hard_stiffness * dt_scale, 0.18f, 0.95f);
        float intent_smooth_dt = MathUtils::pow(0.45f, dt_scale);
        float idle_coast_dt = MathUtils::pow(0.65f, dt_scale);
        float vel_feedback_dt = MathUtils::pow(0.50f, dt_scale);
        float density_decay_dt = MathUtils::pow(0.90f, dt_scale);

        pbd_pred_x.resize(agents_count);
        pbd_pred_y.resize(agents_count);
        pbd_corr_x.resize(agents_count);
        pbd_corr_y.resize(agents_count);
        pbd_overlap_count.resize(agents_count);
        pbd_last_overlap_count.resize(agents_count);
        pbd_block_accum_x.resize(agents_count);
        pbd_block_accum_y.resize(agents_count);

        int prev_block_count = pbd_block_strength.size();
        pbd_block_nx.resize(agents_count);
        pbd_block_ny.resize(agents_count);
        pbd_block_strength.resize(agents_count);
        for (int b = prev_block_count; b < agents_count; b++)
        {
            pbd_block_nx[b] = 0.0f;
            pbd_block_ny[b] = 0.0f;
            pbd_block_strength[b] = 0.0f;
        }

        pbd_blocked_by_arrived.resize(agents_count);
        for (int i = 0; i < agents_count; i++)
        {
            pbd_blocked_by_arrived[i] = 0;
        }

        pbd_max_corr.resize(agents_count);
        pbd_agent_is_moving.resize(agents_count);
        pbd_wall_contact.resize(agents_count);

        int prev_arrive_count = pbd_crowd_arrive_time.size();
        pbd_crowd_arrive_time.resize(agents_count);
        for (int a = prev_arrive_count; a < agents_count; a++)
        {
            pbd_crowd_arrive_time[a] = 0.0f;
        }

        for (int i = 0; i < agents_count; i++)
        {
            if (spatial_grid.grid_agent_is_static[i] != 0)
            {
                pbd_agent_is_moving[i] = 0;
                pbd_wall_contact[i] = 0;
                pbd_max_corr[i] = 0.0f;
                pbd_pred_x[i] = agentPositions[i].x;
                pbd_pred_y[i] = agentPositions[i].y;
                pbd_last_overlap_count[i] = 0;
            }
            else
            {
                bool is_moving = agents[i].followingPath;
                pbd_agent_is_moving[i] = is_moving ? 1 : 0;
                pbd_wall_contact[i] = agents[i].wall_contact_steps > 0 ? 1 : 0;
                float radius = spatial_grid.grid_agent_radius[i];
                float agent_speed = agents[i].speed;
                float speed_delta_time = agent_speed * deltaTime;
                pbd_max_corr[i] = MathUtils::min(
                    0.25f * radius,
                    MathUtils::max(speed_delta_time * 1.45f, 1e-4f));

                if (!is_moving)
                {
                    agents[i].localAvoidanceVelocity = Float2(0.0f, 0.0f);
                    Float2 predicted_step = (agents[i].finalVelocity * prev_dt_ratio) * idle_coast_dt;
                    if (predicted_step.length_squared() < 1e-8f)
                    {
                        predicted_step = Float2(0.0f, 0.0f);
                    }
                    if (predicted_step.length_squared() > speed_delta_time * speed_delta_time && speed_delta_time > 0.0f)
                    {
                        predicted_step = predicted_step.normalized() * speed_delta_time;
                    }
                    pbd_pred_x[i] = agentPositions[i].x + predicted_step.x;
                    pbd_pred_y[i] = agentPositions[i].y + predicted_step.y;
                    pbd_last_overlap_count[i] = 0;
                }
                else
                {
                    Float2 agent_position = agentPositions[i];
                    Float2 path_dir = agents[i].pathVelocity;
                    Float2 right_dir = Float2(path_dir.y, -path_dir.x);
                    Float2 to_destination = agents[i].destination - agent_position;
                    float dist_to_dest_sqr = to_destination.length_squared();
                    float destination_min_sqr = 4.0f * radius * radius;
                    bool can_predict_avoidance =
                        agents[i].powerFactorSum == 0.0f &&
                        agents[i].density < 0.15f &&
                        agents[i].wall_contact_steps == 0 &&
                        agent_speed > 0.001f &&
                        path_dir.length_squared() > 0.5f &&
                        dist_to_dest_sqr > destination_min_sqr;

                    Float2 avoidance_velocity = Float2(0.0f, 0.0f);

                    if (can_predict_avoidance)
                    {
                        bool has_overlap = false;
                        float predictive_lateral_steer = 0.0f;
                        float my_vx = path_dir.x * agent_speed;
                        float my_vy = path_dir.y * agent_speed;
                        float density_factor = MathUtils::clamp01(1.0f - (agents[i].density / 0.15f));
                        float destination_factor = 1.0f;
                        float destination_full_sqr = 25.0f * radius * radius;
                        if (dist_to_dest_sqr < destination_full_sqr)
                        {
                            float dist_to_dest = MathUtils::sqrt(dist_to_dest_sqr);
                            destination_factor = MathUtils::clamp01((dist_to_dest - 2.0f * radius) / (3.0f * radius));
                        }
                        float agent_predict_scale = density_factor * destination_factor;
                        float agent_speed_sqr = agent_speed * agent_speed;
                        float min_closing_sqr = 0.04f * agent_speed_sqr;
                        float min_other_approach_sqr = 0.01f * agent_speed_sqr;

                        if (use_spatial_grid)
                        {
                            int cell_x = spatial_grid.grid_agent_cell_x[i];
                            int cell_y = spatial_grid.grid_agent_cell_y[i];

                            for (int dx = -1; dx <= 1; dx++)
                            {
                                int target_cell_x = cell_x + dx;
                                for (int dy = -1; dy <= 1; dy++)
                                {
                                    int target_cell_y = cell_y + dy;
                                    int bucket = CrowdSpatialGrid::HashGridCell(target_cell_x, target_cell_y, spatial_grid.grid_bucket_mask);
                                    int neighbour = spatial_grid.grid_cell_heads[bucket];
                                    int chain_steps = 0;

                                    while (neighbour != -1)
                                    {
                                        if (chain_steps >= agents_count || neighbour < 0 || neighbour >= agents_count)
                                        {
                                            Debug::log("PbdCrowdSolver predictive spatial grid chain limit reached");
                                            break;
                                        }
                                        chain_steps++;
                                        if (neighbour != i &&
                                            spatial_grid.grid_agent_cell_x[neighbour] == target_cell_x &&
                                            spatial_grid.grid_agent_cell_y[neighbour] == target_cell_y)
                                        {
                                            Float2 relative = agent_position - agentPositions[neighbour];
                                            float distance_square = relative.length_squared();
                                            float radii_sum = radius + spatial_grid.grid_agent_radius[neighbour];
                                            float radii_sum_square = radii_sum * radii_sum;

                                            if (distance_square < radii_sum_square)
                                            {
                                                has_overlap = true;
                                            }
                                            else if (!has_overlap &&
                                                     distance_square < 12.25f * radii_sum_square &&
                                                     spatial_grid.grid_agent_is_soft[neighbour] == 0)
                                            {
                                                float other_vx = spatial_grid.grid_agent_vel_x[neighbour];
                                                float other_vy = spatial_grid.grid_agent_vel_y[neighbour];
                                                float other_speed_sqr = other_vx * other_vx + other_vy * other_vy;
                                                if (other_speed_sqr > 1e-8f)
                                                {
                                                    float velocity_alignment = my_vx * other_vx + my_vy * other_vy;
                                                    if (velocity_alignment <= 0.0f ||
                                                        (velocity_alignment * velocity_alignment < 0.01f * agent_speed_sqr * other_speed_sqr))
                                                    {
                                                        float other_approach_dot = other_vx * relative.x + other_vy * relative.y;
                                                        if (other_approach_dot > 0.0f &&
                                                            other_approach_dot * other_approach_dot > min_other_approach_sqr * distance_square)
                                                        {
                                                            float forward_dot = -(relative.x * path_dir.x + relative.y * path_dir.y);
                                                            if (forward_dot > 0.0f && forward_dot * forward_dot > 0.01f * distance_square)
                                                            {
                                                                float rel_vx = my_vx - other_vx;
                                                                float rel_vy = my_vy - other_vy;
                                                                float rel_dot_to_neighbour = -(rel_vx * relative.x + rel_vy * relative.y);
                                                                if (rel_dot_to_neighbour > 0.0f &&
                                                                    rel_dot_to_neighbour * rel_dot_to_neighbour > min_closing_sqr * distance_square)
                                                                {
                                                                    CrowdSpatialGrid::AccumulatePredictiveAvoidanceFromCpa(
                                                                        relative,
                                                                        distance_square,
                                                                        radii_sum,
                                                                        right_dir,
                                                                        agent_speed,
                                                                        velocity_alignment,
                                                                        other_speed_sqr,
                                                                        other_approach_dot,
                                                                        forward_dot,
                                                                        rel_vx,
                                                                        rel_vy,
                                                                        rel_dot_to_neighbour,
                                                                        predictive_lateral_steer);
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                            }
                                        }

                                        neighbour = spatial_grid.grid_agent_next[neighbour];
                                    }
                                }
                            }
                        }
                        else
                        {
                            for (int j = 0; j < agents_count; j++)
                            {
                                if (j != i)
                                {
                                    Float2 relative = agent_position - agentPositions[j];
                                    float distance_square = relative.length_squared();
                                    float radii_sum = radius + spatial_grid.grid_agent_radius[j];
                                    float radii_sum_square = radii_sum * radii_sum;

                                    if (distance_square < radii_sum_square)
                                    {
                                        has_overlap = true;
                                    }
                                    else if (!has_overlap &&
                                             distance_square < 12.25f * radii_sum_square &&
                                             spatial_grid.grid_agent_is_soft[j] == 0)
                                    {
                                        float other_vx = spatial_grid.grid_agent_vel_x[j];
                                        float other_vy = spatial_grid.grid_agent_vel_y[j];
                                        float other_speed_sqr = other_vx * other_vx + other_vy * other_vy;
                                        if (other_speed_sqr > 1e-8f)
                                        {
                                            float velocity_alignment = my_vx * other_vx + my_vy * other_vy;
                                            if (velocity_alignment <= 0.0f ||
                                                (velocity_alignment * velocity_alignment < 0.01f * agent_speed_sqr * other_speed_sqr))
                                            {
                                                float other_approach_dot = other_vx * relative.x + other_vy * relative.y;
                                                if (other_approach_dot > 0.0f &&
                                                    other_approach_dot * other_approach_dot > min_other_approach_sqr * distance_square)
                                                {
                                                    float forward_dot = -(relative.x * path_dir.x + relative.y * path_dir.y);
                                                    if (forward_dot > 0.0f && forward_dot * forward_dot > 0.01f * distance_square)
                                                    {
                                                        float rel_vx = my_vx - other_vx;
                                                        float rel_vy = my_vy - other_vy;
                                                        float rel_dot_to_neighbour = -(rel_vx * relative.x + rel_vy * relative.y);
                                                        if (rel_dot_to_neighbour > 0.0f &&
                                                            rel_dot_to_neighbour * rel_dot_to_neighbour > min_closing_sqr * distance_square)
                                                        {
                                                            CrowdSpatialGrid::AccumulatePredictiveAvoidanceFromCpa(
                                                                relative,
                                                                distance_square,
                                                                radii_sum,
                                                                right_dir,
                                                                agent_speed,
                                                                velocity_alignment,
                                                                other_speed_sqr,
                                                                other_approach_dot,
                                                                forward_dot,
                                                                rel_vx,
                                                                rel_vy,
                                                                rel_dot_to_neighbour,
                                                                predictive_lateral_steer);
                                                        }
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        if (!has_overlap && predictive_lateral_steer != 0.0f)
                        {
                            float clamped_steer = MathUtils::clamp(predictive_lateral_steer * agent_predict_scale, -1.0f, 1.0f);
                            avoidance_velocity = right_dir * clamped_steer;
                        }
                    }

                    agents[i].localAvoidanceVelocity = avoidance_velocity;

                    Float2 steer_dir = path_dir + avoidance_velocity;
                    Float2 target_step = Float2(0.0f, 0.0f);
                    if (steer_dir.length_squared() > 1e-8f)
                    {
                        target_step = steer_dir.normalized() * speed_delta_time;
                    }

                    if (agents[i].powerFactorSum > 0.0f &&
                        pbd_block_strength[i] > 0.0f &&
                        target_step.length_squared() > 1e-12f)
                    {
                        float bnx = pbd_block_nx[i];
                        float bny = pbd_block_ny[i];
                        float inward = -(target_step.x * bnx + target_step.y * bny);
                        if (inward > 0.0f)
                        {
                            float block_damp = MathUtils::clamp(pbd_block_strength[i] * 0.35f, 0.0f, 0.35f);
                            target_step.x += bnx * (inward * block_damp);
                            target_step.y += bny * (inward * block_damp);
                        }
                    }

                    Float2 prev_step = agents[i].finalVelocity * prev_dt_ratio;
                    Float2 predicted_step = Float2(0.0f, 0.0f);
                    if (target_step.length_squared() > 1e-12f)
                    {
                        float prev_len_sqr = prev_step.length_squared();
                        float speed_ratio = 0.0f;
                        if (prev_len_sqr > 1e-12f && speed_delta_time > 1e-6f)
                        {
                            speed_ratio = MathUtils::clamp01(MathUtils::sqrt(prev_len_sqr) / speed_delta_time);
                        }
                        predicted_step = prev_step * intent_smooth_dt + target_step * (1.0f - speed_ratio * intent_smooth_dt);
                    }
                    else
                    {
                        predicted_step = prev_step * idle_coast_dt;
                        if (predicted_step.length_squared() < 1e-8f)
                        {
                            predicted_step = Float2(0.0f, 0.0f);
                        }
                    }
                    if (predicted_step.length_squared() > speed_delta_time * speed_delta_time && speed_delta_time > 0.0f)
                    {
                        predicted_step = predicted_step.normalized() * speed_delta_time;
                    }

                    pbd_pred_x[i] = agent_position.x + predicted_step.x;
                    pbd_pred_y[i] = agent_position.y + predicted_step.y;
                    pbd_last_overlap_count[i] = 0;
                }
            }
        }

        pbd_pair_a.clear();
        pbd_pair_b.clear();
        pbd_pair_radii_sum.clear();
        pbd_pair_flags.clear();

        if (pbd_iterations > 0)
        {
            for (int i = 0; i < agents_count; i++)
            {
                pbd_corr_x[i] = 0.0f;
                pbd_corr_y[i] = 0.0f;
                pbd_overlap_count[i] = 0;
                pbd_block_accum_x[i] = 0.0f;
                pbd_block_accum_y[i] = 0.0f;
            }

            if (use_spatial_grid)
            {
                const int forward_dx[4] = { 1, -1, 0, 1 };
                const int forward_dy[4] = { 0, 1, 1, 1 };
                for (int i = 0; i < agents_count; i++)
                {
                    int cell_x = spatial_grid.grid_agent_cell_x[i];
                    int cell_y = spatial_grid.grid_agent_cell_y[i];

                    int self_bucket = CrowdSpatialGrid::HashGridCell(cell_x, cell_y, spatial_grid.grid_bucket_mask);
                    int self_neighbour = spatial_grid.grid_cell_heads[self_bucket];
                    int self_chain_steps = 0;
                    while (self_neighbour != -1)
                    {
                        if (self_chain_steps >= agents_count || self_neighbour < 0 || self_neighbour >= agents_count)
                        {
                            Debug::log("PbdCrowdSolver self spatial grid chain limit reached");
                            break;
                        }
                        self_chain_steps++;
                        if (self_neighbour > i &&
                            spatial_grid.grid_agent_cell_x[self_neighbour] == cell_x &&
                            spatial_grid.grid_agent_cell_y[self_neighbour] == cell_y)
                        {
                            ResolvePbdPair(
                                spatial_grid,
                                i,
                                self_neighbour,
                                dt_scale,
                                soft_stiffness_dt,
                                hard_min_stiffness_dt,
                                hard_max_stiffness_dt,
                                agents);
                        }
                        self_neighbour = spatial_grid.grid_agent_next[self_neighbour];
                    }

                    for (int dir = 0; dir < 4; dir++)
                    {
                        int target_cell_x = cell_x + forward_dx[dir];
                        int target_cell_y = cell_y + forward_dy[dir];
                        int bucket = CrowdSpatialGrid::HashGridCell(target_cell_x, target_cell_y, spatial_grid.grid_bucket_mask);
                        int neighbour = spatial_grid.grid_cell_heads[bucket];
                        int chain_steps = 0;

                        while (neighbour != -1)
                        {
                            if (chain_steps >= agents_count || neighbour < 0 || neighbour >= agents_count)
                            {
                                Debug::log("PbdCrowdSolver neighbour spatial grid chain limit reached");
                                break;
                            }
                            chain_steps++;
                            if (spatial_grid.grid_agent_cell_x[neighbour] == target_cell_x &&
                                spatial_grid.grid_agent_cell_y[neighbour] == target_cell_y)
                            {
                                ResolvePbdPair(
                                    spatial_grid,
                                    i,
                                    neighbour,
                                    dt_scale,
                                    soft_stiffness_dt,
                                    hard_min_stiffness_dt,
                                    hard_max_stiffness_dt,
                                    agents);
                            }

                            neighbour = spatial_grid.grid_agent_next[neighbour];
                        }
                    }
                }
            }
            else
            {
                for (int i = 0; i < agents_count; i++)
                {
                    for (int j = i + 1; j < agents_count; j++)
                    {
                        ResolvePbdPair(
                            spatial_grid,
                            i,
                            j,
                            dt_scale,
                            soft_stiffness_dt,
                            hard_min_stiffness_dt,
                            hard_max_stiffness_dt,
                            agents);
                    }
                }
            }

            for (int i = 0; i < agents_count; i++)
            {
                if (spatial_grid.grid_agent_is_static[i] == 0)
                {
                    float sep_sqr = pbd_block_accum_x[i] * pbd_block_accum_x[i] +
                                    pbd_block_accum_y[i] * pbd_block_accum_y[i];
                    if (sep_sqr > 1e-12f)
                    {
                        float sep_len = MathUtils::sqrt(sep_sqr);
                        pbd_block_nx[i] = pbd_block_accum_x[i] / sep_len;
                        pbd_block_ny[i] = pbd_block_accum_y[i] / sep_len;
                        float block_ref = 0.15f * spatial_grid.grid_agent_radius[i] * dt_scale;
                        pbd_block_strength[i] = block_ref > 1e-6f ? MathUtils::clamp01(sep_len / block_ref) : 0.0f;
                    }
                    else
                    {
                        pbd_block_strength[i] = 0.0f;
                    }

                    int overlap_count = pbd_overlap_count[i];
                    if (overlap_count > 0)
                    {
                        float divisor = 1.0f + 0.30f * (float)(overlap_count - 1);
                        float cx = pbd_corr_x[i] / divisor;
                        float cy = pbd_corr_y[i] / divisor;
                        float max_corr = pbd_max_corr[i];
                        float corr_sqr = cx * cx + cy * cy;
                        if (corr_sqr > max_corr * max_corr && corr_sqr > 1e-12f)
                        {
                            float scale = max_corr / MathUtils::sqrt(corr_sqr);
                            cx *= scale;
                            cy *= scale;
                        }
                        pbd_pred_x[i] += cx;
                        pbd_pred_y[i] += cy;
                        pbd_last_overlap_count[i] = MathUtils::max(pbd_last_overlap_count[i], overlap_count);

                        if (pbd_iterations > 1 && pbd_wall_contact[i] != 0)
                        {
                            Float2 wall_pos = Float2(pbd_pred_x[i], pbd_pred_y[i]);
                            GetNearestWalkablePositionResult wall_res = navMesh.TryMoveToWalkableArea(wall_pos);
                            if (wall_res.wasMoved)
                            {
                                pbd_pred_x[i] = wall_res.position.x;
                                pbd_pred_y[i] = wall_res.position.y;
                            }
                        }
                    }
                }
            }

            int pairs_count = pbd_pair_a.size();
            if (pairs_count > 0)
            {
                for (int iter = 1; iter < pbd_iterations; iter++)
                {
                    for (int i = 0; i < agents_count; i++)
                    {
                        pbd_corr_x[i] = 0.0f;
                        pbd_corr_y[i] = 0.0f;
                        pbd_overlap_count[i] = 0;
                    }

                    for (int p = 0; p < pairs_count; p++)
                    {
                        int i = pbd_pair_a[p];
                        int j = pbd_pair_b[p];
                        float diff_x = pbd_pred_x[i] - pbd_pred_x[j];
                        float diff_y = pbd_pred_y[i] - pbd_pred_y[j];
                        float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                        float radii_sum = pbd_pair_radii_sum[p];

                        if (dist_sqr < radii_sum * radii_sum)
                        {
                            float nx = 0.0f;
                            float ny = 0.0f;
                            float dist = 0.0f;
                            if (dist_sqr < 1e-8f)
                            {
                                nx = 1.0f;
                                ny = 0.0f;
                            }
                            else
                            {
                                dist = MathUtils::sqrt(dist_sqr);
                                float inv_dist = 1.0f / dist;
                                nx = diff_x * inv_dist;
                                ny = diff_y * inv_dist;
                            }

                            float pen = radii_sum - dist;
                            float overlap_ratio = pen / radii_sum;
                            unsigned char pair_flags = pbd_pair_flags[p];
                            bool is_static_i = (pair_flags & 1) != 0;
                            bool is_static_j = (pair_flags & 2) != 0;
                            bool soft_pair = (pair_flags & 4) != 0;

                            float w_i = is_static_i ? 0.0f : 1.0f;
                            float w_j = is_static_j ? 0.0f : 1.0f;
                            if ((pair_flags & 8) != 0)
                            {
                                float yield_weight = MathUtils::interpolate_clamped(overlap_ratio, 0.08f, 0.18f, 0.60f, 1.00f);
                                w_i = yield_weight;
                                w_j = 2.00f - yield_weight;
                            }
                            else if ((pair_flags & 16) != 0)
                            {
                                float yield_weight = MathUtils::interpolate_clamped(overlap_ratio, 0.08f, 0.18f, 0.60f, 1.00f);
                                w_i = 2.00f - yield_weight;
                                w_j = yield_weight;
                            }
                            float w_sum = w_i + w_j;
                            float share_i = w_i / w_sum;
                            float share_j = w_j / w_sum;

                            float stiffness = soft_pair
                                ? soft_stiffness_dt
                                : MathUtils::interpolate_clamped(overlap_ratio, 0.06f, 0.24f, hard_min_stiffness_dt, hard_max_stiffness_dt);
                            float push = pen * stiffness;

                            if (!is_static_i)
                            {
                                float push_i = push * share_i;
                                pbd_corr_x[i] += nx * push_i;
                                pbd_corr_y[i] += ny * push_i;
                                pbd_overlap_count[i]++;
                            }
                            if (!is_static_j)
                            {
                                float push_j = push * share_j;
                                pbd_corr_x[j] -= nx * push_j;
                                pbd_corr_y[j] -= ny * push_j;
                                pbd_overlap_count[j]++;
                            }
                        }
                    }

                    bool check_wall_clamp = iter + 1 < pbd_iterations;
                    for (int i = 0; i < agents_count; i++)
                    {
                        int overlap_count = pbd_overlap_count[i];
                        if (overlap_count > 0)
                        {
                            float divisor = 1.0f + 0.30f * (float)(overlap_count - 1);
                            float cx = pbd_corr_x[i] / divisor;
                            float cy = pbd_corr_y[i] / divisor;
                            float max_corr = pbd_max_corr[i];
                            float corr_sqr = cx * cx + cy * cy;
                            if (corr_sqr > max_corr * max_corr && corr_sqr > 1e-12f)
                            {
                                float scale = max_corr / MathUtils::sqrt(corr_sqr);
                                cx *= scale;
                                cy *= scale;
                            }
                            pbd_pred_x[i] += cx;
                            pbd_pred_y[i] += cy;
                            pbd_last_overlap_count[i] = MathUtils::max(pbd_last_overlap_count[i], overlap_count);

                            if (check_wall_clamp && pbd_wall_contact[i] != 0)
                            {
                                Float2 wall_pos = Float2(pbd_pred_x[i], pbd_pred_y[i]);
                                GetNearestWalkablePositionResult wall_res = navMesh.TryMoveToWalkableArea(wall_pos);
                                if (wall_res.wasMoved)
                                {
                                    pbd_pred_x[i] = wall_res.position.x;
                                    pbd_pred_y[i] = wall_res.position.y;
                                }
                            }
                        }
                    }
                }
            }
        }

        for (int i = 0; i < agents_count; i++)
        {
            if (spatial_grid.grid_agent_is_static[i] == 0)
            {
                float raw_density = MathUtils::clamp01((float)pbd_last_overlap_count[i] / 3.0f);
                agents[i].density = density_decay_dt * agents[i].density + (1.0f - density_decay_dt) * raw_density;
                agents[i].powerFactorSum = (float)pbd_last_overlap_count[i];

                Float2 current_position = agentPositions[i];
                Float2 new_position = Float2(pbd_pred_x[i], pbd_pred_y[i]);
                Float2 disp = new_position - current_position;
                float speed_delta_time = agents[i].speed * deltaTime;
                Float2 realized = Float2(0.0f, 0.0f);

                if (disp.length_squared() < 1e-10f && !force_walkable_check)
                {
                    agents[i].finalVelocity = Float2(0.0f, 0.0f);
                }
                else
                {
                    if (speed_delta_time > 0.0f && disp.length_squared() > speed_delta_time * speed_delta_time)
                    {
                        disp = disp.normalized() * speed_delta_time;
                        new_position = current_position + disp;
                    }

                    GetNearestWalkablePositionResult res = navMesh.TryMoveToWalkableArea(new_position);
                    if (res.wasMoved)
                    {
                        new_position = res.position;
                        agents[i].wall_contact_steps++;
                    }
                    else
                    {
                        agents[i].wall_contact_steps = 0;
                    }

                    realized = new_position - current_position;
                    if (realized.length_squared() > speed_delta_time * speed_delta_time && speed_delta_time > 0.0f)
                    {
                        realized = realized.normalized() * speed_delta_time;
                    }

                    agents[i].finalVelocity = (agents[i].finalVelocity * prev_dt_ratio) * vel_feedback_dt + realized * (1.0f - vel_feedback_dt);
                    agentPositions[i] = current_position + realized;
                }

                if (agents[i].followingPath && !agents[i].destinationUpdateNeeded)
                {
                    float forward_disp = realized.x * agents[i].pathVelocity.x + realized.y * agents[i].pathVelocity.y;
                    if (pbd_blocked_by_arrived[i] != 0 && forward_disp < 0.35f * speed_delta_time)
                    {
                        pbd_crowd_arrive_time[i] += deltaTime;
                        if (pbd_crowd_arrive_time[i] >= 0.22f)
                        {
                            agents[i].followingPath = false;
                            agents[i].currentWaypointIndex = agents[i].waypoints.size();
                            agents[i].pathVelocity = Float2(0.0f, 0.0f);
                            agents[i].pathMovementFailuresCount = 0;
                            pbd_crowd_arrive_time[i] = 0.0f;
                        }
                    }
                    else
                    {
                        pbd_crowd_arrive_time[i] = MathUtils::max(0.0f, pbd_crowd_arrive_time[i] - 2.0f * deltaTime);
                    }
                }
                else
                {
                    pbd_crowd_arrive_time[i] = 0.0f;
                }
            }
        }

        pbd_last_delta_time = deltaTime;
    }
}
