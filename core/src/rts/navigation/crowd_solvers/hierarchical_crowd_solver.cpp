#include "hierarchical_crowd_solver.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    HierarchicalCrowdSolver::HierarchicalCrowdSolver()
    {
        pbd_iterations = 3;
        pbd_hard_stiffness = 0.92f;
        pbd_soft_stiffness = 0.20f;
        pbd_opposing_slip = 0.28f;
        pbd_last_delta_time = 0.0f;
    }

    void HierarchicalCrowdSolver::Reset()
    {
        flow_field_manager.Reset();
        pbd_last_delta_time = 0.0f;
        pbd_crowd_arrive_time.clear();
        pbd_block_nx.clear();
        pbd_block_ny.clear();
        pbd_block_strength.clear();
    }

    bool HierarchicalCrowdSolver::IsMonotonicCompactionMask(const vector<int> &new_indices)
    {
        int count = new_indices.size();
        int expected_next = 0;
        for (int i = 0; i < count; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                if (mapped != expected_next)
                {
                    return false;
                }
                expected_next++;
            }
        }
        return true;
    }

    void HierarchicalCrowdSolver::OnAgentsRemoved()
    {
        flow_field_manager.OnAgentsRemoved();
        pbd_crowd_arrive_time.clear();
        pbd_blocked_by_arrived.clear();
        pbd_block_strength.clear();
        pbd_block_nx.clear();
        pbd_block_ny.clear();
        pbd_last_overlap_count.clear();
    }

    void HierarchicalCrowdSolver::OnAgentsRemoved(const vector<int> &new_indices)
    {
        flow_field_manager.OnAgentsRemoved();
        if (!IsMonotonicCompactionMask(new_indices))
        {
            pbd_crowd_arrive_time.clear();
            pbd_blocked_by_arrived.clear();
            pbd_block_strength.clear();
            pbd_block_nx.clear();
            pbd_block_ny.clear();
            pbd_last_overlap_count.clear();
            return;
        }

        int old_count = new_indices.size();

        int arrive_size = pbd_crowd_arrive_time.size();
        int arrive_limit = arrive_size < old_count ? arrive_size : old_count;
        int arrive_new_size = 0;
        for (int i = 0; i < arrive_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                pbd_crowd_arrive_time[mapped] = pbd_crowd_arrive_time[i];
                arrive_new_size = mapped + 1;
            }
        }
        pbd_crowd_arrive_time.resize(arrive_new_size);

        int blocked_size = pbd_blocked_by_arrived.size();
        int blocked_limit = blocked_size < old_count ? blocked_size : old_count;
        int blocked_new_size = 0;
        for (int i = 0; i < blocked_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                pbd_blocked_by_arrived[mapped] = pbd_blocked_by_arrived[i];
                blocked_new_size = mapped + 1;
            }
        }
        pbd_blocked_by_arrived.resize(blocked_new_size);

        int strength_size = pbd_block_strength.size();
        int strength_limit = strength_size < old_count ? strength_size : old_count;
        int strength_new_size = 0;
        for (int i = 0; i < strength_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                pbd_block_strength[mapped] = pbd_block_strength[i];
                strength_new_size = mapped + 1;
            }
        }
        pbd_block_strength.resize(strength_new_size);

        int nx_size = pbd_block_nx.size();
        int nx_limit = nx_size < old_count ? nx_size : old_count;
        int nx_new_size = 0;
        for (int i = 0; i < nx_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                pbd_block_nx[mapped] = pbd_block_nx[i];
                nx_new_size = mapped + 1;
            }
        }
        pbd_block_nx.resize(nx_new_size);

        int ny_size = pbd_block_ny.size();
        int ny_limit = ny_size < old_count ? ny_size : old_count;
        int ny_new_size = 0;
        for (int i = 0; i < ny_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                pbd_block_ny[mapped] = pbd_block_ny[i];
                ny_new_size = mapped + 1;
            }
        }
        pbd_block_ny.resize(ny_new_size);

        int overlap_size = pbd_last_overlap_count.size();
        int overlap_limit = overlap_size < old_count ? overlap_size : old_count;
        int overlap_new_size = 0;
        for (int i = 0; i < overlap_limit; i++)
        {
            int mapped = new_indices[i];
            if (mapped != -1)
            {
                pbd_last_overlap_count[mapped] = pbd_last_overlap_count[i];
                overlap_new_size = mapped + 1;
            }
        }
        pbd_last_overlap_count.resize(overlap_new_size);
    }

    void HierarchicalCrowdSolver::PrepareMacroFlowFields(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        NavMesh &nav_mesh)
    {
        flow_field_manager.PrepareFlowFields(agents, agent_positions, nav_mesh);
    }

    bool HierarchicalCrowdSolver::IsFlowFieldAgent(int agent_index) const
    {
        int slots_count = flow_field_manager.goal_slot_by_agent.size();
        if (agent_index >= 0 && agent_index < slots_count)
        {
            return flow_field_manager.goal_slot_by_agent[agent_index] != -1;
        }
        return false;
    }

    bool HierarchicalCrowdSolver::IsFlowFieldSyncedWithNavMesh(const NavMesh &nav_mesh) const
    {
        return flow_field_manager.IsFlowFieldSyncedWithNavMesh(nav_mesh);
    }

    bool HierarchicalCrowdSolver::TraceFlowFieldPath(
        int agent_index,
        const Float2 &position,
        const Agent &agent,
        const NavMesh &nav_mesh,
        vector<Float2> &out_waypoints) const
    {
        return flow_field_manager.TraceFlowFieldPath(agent_index, position, agent, nav_mesh, out_waypoints);
    }

    bool HierarchicalCrowdSolver::CalculateFlowFieldPathVelocity(
        int agent_index,
        const Float2 &position,
        Agent &agent,
        NavMesh &nav_mesh)
    {
        if (!IsFlowFieldAgent(agent_index))
        {
            return false;
        }

        bool reached_goal = false;
        bool request_astar_fallback = false;
        Float2 steer_target = flow_field_manager.ComputeMesoSteerTarget(
            agent_index,
            position,
            agent,
            nav_mesh,
            reached_goal,
            request_astar_fallback);

        if (request_astar_fallback)
        {
            flow_field_manager.goal_slot_by_agent[agent_index] = -1;
            agent.destinationUpdateNeeded = true;
            int wp_count = agent.waypoints.size();
            if (wp_count == 0 || agent.currentWaypointIndex < 0 || agent.currentWaypointIndex >= wp_count)
            {
                agent.followingPath = false;
            }
            return false;
        }

        if (reached_goal)
        {
            float stop_distance_sqr = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
            float own_dest_dist_sqr = (agent.destination - position).length_squared();
            bool dest_unwalkable = nav_mesh.IsDestinationUnreachableOrUnwalkable(position, agent.destination);
            bool reached_own_dest = (own_dest_dist_sqr < stop_distance_sqr);
            if (reached_own_dest && own_dest_dist_sqr > 0.01f && !dest_unwalkable)
            {
                Float2 to_dest = agent.destination - position;
                float to_dest_len = MathUtils::sqrt(own_dest_dist_sqr);
                float pull_distance = MathUtils::min(0.05f, to_dest_len * 0.25f);
                Float2 pulled_dest = agent.destination - to_dest * (pull_distance / to_dest_len);
                reached_own_dest = nav_mesh.CanPointsBeReachedInStraightLine(position, pulled_dest);
            }

            if (reached_own_dest || dest_unwalkable)
            {
                if (agent.waypoints.size() == 0)
                {
                    agent.waypoints.push_back(steer_target);
                }
                agent.followingPath = false;
                agent.destinationUpdateNeeded = false;
                agent.searchPathLater = false;
                agent.pathMovementFailuresCount = 0;
                agent.currentWaypointIndex = agent.waypoints.size();
                agent.pathVelocity = Float2(0.0f, 0.0f);
                return true;
            }

            flow_field_manager.goal_slot_by_agent[agent_index] = -1;
            agent.destinationUpdateNeeded = true;
            agent.followingPath = true;
            agent.searchPathLater = false;
            return false;
        }

        if ((int)agent.waypoints.size() != 1)
        {
            agent.waypoints.resize(1);
        }
        agent.waypoints[0] = steer_target;
        agent.currentWaypointIndex = 0;

        Float2 relative = steer_target - position;
        Float2 desired_dir = relative.normalized();
        if (agent.wall_contact_steps == 0 &&
            desired_dir.length_squared() > 0.5f &&
            agent.pathVelocity.length_squared() > 0.5f)
        {
            float align_dot = desired_dir.x * agent.pathVelocity.x + desired_dir.y * agent.pathVelocity.y;
            if (align_dot > 0.55f)
            {
                Float2 blended = Float2(
                    agent.pathVelocity.x * 0.35f + desired_dir.x * 0.65f,
                    agent.pathVelocity.y * 0.35f + desired_dir.y * 0.65f);
                desired_dir = blended.normalized();
            }
        }
        agent.pathVelocity = desired_dir;
        return true;
    }

    bool HierarchicalCrowdSolver::ProjectAgentAgainstNavMeshWalls(
        float &px,
        float &py,
        int &cached_triangle,
        NavMesh &nav_mesh,
        bool accumulate_block,
        float &out_block_x,
        float &out_block_y)
    {
        Float2 current_pos = Float2(px, py);
        GetNearestWalkablePositionResult res = nav_mesh.TryMoveToWalkableAreaCached(current_pos, cached_triangle);
        if (res.wasMoved)
        {
            if (accumulate_block)
            {
                out_block_x += res.position.x - px;
                out_block_y += res.position.y - py;
            }
            px = res.position.x;
            py = res.position.y;
            return true;
        }

        return false;
    }

    void HierarchicalCrowdSolver::ComputePredictedPosition(
        const Float2 &agent_position,
        const Float2 &path_dir,
        const Float2 &avoidance_velocity,
        const Float2 &prev_final_velocity,
        float power_factor_sum,
        float block_strength,
        float block_nx,
        float block_ny,
        float speed_delta_time,
        float prev_dt_ratio,
        float intent_smooth_dt,
        float idle_coast_dt,
        float &out_pred_x,
        float &out_pred_y)
    {
        Float2 steer_dir = path_dir + avoidance_velocity;
        Float2 target_step = Float2(0.0f, 0.0f);
        if (steer_dir.length_squared() > 1e-8f)
        {
            target_step = steer_dir.normalized() * speed_delta_time;
        }

        if (power_factor_sum > 0.0f &&
            block_strength > 0.0f &&
            target_step.length_squared() > 1e-12f)
        {
            float inward = -(target_step.x * block_nx + target_step.y * block_ny);
            if (inward > 0.0f)
            {
                float block_damp = MathUtils::clamp(block_strength * 0.35f, 0.0f, 0.35f);
                target_step.x += block_nx * (inward * block_damp);
                target_step.y += block_ny * (inward * block_damp);
            }
        }

        Float2 prev_step = prev_final_velocity * prev_dt_ratio;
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

        out_pred_x = agent_position.x + predicted_step.x;
        out_pred_y = agent_position.y + predicted_step.y;
    }

    void HierarchicalCrowdSolver::ResolvePbdPair(
        int i,
        int j,
        float diff_x,
        float diff_y,
        float dist_sqr,
        float radii_sum,
        float dt_scale,
        float soft_stiffness_dt,
        float hard_min_stiffness_dt,
        float hard_max_stiffness_dt,
        vector<Agent> &agents)
    {
        unsigned char fi = pbd_agent_flags[i];
        unsigned char fj = pbd_agent_flags[j];
        bool is_static_i = (fi & 1) != 0;
        bool is_static_j = (fj & 1) != 0;
        if (is_static_i && is_static_j)
        {
            return;
        }

        bool soft_pair = ((fi | fj) & 2) != 0;
        bool moving_i = !is_static_i && ((fi & 4) != 0);
        bool moving_j = !is_static_j && ((fj & 4) != 0);
        float radii_sum_sqr = radii_sum * radii_sum;
        if (!is_static_i && !is_static_j && !moving_i && !moving_j)
        {
            float sleep_radii = radii_sum * 0.98f;
            if (dist_sqr >= sleep_radii * sleep_radii)
            {
                return;
            }
        }
        float inv_radii_sum = radii_sum > 1e-6f ? (1.0f / radii_sum) : 0.0f;

        bool moving_vs_arrived_same_goal = false;
        int arrive_m = -1;
        int arrive_idle = -1;
        if (!is_static_i && !is_static_j && !soft_pair && moving_i != moving_j)
        {
            arrive_m = moving_i ? i : j;
            arrive_idle = moving_i ? j : i;
            int m_waypoints_count = agents[arrive_m].waypoints.size();
            int idle_waypoints_count = agents[arrive_idle].waypoints.size();
            bool idle_is_arrived_same_goal =
                idle_waypoints_count > 0 &&
                !agents[arrive_idle].destinationUpdateNeeded &&
                !agents[arrive_idle].searchPathLater &&
                (agents[arrive_m].destination - agents[arrive_idle].destination).length_squared() <= 0.0625f;
            bool moving_to_final_goal = false;
            if (!agents[arrive_m].destinationUpdateNeeded &&
                m_waypoints_count > 0 &&
                agents[arrive_m].currentWaypointIndex + 1 >= m_waypoints_count)
            {
                if (IsFlowFieldAgent(arrive_m))
                {
                    int slot = flow_field_manager.goal_slot_by_agent[arrive_m];
                    Float2 resolved_goal = flow_field_manager.agent_resolved_goal[arrive_m];
                    Float2 cur_wp = agents[arrive_m].waypoints[agents[arrive_m].currentWaypointIndex];
                    if ((cur_wp - resolved_goal).length_squared() <= 0.25f)
                    {
                        moving_to_final_goal = true;
                    }
                    else if (idle_is_arrived_same_goal)
                    {
                        int cur_tri = agents[arrive_m].current_triangle;
                        int cost_count = flow_field_manager.flow_fields[slot].triangle_cost.size();
                        if (cur_tri >= 0 &&
                            cur_tri < cost_count &&
                            flow_field_manager.flow_fields[slot].IsTriangleCovered(cur_tri) &&
                            flow_field_manager.flow_fields[slot].triangle_cost[cur_tri] <= 40.0f)
                        {
                            moving_to_final_goal = true;
                        }
                    }
                }
                else
                {
                    moving_to_final_goal = true;
                }
            }
            moving_vs_arrived_same_goal = moving_to_final_goal && idle_is_arrived_same_goal;
        }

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
        if (moving_vs_arrived_same_goal)
        {
            pair_flags |= moving_i ? 32 : 64;
        }
        else if (moving_i && !is_static_j && !moving_j)
        {
            pair_flags |= 8;
        }
        else if (moving_j && !is_static_i && !moving_i)
        {
            pair_flags |= 16;
        }
        pbd_pairs.push_back(PbdContactPair{
            .agent_a = i,
            .agent_b = j,
            .radii_sum = radii_sum,
            .inv_radii_sum = inv_radii_sum,
            .radii_sum_sqr = radii_sum_sqr,
            .flags = pair_flags});

        if (dist_sqr < radii_sum_sqr)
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
            float overlap_ratio = pen * inv_radii_sum;
            float share_i = 0.5f;
            float share_j = 0.5f;
            if ((pair_flags & 123) != 0)
            {
                float w_i = is_static_i ? 0.0f : 1.0f;
                float w_j = is_static_j ? 0.0f : 1.0f;
                if ((pair_flags & 32) != 0)
                {
                    w_i = 1.50f;
                    w_j = 0.50f;
                }
                else if ((pair_flags & 64) != 0)
                {
                    w_i = 0.50f;
                    w_j = 1.50f;
                }
                else if ((pair_flags & 8) != 0)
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
                share_i = w_i / w_sum;
                share_j = w_j / w_sum;
            }

            float stiffness = soft_pair
                ? soft_stiffness_dt
                : MathUtils::interpolate_clamped(overlap_ratio, 0.06f, 0.24f, hard_min_stiffness_dt, hard_max_stiffness_dt);
            float push = pen * stiffness;

            bool has_path_dot = moving_i && moving_j;
            float path_dot = 0.0f;
            if (has_path_dot)
            {
                path_dot = pbd_path_vel_x[i] * pbd_path_vel_x[j] +
                           pbd_path_vel_y[i] * pbd_path_vel_y[j];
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
                    if (same_direction_moving && (fj & 16) == 0)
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
                    if (same_direction_moving && (fi & 16) == 0)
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
                if (has_path_dot)
                {
                    float path_dir_i_x = pbd_path_vel_x[i];
                    float path_dir_i_y = pbd_path_vel_y[i];
                    if (path_dot < -0.2f)
                    {
                        float right_ix = path_dir_i_y;
                        float right_iy = -path_dir_i_x;
                        float lateral = diff_x * right_ix + diff_y * right_iy;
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
                        pbd_corr_x[i] += right_ix * (slip * share_i);
                        pbd_corr_y[i] += right_iy * (slip * share_i);
                        pbd_corr_x[j] -= right_ix * (slip * share_j);
                        pbd_corr_y[j] -= right_iy * (slip * share_j);
                    }
                    else if (path_dot >= 0.2f && ((fi | fj) & 8) != 0)
                    {
                        float right_ix = path_dir_i_y;
                        float right_iy = -path_dir_i_x;
                        float lateral = diff_x * right_ix + diff_y * right_iy;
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
                        pbd_corr_x[i] += right_ix * (slip * share_i);
                        pbd_corr_y[i] += right_iy * (slip * share_i);
                        pbd_corr_x[j] -= right_ix * (slip * share_j);
                        pbd_corr_y[j] -= right_iy * (slip * share_j);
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

                    float path_m_x = pbd_path_vel_x[m];
                    float path_m_y = pbd_path_vel_y[m];

                    if (moving_vs_arrived_same_goal)
                    {
                        float forward_dot = -(diff_m_x * path_m_x + diff_m_y * path_m_y);
                        if (forward_dot > 0.35f * dist)
                        {
                            pbd_blocked_by_arrived[m] = 1;
                        }
                    }

                    float right_mx = path_m_y;
                    float right_my = -path_m_x;
                    float lateral = diff_m_x * right_mx + diff_m_y * right_my;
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
                    if (moving_vs_arrived_same_goal)
                    {
                        float slip = pen * (pbd_opposing_slip * 0.50f) * slip_dt_ratio * side_sign;
                        pbd_corr_x[m] += right_mx * (slip * 0.85f);
                        pbd_corr_y[m] += right_my * (slip * 0.85f);
                        pbd_corr_x[idle] -= right_mx * (slip * 0.15f);
                        pbd_corr_y[idle] -= right_my * (slip * 0.15f);
                    }
                    else
                    {
                        float slip = pen * (pbd_opposing_slip * 0.90f) * slip_dt_ratio * side_sign;
                        pbd_corr_x[m] += right_mx * (slip * share_m);
                        pbd_corr_y[m] += right_my * (slip * share_m);
                        pbd_corr_x[idle] -= right_mx * (slip * share_idle);
                        pbd_corr_y[idle] -= right_my * (slip * share_idle);
                    }
                }
            }
        }
    }

    void HierarchicalCrowdSolver::CalculateVelocities(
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
            int agents_count = agents.size();
            int agent_types_count = agentTypes.size();
            float max_moving_step_ratio = 0.0f;
            for (int i = 0; i < agents_count; i++)
            {
                if (agents[i].followingPath && agents[i].speed > 0.001f)
                {
                    int type_idx = agents[i].agentTypeIndex;
                    if (type_idx >= 0 && type_idx < agent_types_count && !agentTypes[type_idx].isStatic)
                    {
                        float r = agentTypes[type_idx].radius;
                        if (r > 1e-4f)
                        {
                            float ratio = (agents[i].speed * deltaTime) / r;
                            if (ratio > max_moving_step_ratio)
                            {
                                max_moving_step_ratio = ratio;
                            }
                        }
                    }
                }
            }
            if (max_moving_step_ratio > 0.35f)
            {
                float exact_substeps = max_moving_step_ratio / 0.35f;
                substeps = MathUtils::floor(exact_substeps);
                if (exact_substeps > (float)substeps + 0.05f)
                {
                    substeps++;
                }
                substeps = MathUtils::clamp(substeps, 2, 4);
            }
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

    void HierarchicalCrowdSolver::CalculateVelocitiesStep(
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
        spatial_grid.PopulateAgentGridCache(agents, agentPositions, agentTypes, prev_inverse_delta_time);
        float prev_dt_ratio = pbd_last_delta_time > 1e-6f ? MathUtils::clamp(deltaTime / pbd_last_delta_time, 0.25f, 4.0f) : 1.0f;

        float dt_scale = MathUtils::clamp(deltaTime * 60.0f, 0.20f, 1.40f);
        bool is_unit_dt = MathUtils::abs(dt_scale - 1.0f) < 1e-4f;
        float soft_stiffness_dt = MathUtils::clamp(pbd_soft_stiffness * dt_scale, 0.04f, 0.90f);
        float hard_min_stiffness_dt = MathUtils::clamp(0.24f * dt_scale, 0.05f, 0.85f);
        float hard_max_stiffness_dt = MathUtils::clamp(pbd_hard_stiffness * dt_scale, 0.18f, 0.95f);
        float intent_smooth_dt = is_unit_dt ? 0.45f : MathUtils::pow(0.45f, dt_scale);
        float idle_coast_dt = is_unit_dt ? 0.65f : MathUtils::pow(0.65f, dt_scale);
        float vel_feedback_dt = is_unit_dt ? 0.50f : MathUtils::pow(0.50f, dt_scale);
        float density_decay_dt = is_unit_dt ? 0.90f : MathUtils::pow(0.90f, dt_scale);

        pbd_pred_x.resize(agents_count);
        pbd_pred_y.resize(agents_count);
        pbd_sorted_pred_x.resize(agents_count);
        pbd_sorted_pred_y.resize(agents_count);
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
        pbd_max_corr.resize(agents_count);
        pbd_path_vel_x.resize(agents_count);
        pbd_path_vel_y.resize(agents_count);
        pbd_agent_flags.resize(agents_count);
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
            pbd_corr_x[i] = 0.0f;
            pbd_corr_y[i] = 0.0f;
            pbd_overlap_count[i] = 0;
            pbd_block_accum_x[i] = 0.0f;
            pbd_block_accum_y[i] = 0.0f;
            pbd_blocked_by_arrived[i] = 0;
            pbd_last_overlap_count[i] = 0;

            unsigned char soft_flag = (spatial_grid.grid_agent_is_soft[i] != 0) ? 2 : 0;

            if (spatial_grid.grid_agent_is_static[i] != 0)
            {
                pbd_agent_flags[i] = 1 | soft_flag;
                pbd_agent_is_moving[i] = 0;
                pbd_wall_contact[i] = 0;
                pbd_max_corr[i] = 0.0f;
                pbd_pred_x[i] = agentPositions[i].x;
                pbd_pred_y[i] = agentPositions[i].y;
            }
            else
            {
                bool is_moving = agents[i].followingPath;
                unsigned char wall_flag = (agents[i].wall_contact_steps > 0) ? 16 : 0;
                unsigned char moving_flag = is_moving ? 4 : 0;
                unsigned char stalled_flag = 0;
                float agent_speed = agents[i].speed;
                if (is_moving)
                {
                    float vel_x = spatial_grid.grid_agent_vel_x[i];
                    float vel_y = spatial_grid.grid_agent_vel_y[i];
                    if (vel_x * vel_x + vel_y * vel_y < 0.09f * agent_speed * agent_speed)
                    {
                        stalled_flag = 8;
                    }
                    pbd_path_vel_x[i] = agents[i].pathVelocity.x;
                    pbd_path_vel_y[i] = agents[i].pathVelocity.y;
                }
                pbd_agent_is_moving[i] = is_moving ? 1 : 0;
                pbd_wall_contact[i] = wall_flag != 0 ? 1 : 0;

                float radius = spatial_grid.grid_agent_radius[i];
                float speed_delta_time = agent_speed * deltaTime;
                pbd_max_corr[i] = MathUtils::min(
                    0.25f * radius,
                    MathUtils::max(speed_delta_time * 1.45f, 1e-4f));

                if (!is_moving)
                {
                    pbd_agent_flags[i] = soft_flag | moving_flag | stalled_flag | wall_flag;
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
                }
                else
                {
                    Float2 agent_position = agentPositions[i];
                    Float2 path_dir = agents[i].pathVelocity;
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
                    unsigned char predict_flag = 0;

                    if (use_spatial_grid)
                    {
                        if (can_predict_avoidance)
                        {
                            predict_flag = 32;
                        }
                    }
                    else if (can_predict_avoidance)
                    {
                        bool has_overlap = false;
                        float predictive_lateral_steer = 0.0f;
                        Float2 right_dir = Float2(path_dir.y, -path_dir.x);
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

                        if (!has_overlap && predictive_lateral_steer != 0.0f)
                        {
                            float clamped_steer = MathUtils::clamp(predictive_lateral_steer * agent_predict_scale, -1.0f, 1.0f);
                            avoidance_velocity = right_dir * clamped_steer;
                        }
                    }

                    pbd_agent_flags[i] = soft_flag | moving_flag | stalled_flag | wall_flag | predict_flag;
                    agents[i].localAvoidanceVelocity = avoidance_velocity;
                    ComputePredictedPosition(
                        agent_position,
                        path_dir,
                        avoidance_velocity,
                        agents[i].finalVelocity,
                        agents[i].powerFactorSum,
                        pbd_block_strength[i],
                        pbd_block_nx[i],
                        pbd_block_ny[i],
                        speed_delta_time,
                        prev_dt_ratio,
                        intent_smooth_dt,
                        idle_coast_dt,
                        pbd_pred_x[i],
                        pbd_pred_y[i]);
                }
            }
        }

        if (use_spatial_grid)
        {
            int non_empty_count = spatial_grid.grid_non_empty_buckets.size();
            for (int nb_idx = 0; nb_idx < non_empty_count; nb_idx++)
            {
                int b = spatial_grid.grid_non_empty_buckets[nb_idx];
                int b_start = spatial_grid.grid_bucket_starts[b];
                int b_end = spatial_grid.grid_bucket_starts[b + 1];

                bool any_can_predict = false;
                for (int slot_i = b_start; slot_i < b_end; slot_i++)
                {
                    int agent_idx = spatial_grid.grid_sorted_agents[slot_i];
                    if ((pbd_agent_flags[agent_idx] & 32) != 0)
                    {
                        any_can_predict = true;
                        break;
                    }
                }

                if (any_can_predict)
                {
                    array<int, 9> nb_start;
                    array<int, 9> nb_end;
                    array<int, 9> nb_cx;
                    array<int, 9> nb_cy;
                    array<unsigned char, 9> nb_single;
                    array<uint16_t, 9> nb_dir_mask;
                    uint16_t combined_dir_mask = 0;
                    unsigned char any_active = 0;
                    int nb_count = 0;
                    bool is_single_cell = spatial_grid.grid_bucket_single_cell[b] != 0;

                    if (is_single_cell)
                    {
                        nb_count = spatial_grid.GatherNineNeighborBuckets(
                            spatial_grid.grid_sorted_cell_x[b_start],
                            spatial_grid.grid_sorted_cell_y[b_start],
                            nb_start,
                            nb_end,
                            nb_cx,
                            nb_cy,
                            nb_single,
                            nb_dir_mask,
                            combined_dir_mask,
                            any_active);
                    }

                    for (int slot_i = b_start; slot_i < b_end; slot_i++)
                    {
                        int i = spatial_grid.grid_sorted_agents[slot_i];
                        if ((pbd_agent_flags[i] & 32) != 0)
                        {
                            if (!is_single_cell)
                            {
                                nb_count = spatial_grid.GatherNineNeighborBuckets(
                                    spatial_grid.grid_sorted_cell_x[slot_i],
                                    spatial_grid.grid_sorted_cell_y[slot_i],
                                    nb_start,
                                    nb_end,
                                    nb_cx,
                                    nb_cy,
                                    nb_single,
                                    nb_dir_mask,
                                    combined_dir_mask,
                                    any_active);
                            }

                            Float2 path_dir = Float2(pbd_path_vel_x[i], pbd_path_vel_y[i]);
                            float agent_speed = agents[i].speed;
                            float my_vx = path_dir.x * agent_speed;
                            float my_vy = path_dir.y * agent_speed;
                            int sector = CrowdSpatialGrid::ComputeVelocitySector16(my_vx, my_vy);
                            uint16_t opposing_mask = CrowdSpatialGrid::ComputeOpposingSectorMask16(sector);

                            if ((combined_dir_mask & opposing_mask) != 0)
                            {
                                Float2 agent_position = Float2(spatial_grid.grid_sorted_pos_x[slot_i], spatial_grid.grid_sorted_pos_y[slot_i]);
                                float radius = spatial_grid.grid_sorted_radius[slot_i];
                                Float2 right_dir = Float2(path_dir.y, -path_dir.x);
                                float agent_speed_sqr = agent_speed * agent_speed;
                                float min_closing_sqr = 0.04f * agent_speed_sqr;
                                float min_other_approach_sqr = 0.01f * agent_speed_sqr;
                                float predictive_lateral_steer = 0.0f;

                                bool has_overlap = spatial_grid.EvaluateHoistedCpaAvoidance(
                                    i,
                                    agent_position,
                                    radius,
                                    path_dir,
                                    right_dir,
                                    agent_speed,
                                    agent_speed_sqr,
                                    my_vx,
                                    my_vy,
                                    min_other_approach_sqr,
                                    min_closing_sqr,
                                    opposing_mask,
                                    nb_start,
                                    nb_end,
                                    nb_cx,
                                    nb_cy,
                                    nb_single,
                                    nb_dir_mask,
                                    nb_count,
                                    combined_dir_mask,
                                    true,
                                    predictive_lateral_steer);

                                if (!has_overlap && predictive_lateral_steer != 0.0f)
                                {
                                    float density_factor = MathUtils::clamp01(1.0f - (agents[i].density / 0.15f));
                                    Float2 to_destination = agents[i].destination - agent_position;
                                    float dist_to_dest_sqr = to_destination.length_squared();
                                    float destination_factor = 1.0f;
                                    float destination_full_sqr = 25.0f * radius * radius;
                                    if (dist_to_dest_sqr < destination_full_sqr)
                                    {
                                        float dist_to_dest = MathUtils::sqrt(dist_to_dest_sqr);
                                        destination_factor = MathUtils::clamp01((dist_to_dest - 2.0f * radius) / (3.0f * radius));
                                    }
                                    float agent_predict_scale = density_factor * destination_factor;
                                    float clamped_steer = MathUtils::clamp(predictive_lateral_steer * agent_predict_scale, -1.0f, 1.0f);
                                    Float2 avoidance_velocity = right_dir * clamped_steer;

                                    agents[i].localAvoidanceVelocity = avoidance_velocity;
                                    ComputePredictedPosition(
                                        agent_position,
                                        path_dir,
                                        avoidance_velocity,
                                        agents[i].finalVelocity,
                                        agents[i].powerFactorSum,
                                        pbd_block_strength[i],
                                        pbd_block_nx[i],
                                        pbd_block_ny[i],
                                        agent_speed * deltaTime,
                                        prev_dt_ratio,
                                        intent_smooth_dt,
                                        idle_coast_dt,
                                        pbd_pred_x[i],
                                        pbd_pred_y[i]);
                                }
                            }
                        }
                    }
                }

                if (pbd_iterations > 0)
                {
                    for (int slot_i = b_start; slot_i < b_end; slot_i++)
                    {
                        int agent_idx = spatial_grid.grid_sorted_agents[slot_i];
                        pbd_sorted_pred_x[slot_i] = pbd_pred_x[agent_idx];
                        pbd_sorted_pred_y[slot_i] = pbd_pred_y[agent_idx];
                    }
                }
            }
        }

        pbd_pairs.clear();
        if ((int)pbd_pairs.capacity() < agents_count * 2)
        {
            pbd_pairs.reserve(agents_count * 2);
        }

        if (pbd_iterations > 0)
        {
            if (use_spatial_grid)
            {
                int non_empty_count = spatial_grid.grid_non_empty_buckets.size();
                for (int nb_idx = 0; nb_idx < non_empty_count; nb_idx++)
                {
                    int b = spatial_grid.grid_non_empty_buckets[nb_idx];
                    int b_start = spatial_grid.grid_bucket_starts[b];
                    int b_end = spatial_grid.grid_bucket_starts[b + 1];
                    bool bucket_has_active = spatial_grid.grid_bucket_has_active[b] != 0;

                    if (spatial_grid.grid_bucket_single_cell[b] != 0)
                    {
                        array<int, 4> fwd_start;
                        array<int, 4> fwd_end;
                        array<int, 4> fwd_cx;
                        array<int, 4> fwd_cy;
                        array<unsigned char, 4> fwd_single;
                        array<unsigned char, 4> fwd_has_active;
                        int fwd_count = spatial_grid.GatherFourForwardNeighborBuckets(
                            spatial_grid.grid_sorted_cell_x[b_start],
                            spatial_grid.grid_sorted_cell_y[b_start],
                            fwd_start,
                            fwd_end,
                            fwd_cx,
                            fwd_cy,
                            fwd_single,
                            fwd_has_active);

                        bool any_fwd_active = false;
                        for (int d = 0; d < fwd_count; d++)
                        {
                            if (fwd_has_active[d] != 0)
                            {
                                any_fwd_active = true;
                            }
                        }

                        if (force_walkable_check || bucket_has_active || any_fwd_active)
                        {
                        for (int slot_i = b_start; slot_i < b_end; slot_i++)
                        {
                            int i = spatial_grid.grid_sorted_agents[slot_i];
                            float px_i = pbd_sorted_pred_x[slot_i];
                            float py_i = pbd_sorted_pred_y[slot_i];
                            float rad_i = spatial_grid.grid_sorted_radius[slot_i];
                            float max_collect_rad = 1.12f * (rad_i + spatial_grid.grid_max_radius);
                            float max_collect_sqr = max_collect_rad * max_collect_rad;
                            bool scan_all_buckets = force_walkable_check || spatial_grid.grid_agent_is_active[i] != 0;

                            if (scan_all_buckets || bucket_has_active)
                            {
                                for (int slot_j = slot_i + 1; slot_j < b_end; slot_j++)
                                {
                                    float diff_x = px_i - pbd_sorted_pred_x[slot_j];
                                    float diff_y = py_i - pbd_sorted_pred_y[slot_j];
                                    float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                                    if (dist_sqr < max_collect_sqr)
                                    {
                                        float radii_sum = rad_i + spatial_grid.grid_sorted_radius[slot_j];
                                        float collect_dist = 1.12f * radii_sum;
                                        if (dist_sqr < collect_dist * collect_dist)
                                        {
                                            int j = spatial_grid.grid_sorted_agents[slot_j];
                                            if (i < j)
                                            {
                                                ResolvePbdPair(
                                                    i,
                                                    j,
                                                    diff_x,
                                                    diff_y,
                                                    dist_sqr,
                                                    radii_sum,
                                                    dt_scale,
                                                    soft_stiffness_dt,
                                                    hard_min_stiffness_dt,
                                                    hard_max_stiffness_dt,
                                                    agents);
                                            }
                                            else
                                            {
                                                ResolvePbdPair(
                                                    j,
                                                    i,
                                                    -diff_x,
                                                    -diff_y,
                                                    dist_sqr,
                                                    radii_sum,
                                                    dt_scale,
                                                    soft_stiffness_dt,
                                                    hard_min_stiffness_dt,
                                                    hard_max_stiffness_dt,
                                                    agents);
                                            }
                                        }
                                    }
                                }
                            }

                            for (int d = 0; d < fwd_count; d++)
                            {
                                if (scan_all_buckets || fwd_has_active[d] != 0)
                                {
                                    int slot_start = fwd_start[d];
                                    int slot_end = fwd_end[d];
                                    if (fwd_single[d] != 0)
                                    {
                                        for (int slot_j = slot_start; slot_j < slot_end; slot_j++)
                                        {
                                            float diff_x = px_i - pbd_sorted_pred_x[slot_j];
                                            float diff_y = py_i - pbd_sorted_pred_y[slot_j];
                                            float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                                            if (dist_sqr < max_collect_sqr)
                                            {
                                                float radii_sum = rad_i + spatial_grid.grid_sorted_radius[slot_j];
                                                float collect_dist = 1.12f * radii_sum;
                                                if (dist_sqr < collect_dist * collect_dist)
                                                {
                                                    int j = spatial_grid.grid_sorted_agents[slot_j];
                                                    ResolvePbdPair(
                                                        i,
                                                        j,
                                                        diff_x,
                                                        diff_y,
                                                        dist_sqr,
                                                        radii_sum,
                                                        dt_scale,
                                                        soft_stiffness_dt,
                                                        hard_min_stiffness_dt,
                                                        hard_max_stiffness_dt,
                                                        agents);
                                                }
                                            }
                                        }
                                    }
                                    else
                                    {
                                        int target_cell_x = fwd_cx[d];
                                        int target_cell_y = fwd_cy[d];
                                        for (int slot_j = slot_start; slot_j < slot_end; slot_j++)
                                        {
                                            if (spatial_grid.grid_sorted_cell_x[slot_j] == target_cell_x &&
                                                spatial_grid.grid_sorted_cell_y[slot_j] == target_cell_y)
                                            {
                                                float diff_x = px_i - pbd_sorted_pred_x[slot_j];
                                                float diff_y = py_i - pbd_sorted_pred_y[slot_j];
                                                float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                                                if (dist_sqr < max_collect_sqr)
                                                {
                                                    float radii_sum = rad_i + spatial_grid.grid_sorted_radius[slot_j];
                                                    float collect_dist = 1.12f * radii_sum;
                                                    if (dist_sqr < collect_dist * collect_dist)
                                                    {
                                                        int j = spatial_grid.grid_sorted_agents[slot_j];
                                                        ResolvePbdPair(
                                                            i,
                                                            j,
                                                            diff_x,
                                                            diff_y,
                                                            dist_sqr,
                                                            radii_sum,
                                                            dt_scale,
                                                            soft_stiffness_dt,
                                                            hard_min_stiffness_dt,
                                                            hard_max_stiffness_dt,
                                                            agents);
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                        }
                    }
                    else
                    {
                        for (int slot_i = b_start; slot_i < b_end; slot_i++)
                        {
                            int i = spatial_grid.grid_sorted_agents[slot_i];
                            int cell_x = spatial_grid.grid_sorted_cell_x[slot_i];
                            int cell_y = spatial_grid.grid_sorted_cell_y[slot_i];
                            float px_i = pbd_sorted_pred_x[slot_i];
                            float py_i = pbd_sorted_pred_y[slot_i];
                            float rad_i = spatial_grid.grid_sorted_radius[slot_i];
                            float max_collect_rad = 1.12f * (rad_i + spatial_grid.grid_max_radius);
                            float max_collect_sqr = max_collect_rad * max_collect_rad;
                            bool scan_all_buckets = force_walkable_check || spatial_grid.grid_agent_is_active[i] != 0;

                            if (scan_all_buckets || bucket_has_active)
                            {
                                for (int slot_j = slot_i + 1; slot_j < b_end; slot_j++)
                                {
                                    if (spatial_grid.grid_sorted_cell_x[slot_j] == cell_x &&
                                        spatial_grid.grid_sorted_cell_y[slot_j] == cell_y)
                                    {
                                        float diff_x = px_i - pbd_sorted_pred_x[slot_j];
                                        float diff_y = py_i - pbd_sorted_pred_y[slot_j];
                                        float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                                        if (dist_sqr < max_collect_sqr)
                                        {
                                            float radii_sum = rad_i + spatial_grid.grid_sorted_radius[slot_j];
                                            float collect_dist = 1.12f * radii_sum;
                                            if (dist_sqr < collect_dist * collect_dist)
                                            {
                                                int j = spatial_grid.grid_sorted_agents[slot_j];
                                                if (i < j)
                                                {
                                                    ResolvePbdPair(
                                                        i,
                                                        j,
                                                        diff_x,
                                                        diff_y,
                                                        dist_sqr,
                                                        radii_sum,
                                                        dt_scale,
                                                        soft_stiffness_dt,
                                                        hard_min_stiffness_dt,
                                                        hard_max_stiffness_dt,
                                                        agents);
                                                }
                                                else
                                                {
                                                    ResolvePbdPair(
                                                        j,
                                                        i,
                                                        -diff_x,
                                                        -diff_y,
                                                        dist_sqr,
                                                        radii_sum,
                                                        dt_scale,
                                                        soft_stiffness_dt,
                                                        hard_min_stiffness_dt,
                                                        hard_max_stiffness_dt,
                                                        agents);
                                                }
                                            }
                                        }
                                    }
                                }
                            }

                            array<int, 4> fwd_start;
                            array<int, 4> fwd_end;
                            array<int, 4> fwd_cx;
                            array<int, 4> fwd_cy;
                            array<unsigned char, 4> fwd_single;
                            array<unsigned char, 4> fwd_has_active;
                            int fwd_count = spatial_grid.GatherFourForwardNeighborBuckets(
                                cell_x,
                                cell_y,
                                fwd_start,
                                fwd_end,
                                fwd_cx,
                                fwd_cy,
                                fwd_single,
                                fwd_has_active);

                            for (int d = 0; d < fwd_count; d++)
                            {
                                if (scan_all_buckets || fwd_has_active[d] != 0)
                                {
                                    int slot_start = fwd_start[d];
                                    int slot_end = fwd_end[d];
                                    if (fwd_single[d] != 0)
                                    {
                                        for (int slot_j = slot_start; slot_j < slot_end; slot_j++)
                                        {
                                            float diff_x = px_i - pbd_sorted_pred_x[slot_j];
                                            float diff_y = py_i - pbd_sorted_pred_y[slot_j];
                                            float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                                            if (dist_sqr < max_collect_sqr)
                                            {
                                                float radii_sum = rad_i + spatial_grid.grid_sorted_radius[slot_j];
                                                float collect_dist = 1.12f * radii_sum;
                                                if (dist_sqr < collect_dist * collect_dist)
                                                {
                                                    int j = spatial_grid.grid_sorted_agents[slot_j];
                                                    ResolvePbdPair(
                                                        i,
                                                        j,
                                                        diff_x,
                                                        diff_y,
                                                        dist_sqr,
                                                        radii_sum,
                                                        dt_scale,
                                                        soft_stiffness_dt,
                                                        hard_min_stiffness_dt,
                                                        hard_max_stiffness_dt,
                                                        agents);
                                                }
                                            }
                                        }
                                    }
                                    else
                                    {
                                        int target_cell_x = fwd_cx[d];
                                        int target_cell_y = fwd_cy[d];
                                        for (int slot_j = slot_start; slot_j < slot_end; slot_j++)
                                        {
                                            if (spatial_grid.grid_sorted_cell_x[slot_j] == target_cell_x &&
                                                spatial_grid.grid_sorted_cell_y[slot_j] == target_cell_y)
                                            {
                                                float diff_x = px_i - pbd_sorted_pred_x[slot_j];
                                                float diff_y = py_i - pbd_sorted_pred_y[slot_j];
                                                float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                                                if (dist_sqr < max_collect_sqr)
                                                {
                                                    float radii_sum = rad_i + spatial_grid.grid_sorted_radius[slot_j];
                                                    float collect_dist = 1.12f * radii_sum;
                                                    if (dist_sqr < collect_dist * collect_dist)
                                                    {
                                                        int j = spatial_grid.grid_sorted_agents[slot_j];
                                                        ResolvePbdPair(
                                                            i,
                                                            j,
                                                            diff_x,
                                                            diff_y,
                                                            dist_sqr,
                                                            radii_sum,
                                                            dt_scale,
                                                            soft_stiffness_dt,
                                                            hard_min_stiffness_dt,
                                                            hard_max_stiffness_dt,
                                                            agents);
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }
            else
            {
                for (int i = 0; i < agents_count; i++)
                {
                    float px_i = pbd_pred_x[i];
                    float py_i = pbd_pred_y[i];
                    float rad_i = spatial_grid.grid_agent_radius[i];
                    for (int j = i + 1; j < agents_count; j++)
                    {
                        float diff_x = px_i - pbd_pred_x[j];
                        float diff_y = py_i - pbd_pred_y[j];
                        float dist_sqr = diff_x * diff_x + diff_y * diff_y;
                        float radii_sum = rad_i + spatial_grid.grid_agent_radius[j];
                        float collect_dist = 1.12f * radii_sum;
                        if (dist_sqr < collect_dist * collect_dist)
                        {
                            ResolvePbdPair(
                                i,
                                j,
                                diff_x,
                                diff_y,
                                dist_sqr,
                                radii_sum,
                                dt_scale,
                                soft_stiffness_dt,
                                hard_min_stiffness_dt,
                                hard_max_stiffness_dt,
                                agents);
                        }
                    }
                }
            }

            for (int i = 0; i < agents_count; i++)
            {
                if ((pbd_agent_flags[i] & 1) == 0)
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
                    }

                    if (overlap_count > 0 || pbd_wall_contact[i] != 0)
                    {
                        float wall_block_x = 0.0f;
                        float wall_block_y = 0.0f;
                        if (ProjectAgentAgainstNavMeshWalls(
                                pbd_pred_x[i],
                                pbd_pred_y[i],
                                agents[i].current_triangle,
                                navMesh,
                                true,
                                wall_block_x,
                                wall_block_y))
                        {
                            pbd_wall_contact[i] = 1;
                            pbd_block_accum_x[i] += wall_block_x;
                            pbd_block_accum_y[i] += wall_block_y;
                        }
                    }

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
                }

                pbd_corr_x[i] = 0.0f;
                pbd_corr_y[i] = 0.0f;
                pbd_overlap_count[i] = 0;
            }

            int pairs_count = pbd_pairs.size();
            if (pairs_count > 0)
            {
                if ((int)pbd_touched_agents.capacity() < agents_count)
                {
                    pbd_touched_agents.reserve(agents_count);
                }

                for (int iter = 1; iter < pbd_iterations; iter++)
                {
                    pbd_touched_agents.clear();

                    for (int p = 0; p < pairs_count; p++)
                    {
                        PbdContactPair pair = pbd_pairs[p];
                        int i = pair.agent_a;
                        int j = pair.agent_b;
                        float diff_x = pbd_pred_x[i] - pbd_pred_x[j];
                        float diff_y = pbd_pred_y[i] - pbd_pred_y[j];
                        float dist_sqr = diff_x * diff_x + diff_y * diff_y;

                        if (dist_sqr < pair.radii_sum_sqr)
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

                            float pen = pair.radii_sum - dist;
                            float overlap_ratio = pen * pair.inv_radii_sum;
                            unsigned char pair_flags = pair.flags;

                            if ((pair_flags & 127) == 0)
                            {
                                if (pbd_agent_is_moving[i] != 0 || pbd_agent_is_moving[j] != 0 || overlap_ratio > 0.02f)
                                {
                                    float stiffness = MathUtils::interpolate_clamped(overlap_ratio, 0.06f, 0.24f, hard_min_stiffness_dt, hard_max_stiffness_dt);
                                    float push_half = (pen * stiffness) * 0.5f;
                                    float push_x = nx * push_half;
                                    float push_y = ny * push_half;

                                    if (pbd_overlap_count[i] == 0)
                                    {
                                        pbd_touched_agents.push_back(i);
                                    }
                                    pbd_corr_x[i] += push_x;
                                    pbd_corr_y[i] += push_y;
                                    pbd_overlap_count[i]++;

                                    if (pbd_overlap_count[j] == 0)
                                    {
                                        pbd_touched_agents.push_back(j);
                                    }
                                    pbd_corr_x[j] -= push_x;
                                    pbd_corr_y[j] -= push_y;
                                    pbd_overlap_count[j]++;
                                }
                            }
                            else
                            {
                                bool is_static_i = (pair_flags & 1) != 0;
                                bool is_static_j = (pair_flags & 2) != 0;
                                bool soft_pair = (pair_flags & 4) != 0;

                                float share_i = 0.5f;
                                float share_j = 0.5f;
                                if ((pair_flags & 123) != 0)
                                {
                                    float w_i = is_static_i ? 0.0f : 1.0f;
                                    float w_j = is_static_j ? 0.0f : 1.0f;
                                    if ((pair_flags & 32) != 0)
                                    {
                                        w_i = 1.50f;
                                        w_j = 0.50f;
                                    }
                                    else if ((pair_flags & 64) != 0)
                                    {
                                        w_i = 0.50f;
                                        w_j = 1.50f;
                                    }
                                    else if ((pair_flags & 8) != 0)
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
                                    share_i = w_i / w_sum;
                                    share_j = w_j / w_sum;
                                }

                                float stiffness = soft_pair
                                    ? soft_stiffness_dt
                                    : MathUtils::interpolate_clamped(overlap_ratio, 0.06f, 0.24f, hard_min_stiffness_dt, hard_max_stiffness_dt);
                                float push = pen * stiffness;

                                if (!is_static_i)
                                {
                                    float push_i = push * share_i;
                                    if (pbd_overlap_count[i] == 0)
                                    {
                                        pbd_touched_agents.push_back(i);
                                    }
                                    pbd_corr_x[i] += nx * push_i;
                                    pbd_corr_y[i] += ny * push_i;
                                    pbd_overlap_count[i]++;
                                }
                                if (!is_static_j)
                                {
                                    float push_j = push * share_j;
                                    if (pbd_overlap_count[j] == 0)
                                    {
                                        pbd_touched_agents.push_back(j);
                                    }
                                    pbd_corr_x[j] -= nx * push_j;
                                    pbd_corr_y[j] -= ny * push_j;
                                    pbd_overlap_count[j]++;
                                }
                            }
                        }
                    }

                    int touched_count = pbd_touched_agents.size();
                    if (touched_count == 0)
                    {
                        break;
                    }

                    bool check_wall_clamp = iter + 1 < pbd_iterations;
                    for (int t = 0; t < touched_count; t++)
                    {
                        int idx = pbd_touched_agents[t];
                        int overlap_count = pbd_overlap_count[idx];
                        if (overlap_count > 0)
                        {
                            float divisor = 1.0f + 0.30f * (float)(overlap_count - 1);
                            float cx = pbd_corr_x[idx] / divisor;
                            float cy = pbd_corr_y[idx] / divisor;
                            float max_corr = pbd_max_corr[idx];
                            float corr_sqr = cx * cx + cy * cy;
                            if (corr_sqr > max_corr * max_corr && corr_sqr > 1e-12f)
                            {
                                float scale = max_corr / MathUtils::sqrt(corr_sqr);
                                cx *= scale;
                                cy *= scale;
                            }
                            pbd_pred_x[idx] += cx;
                            pbd_pred_y[idx] += cy;
                            pbd_last_overlap_count[idx] = MathUtils::max(pbd_last_overlap_count[idx], overlap_count);

                            if (check_wall_clamp && pbd_wall_contact[idx] != 0)
                            {
                                float dummy_bx = 0.0f;
                                float dummy_by = 0.0f;
                                if (ProjectAgentAgainstNavMeshWalls(
                                        pbd_pred_x[idx],
                                        pbd_pred_y[idx],
                                        agents[idx].current_triangle,
                                        navMesh,
                                        false,
                                        dummy_bx,
                                        dummy_by))
                                {
                                    pbd_wall_contact[idx] = 1;
                                }
                            }
                        }

                        pbd_corr_x[idx] = 0.0f;
                        pbd_corr_y[idx] = 0.0f;
                        pbd_overlap_count[idx] = 0;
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

                float sleep_disp_sqr = (!agents[i].followingPath && pbd_last_overlap_count[i] == 0) ? 1e-6f : 1e-10f;
                if (disp.length_squared() < sleep_disp_sqr && !force_walkable_check && agents[i].wall_contact_steps == 0)
                {
                    agents[i].finalVelocity = Float2(0.0f, 0.0f);
                    if (pbd_wall_contact[i] != 0)
                    {
                        agents[i].wall_contact_steps++;
                    }
                    else
                    {
                        agents[i].wall_contact_steps = 0;
                    }
                }
                else
                {
                    if (speed_delta_time > 0.0f && disp.length_squared() > speed_delta_time * speed_delta_time)
                    {
                        disp = disp.normalized() * speed_delta_time;
                        new_position = current_position + disp;
                    }

                    GetNearestWalkablePositionResult res = navMesh.TryMoveToWalkableAreaCached(new_position, agents[i].current_triangle);
                    if (res.wasMoved)
                    {
                        new_position = res.position;
                        agents[i].wall_contact_steps++;
                    }
                    else if (pbd_wall_contact[i] != 0)
                    {
                        agents[i].wall_contact_steps++;
                    }
                    else
                    {
                        agents[i].wall_contact_steps = 0;
                    }

                    realized = new_position - current_position;
                    Float2 velocity_sample = realized;
                    if (velocity_sample.length_squared() > speed_delta_time * speed_delta_time && speed_delta_time > 0.0f)
                    {
                        velocity_sample = velocity_sample.normalized() * speed_delta_time;
                    }

                    if (res.wasMoved && speed_delta_time > 0.0f && realized.length_squared() > speed_delta_time * speed_delta_time)
                    {
                        Float2 clamped_step = realized.normalized() * speed_delta_time;
                        Float2 clamped_pos = current_position + clamped_step;
                        bool clamped_walkable = navMesh.worldBounds.IsInside(clamped_pos) &&
                                                navMesh.FindUnwalkableTriangleForPoint(clamped_pos) == -1;
                        if (clamped_walkable)
                        {
                            realized = clamped_step;
                            agents[i].current_triangle = navMesh.FindWalkableTriangleForPoint(clamped_pos);
                        }
                        else
                        {
                            bool current_walkable = navMesh.worldBounds.IsInside(current_position) &&
                                                    navMesh.FindUnwalkableTriangleForPoint(current_position) == -1;
                            if (!current_walkable)
                            {
                                realized = clamped_step;
                                agents[i].current_triangle = -1;
                            }
                            else
                            {
                                Float2 slide_probe = current_position + clamped_step * 0.45f;
                                GetNearestWalkablePositionResult slide_res = navMesh.TryMoveToWalkableAreaCached(slide_probe, agents[i].current_triangle);
                                Float2 slide_step = slide_res.position - current_position;
                                bool slide_valid =
                                    slide_step.length_squared() <= speed_delta_time * speed_delta_time &&
                                    navMesh.worldBounds.IsInside(slide_res.position) &&
                                    navMesh.FindUnwalkableTriangleForPoint(slide_res.position) == -1;
                                if (slide_valid)
                                {
                                    realized = slide_step;
                                    velocity_sample = slide_step;
                                }
                                else
                                {
                                    realized = Float2(0.0f, 0.0f);
                                    velocity_sample = Float2(0.0f, 0.0f);
                                    agents[i].current_triangle = navMesh.FindWalkableTriangleForPoint(current_position);
                                }
                            }
                        }
                    }

                    agents[i].finalVelocity = (agents[i].finalVelocity * prev_dt_ratio) * vel_feedback_dt + velocity_sample * (1.0f - vel_feedback_dt);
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
                            int wp_count = agents[i].waypoints.size();
                            Float2 last_wp = (wp_count > 0) ? agents[i].waypoints[wp_count - 1] : agents[i].destination;
                            bool dest_unwalkable = navMesh.IsDestinationUnreachableOrUnwalkable(agentPositions[i], agents[i].destination);
                            bool last_wp_is_goal =
                                (wp_count > 0) &&
                                (((last_wp - agents[i].destination).length_squared() <= 1.0f) || dest_unwalkable);
                            bool flow_goal_direct = false;
                            if (!last_wp_is_goal && IsFlowFieldAgent(i))
                            {
                                int slot = flow_field_manager.goal_slot_by_agent[i];
                                Float2 resolved_goal = flow_field_manager.agent_resolved_goal[i];
                                int cur_tri = agents[i].current_triangle;
                                int cost_count = flow_field_manager.flow_fields[slot].triangle_cost.size();
                                if (cur_tri >= 0 &&
                                    cur_tri < cost_count &&
                                    flow_field_manager.flow_fields[slot].IsTriangleCovered(cur_tri) &&
                                    flow_field_manager.flow_fields[slot].triangle_cost[cur_tri] <= 40.0f)
                                {
                                    Float2 to_goal = resolved_goal - agentPositions[i];
                                    float to_goal_len_sqr = to_goal.length_squared();
                                    Float2 pulled_goal = resolved_goal;
                                    if (to_goal_len_sqr > 0.01f)
                                    {
                                        float to_goal_len = MathUtils::sqrt(to_goal_len_sqr);
                                        float pull_distance = MathUtils::min(0.05f, to_goal_len * 0.25f);
                                        pulled_goal = resolved_goal - to_goal * (pull_distance / to_goal_len);
                                    }
                                    flow_goal_direct = navMesh.CanPointsBeReachedInStraightLine(agentPositions[i], pulled_goal);
                                }
                            }

                            bool can_reach_last_wp = false;
                            if (last_wp_is_goal)
                            {
                                Float2 to_target = last_wp - agentPositions[i];
                                float to_target_len_sqr = to_target.length_squared();
                                Float2 pulled_target = last_wp;
                                if (to_target_len_sqr > 0.01f)
                                {
                                    float to_target_len = MathUtils::sqrt(to_target_len_sqr);
                                    float pull_distance = MathUtils::min(0.05f, to_target_len * 0.25f);
                                    pulled_target = last_wp - to_target * (pull_distance / to_target_len);
                                }
                                can_reach_last_wp = navMesh.CanPointsBeReachedInStraightLine(agentPositions[i], pulled_target);
                            }

                            if ((last_wp_is_goal && can_reach_last_wp) || flow_goal_direct)
                            {
                                agents[i].followingPath = false;
                                agents[i].destinationUpdateNeeded = false;
                                agents[i].searchPathLater = false;
                                agents[i].currentWaypointIndex = wp_count;
                                agents[i].pathVelocity = Float2(0.0f, 0.0f);
                                agents[i].pathMovementFailuresCount = 0;
                                if (i < (int)flow_field_manager.goal_slot_by_agent.size())
                                {
                                    flow_field_manager.goal_slot_by_agent[i] = -1;
                                }
                            }
                            else if (!last_wp_is_goal && !flow_goal_direct)
                            {
                                agents[i].destinationUpdateNeeded = true;
                            }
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
