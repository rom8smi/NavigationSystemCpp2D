#include "damped_crowd_solver.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    DampedCrowdSolver::DampedCrowdSolver()
    {
        epsilon = 0.001f;
        damped_last_delta_time = 0.0f;
    }

    void DampedCrowdSolver::AccumulateDampedOverlapAvoidance(
        const Float2 &relative,
        float distance_square,
        float radii_sum,
        bool is_soft_avoidance,
        float slip_strength,
        const Float2 &right_dir,
        float epsilon,
        int agent_index,
        int neighbour_index,
        Float2 &avoidance_velocity,
        Float2 &soft_avoidance_velocity,
        bool &has_soft_avoidance,
        float &power_factor_sum)
    {
        if (distance_square < epsilon)
        {
            distance_square = epsilon;
        }

        float distance = MathUtils::sqrt(distance_square);
        float inverse_distance = 1.0f / distance;
        Float2 normal = Float2(relative.x * inverse_distance, relative.y * inverse_distance);
        float overlap_ratio = MathUtils::clamp01((radii_sum - distance) / radii_sum);

        if (is_soft_avoidance)
        {
            soft_avoidance_velocity += normal * (0.35f + 0.65f * overlap_ratio);
            has_soft_avoidance = true;
        }
        else
        {
            float overlap_sqr = overlap_ratio * overlap_ratio;
            float weight = 9.0f * overlap_ratio + 55.0f * overlap_sqr + 260.0f * overlap_sqr * overlap_ratio;
            avoidance_velocity += normal * weight;
            power_factor_sum += weight;
            if (slip_strength > 0.0f)
            {
                float lateral = relative.x * right_dir.x + relative.y * right_dir.y;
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
                    side_sign = (((agent_index + neighbour_index) & 1) == 0) ? 1.0f : -1.0f;
                }
                float slip_mag = slip_strength * MathUtils::min(weight, 1.8f);
                avoidance_velocity += right_dir * (side_sign * slip_mag);
            }
        }
    }

    void DampedCrowdSolver::CalculateDampedFinalVelocities(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        NavMesh &navMesh,
        float deltaTime,
        int i,
        bool force_walkable_check,
        float prev_dt_ratio,
        float dt_scale,
        bool is_unit_dt,
        float density_decay_dt,
        bool blocked_by_arrived)
    {
        float previous_density = agents[i].density;
        float density = MathUtils::clamp01(agents[i].powerFactorSum / 12.0f);
        density = density_decay_dt * previous_density + (1.0f - density_decay_dt) * density;
        agents[i].density = density;

        Float2 final_velocity = agents[i].finalVelocity * prev_dt_ratio;
        if (agents[i].powerFactorSum > 0.0f && agents[i].localAvoidanceVelocity.length_squared() > 1e-8f)
        {
            Float2 avoid_dir = agents[i].localAvoidanceVelocity.normalized();
            float inward = -(final_velocity.x * avoid_dir.x + final_velocity.y * avoid_dir.y);
            if (inward > 0.0f)
            {
                float arrest = MathUtils::clamp01(agents[i].powerFactorSum / 4.0f) * 0.45f * (1.0f - 0.5f * density);
                final_velocity += avoid_dir * (inward * arrest);
            }
        }

        float base_smoothing = MathUtils::interpolate_clamped(density, 0.0f, 1.0f, 0.78f, 0.93f);
        float current_velocity_smoothing_factor = is_unit_dt ? base_smoothing : MathUtils::pow(base_smoothing, dt_scale);

        float speed_delta_time = agents[i].speed * deltaTime;
        Float2 desired_velocity = agents[i].pathVelocity + agents[i].localAvoidanceVelocity;
        float desired_len_sqr = desired_velocity.length_squared();

        if (desired_len_sqr <= 1e-8f)
        {
            final_velocity = final_velocity * current_velocity_smoothing_factor;
            if (final_velocity.length_squared() < 1e-8f)
            {
                final_velocity = Float2(0.0f, 0.0f);
                if (!force_walkable_check && agents[i].wall_contact_steps == 0)
                {
                    agents[i].finalVelocity = Float2(0.0f, 0.0f);
                    damped_crowd_arrive_time[i] = 0.0f;
                    return;
                }
            }
        }
        else
        {
            Float2 target_step = desired_len_sqr > 1.0f
                ? (desired_velocity.normalized() * speed_delta_time)
                : (desired_velocity * speed_delta_time);
            final_velocity = final_velocity * current_velocity_smoothing_factor +
                             target_step * (1.0f - current_velocity_smoothing_factor);
        }

        Float2 current_position = agentPositions[i];
        Float2 new_position = current_position + final_velocity;
        GetNearestWalkablePositionResult get_nearest_walkable_position_result = navMesh.TryMoveToWalkableAreaCached(new_position, agents[i].current_triangle);

        if (get_nearest_walkable_position_result.wasMoved)
        {
            new_position = get_nearest_walkable_position_result.position;
            agents[i].wall_contact_steps++;
        }
        else
        {
            agents[i].wall_contact_steps = 0;
        }

        Float2 realized = new_position - current_position;
        Float2 velocity_sample = realized;
        if (speed_delta_time > 0.0f && velocity_sample.length_squared() > speed_delta_time * speed_delta_time)
        {
            velocity_sample = velocity_sample.normalized() * speed_delta_time;
        }

        if (get_nearest_walkable_position_result.wasMoved &&
            speed_delta_time > 0.0f &&
            realized.length_squared() > speed_delta_time * speed_delta_time)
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

        final_velocity = velocity_sample;
        agents[i].finalVelocity = velocity_sample;
        agentPositions[i] = current_position + realized;

        if (agents[i].followingPath && !agents[i].destinationUpdateNeeded)
        {
            float forward_disp = final_velocity.x * agents[i].pathVelocity.x + final_velocity.y * agents[i].pathVelocity.y;
            if (blocked_by_arrived && forward_disp < 0.35f * speed_delta_time)
            {
                damped_crowd_arrive_time[i] += deltaTime;
                if (damped_crowd_arrive_time[i] >= 0.22f)
                {
                    int wp_count = agents[i].waypoints.size();
                    Float2 last_wp = (wp_count > 0) ? agents[i].waypoints[wp_count - 1] : agents[i].destination;
                    bool last_wp_is_goal =
                        (wp_count > 0) &&
                        (((last_wp - agents[i].destination).length_squared() <= 1.0f) ||
                         navMesh.IsDestinationUnreachableOrUnwalkable(agentPositions[i], agents[i].destination));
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

                    if (last_wp_is_goal && can_reach_last_wp)
                    {
                        agents[i].followingPath = false;
                        agents[i].currentWaypointIndex = wp_count;
                        agents[i].pathVelocity = Float2(0.0f, 0.0f);
                        agents[i].pathMovementFailuresCount = 0;
                    }
                    else if (!last_wp_is_goal)
                    {
                        agents[i].destinationUpdateNeeded = true;
                    }
                    damped_crowd_arrive_time[i] = 0.0f;
                }
            }
            else
            {
                damped_crowd_arrive_time[i] = MathUtils::max(0.0f, damped_crowd_arrive_time[i] - 2.0f * deltaTime);
            }
        }
        else
        {
            damped_crowd_arrive_time[i] = 0.0f;
        }
    }

    void DampedCrowdSolver::CalculateVelocitiesDirect(
        CrowdSpatialGrid &spatial_grid,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime,
        bool force_walkable_check)
    {
        int agents_count = agents.size();
        float inverse_delta_time = deltaTime > 1e-6f ? (1.0f / deltaTime) : 0.0f;
        float prev_inverse_delta_time = damped_last_delta_time > 1e-6f ? (1.0f / damped_last_delta_time) : inverse_delta_time;
        spatial_grid.PopulateAgentGridCache(agents, agentPositions, agentTypes, prev_inverse_delta_time);
        float prev_dt_ratio = damped_last_delta_time > 1e-6f ? MathUtils::clamp(deltaTime / damped_last_delta_time, 0.25f, 4.0f) : 1.0f;
        float dt_scale = MathUtils::clamp(deltaTime * 60.0f, 0.20f, 2.0f);
        bool is_unit_dt = MathUtils::abs(dt_scale - 1.0f) < 1e-4f;
        float density_decay_dt = is_unit_dt ? 0.90f : MathUtils::pow(0.90f, dt_scale);

        int prev_arrive_count = damped_crowd_arrive_time.size();
        damped_crowd_arrive_time.resize(agents_count);
        for (int a = prev_arrive_count; a < agents_count; a++)
        {
            damped_crowd_arrive_time[a] = 0.0f;
        }

        for (int i = 0; i < agents_count; i++)
        {
            int agent_type_index = agents[i].agentTypeIndex;
            if (!agentTypes[agent_type_index].isStatic)
            {
                Float2 agent_position = agentPositions[i];
                float radius = spatial_grid.grid_agent_radius[i];
                Float2 path_dir = agents[i].pathVelocity;
                Float2 right_dir = Float2(path_dir.y, -path_dir.x);
                float agent_speed = agents[i].speed;
                bool has_path_dir = agents[i].followingPath && path_dir.length_squared() > 0.25f;
                float my_vel_sqr = spatial_grid.grid_agent_vel_x[i] * spatial_grid.grid_agent_vel_x[i] +
                                   spatial_grid.grid_agent_vel_y[i] * spatial_grid.grid_agent_vel_y[i];
                bool is_stalled_i = my_vel_sqr < 0.09f * agent_speed * agent_speed;
                int waypoints_count_i = agents[i].waypoints.size();
                bool on_final_waypoint_i =
                    agents[i].followingPath &&
                    !agents[i].destinationUpdateNeeded &&
                    waypoints_count_i > 0 &&
                    agents[i].currentWaypointIndex + 1 >= waypoints_count_i;
                bool blocked_by_arrived = false;
                Float2 to_destination = agents[i].destination - agent_position;
                float dist_to_dest_sqr = to_destination.length_squared();
                float destination_min_sqr = 4.0f * radius * radius;
                bool can_predict_avoidance =
                    agents[i].followingPath &&
                    agents[i].powerFactorSum == 0.0f &&
                    agents[i].density < 0.15f &&
                    agents[i].wall_contact_steps == 0 &&
                    agent_speed > 0.001f &&
                    path_dir.length_squared() > 0.5f &&
                    dist_to_dest_sqr > destination_min_sqr;

                Float2 avoidance_velocity = Float2(0.0f, 0.0f);
                Float2 soft_avoidance_velocity = Float2(0.0f, 0.0f);
                bool has_soft_avoidance = false;
                float power_factor_sum = 0.0f;

                if (!can_predict_avoidance)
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
                                float slip_strength = 0.0f;
                                if (has_path_dir &&
                                    spatial_grid.grid_agent_is_soft[j] == 0 &&
                                    spatial_grid.grid_agent_is_static[j] == 0)
                                {
                                    if (agents[j].followingPath)
                                    {
                                        float path_dot = path_dir.x * agents[j].pathVelocity.x + path_dir.y * agents[j].pathVelocity.y;
                                        if (path_dot < -0.2f)
                                        {
                                            slip_strength = 0.30f;
                                        }
                                        else if (path_dot >= 0.2f)
                                        {
                                            float other_vel_sqr = spatial_grid.grid_agent_vel_x[j] * spatial_grid.grid_agent_vel_x[j] +
                                                                  spatial_grid.grid_agent_vel_y[j] * spatial_grid.grid_agent_vel_y[j];
                                            bool is_stalled_other = other_vel_sqr < 0.09f * agents[j].speed * agents[j].speed;
                                            if (is_stalled_i || is_stalled_other)
                                            {
                                                slip_strength = 0.24f;
                                            }
                                        }
                                    }
                                    else
                                    {
                                        slip_strength = 0.26f;
                                        if (on_final_waypoint_i &&
                                            !blocked_by_arrived &&
                                            agents[i].waypoints.size() > 0 &&
                                            agents[j].waypoints.size() > 0 &&
                                            !agents[j].destinationUpdateNeeded &&
                                            !agents[j].searchPathLater &&
                                            (agents[i].destination - agents[j].destination).length_squared() <= 0.0625f &&
                                            (agents[i].waypoints[agents[i].waypoints.size() - 1] - agents[j].waypoints[agents[j].waypoints.size() - 1]).length_squared() <= 1.0f)
                                        {
                                            float forward_dot = -(relative.x * path_dir.x + relative.y * path_dir.y);
                                            if (forward_dot > 0.0f && forward_dot * forward_dot > 0.1225f * distance_square)
                                            {
                                                blocked_by_arrived = true;
                                            }
                                        }
                                    }
                                }
                                AccumulateDampedOverlapAvoidance(
                                    relative,
                                    distance_square,
                                    radii_sum,
                                    spatial_grid.grid_agent_is_soft[j] != 0,
                                    slip_strength,
                                    right_dir,
                                    epsilon,
                                    i,
                                    j,
                                    avoidance_velocity,
                                    soft_avoidance_velocity,
                                    has_soft_avoidance,
                                    power_factor_sum);
                            }
                        }
                    }
                }
                else
                {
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
                    float predictive_lateral_steer = 0.0f;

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
                                float slip_strength = 0.0f;
                                if (has_path_dir &&
                                    spatial_grid.grid_agent_is_soft[j] == 0 &&
                                    spatial_grid.grid_agent_is_static[j] == 0)
                                {
                                    if (agents[j].followingPath)
                                    {
                                        float path_dot = path_dir.x * agents[j].pathVelocity.x + path_dir.y * agents[j].pathVelocity.y;
                                        if (path_dot < -0.2f)
                                        {
                                            slip_strength = 0.30f;
                                        }
                                        else if (path_dot >= 0.2f)
                                        {
                                            float other_vel_sqr = spatial_grid.grid_agent_vel_x[j] * spatial_grid.grid_agent_vel_x[j] +
                                                                  spatial_grid.grid_agent_vel_y[j] * spatial_grid.grid_agent_vel_y[j];
                                            bool is_stalled_other = other_vel_sqr < 0.09f * agents[j].speed * agents[j].speed;
                                            if (is_stalled_i || is_stalled_other)
                                            {
                                                slip_strength = 0.24f;
                                            }
                                        }
                                    }
                                    else
                                    {
                                        slip_strength = 0.26f;
                                        if (on_final_waypoint_i &&
                                            !blocked_by_arrived &&
                                            agents[i].waypoints.size() > 0 &&
                                            agents[j].waypoints.size() > 0 &&
                                            !agents[j].destinationUpdateNeeded &&
                                            !agents[j].searchPathLater &&
                                            (agents[i].destination - agents[j].destination).length_squared() <= 0.0625f &&
                                            (agents[i].waypoints[agents[i].waypoints.size() - 1] - agents[j].waypoints[agents[j].waypoints.size() - 1]).length_squared() <= 1.0f)
                                        {
                                            float forward_dot = -(relative.x * path_dir.x + relative.y * path_dir.y);
                                            if (forward_dot > 0.0f && forward_dot * forward_dot > 0.1225f * distance_square)
                                            {
                                                blocked_by_arrived = true;
                                            }
                                        }
                                    }
                                }
                                AccumulateDampedOverlapAvoidance(
                                    relative,
                                    distance_square,
                                    radii_sum,
                                    spatial_grid.grid_agent_is_soft[j] != 0,
                                    slip_strength,
                                    right_dir,
                                    epsilon,
                                    i,
                                    j,
                                    avoidance_velocity,
                                    soft_avoidance_velocity,
                                    has_soft_avoidance,
                                    power_factor_sum);
                            }
                            else if (power_factor_sum == 0.0f &&
                                     !has_soft_avoidance &&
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

                    if (power_factor_sum == 0.0f &&
                        !has_soft_avoidance &&
                        predictive_lateral_steer != 0.0f)
                    {
                        float clamped_steer = MathUtils::clamp(predictive_lateral_steer * agent_predict_scale, -1.0f, 1.0f);
                        avoidance_velocity = right_dir * clamped_steer;
                    }
                }

                if (has_soft_avoidance)
                {
                    soft_avoidance_velocity.normalize();
                    soft_avoidance_velocity = soft_avoidance_velocity * (agents[i].pathVelocity.length() * 0.8f);
                    avoidance_velocity += soft_avoidance_velocity;
                }

                agents[i].localAvoidanceVelocity = avoidance_velocity;
                agents[i].powerFactorSum = power_factor_sum;
                CalculateDampedFinalVelocities(
                    agents,
                    agentPositions,
                    navMesh,
                    deltaTime,
                    i,
                    force_walkable_check,
                    prev_dt_ratio,
                    dt_scale,
                    is_unit_dt,
                    density_decay_dt,
                    blocked_by_arrived);
            }
        }

        damped_last_delta_time = deltaTime;
    }

    void DampedCrowdSolver::CalculateVelocitiesWithSpatialGrid(
        CrowdSpatialGrid &spatial_grid,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime,
        bool force_walkable_check)
    {
        int agents_count = agents.size();
        float inverse_delta_time = deltaTime > 1e-6f ? (1.0f / deltaTime) : 0.0f;
        float prev_inverse_delta_time = damped_last_delta_time > 1e-6f ? (1.0f / damped_last_delta_time) : inverse_delta_time;
        spatial_grid.PopulateAgentGridCache(agents, agentPositions, agentTypes, prev_inverse_delta_time);
        float prev_dt_ratio = damped_last_delta_time > 1e-6f ? MathUtils::clamp(deltaTime / damped_last_delta_time, 0.25f, 4.0f) : 1.0f;
        float dt_scale = MathUtils::clamp(deltaTime * 60.0f, 0.20f, 2.0f);
        bool is_unit_dt = MathUtils::abs(dt_scale - 1.0f) < 1e-4f;
        float density_decay_dt = is_unit_dt ? 0.90f : MathUtils::pow(0.90f, dt_scale);

        int prev_arrive_count = damped_crowd_arrive_time.size();
        damped_crowd_arrive_time.resize(agents_count);
        for (int a = prev_arrive_count; a < agents_count; a++)
        {
            damped_crowd_arrive_time[a] = 0.0f;
        }

        int non_empty_count = spatial_grid.grid_non_empty_buckets.size();
        for (int nb_idx = 0; nb_idx < non_empty_count; nb_idx++)
        {
            int b = spatial_grid.grid_non_empty_buckets[nb_idx];
            int b_start = spatial_grid.grid_bucket_starts[b];
            int b_end = spatial_grid.grid_bucket_starts[b + 1];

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
                if (spatial_grid.grid_agent_is_static[i] == 0)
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

                    bool skip_idle =
                        !force_walkable_check &&
                        agents[i].wall_contact_steps == 0 &&
                        spatial_grid.grid_agent_is_active[i] == 0 &&
                        any_active == 0;

                    if (skip_idle)
                    {
                        agents[i].localAvoidanceVelocity = Float2(0.0f, 0.0f);
                        agents[i].powerFactorSum = 0.0f;
                        agents[i].finalVelocity = Float2(0.0f, 0.0f);
                        if (agents[i].density > 0.0f)
                        {
                            agents[i].density = density_decay_dt * agents[i].density;
                            if (agents[i].density < 1e-6f)
                            {
                                agents[i].density = 0.0f;
                            }
                        }
                        damped_crowd_arrive_time[i] = 0.0f;
                    }
                    else
                    {
                        Float2 agent_position = Float2(spatial_grid.grid_sorted_pos_x[slot_i], spatial_grid.grid_sorted_pos_y[slot_i]);
                        float radius = spatial_grid.grid_sorted_radius[slot_i];
                        float max_overlap_rad = radius + spatial_grid.grid_max_radius;
                        float max_overlap_sqr = max_overlap_rad * max_overlap_rad;

                        Float2 path_dir = agents[i].pathVelocity;
                        Float2 right_dir = Float2(path_dir.y, -path_dir.x);
                        float agent_speed = agents[i].speed;
                        bool has_path_dir = agents[i].followingPath && path_dir.length_squared() > 0.25f;
                        float my_vel_sqr = spatial_grid.grid_sorted_vel_x[slot_i] * spatial_grid.grid_sorted_vel_x[slot_i] +
                                           spatial_grid.grid_sorted_vel_y[slot_i] * spatial_grid.grid_sorted_vel_y[slot_i];
                        bool is_stalled_i = my_vel_sqr < 0.09f * agent_speed * agent_speed;
                        int waypoints_count_i = agents[i].waypoints.size();
                        bool on_final_waypoint_i =
                            agents[i].followingPath &&
                            !agents[i].destinationUpdateNeeded &&
                            waypoints_count_i > 0 &&
                            agents[i].currentWaypointIndex + 1 >= waypoints_count_i;
                        bool blocked_by_arrived = false;
                        Float2 to_destination = agents[i].destination - agent_position;
                        float dist_to_dest_sqr = to_destination.length_squared();
                        float destination_min_sqr = 4.0f * radius * radius;
                        bool can_predict_avoidance =
                            agents[i].followingPath &&
                            agents[i].powerFactorSum == 0.0f &&
                            agents[i].density < 0.15f &&
                            agents[i].wall_contact_steps == 0 &&
                            agent_speed > 0.001f &&
                            path_dir.length_squared() > 0.5f &&
                            dist_to_dest_sqr > destination_min_sqr;

                        Float2 avoidance_velocity = Float2(0.0f, 0.0f);
                        Float2 soft_avoidance_velocity = Float2(0.0f, 0.0f);
                        bool has_soft_avoidance = false;
                        float power_factor_sum = 0.0f;

                        for (int n = 0; n < nb_count; n++)
                        {
                            int slot_start = nb_start[n];
                            int slot_end = nb_end[n];
                            int target_cell_x = nb_cx[n];
                            int target_cell_y = nb_cy[n];
                            bool nb_is_single = nb_single[n] != 0;

                            for (int slot = slot_start; slot < slot_end; slot++)
                            {
                                if (nb_is_single ||
                                    (spatial_grid.grid_sorted_cell_x[slot] == target_cell_x &&
                                     spatial_grid.grid_sorted_cell_y[slot] == target_cell_y))
                                {
                                    float rel_x = agent_position.x - spatial_grid.grid_sorted_pos_x[slot];
                                    float rel_y = agent_position.y - spatial_grid.grid_sorted_pos_y[slot];
                                    float distance_square = rel_x * rel_x + rel_y * rel_y;
                                    if (distance_square < max_overlap_sqr)
                                    {
                                        int neighbour = spatial_grid.grid_sorted_agents[slot];
                                        if (neighbour != i)
                                        {
                                            float radii_sum = radius + spatial_grid.grid_sorted_radius[slot];
                                            float radii_sum_square = radii_sum * radii_sum;
                                            if (distance_square < radii_sum_square)
                                            {
                                                Float2 relative = Float2(rel_x, rel_y);
                                                unsigned char is_soft_other = spatial_grid.grid_sorted_is_soft[slot];
                                                float slip_strength = 0.0f;
                                                if (has_path_dir &&
                                                    is_soft_other == 0 &&
                                                    spatial_grid.grid_agent_is_static[neighbour] == 0)
                                                {
                                                    if (agents[neighbour].followingPath)
                                                    {
                                                        float path_dot = path_dir.x * agents[neighbour].pathVelocity.x + path_dir.y * agents[neighbour].pathVelocity.y;
                                                        if (path_dot < -0.2f)
                                                        {
                                                            slip_strength = 0.30f;
                                                        }
                                                        else if (path_dot >= 0.2f)
                                                        {
                                                            float other_vel_x = spatial_grid.grid_sorted_vel_x[slot];
                                                            float other_vel_y = spatial_grid.grid_sorted_vel_y[slot];
                                                            float other_vel_sqr = other_vel_x * other_vel_x + other_vel_y * other_vel_y;
                                                            bool is_stalled_other = other_vel_sqr < 0.09f * agents[neighbour].speed * agents[neighbour].speed;
                                                            if (is_stalled_i || is_stalled_other)
                                                            {
                                                                slip_strength = 0.24f;
                                                            }
                                                        }
                                                    }
                                                    else
                                                    {
                                                        slip_strength = 0.26f;
                                                        if (on_final_waypoint_i &&
                                                            !blocked_by_arrived &&
                                                            agents[i].waypoints.size() > 0 &&
                                                            agents[neighbour].waypoints.size() > 0 &&
                                                            !agents[neighbour].destinationUpdateNeeded &&
                                                            !agents[neighbour].searchPathLater &&
                                                            (agents[i].destination - agents[neighbour].destination).length_squared() <= 0.0625f &&
                                                            (agents[i].waypoints[agents[i].waypoints.size() - 1] - agents[neighbour].waypoints[agents[neighbour].waypoints.size() - 1]).length_squared() <= 1.0f)
                                                        {
                                                            float forward_dot = -(relative.x * path_dir.x + relative.y * path_dir.y);
                                                            if (forward_dot > 0.0f && forward_dot * forward_dot > 0.1225f * distance_square)
                                                            {
                                                                blocked_by_arrived = true;
                                                            }
                                                        }
                                                    }
                                                }
                                                AccumulateDampedOverlapAvoidance(
                                                    relative,
                                                    distance_square,
                                                    radii_sum,
                                                    is_soft_other != 0,
                                                    slip_strength,
                                                    right_dir,
                                                    epsilon,
                                                    i,
                                                    neighbour,
                                                    avoidance_velocity,
                                                    soft_avoidance_velocity,
                                                    has_soft_avoidance,
                                                    power_factor_sum);
                                            }
                                        }
                                    }
                                }
                            }
                        }

                        if (can_predict_avoidance &&
                            power_factor_sum == 0.0f &&
                            !has_soft_avoidance)
                        {
                            float my_vx = path_dir.x * agent_speed;
                            float my_vy = path_dir.y * agent_speed;
                            int sector = CrowdSpatialGrid::ComputeVelocitySector16(my_vx, my_vy);
                            uint16_t opposing_mask = CrowdSpatialGrid::ComputeOpposingSectorMask16(sector);

                            if ((combined_dir_mask & opposing_mask) != 0)
                            {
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
                                float predictive_lateral_steer = 0.0f;

                                spatial_grid.EvaluateHoistedCpaAvoidance(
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
                                    false,
                                    predictive_lateral_steer);

                                if (predictive_lateral_steer != 0.0f)
                                {
                                    float clamped_steer = MathUtils::clamp(predictive_lateral_steer * agent_predict_scale, -1.0f, 1.0f);
                                    avoidance_velocity = right_dir * clamped_steer;
                                }
                            }
                        }

                        if (has_soft_avoidance)
                        {
                            soft_avoidance_velocity.normalize();
                            soft_avoidance_velocity = soft_avoidance_velocity * (agents[i].pathVelocity.length() * 0.8f);
                            avoidance_velocity += soft_avoidance_velocity;
                        }

                        agents[i].localAvoidanceVelocity = avoidance_velocity;
                        agents[i].powerFactorSum = power_factor_sum;
                        CalculateDampedFinalVelocities(
                            agents,
                            agentPositions,
                            navMesh,
                            deltaTime,
                            i,
                            force_walkable_check,
                            prev_dt_ratio,
                            dt_scale,
                            is_unit_dt,
                            density_decay_dt,
                            blocked_by_arrived);
                    }
                }
            }
        }

        damped_last_delta_time = deltaTime;
    }
}
