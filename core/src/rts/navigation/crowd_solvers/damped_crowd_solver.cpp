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
                if (!force_walkable_check)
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
            final_velocity = new_position - current_position;

            if (final_velocity.length_squared() > speed_delta_time * speed_delta_time)
            {
                final_velocity = final_velocity.normalized() * speed_delta_time;
            }
            agents[i].wall_contact_steps++;
        }
        else
        {
            agents[i].wall_contact_steps = 0;
        }

        agents[i].finalVelocity = final_velocity;
        agentPositions[i] += final_velocity;

        if (agents[i].followingPath && !agents[i].destinationUpdateNeeded)
        {
            float forward_disp = final_velocity.x * agents[i].pathVelocity.x + final_velocity.y * agents[i].pathVelocity.y;
            if (blocked_by_arrived && forward_disp < 0.35f * speed_delta_time)
            {
                damped_crowd_arrive_time[i] += deltaTime;
                if (damped_crowd_arrive_time[i] >= 0.22f)
                {
                    agents[i].followingPath = false;
                    agents[i].currentWaypointIndex = agents[i].waypoints.size();
                    agents[i].pathVelocity = Float2(0.0f, 0.0f);
                    agents[i].pathMovementFailuresCount = 0;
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
        spatial_grid.PopulateAgentGridCache(agents, agentTypes, prev_inverse_delta_time);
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
                                            agents[j].waypoints.size() > 0 &&
                                            !agents[j].destinationUpdateNeeded &&
                                            !agents[j].searchPathLater &&
                                            (agents[i].destination - agents[j].destination).length_squared() <= 0.0625f)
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
                                            agents[j].waypoints.size() > 0 &&
                                            !agents[j].destinationUpdateNeeded &&
                                            !agents[j].searchPathLater &&
                                            (agents[i].destination - agents[j].destination).length_squared() <= 0.0625f)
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
        spatial_grid.PopulateAgentGridCache(agents, agentTypes, prev_inverse_delta_time);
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
                int cell_x = spatial_grid.grid_agent_cell_x[i];
                int cell_y = spatial_grid.grid_agent_cell_y[i];

                bool skip_idle = false;
                if (!force_walkable_check && spatial_grid.grid_agent_is_active[i] == 0)
                {
                    bool any_active_bucket = false;
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int target_cell_x = cell_x + dx;
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int target_cell_y = cell_y + dy;
                            int bucket = CrowdSpatialGrid::HashGridCell(target_cell_x, target_cell_y, spatial_grid.grid_bucket_mask);
                            if (spatial_grid.grid_bucket_has_active[bucket] != 0)
                            {
                                any_active_bucket = true;
                                break;
                            }
                        }
                        if (any_active_bucket)
                        {
                            break;
                        }
                    }
                    if (!any_active_bucket)
                    {
                        skip_idle = true;
                    }
                }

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
                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int target_cell_x = cell_x + dx;
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int target_cell_y = cell_y + dy;
                            int bucket = CrowdSpatialGrid::HashGridCell(target_cell_x, target_cell_y, spatial_grid.grid_bucket_mask);
                            int slot_start = spatial_grid.grid_bucket_starts[bucket];
                            int slot_end = spatial_grid.grid_bucket_starts[bucket + 1];

                            for (int slot = slot_start; slot < slot_end; slot++)
                            {
                                int neighbour = spatial_grid.grid_sorted_agents[slot];
                                if (neighbour != i &&
                                    spatial_grid.grid_sorted_cell_x[slot] == target_cell_x &&
                                    spatial_grid.grid_sorted_cell_y[slot] == target_cell_y)
                                {
                                    Float2 relative = agent_position - agentPositions[neighbour];
                                    float distance_square = relative.length_squared();
                                    float radii_sum = radius + spatial_grid.grid_sorted_radius[slot];
                                    float radii_sum_square = radii_sum * radii_sum;
                                    if (distance_square < radii_sum_square)
                                    {
                                        float slip_strength = 0.0f;
                                        if (has_path_dir &&
                                            spatial_grid.grid_agent_is_soft[neighbour] == 0 &&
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
                                                    float other_vel_sqr = spatial_grid.grid_agent_vel_x[neighbour] * spatial_grid.grid_agent_vel_x[neighbour] +
                                                                          spatial_grid.grid_agent_vel_y[neighbour] * spatial_grid.grid_agent_vel_y[neighbour];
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
                                                    agents[neighbour].waypoints.size() > 0 &&
                                                    !agents[neighbour].destinationUpdateNeeded &&
                                                    !agents[neighbour].searchPathLater &&
                                                    (agents[i].destination - agents[neighbour].destination).length_squared() <= 0.0625f)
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
                                            spatial_grid.grid_agent_is_soft[neighbour] != 0,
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

                    for (int dx = -1; dx <= 1; dx++)
                    {
                        int target_cell_x = cell_x + dx;
                        for (int dy = -1; dy <= 1; dy++)
                        {
                            int target_cell_y = cell_y + dy;
                            int bucket = CrowdSpatialGrid::HashGridCell(target_cell_x, target_cell_y, spatial_grid.grid_bucket_mask);
                            int slot_start = spatial_grid.grid_bucket_starts[bucket];
                            int slot_end = spatial_grid.grid_bucket_starts[bucket + 1];

                            for (int slot = slot_start; slot < slot_end; slot++)
                            {
                                int neighbour = spatial_grid.grid_sorted_agents[slot];
                                if (neighbour != i &&
                                    spatial_grid.grid_sorted_cell_x[slot] == target_cell_x &&
                                    spatial_grid.grid_sorted_cell_y[slot] == target_cell_y)
                                {
                                    Float2 relative = agent_position - agentPositions[neighbour];
                                    float distance_square = relative.length_squared();
                                    float radii_sum = radius + spatial_grid.grid_sorted_radius[slot];
                                    float radii_sum_square = radii_sum * radii_sum;

                                    if (distance_square < radii_sum_square)
                                    {
                                        float slip_strength = 0.0f;
                                        if (has_path_dir &&
                                            spatial_grid.grid_agent_is_soft[neighbour] == 0 &&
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
                                                    float other_vel_sqr = spatial_grid.grid_agent_vel_x[neighbour] * spatial_grid.grid_agent_vel_x[neighbour] +
                                                                          spatial_grid.grid_agent_vel_y[neighbour] * spatial_grid.grid_agent_vel_y[neighbour];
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
                                                    agents[neighbour].waypoints.size() > 0 &&
                                                    !agents[neighbour].destinationUpdateNeeded &&
                                                    !agents[neighbour].searchPathLater &&
                                                    (agents[i].destination - agents[neighbour].destination).length_squared() <= 0.0625f)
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
                                            spatial_grid.grid_agent_is_soft[neighbour] != 0,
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
                                    else if (power_factor_sum == 0.0f &&
                                             !has_soft_avoidance &&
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
        }

        damped_last_delta_time = deltaTime;
    }
}
