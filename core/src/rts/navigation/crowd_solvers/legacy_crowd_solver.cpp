#include "legacy_crowd_solver.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    LegacyCrowdSolver::LegacyCrowdSolver()
    {
        epsilon = 0.001f;
        velocitySmoothingMin = 0.8f;
        velocitySmoothingMax = 0.97f;
        localAvoidancePowerFactor = 5;
    }

    void LegacyCrowdSolver::AccumulateOverlapAvoidance(
        const Float2 &relative,
        float distance_square,
        float radii_sum_square,
        bool is_soft_avoidance,
        float epsilon,
        int local_avoidance_power_factor,
        Float2 &avoidance_velocity,
        Float2 &soft_avoidance_velocity,
        bool &has_soft_avoidance,
        float &power_factor_sum)
    {
        if (distance_square < epsilon)
        {
            distance_square = epsilon;
        }

        float normalized_distance_square = distance_square / radii_sum_square;
        float inverse_distance = 1.0f / MathUtils::sqrt(distance_square);
        Float2 relative_normalized = Float2(relative.x * inverse_distance, relative.y * inverse_distance);

        if (is_soft_avoidance)
        {
            soft_avoidance_velocity += relative_normalized;
            has_soft_avoidance = true;
        }
        else
        {
            float power_factor = 1.0f;
            for (int l = 0; l < local_avoidance_power_factor; l++)
            {
                power_factor *= normalized_distance_square;
            }
            float inverse_power_factor = 1.0f / power_factor;
            avoidance_velocity += relative_normalized * inverse_power_factor;
            power_factor_sum += inverse_power_factor;
        }
    }

    void LegacyCrowdSolver::CalculateVelocitiesDirect(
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
        spatial_grid.PopulateAgentGridCache(agents, agentTypes, inverse_delta_time);

        for (int i = 0; i < agents_count; i++)
        {
            int agent_type_index = agents[i].agentTypeIndex;
            if (!agentTypes[agent_type_index].isStatic)
            {
                Float2 agent_position = agentPositions[i];
                float radius = spatial_grid.grid_agent_radius[i];
                Float2 path_dir = agents[i].pathVelocity;
                float agent_speed = agents[i].speed;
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
                                AccumulateOverlapAvoidance(
                                    relative,
                                    distance_square,
                                    radii_sum_square,
                                    spatial_grid.grid_agent_is_soft[j] != 0,
                                    epsilon,
                                    localAvoidancePowerFactor,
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
                                AccumulateOverlapAvoidance(
                                    relative,
                                    distance_square,
                                    radii_sum_square,
                                    spatial_grid.grid_agent_is_soft[j] != 0,
                                    epsilon,
                                    localAvoidancePowerFactor,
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
                CalculateFinalVelocities(agents, agentPositions, navMesh, deltaTime, i, force_walkable_check);
            }
        }
    }

    void LegacyCrowdSolver::CalculateVelocitiesWithSpatialGrid(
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
        spatial_grid.PopulateAgentGridCache(agents, agentTypes, inverse_delta_time);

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
                        agents[i].density = 0.9f * agents[i].density;
                        if (agents[i].density < 1e-6f)
                        {
                            agents[i].density = 0.0f;
                        }
                    }
                }
                else
                {
                    Float2 agent_position = agentPositions[i];
                    float radius = spatial_grid.grid_agent_radius[i];

                Float2 path_dir = agents[i].pathVelocity;
                float agent_speed = agents[i].speed;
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
                                        AccumulateOverlapAvoidance(
                                            relative,
                                            distance_square,
                                            radii_sum_square,
                                            spatial_grid.grid_agent_is_soft[neighbour] != 0,
                                            epsilon,
                                            localAvoidancePowerFactor,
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
                                        AccumulateOverlapAvoidance(
                                            relative,
                                            distance_square,
                                            radii_sum_square,
                                            spatial_grid.grid_agent_is_soft[neighbour] != 0,
                                            epsilon,
                                            localAvoidancePowerFactor,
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
                CalculateFinalVelocities(agents, agentPositions, navMesh, deltaTime, i, force_walkable_check);
                }
            }
        }
    }

    void LegacyCrowdSolver::CalculateFinalVelocities(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        NavMesh &navMesh,
        float deltaTime,
        int i,
        bool force_walkable_check)
    {
        float previousDensity = agents[i].density;
        float density = 1.0f - MathUtils::clamp01(1.0f / agents[i].powerFactorSum);
        density = 0.9f * previousDensity + 0.1f * density;
        agents[i].density = density;

        Float2 finalVelocity = agents[i].finalVelocity;
        float currentVelocitySmoothingFactor = MathUtils::interpolate_clamped(density, 0.0f, 1.0f, velocitySmoothingMin, velocitySmoothingMax);
        float speedDeltaTime = agents[i].speed * deltaTime;
        Float2 desired_velocity = agents[i].pathVelocity + agents[i].localAvoidanceVelocity;

        if (desired_velocity.length_squared() == 0.0f)
        {
            finalVelocity = finalVelocity * currentVelocitySmoothingFactor;
            if (finalVelocity.length_squared() < 1e-8f)
            {
                finalVelocity = Float2(0.0f, 0.0f);
                if (!force_walkable_check)
                {
                    agents[i].finalVelocity = Float2(0.0f, 0.0f);
                    return;
                }
            }
        }
        else
        {
            finalVelocity = finalVelocity * currentVelocitySmoothingFactor +
                            desired_velocity.normalized() * (1.0f - currentVelocitySmoothingFactor) * speedDeltaTime;
        }

        Float2 currentPosition = agentPositions[i];
        Float2 newPosition = currentPosition + finalVelocity;
        GetNearestWalkablePositionResult getNearestWalkablePositionResult = navMesh.TryMoveToWalkableAreaCached(newPosition, agents[i].current_triangle);

        if (getNearestWalkablePositionResult.wasMoved)
        {
            newPosition = getNearestWalkablePositionResult.position;
            finalVelocity = newPosition - currentPosition;

            if (finalVelocity.length_squared() > speedDeltaTime * speedDeltaTime)
            {
                finalVelocity = finalVelocity.normalized() * speedDeltaTime;
            }
            agents[i].wall_contact_steps++;
        }
        else
        {
            agents[i].wall_contact_steps = 0;
        }

        agents[i].finalVelocity = finalVelocity;
        agentPositions[i] += finalVelocity;
    }
}
