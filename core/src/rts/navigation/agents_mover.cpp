#include "agents_mover.hpp"
#include "path_utils.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    rts::AgentsMover::AgentsMover()
    {
        epsilon = 0.001f;
        findPathsIndex = 0;
        maxRepathsCount = 40;
        velocitySmoothingMin = 0.8f;
        velocitySmoothingMax = 0.97f;
        localAvoidancePowerFactor = 5;
        grid_cell_size = 1.0f;
        grid_inverse_cell_size = 1.0f;
        grid_bucket_mask = 0;
        force_walkable_check_next_step = true;
    }

    void AgentsMover::MoveAgents(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius,
        NavMesh &navMesh,
        Pathfinding &pathfinding,
        float deltaTime)
    {
        Repath(agents, agentPositions, pathfinding, navMesh);
        CalculatePathVelocities(agents, agentPositions, navMesh);

        if (agents.size() < 3)
        {
            CalculateVelocitiesDirect(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
        else
        {
            BuildSpatialGrid(agentPositions, largestAgentRadius);
            CalculateVelocitiesWithSpatialGrid(agents, agentPositions, agentTypes, navMesh, deltaTime);
        }
    }

    void AgentsMover::CalculatePathVelocities(vector<Agent> &agents, vector<Float2> &agentPositions, NavMesh &navMesh)
    {
        int agents_count = agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            agents[i].pathVelocity = FollowPath(agentPositions[i], agents[i], navMesh);
        }
    }

    int AgentsMover::HashGridCell(int cell_x, int cell_y, int bucket_mask)
    {
        unsigned int h = ((unsigned int)cell_x * 73856093u) ^ ((unsigned int)cell_y * 19349663u);
        return (int)(h & (unsigned int)bucket_mask);
    }

    void AgentsMover::BuildSpatialGrid(
        vector<Float2> &agentPositions,
        float largestAgentRadius)
    {
        int agents_count = agentPositions.size();
        grid_cell_size = 2.0f * largestAgentRadius;
        if (grid_cell_size < 0.001f)
        {
            grid_cell_size = 1.0f;
        }
        grid_inverse_cell_size = 1.0f / grid_cell_size;

        if (agents_count < 2)
        {
            return;
        }

        int target_buckets = 256;
        while (target_buckets < agents_count * 2)
        {
            target_buckets = target_buckets * 2;
        }

        if ((int)grid_cell_heads.size() < target_buckets)
        {
            grid_cell_heads.resize(target_buckets);
            for (int i = 0; i < target_buckets; i++)
            {
                grid_cell_heads[i] = -1;
            }
            grid_touched_buckets.clear();
        }
        else
        {
            int touched_count = grid_touched_buckets.size();
            for (int i = 0; i < touched_count; i++)
            {
                grid_cell_heads[grid_touched_buckets[i]] = -1;
            }
            grid_touched_buckets.clear();
        }

        grid_bucket_mask = (int)grid_cell_heads.size() - 1;

        grid_agent_next.resize(agents_count);
        grid_agent_cell_x.resize(agents_count);
        grid_agent_cell_y.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            int cell_x = MathUtils::floor(agentPositions[i].x * grid_inverse_cell_size);
            int cell_y = MathUtils::floor(agentPositions[i].y * grid_inverse_cell_size);
            grid_agent_cell_x[i] = cell_x;
            grid_agent_cell_y[i] = cell_y;

            int bucket = HashGridCell(cell_x, cell_y, grid_bucket_mask);
            if (grid_cell_heads[bucket] == -1)
            {
                grid_touched_buckets.push_back(bucket);
            }
            grid_agent_next[i] = grid_cell_heads[bucket];
            grid_cell_heads[bucket] = i;
        }
    }

    void AgentsMover::PopulateAgentGridCache(
        vector<Agent> &agents,
        vector<AgentType> &agentTypes,
        float inverse_delta_time)
    {
        int agents_count = agents.size();
        grid_agent_vel_x.resize(agents_count);
        grid_agent_vel_y.resize(agents_count);
        grid_agent_radius.resize(agents_count);
        grid_agent_is_soft.resize(agents_count);
        for (int i = 0; i < agents_count; i++)
        {
            int type_index = agents[i].agentTypeIndex;
            grid_agent_radius[i] = agentTypes[type_index].radius;
            grid_agent_is_soft[i] = agentTypes[type_index].softLocalAvoidance ? 1 : 0;

            if (agentTypes[type_index].isStatic)
            {
                grid_agent_vel_x[i] = 0.0f;
                grid_agent_vel_y[i] = 0.0f;
            }
            else if (inverse_delta_time > 0.0f && agents[i].finalVelocity.length_squared() > 1e-8f)
            {
                grid_agent_vel_x[i] = agents[i].finalVelocity.x * inverse_delta_time;
                grid_agent_vel_y[i] = agents[i].finalVelocity.y * inverse_delta_time;
            }
            else if (agents[i].followingPath)
            {
                grid_agent_vel_x[i] = agents[i].pathVelocity.x * agents[i].speed;
                grid_agent_vel_y[i] = agents[i].pathVelocity.y * agents[i].speed;
            }
            else
            {
                grid_agent_vel_x[i] = 0.0f;
                grid_agent_vel_y[i] = 0.0f;
            }
        }
    }

    void AgentsMover::AccumulatePredictiveAvoidanceFromCpa(
        const Float2 &relative,
        float distance_square,
        float radii_sum,
        const Float2 &right_dir,
        float agent_speed,
        float velocity_alignment,
        float other_speed_sqr,
        float other_approach_dot,
        float forward_dot,
        float rel_vx,
        float rel_vy,
        float rel_dot_to_neighbour,
        float &predictive_lateral_steer)
    {
        float rel_vel_sqr = rel_vx * rel_vx + rel_vy * rel_vy;
        if (rel_vel_sqr <= 1e-8f || other_speed_sqr <= 1e-8f || agent_speed <= 1e-6f)
        {
            return;
        }

        float t_cpa = rel_dot_to_neighbour / rel_vel_sqr;
        float closest_x = relative.x + rel_vx * t_cpa;
        float closest_y = relative.y + rel_vy * t_cpa;
        float clearance = 1.35f * radii_sum;
        float closest_dist_sqr = closest_x * closest_x + closest_y * closest_y;
        if (closest_dist_sqr >= clearance * clearance)
        {
            return;
        }

        float dist = MathUtils::sqrt(distance_square);
        float inverse_dist = 1.0f / dist;
        float inverse_agent_speed = 1.0f / agent_speed;

        float other_speed = MathUtils::sqrt(other_speed_sqr);
        float cos_theta = velocity_alignment / (agent_speed * other_speed);
        float oppose_factor = MathUtils::clamp01((0.10f - cos_theta) / 0.50f);

        float other_approach_ratio = (other_approach_dot * inverse_dist) * inverse_agent_speed;
        float approach_factor = MathUtils::clamp01((other_approach_ratio - 0.10f) / 0.40f);

        float forward_cos = forward_dot * inverse_dist;
        float forward_factor = MathUtils::clamp01((forward_cos - 0.10f) / 0.40f);

        float closing_ratio = (rel_dot_to_neighbour * inverse_dist) * inverse_agent_speed;
        float closing_factor = MathUtils::clamp01((closing_ratio - 0.20f) / 0.50f);

        float near_field_dist = 3.5f * radii_sum;
        float prox = MathUtils::clamp01((near_field_dist - dist) / (near_field_dist - radii_sum));
        float prox_ramp = MathUtils::min(1.0f, prox * 2.5f);
        float prox_smooth = prox_ramp * prox_ramp * (3.0f - 2.0f * prox_ramp);

        float severity = MathUtils::clamp01((clearance - MathUtils::sqrt(closest_dist_sqr)) / clearance);

        float collision_likelihood =
            oppose_factor *
            approach_factor *
            forward_factor *
            closing_factor *
            prox_smooth *
            severity;

        if (collision_likelihood > 0.0f)
        {
            float lateral_cpa = closest_x * right_dir.x + closest_y * right_dir.y;
            float side_sign = lateral_cpa < (-0.1f * radii_sum) ? -1.0f : 1.0f;
            predictive_lateral_steer += side_sign * (collision_likelihood * 1.35f);
        }
    }

    void AgentsMover::AccumulateOverlapAvoidance(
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

    void AgentsMover::CalculateVelocitiesDirect(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        int agents_count = agents.size();
        float inverse_delta_time = deltaTime > 1e-6f ? (1.0f / deltaTime) : 0.0f;
        PopulateAgentGridCache(agents, agentTypes, inverse_delta_time);

        for (int i = 0; i < agents_count; i++)
        {
            int agent_type_index = agents[i].agentTypeIndex;
            if (!agentTypes[agent_type_index].isStatic)
            {
                Float2 agent_position = agentPositions[i];
                float radius = grid_agent_radius[i];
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
                            float radii_sum = radius + grid_agent_radius[j];
                            float radii_sum_square = radii_sum * radii_sum;
                            if (distance_square < radii_sum_square)
                            {
                                AccumulateOverlapAvoidance(
                                    relative,
                                    distance_square,
                                    radii_sum_square,
                                    grid_agent_is_soft[j] != 0,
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
                            float radii_sum = radius + grid_agent_radius[j];
                            float radii_sum_square = radii_sum * radii_sum;

                            if (distance_square < radii_sum_square)
                            {
                                AccumulateOverlapAvoidance(
                                    relative,
                                    distance_square,
                                    radii_sum_square,
                                    grid_agent_is_soft[j] != 0,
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
                                     grid_agent_is_soft[j] == 0)
                            {
                                float other_vx = grid_agent_vel_x[j];
                                float other_vy = grid_agent_vel_y[j];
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
                                                    AccumulatePredictiveAvoidanceFromCpa(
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
                CalculateFinalVelocities(agents, agentPositions, navMesh, deltaTime, i);
            }
        }

        force_walkable_check_next_step = false;
    }

    void AgentsMover::CalculateVelocitiesWithSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime)
    {
        int agents_count = agents.size();
        float inverse_delta_time = deltaTime > 1e-6f ? (1.0f / deltaTime) : 0.0f;
        PopulateAgentGridCache(agents, agentTypes, inverse_delta_time);

        for (int i = 0; i < agents_count; i++)
        {
            int agent_type_index = agents[i].agentTypeIndex;
            if (!agentTypes[agent_type_index].isStatic)
            {
                Float2 agent_position = agentPositions[i];
                float radius = grid_agent_radius[i];
                int cell_x = grid_agent_cell_x[i];
                int cell_y = grid_agent_cell_y[i];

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
                            int bucket = HashGridCell(target_cell_x, target_cell_y, grid_bucket_mask);
                            int neighbour = grid_cell_heads[bucket];

                            while (neighbour != -1)
                            {
                                if (neighbour != i &&
                                    grid_agent_cell_x[neighbour] == target_cell_x &&
                                    grid_agent_cell_y[neighbour] == target_cell_y)
                                {
                                    Float2 relative = agent_position - agentPositions[neighbour];
                                    float distance_square = relative.length_squared();
                                    float radii_sum = radius + grid_agent_radius[neighbour];
                                    float radii_sum_square = radii_sum * radii_sum;
                                    if (distance_square < radii_sum_square)
                                    {
                                        AccumulateOverlapAvoidance(
                                            relative,
                                            distance_square,
                                            radii_sum_square,
                                            grid_agent_is_soft[neighbour] != 0,
                                            epsilon,
                                            localAvoidancePowerFactor,
                                            avoidance_velocity,
                                            soft_avoidance_velocity,
                                            has_soft_avoidance,
                                            power_factor_sum);
                                    }
                                }

                                neighbour = grid_agent_next[neighbour];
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
                            int bucket = HashGridCell(target_cell_x, target_cell_y, grid_bucket_mask);
                            int neighbour = grid_cell_heads[bucket];

                            while (neighbour != -1)
                            {
                                if (neighbour != i &&
                                    grid_agent_cell_x[neighbour] == target_cell_x &&
                                    grid_agent_cell_y[neighbour] == target_cell_y)
                                {
                                    Float2 relative = agent_position - agentPositions[neighbour];
                                    float distance_square = relative.length_squared();
                                    float radii_sum = radius + grid_agent_radius[neighbour];
                                    float radii_sum_square = radii_sum * radii_sum;

                                    if (distance_square < radii_sum_square)
                                    {
                                        AccumulateOverlapAvoidance(
                                            relative,
                                            distance_square,
                                            radii_sum_square,
                                            grid_agent_is_soft[neighbour] != 0,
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
                                             grid_agent_is_soft[neighbour] == 0)
                                    {
                                        float other_vx = grid_agent_vel_x[neighbour];
                                        float other_vy = grid_agent_vel_y[neighbour];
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
                                                            AccumulatePredictiveAvoidanceFromCpa(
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

                                neighbour = grid_agent_next[neighbour];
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
                CalculateFinalVelocities(agents, agentPositions, navMesh, deltaTime, i);
            }
        }

        force_walkable_check_next_step = false;
    }

    void AgentsMover::CalculateFinalVelocities(vector<Agent> &agents, vector<Float2> &agentPositions, NavMesh &navMesh, float deltaTime, int i)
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
                if (!force_walkable_check_next_step)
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
        GetNearestWalkablePositionResult getNearestWalkablePositionResult = navMesh.TryMoveToWalkableArea(newPosition);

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

    void AgentsMover::Repath(vector<Agent> &agents, vector<Float2> &agentPositions, Pathfinding &pathfinding, NavMesh &navMesh)
    {
        int repathsCount = 0;

        int agents_count = agents.size();
        for (int i = 0; i < agents_count; i++)
        {
            findPathsIndex++;
            if (findPathsIndex >= agents.size())
            {
                findPathsIndex = 0;
            }

            if (agents[findPathsIndex].corner_repath_cooldown > 0)
            {
                agents[findPathsIndex].corner_repath_cooldown--;
            }

            if (agents[findPathsIndex].destinationUpdateNeeded)
            {
                Float2 targetPosition = agents[findPathsIndex].destination;
                Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                if (path.success)
                {
                    agents[findPathsIndex].waypoints = path.waypoints;
                    agents[findPathsIndex].currentWaypointIndex = 0;
                    agents[findPathsIndex].followingPath = true;
                    agents[findPathsIndex].searchPathLater = false;
                }
                else
                {
                    agents[findPathsIndex].searchPathLater = true;
                }

                agents[findPathsIndex].destinationUpdateNeeded = false;
                agents[findPathsIndex].pathMovementFailuresCount = 0;
                agents[findPathsIndex].wall_contact_steps = 0;
                agents[findPathsIndex].corner_repath_cooldown = 0;
                agents[findPathsIndex].waypoint_lookahead_cooldown = 0;
                repathsCount++;

                if (repathsCount >= maxRepathsCount)
                {
                    return;
                }
            }
            else
            {
                if (agents[findPathsIndex].followingPath)
                {
                    int currentWaypointIndex = agents[findPathsIndex].currentWaypointIndex;
                    Float2 currentPos = agentPositions[findPathsIndex];
                    float remainingPathDistance = (agents[findPathsIndex].waypoints[currentWaypointIndex] - currentPos).length() +
                                                  PathUtils::CalculatePathLength(agents[findPathsIndex].waypoints, currentWaypointIndex);

                    if (remainingPathDistance >= agents[findPathsIndex].remainingPathDistance)
                    {
                        agents[findPathsIndex].pathMovementFailuresCount++;
                    }

                    bool shouldCheckCornerLos = false;
                    if (agents[findPathsIndex].corner_repath_cooldown == 0 &&
                        navMesh.worldBounds.IsInside(currentPos))
                    {
                        if (agents[findPathsIndex].wall_contact_steps >= 3 &&
                            (agents[findPathsIndex].wall_contact_steps == 3 ||
                             (agents[findPathsIndex].wall_contact_steps % 10) == 0))
                        {
                            shouldCheckCornerLos = true;
                        }
                        else if (agents[findPathsIndex].pathMovementFailuresCount > 0 &&
                                 (agents[findPathsIndex].pathMovementFailuresCount % 8) == 0)
                        {
                            shouldCheckCornerLos = true;
                        }
                    }

                    bool waypointBlocked = false;
                    if (shouldCheckCornerLos)
                    {
                        int waypointsCount = agents[findPathsIndex].waypoints.size();
                        if (currentWaypointIndex >= 0 && currentWaypointIndex < waypointsCount)
                        {
                            Float2 targetWaypoint = agents[findPathsIndex].waypoints[currentWaypointIndex];
                            Float2 toWaypoint = targetWaypoint - currentPos;
                            float distToWaypointSqr = toWaypoint.length_squared();
                            if (distToWaypointSqr > 0.25f)
                            {
                                if (!CanReachWaypointInStraightLine(currentPos, targetWaypoint, navMesh))
                                {
                                    waypointBlocked = true;
                                }
                            }
                        }
                    }

                    if (waypointBlocked || agents[findPathsIndex].pathMovementFailuresCount > 50)
                    {
                        Float2 targetPosition = agents[findPathsIndex].destination;
                        Path path = pathfinding.FindPath(currentPos, targetPosition, navMesh);

                        if (path.success)
                        {
                            agents[findPathsIndex].waypoints = path.waypoints;
                            agents[findPathsIndex].currentWaypointIndex = 0;
                            remainingPathDistance = (agents[findPathsIndex].waypoints[0] - currentPos).length() +
                                                    PathUtils::CalculatePathLength(agents[findPathsIndex].waypoints, 0);
                        }

                        agents[findPathsIndex].pathMovementFailuresCount = 0;
                        agents[findPathsIndex].wall_contact_steps = 0;
                        agents[findPathsIndex].waypoint_lookahead_cooldown = 0;
                        if (waypointBlocked)
                        {
                            agents[findPathsIndex].corner_repath_cooldown = 15;
                        }

                        agents[findPathsIndex].remainingPathDistance = remainingPathDistance;
                        repathsCount++;

                        if (repathsCount >= maxRepathsCount)
                        {
                            return;
                        }
                    }
                    else
                    {
                        agents[findPathsIndex].remainingPathDistance = remainingPathDistance;
                    }
                }
                else if (agents[findPathsIndex].searchPathLater)
                {
                    agents[findPathsIndex].pathMovementFailuresCount++;

                    if (agents[findPathsIndex].pathMovementFailuresCount > 100)
                    {
                        Float2 targetPosition = agents[findPathsIndex].destination;
                        Path path = pathfinding.FindPath(agentPositions[findPathsIndex], targetPosition, navMesh);

                        if (path.success)
                        {
                            agents[findPathsIndex].waypoints = path.waypoints;
                            agents[findPathsIndex].currentWaypointIndex = 0;
                            agents[findPathsIndex].followingPath = true;
                            agents[findPathsIndex].searchPathLater = false;
                            agents[findPathsIndex].waypoint_lookahead_cooldown = 0;
                        }

                        agents[findPathsIndex].pathMovementFailuresCount = 0;
                        repathsCount++;

                        if (repathsCount >= maxRepathsCount)
                        {
                            return;
                        }
                    }
                }
            }
        }
    }

    bool AgentsMover::CanReachWaypointInStraightLine(const Float2 &position, const Float2 &targetWaypoint, NavMesh &navMesh)
    {
        Float2 toTarget = targetWaypoint - position;
        float toTargetLenSqr = toTarget.length_squared();
        Float2 pulledTarget = targetWaypoint;
        if (toTargetLenSqr > 0.01f)
        {
            float toTargetLen = MathUtils::sqrt(toTargetLenSqr);
            float pullDistance = MathUtils::min(0.05f, toTargetLen * 0.25f);
            pulledTarget = targetWaypoint - toTarget * (pullDistance / toTargetLen);
        }
        return navMesh.CanPointsBeReachedInStraightLine(position, pulledTarget);
    }

    Float2 AgentsMover::FollowPath(Float2 &position, Agent &agent, NavMesh &navMesh)
    {
        if (!agent.followingPath)
        {
            return Float2(0.0f, 0.0f);
        }

        if (agent.waypoint_lookahead_cooldown > 0)
        {
            agent.waypoint_lookahead_cooldown--;
        }

        int waypointsCount = agent.waypoints.size();
        Float2 currentWaypoint = agent.waypoints[agent.currentWaypointIndex];
        Float2 relative = currentWaypoint - position;
        float stopDistanceSquare = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
        float currentDistanceSqr = relative.length_squared();
        int nextWaypoint = agent.currentWaypointIndex + 1;
        bool advancedWaypoint = false;

        if (currentDistanceSqr < stopDistanceSquare)
        {
            bool canNextWaypointBeReached = true;

            if (nextWaypoint < waypointsCount &&
                currentDistanceSqr > 0.01f)
            {
                if (!CanReachWaypointInStraightLine(position, agent.waypoints[nextWaypoint], navMesh))
                {
                    canNextWaypointBeReached = false;
                }
            }

            if (canNextWaypointBeReached)
            {
                agent.currentWaypointIndex++;
                agent.waypoint_lookahead_cooldown = 0;
                agent.pathMovementFailuresCount = 0;
                advancedWaypoint = true;
                if (agent.currentWaypointIndex >= waypointsCount)
                {
                    agent.followingPath = false;
                    return Float2(0.0f, 0.0f);
                }
            }
        }
        else if (nextWaypoint < waypointsCount &&
                 agent.waypoint_lookahead_cooldown == 0 &&
                 navMesh.worldBounds.IsInside(position))
        {
            Float2 nextTarget = agent.waypoints[nextWaypoint];
            Float2 curToNext = nextTarget - currentWaypoint;
            Float2 curToPos = position - currentWaypoint;
            float passedProjection = curToPos.x * curToNext.x + curToPos.y * curToNext.y;

            bool shouldCheckLookahead = false;
            if (passedProjection > 0.0f)
            {
                shouldCheckLookahead = true;
            }
            else if (currentDistanceSqr < 144.0f)
            {
                Float2 toNext = nextTarget - position;
                float toNextLenSqr = toNext.length_squared();
                if (toNextLenSqr > 0.01f)
                {
                    float cross = relative.x * toNext.y - relative.y * toNext.x;
                    if (cross * cross >= 0.09f * toNextLenSqr)
                    {
                        shouldCheckLookahead = true;
                    }
                }
            }

            if (shouldCheckLookahead)
            {
                if (CanReachWaypointInStraightLine(position, nextTarget, navMesh))
                {
                    agent.currentWaypointIndex++;
                    agent.waypoint_lookahead_cooldown = 0;
                    agent.pathMovementFailuresCount = 0;
                    advancedWaypoint = true;
                }
                else
                {
                    agent.waypoint_lookahead_cooldown = 10;
                }
            }
        }

        if (advancedWaypoint)
        {
            relative = agent.waypoints[agent.currentWaypointIndex] - position;
        }

        return relative.normalized();
    }
}
