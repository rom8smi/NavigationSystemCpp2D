#include "crowd_spatial_grid.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    CrowdSpatialGrid::CrowdSpatialGrid()
    {
        grid_cell_size = 1.0f;
        grid_inverse_cell_size = 1.0f;
        grid_bucket_mask = 0;
        grid_active_buckets = 0;
    }

    int CrowdSpatialGrid::HashGridCell(int cell_x, int cell_y, int bucket_mask)
    {
        unsigned int h = ((unsigned int)cell_x * 73856093u) ^ ((unsigned int)cell_y * 19349663u);
        return (int)(h & (unsigned int)bucket_mask);
    }

    void CrowdSpatialGrid::BuildSpatialGrid(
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
            grid_active_buckets = 0;
            grid_bucket_mask = 0;
            return;
        }

        const int max_buckets = 1 << 24;
        int target_minimum_buckets = agents_count > (max_buckets / 2) ? max_buckets : agents_count * 2;
        int target_buckets = 256;
        int power_steps = 0;
        while (target_buckets < target_minimum_buckets && target_buckets < max_buckets && power_steps < 32)
        {
            target_buckets = target_buckets * 2;
            power_steps++;
        }

        grid_active_buckets = target_buckets;
        grid_bucket_mask = target_buckets - 1;

        if ((int)grid_bucket_starts.size() < target_buckets + 1)
        {
            grid_bucket_starts.resize(target_buckets + 1);
        }
        if ((int)grid_bucket_cursors.size() < target_buckets)
        {
            grid_bucket_cursors.resize(target_buckets);
        }
        for (int b = 0; b < target_buckets; b++)
        {
            grid_bucket_cursors[b] = 0;
        }

        grid_agent_cell_x.resize(agents_count);
        grid_agent_cell_y.resize(agents_count);
        grid_agent_buckets.resize(agents_count);
        grid_sorted_agents.resize(agents_count);
        grid_sorted_cell_x.resize(agents_count);
        grid_sorted_cell_y.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            int cell_x = MathUtils::floor(agentPositions[i].x * grid_inverse_cell_size);
            int cell_y = MathUtils::floor(agentPositions[i].y * grid_inverse_cell_size);
            int bucket = HashGridCell(cell_x, cell_y, grid_bucket_mask);
            grid_agent_cell_x[i] = cell_x;
            grid_agent_cell_y[i] = cell_y;
            grid_agent_buckets[i] = bucket;
            grid_bucket_cursors[bucket]++;
        }

        int running = 0;
        for (int b = 0; b < target_buckets; b++)
        {
            grid_bucket_starts[b] = running;
            int count = grid_bucket_cursors[b];
            grid_bucket_cursors[b] = running;
            running += count;
        }
        grid_bucket_starts[target_buckets] = running;

        for (int i = 0; i < agents_count; i++)
        {
            int bucket = grid_agent_buckets[i];
            int slot = grid_bucket_cursors[bucket];
            grid_bucket_cursors[bucket] = slot + 1;

            grid_sorted_agents[slot] = i;
            grid_sorted_cell_x[slot] = grid_agent_cell_x[i];
            grid_sorted_cell_y[slot] = grid_agent_cell_y[i];
        }
    }

    void CrowdSpatialGrid::PopulateAgentGridCache(
        vector<Agent> &agents,
        vector<AgentType> &agentTypes,
        float inverse_delta_time)
    {
        int agents_count = agents.size();
        grid_agent_vel_x.resize(agents_count);
        grid_agent_vel_y.resize(agents_count);
        grid_agent_radius.resize(agents_count);
        grid_agent_is_soft.resize(agents_count);
        grid_agent_is_static.resize(agents_count);
        grid_agent_is_active.resize(agents_count);
        for (int i = 0; i < agents_count; i++)
        {
            int type_index = agents[i].agentTypeIndex;
            bool is_static = agentTypes[type_index].isStatic;
            grid_agent_radius[i] = agentTypes[type_index].radius;
            grid_agent_is_soft[i] = agentTypes[type_index].softLocalAvoidance ? 1 : 0;
            grid_agent_is_static[i] = is_static ? 1 : 0;

            bool is_active =
                !is_static &&
                (agents[i].followingPath ||
                 agents[i].pathVelocity.length_squared() > 0.0f ||
                 agents[i].powerFactorSum > 0.0f ||
                 agents[i].finalVelocity.length_squared() > 1e-8f);
            grid_agent_is_active[i] = is_active ? 1 : 0;

            if (is_static)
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

        if (grid_active_buckets > 0 && (int)grid_sorted_agents.size() == agents_count)
        {
            if ((int)grid_bucket_has_active.size() < grid_active_buckets)
            {
                grid_bucket_has_active.resize(grid_active_buckets);
            }
            for (int b = 0; b < grid_active_buckets; b++)
            {
                grid_bucket_has_active[b] = 0;
            }
            for (int i = 0; i < agents_count; i++)
            {
                if (grid_agent_is_active[i] != 0)
                {
                    grid_bucket_has_active[grid_agent_buckets[i]] = 1;
                }
            }

            grid_sorted_radius.resize(agents_count);
            for (int slot = 0; slot < agents_count; slot++)
            {
                grid_sorted_radius[slot] = grid_agent_radius[grid_sorted_agents[slot]];
            }
        }
    }

    void CrowdSpatialGrid::AccumulatePredictiveAvoidanceFromCpa(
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
}
