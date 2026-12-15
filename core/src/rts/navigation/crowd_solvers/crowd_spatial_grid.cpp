#include "crowd_spatial_grid.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    CrowdSpatialGrid::CrowdSpatialGrid()
    {
        grid_cell_size = 1.0f;
        grid_inverse_cell_size = 1.0f;
        grid_bucket_mask = 0;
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
            return;
        }

        const int max_buckets = 1 << 24;
        int target_minimum_buckets = agents_count > (max_buckets / 2) ? max_buckets : agents_count * 2;
        int target_buckets = 256;
        while (target_buckets < target_minimum_buckets && target_buckets < max_buckets)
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
        for (int i = 0; i < agents_count; i++)
        {
            int type_index = agents[i].agentTypeIndex;
            grid_agent_radius[i] = agentTypes[type_index].radius;
            grid_agent_is_soft[i] = agentTypes[type_index].softLocalAvoidance ? 1 : 0;
            grid_agent_is_static[i] = agentTypes[type_index].isStatic ? 1 : 0;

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
