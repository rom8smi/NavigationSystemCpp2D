#include "crowd_spatial_grid.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    CrowdSpatialGrid::CrowdSpatialGrid()
    {
        grid_cell_size = 1.0f;
        grid_inverse_cell_size = 1.0f;
        grid_max_radius = 0.0f;
        grid_bucket_mask = 0;
        grid_active_buckets = 0;
    }

    int CrowdSpatialGrid::HashGridCell(int cell_x, int cell_y, int bucket_mask)
    {
        unsigned int h = ((unsigned int)cell_x * 73856093u) ^ ((unsigned int)cell_y * 19349663u);
        return (int)(h & (unsigned int)bucket_mask);
    }

    int CrowdSpatialGrid::ComputeVelocitySector16(float vx, float vy)
    {
        float ax = MathUtils::abs(vx);
        float ay = MathUtils::abs(vy);
        float tan_22_5 = 0.41421356f;

        if (vx >= 0.0f)
        {
            if (vy >= 0.0f)
            {
                if (ay <= ax * tan_22_5)
                {
                    return 0;
                }
                if (ay <= ax)
                {
                    return 1;
                }
                if (ax > ay * tan_22_5)
                {
                    return 2;
                }
                return 3;
            }
            else
            {
                if (ax <= ay * tan_22_5)
                {
                    return 12;
                }
                if (ax <= ay)
                {
                    return 13;
                }
                if (ay > ax * tan_22_5)
                {
                    return 14;
                }
                return 15;
            }
        }
        else
        {
            if (vy >= 0.0f)
            {
                if (ax <= ay * tan_22_5)
                {
                    return 4;
                }
                if (ax <= ay)
                {
                    return 5;
                }
                if (ay > ax * tan_22_5)
                {
                    return 6;
                }
                return 7;
            }
            else
            {
                if (ay <= ax * tan_22_5)
                {
                    return 8;
                }
                if (ay <= ax)
                {
                    return 9;
                }
                if (ax > ay * tan_22_5)
                {
                    return 10;
                }
                return 11;
            }
        }
    }

    uint16_t CrowdSpatialGrid::ComputeOpposingSectorMask16(int sector)
    {
        uint16_t excluded = 0;
        for (int offset = -2; offset <= 2; offset++)
        {
            int s = (sector + offset + 16) & 15;
            excluded |= static_cast<uint16_t>(1u << s);
        }
        return static_cast<uint16_t>(0xFFFFu ^ excluded);
    }

    void CrowdSpatialGrid::BuildSpatialGrid(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        float largestAgentRadius)
    {
        int agents_count = agentPositions.size();
        int agent_types_count = agentTypes.size();
        float max_present_radius = 0.0f;
        for (int i = 0; i < agents_count; i++)
        {
            int type_index = agents[i].agentTypeIndex;
            if (type_index >= 0 && type_index < agent_types_count)
            {
                float r = agentTypes[type_index].radius;
                if (r > max_present_radius)
                {
                    max_present_radius = r;
                }
            }
        }
        if (max_present_radius <= 0.0f)
        {
            max_present_radius = largestAgentRadius;
        }
        grid_max_radius = max_present_radius;
        float min_pbd_cell = 2.25f * max_present_radius;
        float cpa_cell = 7.0f * max_present_radius;
        float fallback_cap = 2.0f * largestAgentRadius;
        grid_cell_size = MathUtils::max(min_pbd_cell, MathUtils::min(cpa_cell, fallback_cap));
        if (grid_cell_size < 0.001f)
        {
            grid_cell_size = 1.0f;
        }
        grid_inverse_cell_size = 1.0f / grid_cell_size;

        if (agents_count < 2)
        {
            grid_non_empty_buckets.clear();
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
        grid_sorted_pos_x.resize(agents_count);
        grid_sorted_pos_y.resize(agents_count);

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

        grid_non_empty_buckets.clear();
        if ((int)grid_non_empty_buckets.capacity() < agents_count)
        {
            grid_non_empty_buckets.reserve(agents_count);
        }

        int running = 0;
        for (int b = 0; b < target_buckets; b++)
        {
            grid_bucket_starts[b] = running;
            int count = grid_bucket_cursors[b];
            if (count > 0)
            {
                grid_non_empty_buckets.push_back(b);
            }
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
            grid_sorted_pos_x[slot] = agentPositions[i].x;
            grid_sorted_pos_y[slot] = agentPositions[i].y;
        }
    }

    void CrowdSpatialGrid::PopulateAgentGridCache(
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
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

        float min_moving_speed = 1e30f;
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
            else
            {
                if (agents[i].followingPath && agents[i].speed > 0.001f)
                {
                    min_moving_speed = MathUtils::min(min_moving_speed, agents[i].speed);
                }

                if (inverse_delta_time > 0.0f && agents[i].finalVelocity.length_squared() > 1e-8f)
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

        float min_cpa_other_speed_sqr = (min_moving_speed < 1e20f)
            ? MathUtils::max(1e-8f, 0.01f * min_moving_speed * min_moving_speed)
            : 1e-8f;

        if (grid_active_buckets > 0 && (int)grid_sorted_agents.size() == agents_count)
        {
            if ((int)grid_bucket_has_active.size() < grid_active_buckets)
            {
                grid_bucket_has_active.resize(grid_active_buckets);
            }
            if ((int)grid_bucket_single_cell.size() < grid_active_buckets)
            {
                grid_bucket_single_cell.resize(grid_active_buckets);
            }
            if ((int)grid_bucket_dir_mask.size() < grid_active_buckets)
            {
                grid_bucket_dir_mask.resize(grid_active_buckets);
            }
            for (int b = 0; b < grid_active_buckets; b++)
            {
                grid_bucket_has_active[b] = 0;
                grid_bucket_single_cell[b] = 0;
                grid_bucket_dir_mask[b] = 0;
            }

            grid_sorted_vel_x.resize(agents_count);
            grid_sorted_vel_y.resize(agents_count);
            grid_sorted_radius.resize(agents_count);
            grid_sorted_is_soft.resize(agents_count);

            int non_empty_count = grid_non_empty_buckets.size();
            for (int nb_idx = 0; nb_idx < non_empty_count; nb_idx++)
            {
                int b = grid_non_empty_buckets[nb_idx];
                int b_start = grid_bucket_starts[b];
                int b_end = grid_bucket_starts[b + 1];
                int first_cx = grid_sorted_cell_x[b_start];
                int first_cy = grid_sorted_cell_y[b_start];
                unsigned char single_cell = 1;
                unsigned char has_active = 0;
                uint16_t dir_mask = 0;

                for (int slot = b_start; slot < b_end; slot++)
                {
                    if (grid_sorted_cell_x[slot] != first_cx || grid_sorted_cell_y[slot] != first_cy)
                    {
                        single_cell = 0;
                    }

                    int agent_index = grid_sorted_agents[slot];
                    float vx = grid_agent_vel_x[agent_index];
                    float vy = grid_agent_vel_y[agent_index];
                    unsigned char is_soft = grid_agent_is_soft[agent_index];

                    grid_sorted_vel_x[slot] = vx;
                    grid_sorted_vel_y[slot] = vy;
                    grid_sorted_radius[slot] = grid_agent_radius[agent_index];
                    grid_sorted_is_soft[slot] = is_soft;

                    if (grid_agent_is_active[agent_index] != 0)
                    {
                        has_active = 1;
                    }

                    if (grid_agent_is_static[agent_index] == 0 &&
                        is_soft == 0 &&
                        (vx * vx + vy * vy > min_cpa_other_speed_sqr))
                    {
                        int sector = ComputeVelocitySector16(vx, vy);
                        dir_mask |= static_cast<uint16_t>(1u << sector);
                    }
                }

                grid_bucket_single_cell[b] = single_cell;
                grid_bucket_has_active[b] = has_active;
                grid_bucket_dir_mask[b] = dir_mask;
            }
        }
    }

    int CrowdSpatialGrid::GatherNineNeighborBuckets(
        int cell_x,
        int cell_y,
        array<int, 9> &out_start,
        array<int, 9> &out_end,
        array<int, 9> &out_cx,
        array<int, 9> &out_cy,
        array<unsigned char, 9> &out_single,
        array<uint16_t, 9> &out_dir_mask,
        uint16_t &out_combined_dir_mask,
        unsigned char &out_any_active) const
    {
        const int cpa_dx[9] = { 0, -1, 0, 1, -1, 1, -1, 0, 1 };
        const int cpa_dy[9] = { 0, -1, -1, -1, 0, 0, 1, 1, 1 };

        int count = 0;
        out_combined_dir_mask = 0;
        out_any_active = 0;

        for (int d = 0; d < 9; d++)
        {
            int tx = cell_x + cpa_dx[d];
            int ty = cell_y + cpa_dy[d];
            int bucket = HashGridCell(tx, ty, grid_bucket_mask);
            int ns = grid_bucket_starts[bucket];
            int ne = grid_bucket_starts[bucket + 1];
            if (ns < ne)
            {
                unsigned char single = grid_bucket_single_cell[bucket];
                if (single == 0 ||
                    (grid_sorted_cell_x[ns] == tx && grid_sorted_cell_y[ns] == ty))
                {
                    out_start[count] = ns;
                    out_end[count] = ne;
                    out_cx[count] = tx;
                    out_cy[count] = ty;
                    out_single[count] = single;
                    uint16_t b_dir = grid_bucket_dir_mask[bucket];
                    out_dir_mask[count] = b_dir;
                    out_combined_dir_mask |= b_dir;
                    if (grid_bucket_has_active[bucket] != 0)
                    {
                        out_any_active = 1;
                    }
                    count++;
                }
            }
        }

        return count;
    }

    int CrowdSpatialGrid::GatherFourForwardNeighborBuckets(
        int cell_x,
        int cell_y,
        array<int, 4> &out_start,
        array<int, 4> &out_end,
        array<int, 4> &out_cx,
        array<int, 4> &out_cy,
        array<unsigned char, 4> &out_single,
        array<unsigned char, 4> &out_has_active) const
    {
        const int forward_dx[4] = { 1, -1, 0, 1 };
        const int forward_dy[4] = { 0, 1, 1, 1 };

        int count = 0;
        for (int d = 0; d < 4; d++)
        {
            int tx = cell_x + forward_dx[d];
            int ty = cell_y + forward_dy[d];
            int bucket = HashGridCell(tx, ty, grid_bucket_mask);
            int ns = grid_bucket_starts[bucket];
            int ne = grid_bucket_starts[bucket + 1];
            if (ns < ne)
            {
                unsigned char single = grid_bucket_single_cell[bucket];
                if (single == 0 ||
                    (grid_sorted_cell_x[ns] == tx && grid_sorted_cell_y[ns] == ty))
                {
                    out_start[count] = ns;
                    out_end[count] = ne;
                    out_cx[count] = tx;
                    out_cy[count] = ty;
                    out_single[count] = single;
                    out_has_active[count] = grid_bucket_has_active[bucket];
                    count++;
                }
            }
        }

        return count;
    }

    bool CrowdSpatialGrid::EvaluateHoistedCpaAvoidance(
        int agent_index,
        const Float2 &agent_position,
        float radius,
        const Float2 &path_dir,
        const Float2 &right_dir,
        float agent_speed,
        float agent_speed_sqr,
        float my_vx,
        float my_vy,
        float min_other_approach_sqr,
        float min_closing_sqr,
        uint16_t opposing_mask,
        const array<int, 9> &nb_start,
        const array<int, 9> &nb_end,
        const array<int, 9> &nb_cx,
        const array<int, 9> &nb_cy,
        const array<unsigned char, 9> &nb_single,
        const array<uint16_t, 9> &nb_dir_mask,
        int nb_count,
        uint16_t combined_dir_mask,
        bool check_remaining_overlap,
        float &out_predictive_lateral_steer) const
    {
        out_predictive_lateral_steer = 0.0f;
        if ((combined_dir_mask & opposing_mask) == 0)
        {
            return false;
        }

        for (int n = 0; n < nb_count; n++)
        {
            if ((nb_dir_mask[n] & opposing_mask) != 0)
            {
                int slot_start = nb_start[n];
                int slot_end = nb_end[n];
                if (nb_single[n] != 0)
                {
                    for (int slot = slot_start; slot < slot_end; slot++)
                    {
                        if (grid_sorted_agents[slot] != agent_index)
                        {
                            float rel_x = agent_position.x - grid_sorted_pos_x[slot];
                            float rel_y = agent_position.y - grid_sorted_pos_y[slot];
                            float distance_square = rel_x * rel_x + rel_y * rel_y;
                            float radii_sum = radius + grid_sorted_radius[slot];
                            float radii_sum_square = radii_sum * radii_sum;

                            if (distance_square < radii_sum_square)
                            {
                                out_predictive_lateral_steer = 0.0f;
                                return true;
                            }
                            else if (distance_square < 12.25f * radii_sum_square &&
                                     grid_sorted_is_soft[slot] == 0)
                            {
                                float other_vx = grid_sorted_vel_x[slot];
                                float other_vy = grid_sorted_vel_y[slot];
                                float other_speed_sqr = other_vx * other_vx + other_vy * other_vy;
                                if (other_speed_sqr > 1e-8f)
                                {
                                    float velocity_alignment = my_vx * other_vx + my_vy * other_vy;
                                    if (velocity_alignment <= 0.0f ||
                                        (velocity_alignment * velocity_alignment < 0.01f * agent_speed_sqr * other_speed_sqr))
                                    {
                                        float other_approach_dot = other_vx * rel_x + other_vy * rel_y;
                                        if (other_approach_dot > 0.0f &&
                                            other_approach_dot * other_approach_dot > min_other_approach_sqr * distance_square)
                                        {
                                            float forward_dot = -(rel_x * path_dir.x + rel_y * path_dir.y);
                                            if (forward_dot > 0.0f && forward_dot * forward_dot > 0.01f * distance_square)
                                            {
                                                float rel_vx = my_vx - other_vx;
                                                float rel_vy = my_vy - other_vy;
                                                float rel_dot_to_neighbour = -(rel_vx * rel_x + rel_vy * rel_y);
                                                if (rel_dot_to_neighbour > 0.0f &&
                                                    rel_dot_to_neighbour * rel_dot_to_neighbour > min_closing_sqr * distance_square)
                                                {
                                                    AccumulatePredictiveAvoidanceFromCpa(
                                                        Float2(rel_x, rel_y),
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
                                                        out_predictive_lateral_steer);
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
                    int target_x = nb_cx[n];
                    int target_y = nb_cy[n];
                    for (int slot = slot_start; slot < slot_end; slot++)
                    {
                        if (grid_sorted_cell_x[slot] == target_x &&
                            grid_sorted_cell_y[slot] == target_y &&
                            grid_sorted_agents[slot] != agent_index)
                        {
                            float rel_x = agent_position.x - grid_sorted_pos_x[slot];
                            float rel_y = agent_position.y - grid_sorted_pos_y[slot];
                            float distance_square = rel_x * rel_x + rel_y * rel_y;
                            float radii_sum = radius + grid_sorted_radius[slot];
                            float radii_sum_square = radii_sum * radii_sum;

                            if (distance_square < radii_sum_square)
                            {
                                out_predictive_lateral_steer = 0.0f;
                                return true;
                            }
                            else if (distance_square < 12.25f * radii_sum_square &&
                                     grid_sorted_is_soft[slot] == 0)
                            {
                                float other_vx = grid_sorted_vel_x[slot];
                                float other_vy = grid_sorted_vel_y[slot];
                                float other_speed_sqr = other_vx * other_vx + other_vy * other_vy;
                                if (other_speed_sqr > 1e-8f)
                                {
                                    float velocity_alignment = my_vx * other_vx + my_vy * other_vy;
                                    if (velocity_alignment <= 0.0f ||
                                        (velocity_alignment * velocity_alignment < 0.01f * agent_speed_sqr * other_speed_sqr))
                                    {
                                        float other_approach_dot = other_vx * rel_x + other_vy * rel_y;
                                        if (other_approach_dot > 0.0f &&
                                            other_approach_dot * other_approach_dot > min_other_approach_sqr * distance_square)
                                        {
                                            float forward_dot = -(rel_x * path_dir.x + rel_y * path_dir.y);
                                            if (forward_dot > 0.0f && forward_dot * forward_dot > 0.01f * distance_square)
                                            {
                                                float rel_vx = my_vx - other_vx;
                                                float rel_vy = my_vy - other_vy;
                                                float rel_dot_to_neighbour = -(rel_vx * rel_x + rel_vy * rel_y);
                                                if (rel_dot_to_neighbour > 0.0f &&
                                                    rel_dot_to_neighbour * rel_dot_to_neighbour > min_closing_sqr * distance_square)
                                                {
                                                    AccumulatePredictiveAvoidanceFromCpa(
                                                        Float2(rel_x, rel_y),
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
                                                        out_predictive_lateral_steer);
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

        if (check_remaining_overlap && out_predictive_lateral_steer != 0.0f)
        {
            float max_ov_rad = radius + grid_max_radius;
            float max_ov_sqr = max_ov_rad * max_ov_rad;
            for (int n = 0; n < nb_count; n++)
            {
                if ((nb_dir_mask[n] & opposing_mask) == 0)
                {
                    int slot_start = nb_start[n];
                    int slot_end = nb_end[n];
                    if (nb_single[n] != 0)
                    {
                        for (int slot = slot_start; slot < slot_end; slot++)
                        {
                            float rel_x = agent_position.x - grid_sorted_pos_x[slot];
                            float rel_y = agent_position.y - grid_sorted_pos_y[slot];
                            float distance_square = rel_x * rel_x + rel_y * rel_y;
                            if (distance_square < max_ov_sqr &&
                                grid_sorted_agents[slot] != agent_index)
                            {
                                float radii_sum = radius + grid_sorted_radius[slot];
                                if (distance_square < radii_sum * radii_sum)
                                {
                                    out_predictive_lateral_steer = 0.0f;
                                    return true;
                                }
                            }
                        }
                    }
                    else
                    {
                        int target_x = nb_cx[n];
                        int target_y = nb_cy[n];
                        for (int slot = slot_start; slot < slot_end; slot++)
                        {
                            if (grid_sorted_cell_x[slot] == target_x &&
                                grid_sorted_cell_y[slot] == target_y)
                            {
                                float rel_x = agent_position.x - grid_sorted_pos_x[slot];
                                float rel_y = agent_position.y - grid_sorted_pos_y[slot];
                                float distance_square = rel_x * rel_x + rel_y * rel_y;
                                if (distance_square < max_ov_sqr &&
                                    grid_sorted_agents[slot] != agent_index)
                                {
                                    float radii_sum = radius + grid_sorted_radius[slot];
                                    if (distance_square < radii_sum * radii_sum)
                                    {
                                        out_predictive_lateral_steer = 0.0f;
                                        return true;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        return false;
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
