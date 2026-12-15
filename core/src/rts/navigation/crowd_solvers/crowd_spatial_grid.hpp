#ifndef RTS_CROWD_SPATIAL_GRID_HPP
#define RTS_CROWD_SPATIAL_GRID_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../agent_type.hpp"

using namespace std;

namespace rts
{
    struct CrowdSpatialGrid
    {
        float grid_cell_size;
        float grid_inverse_cell_size;
        int grid_bucket_mask;
        int grid_active_buckets;
        vector<int> grid_bucket_starts;
        vector<int> grid_bucket_cursors;
        vector<int> grid_agent_buckets;
        vector<int> grid_sorted_agents;
        vector<int> grid_sorted_cell_x;
        vector<int> grid_sorted_cell_y;
        vector<float> grid_sorted_radius;
        vector<unsigned char> grid_bucket_has_active;
        vector<int> grid_agent_cell_x;
        vector<int> grid_agent_cell_y;
        vector<float> grid_agent_vel_x;
        vector<float> grid_agent_vel_y;
        vector<float> grid_agent_radius;
        vector<unsigned char> grid_agent_is_soft;
        vector<unsigned char> grid_agent_is_static;
        vector<unsigned char> grid_agent_is_active;

        CrowdSpatialGrid();
        static int HashGridCell(int cell_x, int cell_y, int bucket_mask);
        void BuildSpatialGrid(
            vector<Float2> &agentPositions,
            float largestAgentRadius);
        void PopulateAgentGridCache(
            vector<Agent> &agents,
            vector<AgentType> &agentTypes,
            float inverse_delta_time);
        static void AccumulatePredictiveAvoidanceFromCpa(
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
            float &predictive_lateral_steer);
    };
}

#endif
