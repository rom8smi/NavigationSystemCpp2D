#ifndef RTS_CROWD_SPATIAL_GRID_HPP
#define RTS_CROWD_SPATIAL_GRID_HPP

#include "rts/math/float2.hpp"
#include <array>
#include <cstdint>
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
        float grid_max_radius;
        int grid_bucket_mask;
        int grid_active_buckets;
        vector<int> grid_bucket_starts;
        vector<int> grid_bucket_cursors;
        vector<int> grid_non_empty_buckets;
        vector<unsigned char> grid_bucket_single_cell;
        vector<uint16_t> grid_bucket_dir_mask;
        vector<int> grid_agent_buckets;
        vector<int> grid_sorted_agents;
        vector<int> grid_sorted_cell_x;
        vector<int> grid_sorted_cell_y;
        vector<float> grid_sorted_pos_x;
        vector<float> grid_sorted_pos_y;
        vector<float> grid_sorted_vel_x;
        vector<float> grid_sorted_vel_y;
        vector<float> grid_sorted_radius;
        vector<unsigned char> grid_sorted_is_soft;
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
        static int ComputeVelocitySector16(float vx, float vy);
        static uint16_t ComputeOpposingSectorMask16(int sector);
        void BuildSpatialGrid(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float largestAgentRadius);
        void PopulateAgentGridCache(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float inverse_delta_time);
        int GatherNineNeighborBuckets(
            int cell_x,
            int cell_y,
            array<int, 9> &out_start,
            array<int, 9> &out_end,
            array<int, 9> &out_cx,
            array<int, 9> &out_cy,
            array<unsigned char, 9> &out_single,
            array<uint16_t, 9> &out_dir_mask,
            uint16_t &out_combined_dir_mask,
            unsigned char &out_any_active) const;
        int GatherFourForwardNeighborBuckets(
            int cell_x,
            int cell_y,
            array<int, 4> &out_start,
            array<int, 4> &out_end,
            array<int, 4> &out_cx,
            array<int, 4> &out_cy,
            array<unsigned char, 4> &out_single,
            array<unsigned char, 4> &out_has_active) const;
        bool EvaluateHoistedCpaAvoidance(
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
            float &out_predictive_lateral_steer) const;
        static float ComputePredictScale(float density, float dist_to_dest_sqr, float radius);
        static void EvaluateCpaCandidate(
            float rel_x,
            float rel_y,
            float distance_square,
            float radii_sum,
            const Float2 &path_dir,
            const Float2 &right_dir,
            float agent_speed,
            float agent_speed_sqr,
            float my_vx,
            float my_vy,
            float other_vx,
            float other_vy,
            float min_other_approach_sqr,
            float min_closing_sqr,
            float &out_predictive_lateral_steer);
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
