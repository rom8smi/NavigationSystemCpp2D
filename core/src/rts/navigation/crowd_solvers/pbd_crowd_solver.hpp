#ifndef RTS_PBD_CROWD_SOLVER_HPP
#define RTS_PBD_CROWD_SOLVER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../agent_type.hpp"
#include "../nav_mesh.hpp"
#include "crowd_spatial_grid.hpp"

using namespace std;

namespace rts
{
    struct PbdCrowdSolver
    {
        int pbd_iterations;
        float pbd_hard_stiffness;
        float pbd_soft_stiffness;
        float pbd_opposing_slip;
        float pbd_last_delta_time;

        vector<float> pbd_pred_x;
        vector<float> pbd_pred_y;
        vector<float> pbd_corr_x;
        vector<float> pbd_corr_y;
        vector<int> pbd_overlap_count;
        vector<int> pbd_last_overlap_count;
        vector<int> pbd_pair_a;
        vector<int> pbd_pair_b;
        vector<float> pbd_block_nx;
        vector<float> pbd_block_ny;
        vector<float> pbd_block_strength;
        vector<float> pbd_block_accum_x;
        vector<float> pbd_block_accum_y;
        vector<float> pbd_crowd_arrive_time;
        vector<unsigned char> pbd_blocked_by_arrived;
        vector<float> pbd_pair_radii_sum;
        vector<unsigned char> pbd_pair_flags;
        vector<float> pbd_max_corr;
        vector<unsigned char> pbd_agent_is_moving;
        vector<unsigned char> pbd_wall_contact;

        PbdCrowdSolver();
        void ResolvePbdPair(
            CrowdSpatialGrid &spatial_grid,
            int i,
            int j,
            float dt_scale,
            float soft_stiffness_dt,
            float hard_min_stiffness_dt,
            float hard_max_stiffness_dt,
            vector<Agent> &agents);
        void CalculateVelocitiesStep(
            CrowdSpatialGrid &spatial_grid,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid,
            bool force_walkable_check);
        void CalculateVelocities(
            CrowdSpatialGrid &spatial_grid,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid,
            bool force_walkable_check);
    };
}

#endif
