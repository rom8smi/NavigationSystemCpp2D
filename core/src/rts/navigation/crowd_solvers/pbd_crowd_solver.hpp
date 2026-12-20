#ifndef RTS_PBD_CROWD_SOLVER_HPP
#define RTS_PBD_CROWD_SOLVER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../agent_type.hpp"
#include "../nav_mesh.hpp"
#include "crowd_spatial_grid.hpp"
#include "nav_mesh_flow_field_manager.hpp"
#include "pbd_contact_pair.hpp"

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
        vector<float> pbd_sorted_pred_x;
        vector<float> pbd_sorted_pred_y;
        vector<float> pbd_corr_x;
        vector<float> pbd_corr_y;
        vector<int> pbd_overlap_count;
        vector<int> pbd_last_overlap_count;
        vector<PbdContactPair> pbd_pairs;
        vector<int> pbd_touched_agents;
        vector<float> pbd_block_nx;
        vector<float> pbd_block_ny;
        vector<float> pbd_block_strength;
        vector<float> pbd_block_accum_x;
        vector<float> pbd_block_accum_y;
        vector<float> pbd_crowd_arrive_time;
        vector<unsigned char> pbd_blocked_by_arrived;
        vector<float> pbd_max_corr;
        vector<float> pbd_path_vel_x;
        vector<float> pbd_path_vel_y;
        vector<unsigned char> pbd_agent_flags;
        vector<unsigned char> pbd_agent_is_moving;
        vector<unsigned char> pbd_wall_contact;

        PbdCrowdSolver();
        void Reset();
        void OnAgentsRemoved();
        void OnAgentsRemoved(const vector<int> &new_indices);
        static bool ProjectAgentAgainstNavMeshWalls(
            float &px,
            float &py,
            int &cached_triangle,
            NavMesh &nav_mesh,
            bool accumulate_block,
            float &out_block_x,
            float &out_block_y);
        static void ComputePredictedPosition(
            const Float2 &agent_position,
            const Float2 &path_dir,
            const Float2 &avoidance_velocity,
            const Float2 &prev_final_velocity,
            float power_factor_sum,
            float block_strength,
            float block_nx,
            float block_ny,
            float speed_delta_time,
            float prev_dt_ratio,
            float intent_smooth_dt,
            float idle_coast_dt,
            float &out_pred_x,
            float &out_pred_y);
        void ResolvePbdPair(
            int i,
            int j,
            float diff_x,
            float diff_y,
            float dist_sqr,
            float radii_sum,
            float dt_scale,
            float soft_stiffness_dt,
            float hard_min_stiffness_dt,
            float hard_max_stiffness_dt,
            vector<Agent> &agents,
            bool use_flow_field,
            NavMeshFlowFieldManager &flow_field_manager);
        void ProcessPbdBucketRange(
            const CrowdSpatialGrid &spatial_grid,
            int i,
            float px_i,
            float py_i,
            float rad_i,
            float max_collect_sqr,
            int slot_start,
            int slot_end,
            bool is_single,
            int target_cell_x,
            int target_cell_y,
            bool order_pair_indices,
            float dt_scale,
            float soft_stiffness_dt,
            float hard_min_stiffness_dt,
            float hard_max_stiffness_dt,
            vector<Agent> &agents,
            bool use_flow_field,
            NavMeshFlowFieldManager &flow_field_manager);
        void CalculateVelocitiesStep(
            CrowdSpatialGrid &spatial_grid,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid,
            bool force_walkable_check,
            bool use_flow_field,
            NavMeshFlowFieldManager &flow_field_manager);
        void CalculateVelocities(
            CrowdSpatialGrid &spatial_grid,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid,
            bool force_walkable_check,
            bool use_flow_field,
            NavMeshFlowFieldManager &flow_field_manager);
    };
}

#endif
