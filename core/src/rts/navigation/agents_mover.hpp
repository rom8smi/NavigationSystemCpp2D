#ifndef RTS_AGENTS_MOVER_HPP
#define RTS_AGENTS_MOVER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "agent.hpp"
#include "agent_type.hpp"
#include "nav_mesh.hpp"
#include "pathfinding.hpp"
#include "crowd_solver_mode.hpp"

using namespace std;

namespace rts
{
    struct AgentsMover
    {
        float epsilon;
        int findPathsIndex;
        int maxRepathsCount;
        float velocitySmoothingMin;
        float velocitySmoothingMax;
        int localAvoidancePowerFactor;
        int crowd_solver_mode;
        int pbd_iterations;
        float pbd_hard_stiffness;
        float pbd_soft_stiffness;
        float pbd_opposing_slip;
        float pbd_last_delta_time;

        float grid_cell_size;
        float grid_inverse_cell_size;
        int grid_bucket_mask;
        vector<int> grid_cell_heads;
        vector<int> grid_touched_buckets;
        vector<int> grid_agent_next;
        vector<int> grid_agent_cell_x;
        vector<int> grid_agent_cell_y;
        vector<float> grid_agent_vel_x;
        vector<float> grid_agent_vel_y;
        vector<float> grid_agent_radius;
        vector<unsigned char> grid_agent_is_soft;
        vector<unsigned char> grid_agent_is_static;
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
        bool force_walkable_check_next_step;

        AgentsMover();
        void MoveAgents(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float largestAgentRadius,
            NavMesh &navMesh,
            Pathfinding &pathfinding,
            float deltaTime);
        void CalculatePathVelocities(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            NavMesh &navMesh);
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
        static void AccumulateOverlapAvoidance(
            const Float2 &relative,
            float distance_square,
            float radii_sum_square,
            bool is_soft_avoidance,
            float epsilon,
            int local_avoidance_power_factor,
            Float2 &avoidance_velocity,
            Float2 &soft_avoidance_velocity,
            bool &has_soft_avoidance,
            float &power_factor_sum);
        static void AccumulateDampedOverlapAvoidance(
            const Float2 &relative,
            float distance_square,
            float radii_sum,
            bool is_soft_avoidance,
            bool is_opposing_flow,
            const Float2 &right_dir,
            float epsilon,
            int agent_index,
            int neighbour_index,
            Float2 &avoidance_velocity,
            Float2 &soft_avoidance_velocity,
            bool &has_soft_avoidance,
            float &power_factor_sum);
        void CalculateVelocitiesDirect(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime);
        void CalculateVelocitiesWithSpatialGrid(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime);
        void CalculateVelocitiesDampedDirect(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime);
        void CalculateVelocitiesDampedWithSpatialGrid(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime);
        void ResolvePbdPair(
            int i,
            int j,
            float dt_scale,
            float soft_stiffness_dt,
            float hard_min_stiffness_dt,
            float hard_max_stiffness_dt,
            vector<Agent> &agents);
        void CalculateVelocitiesPbdStep(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid);
        void CalculateVelocitiesPbd(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid);
        void CalculateFinalVelocities(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            NavMesh &navMesh,
            float deltaTime,
            int i);
        void CalculateDampedFinalVelocities(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            NavMesh &navMesh,
            float deltaTime,
            int i);
        void Repath(vector<Agent> &agents, vector<Float2> &agentPositions, Pathfinding &pathfinding, NavMesh &navMesh);
        static bool CanReachWaypointInStraightLine(const Float2 &position, const Float2 &targetWaypoint, NavMesh &navMesh);
        Float2 FollowPath(Float2 &position, Agent &agent, NavMesh &navMesh);
    };
}

#endif
