#ifndef RTS_DAMPED_CROWD_SOLVER_HPP
#define RTS_DAMPED_CROWD_SOLVER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../agent_type.hpp"
#include "../nav_mesh.hpp"
#include "crowd_spatial_grid.hpp"

using namespace std;

namespace rts
{
    struct DampedCrowdSolver
    {
        float epsilon;

        DampedCrowdSolver();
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
        void CalculateDampedFinalVelocities(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            NavMesh &navMesh,
            float deltaTime,
            int i,
            bool force_walkable_check);
        void CalculateVelocitiesDirect(
            CrowdSpatialGrid &spatial_grid,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool force_walkable_check);
        void CalculateVelocitiesWithSpatialGrid(
            CrowdSpatialGrid &spatial_grid,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool force_walkable_check);
    };
}

#endif
