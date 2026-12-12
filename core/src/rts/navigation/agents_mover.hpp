#ifndef RTS_AGENTS_MOVER_HPP
#define RTS_AGENTS_MOVER_HPP

#include "rts/math/float2.hpp"
#include "rts/navigation/delaunator/delaunator.hpp"
#include <vector>
#include "agent.hpp"
#include "agent_type.hpp"
#include "nav_mesh.hpp"
#include "pathfinding.hpp"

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
        int maxLocalAvoidanceNeighbours;
        Delaunator triangulation;

        float grid_cell_size;
        float grid_inverse_cell_size;
        int grid_bucket_mask;
        vector<int> grid_cell_heads;
        vector<int> grid_touched_buckets;
        vector<int> grid_agent_next;
        vector<int> grid_agent_cell_x;
        vector<int> grid_agent_cell_y;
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
        void AccumulateNeighbourAvoidance(
            int neighbour_index,
            Float2 &agent_position,
            float radius,
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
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
        void CalculateFinalVelocities(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            NavMesh &navMesh,
            float deltaTime,
            int i);
        void Repath(vector<Agent> &agents, vector<Float2> &agentPositions, Pathfinding &pathfinding, NavMesh &navMesh);
        Float2 FollowPath(Float2 &position, Agent &agent, NavMesh &navMesh);
    };
}

#endif
