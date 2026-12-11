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

        vector<int> grid_cell_heads;
        vector<int> grid_touched_buckets;
        vector<int> grid_agent_next;
        vector<int> grid_agent_cell_x;
        vector<int> grid_agent_cell_y;

        AgentsMover();
        void MoveAgents(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<vector<int>> &agentNeighbours,
            vector<int> &agentNeighbourCounts,
            vector<AgentType> &agentTypes,
            float largestAgentRadius,
            NavMesh &navMesh,
            Pathfinding &pathfinding,
            float deltaTime);
        void CalculatePathVelocities(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            NavMesh &navMesh);
        void FindNeighboursDirect(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<vector<int>> &agentNeighbours,
            vector<int> &agentNeighbourCounts,
            float largestAgentRadius);
        void FindNeighboursWithTriangulation(
            vector<vector<int>> &agentNeighbours,
            vector<int> &agentNeighbourCounts);
        static int HashGridCell(int cell_x, int cell_y, int bucket_mask);
        void FindNeighboursWithSpatialGrid(
            vector<Float2> &agentPositions,
            vector<vector<int>> &agentNeighbours,
            vector<int> &agentNeighbourCounts,
            float largestAgentRadius);
        void CalculateVelocitiesFromNeighbours(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<vector<int>> &agentNeighbours,
            vector<int> &agentNeighbourCounts,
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
