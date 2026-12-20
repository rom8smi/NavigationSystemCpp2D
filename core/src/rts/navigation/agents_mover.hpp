#ifndef RTS_AGENTS_MOVER_HPP
#define RTS_AGENTS_MOVER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "agent.hpp"
#include "agent_type.hpp"
#include "nav_mesh.hpp"
#include "pathfinding.hpp"
#include "crowd_solver_mode.hpp"
#include "agents_mover_profile_timings.hpp"
#include "crowd_solvers/crowd_spatial_grid.hpp"
#include "crowd_solvers/legacy_crowd_solver.hpp"
#include "crowd_solvers/damped_crowd_solver.hpp"
#include "crowd_solvers/pbd_crowd_solver.hpp"
#include "crowd_solvers/hierarchical_crowd_solver.hpp"
#include "crowd_solvers/hierarchical_group_crowd_solver.hpp"

using namespace std;

namespace rts
{
    struct AgentsMover
    {
        int findPathsIndex;
        int maxRepathsCount;
        int crowd_solver_mode;
        int last_crowd_solver_mode;
        bool force_walkable_check_next_step;
        bool has_synced_nav_mesh;
        bool collect_profile_timings;
        AgentsMoverProfileTimings last_profile_timings;

        CrowdSpatialGrid spatial_grid;
        LegacyCrowdSolver legacy_crowd_solver;
        DampedCrowdSolver damped_crowd_solver;
        PbdCrowdSolver pbd_crowd_solver;
        HierarchicalCrowdSolver hierarchical_crowd_solver;
        HierarchicalGroupCrowdSolver hierarchical_group_crowd_solver;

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
        void BuildSpatialGrid(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            float largestAgentRadius);
        void CalculateVelocitiesInternal(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime,
            bool use_spatial_grid);
        void CalculateVelocitiesDirect(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime);
        void SyncAgentTriangleCacheWithNavMesh(
            vector<Agent> &agents,
            NavMesh &navMesh);
        void CalculateVelocitiesWithSpatialGrid(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            NavMesh &navMesh,
            float deltaTime);
        void Repath(
            vector<Agent> &agents,
            vector<Float2> &agentPositions,
            vector<AgentType> &agentTypes,
            Pathfinding &pathfinding,
            NavMesh &navMesh);
        static bool CanReachWaypointInStraightLine(const Float2 &position, const Float2 &targetWaypoint, NavMesh &navMesh);
        static bool HasAnyActiveAgent(const vector<Agent> &agents, const vector<AgentType> &agentTypes);
        static bool HasReachedGoal(
            const Float2 &position,
            const Agent &agent,
            float stop_distance_sqr,
            NavMesh &nav_mesh);
        Float2 FollowPath(const Float2 &position, Agent &agent, NavMesh &navMesh);
    };
}

#endif
