#ifndef RTS_HIERARCHICAL_CROWD_SOLVER_HPP
#define RTS_HIERARCHICAL_CROWD_SOLVER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../agent_type.hpp"
#include "../nav_mesh.hpp"
#include "crowd_spatial_grid.hpp"
#include "nav_mesh_flow_field_manager.hpp"
#include "pbd_crowd_solver.hpp"

using namespace std;

namespace rts
{
    struct HierarchicalCrowdSolver
    {
        NavMeshFlowFieldManager flow_field_manager;

        void Reset();
        void ShiftOrigin(Float2 delta);
        void OnAgentsRemoved();
        void OnAgentsRemoved(const vector<int> &new_indices);
        void PrepareMacroFlowFields(
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            NavMesh &nav_mesh);
        bool IsFlowFieldAgent(int agent_index) const;
        bool TraceFlowFieldPath(
            int agent_index,
            const Float2 &position,
            const Agent &agent,
            const NavMesh &nav_mesh,
            vector<Float2> &out_waypoints) const;
        bool CalculateFlowFieldPathVelocity(
            int agent_index,
            const Float2 &position,
            Agent &agent,
            NavMesh &nav_mesh);
        void CalculateVelocities(
            PbdCrowdSolver &pbd_solver,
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
