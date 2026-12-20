#include "hierarchical_crowd_solver.hpp"
#include "crowd_solver_utils.hpp"
#include "rts/math/math_utils.hpp"

namespace rts
{
    void HierarchicalCrowdSolver::Reset()
    {
        flow_field_manager.Reset();
    }

    void HierarchicalCrowdSolver::ShiftOrigin(Float2 delta)
    {
        flow_field_manager.ShiftOrigin(delta);
    }

    void HierarchicalCrowdSolver::OnAgentsRemoved()
    {
        flow_field_manager.OnAgentsRemoved();
    }

    void HierarchicalCrowdSolver::OnAgentsRemoved(const vector<int> &new_indices)
    {
        (void)new_indices;
        flow_field_manager.OnAgentsRemoved();
    }

    void HierarchicalCrowdSolver::PrepareMacroFlowFields(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        NavMesh &nav_mesh)
    {
        flow_field_manager.PrepareFlowFields(agents, agent_positions, nav_mesh);
    }

    bool HierarchicalCrowdSolver::IsFlowFieldAgent(int agent_index) const
    {
        int slots_count = flow_field_manager.goal_slot_by_agent.size();
        if (agent_index >= 0 && agent_index < slots_count)
        {
            return flow_field_manager.goal_slot_by_agent[agent_index] != -1;
        }
        return false;
    }

    bool HierarchicalCrowdSolver::TraceFlowFieldPath(
        int agent_index,
        const Float2 &position,
        const Agent &agent,
        const NavMesh &nav_mesh,
        vector<Float2> &out_waypoints) const
    {
        return flow_field_manager.TraceFlowFieldPath(agent_index, position, agent, nav_mesh, out_waypoints);
    }

    bool HierarchicalCrowdSolver::CalculateFlowFieldPathVelocity(
        int agent_index,
        const Float2 &position,
        Agent &agent,
        NavMesh &nav_mesh)
    {
        if (!IsFlowFieldAgent(agent_index))
        {
            return false;
        }

        bool reached_goal = false;
        bool request_astar_fallback = false;
        Float2 steer_target = flow_field_manager.ComputeMesoSteerTarget(
            agent_index,
            position,
            agent,
            nav_mesh,
            reached_goal,
            request_astar_fallback);

        if (request_astar_fallback)
        {
            flow_field_manager.goal_slot_by_agent[agent_index] = -1;
            agent.destinationUpdateNeeded = true;
            int wp_count = agent.waypoints.size();
            if (wp_count == 0 || agent.currentWaypointIndex < 0 || agent.currentWaypointIndex >= wp_count)
            {
                agent.followingPath = false;
            }
            return false;
        }

        if (reached_goal)
        {
            float stop_distance_sqr = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
            float own_dest_dist_sqr = (agent.destination - position).length_squared();
            bool dest_unwalkable = nav_mesh.IsDestinationUnreachableOrUnwalkable(position, agent.destination);
            bool reached_own_dest = (own_dest_dist_sqr < stop_distance_sqr);
            if (reached_own_dest && own_dest_dist_sqr > 0.01f && !dest_unwalkable)
            {
                reached_own_dest = CrowdSolverUtils::CanReachPointCleanly(position, agent.destination, nav_mesh);
            }

            if (reached_own_dest || dest_unwalkable)
            {
                if (agent.waypoints.size() == 0)
                {
                    agent.waypoints.push_back(steer_target);
                }
                agent.followingPath = false;
                agent.destinationUpdateNeeded = false;
                agent.searchPathLater = false;
                agent.pathMovementFailuresCount = 0;
                agent.currentWaypointIndex = agent.waypoints.size();
                agent.pathVelocity = Float2(0.0f, 0.0f);
                return true;
            }

            flow_field_manager.goal_slot_by_agent[agent_index] = -1;
            agent.destinationUpdateNeeded = true;
            agent.followingPath = true;
            agent.searchPathLater = false;
            return false;
        }

        if ((int)agent.waypoints.size() != 1)
        {
            agent.waypoints.resize(1);
        }
        agent.waypoints[0] = steer_target;
        agent.currentWaypointIndex = 0;

        Float2 relative = steer_target - position;
        Float2 desired_dir = relative.normalized();
        if (agent.wall_contact_steps == 0 &&
            desired_dir.length_squared() > 0.5f &&
            agent.pathVelocity.length_squared() > 0.5f)
        {
            float align_dot = desired_dir.x * agent.pathVelocity.x + desired_dir.y * agent.pathVelocity.y;
            if (align_dot > 0.55f)
            {
                Float2 blended = Float2(
                    agent.pathVelocity.x * 0.35f + desired_dir.x * 0.65f,
                    agent.pathVelocity.y * 0.35f + desired_dir.y * 0.65f);
                desired_dir = blended.normalized();
            }
        }
        agent.pathVelocity = desired_dir;
        return true;
    }

    void HierarchicalCrowdSolver::CalculateVelocities(
        PbdCrowdSolver &pbd_solver,
        CrowdSpatialGrid &spatial_grid,
        vector<Agent> &agents,
        vector<Float2> &agentPositions,
        vector<AgentType> &agentTypes,
        NavMesh &navMesh,
        float deltaTime,
        bool use_spatial_grid,
        bool force_walkable_check)
    {
        pbd_solver.CalculateVelocities(
            spatial_grid,
            agents,
            agentPositions,
            agentTypes,
            navMesh,
            deltaTime,
            use_spatial_grid,
            force_walkable_check,
            true,
            flow_field_manager);
    }
}
