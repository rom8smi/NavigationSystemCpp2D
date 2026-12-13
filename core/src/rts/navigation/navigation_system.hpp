#ifndef RTS_NAVIGATION_SYSTEM_HPP
#define RTS_NAVIGATION_SYSTEM_HPP

#include "pathfinding.hpp"
#include "agents_mover.hpp"
#include "agent_type.hpp"

#include <vector>

using namespace std;

namespace rts
{
    struct NavigationSystem
    {
        NavMesh navMesh;
        Pathfinding pathfinding;
        AgentsMover agentsMover;
        bool nav_mesh_updated;
        bool nav_mesh_rebuild_needed;
        string nav_mesh_rebuild_reason;
        int nav_mesh_build_count;

        vector<Agent> agents;
        vector<Float2> agentPositions;
        vector<AgentType> agentTypes;

        vector<Obstacle> obstacles;
        vector<Obstacle> unextended_obstacles;

        Aabb worldBounds;
        Aabb paddedWorldBounds;

        float largestAgentRadius;

        void start(const vector<AgentType> &p_agent_types);
        void create_nav_mesh(vector<Obstacle> &p_obstacles, float worldSize, const string &p_reason);
        void create_nav_mesh(vector<Obstacle> &p_obstacles, Aabb &p_bounds, const string &p_reason);
        void request_nav_mesh_rebuild(const string &p_reason);
        void rebuild_nav_mesh_if_needed();
        void update(float delta);
        void AddAgent(Float2 position, int agentTypeIndex, int unitIndex, float speed);
        bool HasPath(int agentIndex);
        void SetDestination(int agentIndex, Float2 destination);
        void SetDestinationInstant(int agentIndex, Float2 destination);
        void stop(int agent_index);
        bool has_path_or_destination_update_needed(int agent_index);
        bool is_obstacle_part_in_unwalkable_navmesh(Obstacle &obstacle);
        void reset();
    };
}

#endif
