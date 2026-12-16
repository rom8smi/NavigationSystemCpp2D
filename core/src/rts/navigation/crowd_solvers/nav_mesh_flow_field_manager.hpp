#ifndef RTS_NAV_MESH_FLOW_FIELD_MANAGER_HPP
#define RTS_NAV_MESH_FLOW_FIELD_MANAGER_HPP

#include "rts/math/float2.hpp"
#include <vector>
#include "../agent.hpp"
#include "../nav_mesh.hpp"
#include "nav_mesh_flow_field.hpp"

using namespace std;

namespace rts
{
    struct NavMeshFlowFieldManager
    {
        int max_flow_fields;
        int flow_field_min_group_size;
        int congestion_refresh_interval;
        int congestion_refresh_min_group_size;
        int max_new_builds_per_step;
        int max_refresh_builds_per_step;
        float congestion_weight;
        float max_congestion_multiplier;

        int last_nav_mesh_build_version;
        int current_step;

        vector<NavMeshFlowField> flow_fields;
        vector<int> triangle_to_field_slot;
        vector<float> triangle_area;
        vector<int> triangle_agent_count;
        vector<float> triangle_congestion;
        vector<int> touched_triangles;

        vector<int> goal_slot_by_agent;
        vector<int> agent_goal_triangle;
        vector<Float2> agent_resolved_goal;
        vector<unsigned char> agent_goal_clamped;

        vector<float> agent_cached_dest_x;
        vector<float> agent_cached_dest_y;
        vector<int> agent_cached_goal_version;
        vector<int> agent_cached_goal_triangle;
        vector<Float2> agent_cached_resolved_goal;
        vector<unsigned char> agent_cached_goal_clamped;
        vector<unsigned char> agent_was_flow_field;

        vector<int> goal_triangle_agent_counts;
        vector<int> goal_triangle_touched;
        vector<int> goal_triangle_representative_agent;
        vector<int> goal_triangle_first_agent;
        vector<int> agent_next_in_goal_group;
        vector<int> source_target_stamps;
        int current_source_stamp;

        vector<int> agent_meso_cache_tri;
        vector<int> agent_meso_cache_slot;
        vector<int> agent_meso_cache_rebuilt_step;
        vector<int> agent_meso_cache_version;
        vector<int> agent_meso_cache_countdown;
        vector<Float2> agent_meso_cache_target;

        vector<int> heap_triangles;
        vector<float> heap_costs;
        vector<int> heap_positions;
        vector<int> visited_stamps;
        int current_stamp;
        int heap_size;

        NavMeshFlowFieldManager();
        void Reset();
        void SyncWithNavMesh(NavMesh &nav_mesh);
        void HeapClear(int triangles_count);
        void HeapPushOrDecrease(int tri, float cost);
        int HeapPopMin();
        static float Orient2D(const Float2 &a, const Float2 &b, const Float2 &c);
        static Float2 ComputeInsetPortalPoint(const Float2 &a, const Float2 &b, const Float2 &anchor, float inset_max);
        static Float2 ComputeInsetCornerTarget(const Float2 &corner_pos, int other_vertex, NavMesh &nav_mesh);
        void BuildFlowField(
            int slot,
            int goal_triangle,
            const Float2 &goal_position,
            bool goal_is_clamped,
            vector<Agent> &agents,
            NavMesh &nav_mesh);
        void PrepareFlowFields(
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            NavMesh &nav_mesh);
        Float2 ComputeMesoSteerTarget(
            int agent_index,
            const Float2 &position,
            Agent &agent,
            NavMesh &nav_mesh,
            bool &out_reached_goal);
    };
}

#endif
