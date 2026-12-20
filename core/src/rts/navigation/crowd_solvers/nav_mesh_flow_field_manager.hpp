#ifndef RTS_NAV_MESH_FLOW_FIELD_MANAGER_HPP
#define RTS_NAV_MESH_FLOW_FIELD_MANAGER_HPP

#include "rts/math/float2.hpp"
#include <cstdint>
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
        int flow_field_keep_group_size;
        int congestion_refresh_min_group_size;
        int max_new_builds_per_step;
        int max_refresh_builds_per_step;
        float congestion_weight;
        float max_congestion_multiplier;
        float goal_cluster_cell_size;

        bool has_synced_nav_mesh;
        int current_step;
        int macro_discovery_interval;
        int last_macro_discovery_step;
        int last_prepared_agents_count;
        bool macro_region_graph_dirty;
        bool halfedge_lengths_dirty;
        bool vertex_obstacle_flags_dirty;

        vector<NavMeshFlowField> flow_fields;
        vector<int> triangle_to_field_slot;
        vector<float> triangle_area;
        vector<float> triangle_occupancy;
        vector<int> touched_triangles;

        vector<float> triangle_diffused_congestion;
        vector<float> triangle_smoothed_congestion;
        vector<int> triangle_smoothed_congestion_step;
        vector<int> diffused_touched_triangles;
        vector<unsigned char> diffused_touched_marks;
        vector<float> halfedge_length;

        vector<unsigned char> vertex_is_obstacle_corner;
        vector<float> vertex_congestion_sum;
        vector<int> vertex_congestion_count;
        vector<int> touched_vertices;

        vector<int> refresh_prev_next_triangle;
        vector<int> refresh_prev_stamps;
        int current_refresh_stamp;

        int macro_regions_count;
        vector<int> triangle_macro_region;
        vector<Float2> macro_region_centroid;
        vector<float> macro_region_area;
        vector<float> macro_region_occupancy;
        vector<float> macro_region_smoothed_congestion;
        vector<int> macro_region_smoothed_step;
        vector<int> touched_macro_regions;
        vector<int> macro_edge_starts;
        vector<int> macro_edge_targets;
        vector<float> macro_edge_lengths;
        vector<float> macro_dist;
        vector<int> macro_parent;
        vector<int> macro_source_stamps;
        int current_macro_source_stamp;
        vector<int> macro_corridor_stamps;
        int current_macro_corridor_stamp;
        vector<int> macro_bfs_queue;
        vector<int> macro_source_region_list;

        vector<int> goal_slot_by_agent;
        vector<int> agent_goal_triangle;
        vector<int> agent_own_goal_triangle;
        vector<Float2> agent_resolved_goal;
        vector<unsigned char> agent_goal_clamped;

        vector<float> agent_cached_dest_x;
        vector<float> agent_cached_dest_y;
        vector<uint8_t> agent_cached_goal_valid;
        vector<int> agent_cached_goal_triangle;
        vector<Float2> agent_cached_resolved_goal;
        vector<unsigned char> agent_cached_goal_clamped;
        vector<unsigned char> agent_was_flow_field;

        vector<int> raw_goal_triangle_touched;
        vector<int> raw_goal_triangle_representative;
        vector<int> raw_goal_triangle_cluster_anchor;
        int goal_cluster_bucket_count;
        vector<int> goal_cluster_bucket_heads;
        vector<int> goal_cluster_touched_buckets;
        vector<int> goal_cluster_entry_cell_x;
        vector<int> goal_cluster_entry_cell_y;
        vector<int> goal_cluster_entry_region;
        vector<int> goal_cluster_entry_anchor_tri;
        vector<Float2> goal_cluster_entry_anchor_pos;
        vector<int> goal_cluster_entry_next;

        int dest_cell_bucket_count;
        vector<int> dest_cell_bucket_heads;
        vector<int> dest_cell_touched_buckets;
        vector<int> dest_cell_x;
        vector<int> dest_cell_y;
        vector<int> dest_cell_count;
        vector<int> dest_cell_first_agent;
        vector<int> dest_cell_next_entry;
        vector<int> agent_next_in_dest_cell;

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
        vector<uint8_t> agent_meso_cache_valid;
        vector<int> agent_meso_cache_countdown;
        vector<Float2> agent_meso_cache_target;

        vector<Float2> agent_stuck_anchor_pos;
        vector<int> agent_stuck_steps;
        vector<int> agent_astar_fallback_until_step;

        vector<int> fast_attach_agents;
        vector<int> fast_attach_slots;
        vector<int> fast_detach_agents;
        vector<unsigned char> fast_detach_needs_repath;

        vector<int> heap_triangles;
        vector<float> heap_costs;
        vector<int> heap_positions;
        vector<int> visited_stamps;
        int current_stamp;
        int heap_size;

        NavMeshFlowFieldManager();
        void Reset();
        void ShiftOrigin(Float2 delta);
        void ClearPerAgentVectors();
        void EnsureAgentCapacity(int agents_count);
        void OnAgentsRemoved();
        void RebaseStepCounters();
        void SyncWithNavMesh(NavMesh &nav_mesh);
        void EnsureHalfedgeLengths(NavMesh &nav_mesh);
        void EnsureMacroRegionGraph(NavMesh &nav_mesh);
        void EnsureVertexObstacleFlags(NavMesh &nav_mesh);
        void BuildMacroRegionGraph(NavMesh &nav_mesh);
        float GetDecayedTriangleCongestion(int tri);
        float GetDecayedMacroCongestion(int region);
        void ComputeDiffusedAndMacroCongestion(const vector<Agent> &agents, NavMesh &nav_mesh);
        void HeapClear(int items_count);
        void HeapPushOrDecrease(int item, float cost);
        int HeapPopMin();
        static float Orient2D(const Float2 &a, const Float2 &b, const Float2 &c);
        static Float2 ComputeInsetPortalPoint(const Float2 &a, const Float2 &b, float edge_len, const Float2 &anchor, float inset_max);
        static Float2 ComputeLaneInsetCornerTarget(
            const Float2 &position,
            const Float2 &apex,
            const Float2 &corner_pos,
            int other_vertex,
            bool is_obstacle_corner,
            bool has_opposite_ray,
            const Float2 &opposite_ray_pos,
            bool is_left_corner,
            const NavMesh &nav_mesh);
        static Float2 ComputeTriangleExitMidpoint(int tri, int exit_halfedge, const NavMesh &nav_mesh);
        static Float2 ComputeTriangleCentroid(int tri, const NavMesh &nav_mesh);
        void BuildFlowField(
            int slot,
            int goal_triangle,
            const Float2 &goal_position,
            int group_count,
            bool is_refresh,
            vector<Agent> &agents,
            NavMesh &nav_mesh);
        void PrepareFlowFields(
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            NavMesh &nav_mesh);
        bool ResolveTriangleForSteer(
            int agent_index,
            int slot,
            const Float2 &position,
            int triangles_count,
            int fallback_steps,
            bool reset_stuck_on_fallback,
            int &in_out_cur_tri,
            Agent &agent,
            NavMesh &nav_mesh,
            bool &out_return_centroid,
            Float2 &out_centroid_target,
            bool &out_request_astar_fallback);
        void RunFlowFieldFunnel(
            int slot,
            int cur_tri,
            int own_goal_tri,
            const Float2 &start_pos,
            const Float2 &final_goal,
            const NavMesh &nav_mesh,
            bool stop_at_first_corner,
            int max_hops,
            int max_loop_iters,
            int max_waypoints,
            bool &out_has_result,
            Float2 &out_first_target,
            Float2 &out_apex,
            bool &out_has_left,
            bool &out_has_right,
            int &out_left_vertex,
            int &out_right_vertex,
            int &out_left_other_vertex,
            int &out_right_other_vertex,
            Float2 &out_funnel_left,
            Float2 &out_funnel_right,
            bool &out_has_last_portal,
            Float2 &out_last_portal_left,
            Float2 &out_last_portal_right,
            bool &out_reached_goal_in_funnel,
            Float2 &out_end_target,
            vector<Float2> &out_waypoints) const;
        Float2 ComputeMesoSteerTarget(
            int agent_index,
            const Float2 &position,
            Agent &agent,
            NavMesh &nav_mesh,
            bool &out_reached_goal,
            bool &out_request_astar_fallback);
        bool TraceFlowFieldPath(
            int agent_index,
            const Float2 &position,
            const Agent &agent,
            const NavMesh &nav_mesh,
            vector<Float2> &out_waypoints) const;
    };
}

#endif
