#ifndef RTS_HIERARCHICAL_GROUP_CROWD_SOLVER_HPP
#define RTS_HIERARCHICAL_GROUP_CROWD_SOLVER_HPP

#include "rts/math/float2.hpp"
#include "rts/math/spatial_particle_cluster.hpp"
#include <vector>
#include "../agent.hpp"
#include "../agent_type.hpp"
#include "../nav_mesh.hpp"
#include "../pathfinding.hpp"
#include "hierarchical_group_node.hpp"
#include "hierarchical_group_persistence.hpp"

using namespace std;

namespace rts
{
    struct HierarchicalGroupCrowdSolver
    {
        int branching_factor;
        int max_hierarchy_levels;
        int min_group_size;
        int rebuild_interval_steps;
        int max_group_repaths_per_step;
        int detour_lock_duration_steps;
        int max_yield_steps;

        int current_step;
        int last_rebuild_step;
        int next_persistent_id;
        bool has_synced_nav_mesh;
        bool agents_reindexed;
        int last_agents_count;
        int last_moving_agents_count;
        int active_groups_count;

        vector<HierarchicalGroupNode> nodes;
        vector<int> level_starts;
        vector<int> level_counts;
        vector<int> active_group_indices;
        vector<int> sorted_agent_indices;
        vector<int> agent_to_active_group;
        vector<int> child_node_indices;
        vector<HierarchicalGroupPersistence> previous_groups;

        vector<Float2> temp_positions;
        vector<Float2> temp_headings;
        vector<Float2> temp_destinations;
        vector<int> temp_indices;
        vector<int> temp_next_sorted_agents;
        vector<int> temp_stack;
        vector<float> temp_remaining_lengths;
        vector<int> temp_moving_indices;
        vector<SpatialParticleCluster> temp_base_clusters;
        vector<SpatialParticleCluster> temp_parent_clusters;
        vector<int> temp_rebase_stack;
        vector<int> temp_matched_prev;
        vector<int> temp_best_prev;
        vector<float> temp_best_dist;
        vector<Float2> temp_tail_waypoints;
        vector<float> temp_opp_min;
        vector<float> temp_opp_max;
        vector<float> temp_block_min;
        vector<float> temp_block_max;
        vector<float> temp_gap_centers;
        vector<Float2> temp_group_planned_vel;
        vector<Float2> temp_group_planned_dir;
        vector<float> temp_group_planned_speed;
        vector<int> ungrouped_moving_indices;
        bool ungrouped_sync_full_needed;

        vector<Float2> agent_cached_steer_target;
        vector<int> agent_cached_steer_group;
        vector<int> agent_cached_steer_wp;
        vector<int> agent_cached_steer_step;
        vector<int> agent_cached_los_blocked_count;
        vector<unsigned char> agent_cached_steer_mode;
        vector<int> agent_individual_until_step;

        HierarchicalGroupCrowdSolver();
        void Reset();
        void ShiftOrigin(Float2 delta);
        void OnAgentsRemoved();
        void OnAgentsRemoved(const vector<int> &new_indices);
        bool IsGroupSteeredAgent(int agent_index) const;
        int GetActiveGroupsCount() const;
        void SnapshotPreviousActiveGroups();
        void RebuildHierarchy(
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            vector<AgentType> &agent_types,
            NavMesh &nav_mesh,
            bool nav_mesh_changed);
        void SelectActiveSteeringGroups(
            NavMesh &nav_mesh,
            bool nav_mesh_changed);
        void MatchTemporalPersistence(NavMesh &nav_mesh, bool nav_mesh_changed);
        void UpdateActiveGroupsLive(
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            vector<AgentType> &agent_types,
            NavMesh &nav_mesh);
        void UpdateGroupPathsAndEncounters(
            vector<Agent> &agents,
            vector<AgentType> &agent_types,
            Pathfinding &pathfinding,
            NavMesh &nav_mesh,
            bool nav_mesh_changed);
        void PrepareGroups(
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            vector<AgentType> &agent_types,
            Pathfinding &pathfinding,
            NavMesh &nav_mesh);
        bool CalculateGroupPathVelocity(
            int agent_index,
            const Float2 &position,
            Agent &agent,
            NavMesh &nav_mesh);
        static Float2 SafeNormalize(const Float2 &v);
        static Float2 GetPlannedGroupVelocity(const HierarchicalGroupNode &node);
        static Float2 ProjectPointOnSegmentClamped(
            const Float2 &origin,
            const Float2 &end,
            const Float2 &point,
            float min_t,
            float max_t);
        static Float2 SmoothPathDirection(const Float2 &prev_dir, const Float2 &desired_dir, int wall_contact_steps);
        static float ComputeRemainingPathLength(
            const Float2 &origin,
            const vector<Float2> &waypoints,
            int start_index);
        static float ProbeCorridorClearance(
            const Float2 &origin,
            const Float2 &direction,
            float max_distance,
            NavMesh &nav_mesh);
        static void StringPullWaypoints(
            const Float2 &origin,
            vector<Float2> &waypoints,
            NavMesh &nav_mesh);
        static void InitDefaultGroupNode(
            HierarchicalGroupNode &node,
            int level,
            int child_start,
            int child_count,
            int agent_start,
            int agent_count,
            const Float2 &centroid,
            float bounding_radius,
            float effective_radius,
            const Float2 &avg_vel,
            const Float2 &avg_head,
            const Float2 &avg_dest,
            bool dest_snapped,
            int walkable_region_id,
            int centroid_triangle);
        static bool ValidateDetourWaypoint(
            const Float2 &origin,
            const Float2 &candidate,
            const Float2 &next_static_wp,
            bool has_after_wp,
            const Float2 &after_static_wp,
            NavMesh &nav_mesh);
        static bool TryFindDetourCandidate(
            const Float2 &origin,
            const Float2 &encounter_center,
            const Float2 &side_dir,
            float full_offset,
            const Float2 &next_static_wp,
            bool has_after_wp,
            const Float2 &after_static_wp,
            NavMesh &nav_mesh,
            Float2 &out_candidate);
        static int GetWalkableRegionForPoint(const Float2 &point, NavMesh &nav_mesh);
        static int GetWalkableRegionForAgent(const Agent &agent, const Float2 &point, NavMesh &nav_mesh);
        static float ComputeEffectiveRadius(int agent_count, float bounding_radius, float agent_radius);
        static bool CanReachTargetCleanly(const Float2 &origin, const Float2 &target, NavMesh &nav_mesh);
        static bool CanReachTargetCleanly(
            const Float2 &origin,
            const Float2 &target,
            int start_triangle_hint,
            int target_triangle_hint,
            NavMesh &nav_mesh);
        static int FindWalkableTriangleWithHint(const Float2 &point, int hint_triangle, NavMesh &nav_mesh);
        static Float2 SnapPointToWalkableAgentPosition(
            const Float2 &point,
            const vector<Agent> &agents,
            const vector<Float2> &agent_positions,
            const vector<int> &sorted_indices,
            int start,
            int count,
            int hint_triangle,
            NavMesh &nav_mesh,
            int &out_triangle);
        static Float2 SnapPointToWalkableAgentDestination(
            const Float2 &point,
            const vector<Agent> &agents,
            const vector<int> &sorted_indices,
            int start,
            int count,
            NavMesh &nav_mesh,
            bool &out_snapped);
    };
}

#endif
