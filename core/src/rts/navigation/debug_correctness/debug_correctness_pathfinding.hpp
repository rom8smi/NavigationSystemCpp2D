#ifndef RTS_DEBUG_CORRECTNESS_PATHFINDING_HPP
#define RTS_DEBUG_CORRECTNESS_PATHFINDING_HPP

#include <string>
#include <vector>
#include "rts/navigation/pathfinding.hpp"
#include "correctness_config.hpp"
#include "correctness_nav_mesh_report.hpp"
#include "correctness_pathfinding_report.hpp"
#include "correctness_anomaly.hpp"

using namespace std;

namespace rts
{
    struct DebugCorrectnessPathfinding
    {
        Pathfinding scratch_pathfinding;
        Heap theta_open_set;
        vector<PathfindingNode> theta_nodes;
        vector<int> theta_closed_set;
        vector<int> theta_touched_nodes;
        vector<Float2> theta_node_positions;
        vector<vector<int>> theta_neighbours;
        int theta_base_nodes_count;
        int built_for_nav_mesh_build_count;

        vector<float> suboptimality_samples;
        vector<float> bloat_samples;

        DebugCorrectnessPathfinding();
        void reset_scene_samples();
        void build_for_nav_mesh(NavMesh &nav_mesh, int nav_mesh_build_count);
        float find_theta_star_length(
            Float2 start_pos,
            Float2 target_pos,
            NavMesh &nav_mesh,
            bool &out_success);
        bool compute_raw_midpoint_length(
            Float2 start_pos,
            Float2 target_pos,
            NavMesh &nav_mesh,
            float &out_raw_length);
        bool has_unwalkable_segment(
            Float2 start_pos,
            vector<Float2> &waypoints,
            NavMesh &nav_mesh);
        static bool has_boundary_detour_waypoint(
            Float2 start_pos,
            Float2 target_pos,
            vector<Float2> &waypoints,
            NavMesh &nav_mesh);
        static float calculate_polyline_length_from_start(
            Float2 start_pos,
            vector<Float2> &waypoints);
        void evaluate_query(
            Float2 start_pos,
            Float2 target_pos,
            bool is_live_agent,
            int agent_index,
            bool has_provided_waypoints,
            const vector<Float2> &provided_waypoints,
            NavMesh &nav_mesh,
            int nav_mesh_build_count,
            const CorrectnessConfig &config,
            const string &scene_name,
            int step,
            CorrectnessPathfindingReport &report,
            vector<CorrectnessAnomaly> &anomalies);
        void run_static_probes(
            NavMesh &nav_mesh,
            int nav_mesh_build_count,
            const CorrectnessNavMeshReport &nav_mesh_report,
            const CorrectnessConfig &config,
            const string &scene_name,
            int step,
            CorrectnessPathfindingReport &report,
            vector<CorrectnessAnomaly> &anomalies);
        void finalize_report(CorrectnessPathfindingReport &report);
        static float compute_percentile(vector<float> &values, float percentile_01);
    };
}

#endif
