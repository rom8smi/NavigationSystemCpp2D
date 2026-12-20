#ifndef RTS_DEBUG_CORRECTNESS_NAV_MESH_HPP
#define RTS_DEBUG_CORRECTNESS_NAV_MESH_HPP

#include <string>
#include <vector>
#include "rts/navigation/navigation_system.hpp"
#include "correctness_config.hpp"
#include "correctness_nav_mesh_report.hpp"
#include "correctness_anomaly.hpp"

using namespace std;

namespace rts
{
    struct DebugCorrectnessNavMesh
    {
        static void reconstruct_constraint_edges(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            vector<ConstraintEdge> &out_constraint_edges,
            vector<vector<int>> &out_obstacle_intersections);
        static int count_failed_constrained_edges(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles);
        static int count_failed_constrained_edges_for_incremental_builds(
            NavMesh &final_nav_mesh,
            vector<Obstacle> &obstacles,
            Aabb &bounds,
            int builds_delta);
        static bool is_point_strictly_inside_obstacle(
            Float2 point,
            vector<Float2> &corners,
            float boundary_epsilon);
        static bool is_point_ground_truth_walkable(
            Float2 point,
            vector<Obstacle> &obstacles,
            const vector<Aabb> &obstacle_aabbs,
            float boundary_epsilon,
            bool &out_near_boundary);
        static void analyze(
            NavMesh &nav_mesh,
            vector<Obstacle> &obstacles,
            vector<Agent> &agents,
            vector<Float2> &agent_positions,
            vector<AgentType> &agent_types,
            const CorrectnessConfig &config,
            const string &scene_name,
            int step,
            bool accumulate_across_builds,
            CorrectnessNavMeshReport &report,
            vector<CorrectnessAnomaly> &anomalies);
    };
}

#endif
