#include "debug_correctness_nav_mesh.hpp"
#include "rts/navigation/constrainautor/constrainautor_edge_validator.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/debug/debug.hpp"
#include <algorithm>
#include <cstdint>

namespace rts
{
    void DebugCorrectnessNavMesh::reconstruct_constraint_edges(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles,
        vector<ConstraintEdge> &out_constraint_edges,
        vector<vector<int>> &out_obstacle_intersections)
    {
        out_constraint_edges.clear();
        out_obstacle_intersections.clear();

        LegacyNavMeshBuilder scratch_builder;
        vector<Obstacle> obstacles_copy = obstacles;
        vector<Float2> scratch_points;
        int scratch_world_bound_corners = 0;
        scratch_builder.BuildArrangement(
            obstacles_copy,
            nav_mesh.worldBounds,
            scratch_points,
            out_constraint_edges,
            out_obstacle_intersections,
            scratch_world_bound_corners);
    }

    int DebugCorrectnessNavMesh::count_failed_constrained_edges(
        NavMesh &nav_mesh,
        vector<Obstacle> &obstacles)
    {
        if (nav_mesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID ||
            nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            nav_mesh.EnsureLegacyDerivedArrays();
            return ConstrainautorEdgeValidator::edges_constrained_test(
                "edges_constrained_test",
                nav_mesh.delaunator,
                nav_mesh.last_constraint_edges);
        }

        vector<ConstraintEdge> constraint_edges;
        vector<vector<int>> obstacle_intersections;
        reconstruct_constraint_edges(nav_mesh, obstacles, constraint_edges, obstacle_intersections);
        return ConstrainautorEdgeValidator::edges_constrained_test(
            "edges_constrained_test",
            nav_mesh.delaunator,
            constraint_edges);
    }

    int DebugCorrectnessNavMesh::count_failed_constrained_edges_for_incremental_builds(
        NavMesh &final_nav_mesh,
        vector<Obstacle> &obstacles,
        Aabb &bounds,
        int builds_delta)
    {
        int final_failed = count_failed_constrained_edges(final_nav_mesh, obstacles);
        int obstacles_count = obstacles.size();
        int final_repeat_count = 1;
        if (builds_delta > obstacles_count && obstacles_count > 0)
        {
            final_repeat_count = 1 + (builds_delta - obstacles_count);
        }
        int total_failed = final_failed * final_repeat_count;

        if (builds_delta > 1 && obstacles_count > 1)
        {
            int start_prefix = MathUtils::max(1, obstacles_count - (builds_delta - 1));
            for (int k = start_prefix; k < obstacles_count; k++)
            {
                vector<Obstacle> prefix_obstacles;
                prefix_obstacles.reserve(k);
                for (int i = 0; i < k; i++)
                {
                    prefix_obstacles.push_back(obstacles[i]);
                }
                NavMesh scratch;
                scratch.builder_mode = final_nav_mesh.builder_mode;
                scratch.Create(prefix_obstacles, bounds, "parity_prefix");
                total_failed += count_failed_constrained_edges(scratch, prefix_obstacles);
            }
        }
        return total_failed;
    }

    bool DebugCorrectnessNavMesh::is_point_strictly_inside_obstacle(
        Float2 point,
        vector<Float2> &corners,
        float boundary_epsilon)
    {
        int corners_count = corners.size();
        if (corners_count < 3)
        {
            return false;
        }

        if (!VectorUtils::IsPointInPolygon(point, corners))
        {
            return false;
        }

        float eps_sqr = boundary_epsilon * boundary_epsilon;
        int prev = corners_count - 1;
        for (int i = 0; i < corners_count; i++)
        {
            Float2 nearest = VectorUtils::FindNearestPointOnLineSegment(corners[prev], corners[i], point);
            if ((nearest - point).length_squared() <= eps_sqr)
            {
                return false;
            }
            prev = i;
        }

        return true;
    }

    bool DebugCorrectnessNavMesh::is_point_ground_truth_walkable(
        Float2 point,
        vector<Obstacle> &obstacles,
        const vector<Aabb> &obstacle_aabbs,
        float boundary_epsilon,
        bool &out_near_boundary)
    {
        out_near_boundary = false;
        float eps_sqr = boundary_epsilon * boundary_epsilon;
        bool inside_any_obstacle = false;
        bool inside_walkable_obstacle = false;

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            if (obstacles[i].is_walkability_enabled &&
                point.x >= obstacle_aabbs[i].minX - boundary_epsilon &&
                point.x <= obstacle_aabbs[i].maxX + boundary_epsilon &&
                point.y >= obstacle_aabbs[i].minY - boundary_epsilon &&
                point.y <= obstacle_aabbs[i].maxY + boundary_epsilon)
            {
                int corners_count = obstacles[i].obstacleCorners.size();
                if (corners_count >= 3)
                {
                    int prev = corners_count - 1;
                    for (int c = 0; c < corners_count; c++)
                    {
                        Float2 nearest = VectorUtils::FindNearestPointOnLineSegment(
                            obstacles[i].obstacleCorners[prev],
                            obstacles[i].obstacleCorners[c],
                            point);
                        if ((nearest - point).length_squared() <= eps_sqr)
                        {
                            out_near_boundary = true;
                        }
                        prev = c;
                    }

                    if (VectorUtils::IsPointInPolygonWithAabb(
                            point,
                            obstacles[i].obstacleCorners,
                            obstacle_aabbs[i].minX,
                            obstacle_aabbs[i].maxX,
                            obstacle_aabbs[i].minY,
                            obstacle_aabbs[i].maxY))
                    {
                        inside_any_obstacle = true;
                        if (obstacles[i].isWalkable)
                        {
                            inside_walkable_obstacle = true;
                        }
                    }
                }
            }
        }

        if (!inside_any_obstacle)
        {
            return true;
        }

        return inside_walkable_obstacle;
    }

    void DebugCorrectnessNavMesh::analyze(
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
        vector<CorrectnessAnomaly> &anomalies)
    {
        if (!accumulate_across_builds)
        {
            report = CorrectnessNavMeshReport();
        }
        else
        {
            report.triangle_component_ids.clear();
        }

        nav_mesh.EnsureLegacyDerivedArrays();
        report.nav_mesh_builds_analyzed++;
        report.all_points_count = nav_mesh.GetActivePointsCount();
        report.all_triangles_count = nav_mesh.GetActiveTrianglesCount();
        report.walkable_triangles_count = nav_mesh.GetActiveWalkableTrianglesCount();
        report.unwalkable_triangles_count = nav_mesh.unwalkableTriangles.size();
        report.obstacles_count = obstacles.size();

        vector<ConstraintEdge> constraint_edges;
        vector<vector<int>> reconstructed_intersections;
        if (nav_mesh.builder_mode == NavMeshBuilderMode::FIXED_POINT_GRID ||
            nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT)
        {
            constraint_edges = nav_mesh.last_constraint_edges;
        }
        else
        {
            reconstruct_constraint_edges(nav_mesh, obstacles, constraint_edges, reconstructed_intersections);
        }

        int failed_constrained = ConstrainautorEdgeValidator::edges_constrained_test(
            "edges_constrained_test",
            nav_mesh.delaunator,
            constraint_edges);
        report.failed_constrained_edges_count = failed_constrained;
        report.total_failed_constrained_edges_across_builds += failed_constrained;

        if (failed_constrained > 0)
        {
            int points_count = nav_mesh.delaunator.coords.size() / 2;
            vector<vector<int>> connections;
            connections.resize(points_count);
            int halfedges_count = nav_mesh.delaunator.triangles.size();
            for (int e = 0; e < halfedges_count; e++)
            {
                int next_e = Delaunator::NextHalfedge(e);
                int p = nav_mesh.delaunator.triangles[e];
                int q = nav_mesh.delaunator.triangles[next_e];
                if (p >= 0 && q >= 0 && p < points_count && q < points_count)
                {
                    connections[p].push_back(q);
                    connections[q].push_back(p);
                }
            }

            int constraint_edges_count = constraint_edges.size();
            int logged_edges = 0;
            for (int i = 0; i < constraint_edges_count; i++)
            {
                int p = constraint_edges[i].p;
                int q = constraint_edges[i].q;
                bool found = false;
                if (p >= 0 && p < points_count && q >= 0 && q < points_count)
                {
                    int conn_count = connections[p].size();
                    for (int j = 0; j < conn_count; j++)
                    {
                        if (connections[p][j] == q)
                        {
                            found = true;
                            break;
                        }
                    }
                    if (!found && logged_edges < config.max_anomalies_per_category)
                    {
                        logged_edges++;
                        Float2 a = nav_mesh.allPoints[p];
                        Float2 b = nav_mesh.allPoints[q];
                        CorrectnessAnomaly anomaly;
                        anomaly.category = "missing_constrained_edge";
                        anomaly.scene_name = scene_name;
                        anomaly.step = step;
                        anomaly.severity = (a - b).length();
                        anomaly.detail = "edge=(" + to_string(p) + "," + to_string(q) +
                                         ") p=(" + to_string(a.x) + "," + to_string(a.y) +
                                         ") q=(" + to_string(b.x) + "," + to_string(b.y) +
                                         ") total_missing=" + to_string(failed_constrained);
                        anomalies.push_back(anomaly);
                    }
                }
            }
        }

        // Duplicate vertices check via sorted x-coordinate sweep
        int points_count = nav_mesh.allPoints.size();
        bool filter_active_vertices =
            nav_mesh.use_halfedge_hull_storage &&
            nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT &&
            nav_mesh.tiled_fixed_point_builder.slotted_mesh_valid;
        int duplicate_vertices = 0;
        if (points_count > 1)
        {
            vector<int> sorted_point_indices;
            sorted_point_indices.reserve(points_count);
            for (int i = 0; i < points_count; i++)
            {
                if (!filter_active_vertices || nav_mesh.tiled_fixed_point_builder.vertex_is_active[i] != 0)
                {
                    sorted_point_indices.push_back(i);
                }
            }
            int active_indices_count = sorted_point_indices.size();
            sort(sorted_point_indices.begin(), sorted_point_indices.end(), [&nav_mesh](int a, int b) {
                return nav_mesh.allPoints[a].x < nav_mesh.allPoints[b].x;
            });

            float eps = config.duplicate_vertex_epsilon;
            float eps_sqr = eps * eps;
            for (int i = 0; i < active_indices_count; i++)
            {
                int idx_a = sorted_point_indices[i];
                Float2 pa = nav_mesh.allPoints[idx_a];
                for (int j = i + 1; j < active_indices_count; j++)
                {
                    int idx_b = sorted_point_indices[j];
                    Float2 pb = nav_mesh.allPoints[idx_b];
                    if (pb.x - pa.x > eps)
                    {
                        break;
                    }
                    if ((pb - pa).length_squared() <= eps_sqr)
                    {
                        duplicate_vertices++;
                    }
                }
            }
        }
        report.duplicate_vertices_count = duplicate_vertices;

        // Triangle quality: degenerate & sliver check
        int triangles_count = nav_mesh.trianglesWalkability.size();
        int degenerate_triangles = 0;
        int sliver_triangles = 0;
        float min_angle_deg = 180.0f;
        float rad_to_deg = 180.0f / MathUtils::PI;

        for (int t = 0; t < triangles_count; t++)
        {
            if (nav_mesh.trianglesWalkability[t] != -2)
            {
                int e0 = 3 * t;
                Float2 p0 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0]];
                Float2 p1 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 1]];
                Float2 p2 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 2]];

                Float2 d01 = p1 - p0;
                Float2 d02 = p2 - p0;
                Float2 d12 = p2 - p1;
                float twice_area = MathUtils::abs(d01.cross(d02));
                float area = 0.5f * twice_area;

                if (area <= config.degenerate_area_epsilon)
                {
                    degenerate_triangles++;
                    if (nav_mesh.trianglesWalkability[t] == -1)
                    {
                        sliver_triangles++;
                        min_angle_deg = 0.0f;
                    }
                }
                else if (nav_mesh.trianglesWalkability[t] == -1)
                {
                    Float2 e_a = p1 - p0;
                    Float2 e_b = p2 - p0;
                    float a0 = MathUtils::atan2(MathUtils::abs(e_a.cross(e_b)), e_a.dot(e_b)) * rad_to_deg;

                    Float2 e_c = p0 - p1;
                    Float2 e_d = d12;
                    float a1 = MathUtils::atan2(MathUtils::abs(e_c.cross(e_d)), e_c.dot(e_d)) * rad_to_deg;

                    Float2 e_e = p0 - p2;
                    Float2 e_f = p1 - p2;
                    float a2 = MathUtils::atan2(MathUtils::abs(e_e.cross(e_f)), e_e.dot(e_f)) * rad_to_deg;

                    float tri_min = MathUtils::min(a0, MathUtils::min(a1, a2));
                    if (tri_min < min_angle_deg)
                    {
                        min_angle_deg = tri_min;
                    }
                    if (tri_min < config.sliver_min_angle_degrees)
                    {
                        sliver_triangles++;
                    }
                }
            }
        }
        report.degenerate_triangles_count = degenerate_triangles;
        report.sliver_triangles_count = sliver_triangles;
        report.min_triangle_angle_degrees = min_angle_deg;

        // Precompute obstacle AABBs once for overlap, interior edge, and walkability queries
        int obstacles_count = obstacles.size();
        vector<Aabb> obstacle_aabbs;
        obstacle_aabbs.resize(obstacles_count);
        for (int i = 0; i < obstacles_count; i++)
        {
            int c_count = obstacles[i].obstacleCorners.size();
            if (c_count > 0)
            {
                float min_x = obstacles[i].obstacleCorners[0].x;
                float max_x = min_x;
                float min_y = obstacles[i].obstacleCorners[0].y;
                float max_y = min_y;
                for (int c = 1; c < c_count; c++)
                {
                    Float2 pt = obstacles[i].obstacleCorners[c];
                    min_x = MathUtils::min(min_x, pt.x);
                    max_x = MathUtils::max(max_x, pt.x);
                    min_y = MathUtils::min(min_y, pt.y);
                    max_y = MathUtils::max(max_y, pt.y);
                }
                obstacle_aabbs[i] = Aabb{.minX = min_x, .maxX = max_x, .minY = min_y, .maxY = max_y};
            }
            else
            {
                obstacle_aabbs[i] = Aabb{.minX = 0.0f, .maxX = -1.0f, .minY = 0.0f, .maxY = -1.0f};
            }
        }

        // Overlapping obstacle pairs (unordered i < j)
        int overlapping_pairs = 0;
        if (obstacles_count > 1)
        {
            vector<uint8_t> pair_marked;
            pair_marked.resize(obstacles_count * obstacles_count, 0);

            int inter_count = reconstructed_intersections.size();
            for (int i = 0; i < inter_count; i++)
            {
                int list_count = reconstructed_intersections[i].size();
                for (int k = 0; k < list_count; k++)
                {
                    int j = reconstructed_intersections[i][k];
                    if (j >= 0 && j < obstacles_count && i != j)
                    {
                        int a = i < j ? i : j;
                        int b = i < j ? j : i;
                        int key = a * obstacles_count + b;
                        if (pair_marked[key] == 0)
                        {
                            pair_marked[key] = 1;
                            overlapping_pairs++;
                        }
                    }
                }
            }

            // Containment check (one obstacle strictly inside another without edge intersection)
            for (int i = 0; i < obstacles_count; i++)
            {
                if (obstacles[i].obstacleCorners.size() >= 3)
                {
                    for (int j = i + 1; j < obstacles_count; j++)
                    {
                        int key = i * obstacles_count + j;
                        if (pair_marked[key] == 0 && obstacles[j].obstacleCorners.size() >= 3)
                        {
                            if (obstacle_aabbs[i].maxX >= obstacle_aabbs[j].minX &&
                                obstacle_aabbs[i].minX <= obstacle_aabbs[j].maxX &&
                                obstacle_aabbs[i].maxY >= obstacle_aabbs[j].minY &&
                                obstacle_aabbs[i].minY <= obstacle_aabbs[j].maxY)
                            {
                                bool contains = VectorUtils::IsPointInPolygon(obstacles[i].obstacleCorners[0], obstacles[j].obstacleCorners) ||
                                                VectorUtils::IsPointInPolygon(obstacles[j].obstacleCorners[0], obstacles[i].obstacleCorners);
                                if (contains)
                                {
                                    pair_marked[key] = 1;
                                    overlapping_pairs++;
                                }
                            }
                        }
                    }
                }
            }
        }
        report.overlapping_obstacle_pairs_count = overlapping_pairs;

        // Interior constrained edges inside unwalkable obstacles (un-unioned overlap artifact)
        int interior_obstacle_edges = 0;
        int constraint_edges_count = constraint_edges.size();
        for (int i = 0; i < constraint_edges_count; i++)
        {
            int p = constraint_edges[i].p;
            int q = constraint_edges[i].q;
            if (p >= 0 && p < points_count && q >= 0 && q < points_count)
            {
                Float2 mid = (nav_mesh.allPoints[p] + nav_mesh.allPoints[q]) * 0.5f;
                bool inside_walkable_bridge = false;
                for (int o = 0; o < obstacles_count; o++)
                {
                    if (obstacles[o].is_walkability_enabled &&
                        obstacles[o].isWalkable &&
                        obstacles[o].obstacleCorners.size() >= 3 &&
                        mid.x >= obstacle_aabbs[o].minX &&
                        mid.x <= obstacle_aabbs[o].maxX &&
                        mid.y >= obstacle_aabbs[o].minY &&
                        mid.y <= obstacle_aabbs[o].maxY)
                    {
                        if (VectorUtils::IsPointInPolygonWithAabb(
                                mid,
                                obstacles[o].obstacleCorners,
                                obstacle_aabbs[o].minX,
                                obstacle_aabbs[o].maxX,
                                obstacle_aabbs[o].minY,
                                obstacle_aabbs[o].maxY))
                        {
                            inside_walkable_bridge = true;
                            break;
                        }
                    }
                }
                if (!inside_walkable_bridge)
                {
                    for (int o = 0; o < obstacles_count; o++)
                    {
                        if (obstacles[o].is_walkability_enabled &&
                            !obstacles[o].isWalkable &&
                            mid.x >= obstacle_aabbs[o].minX &&
                            mid.x <= obstacle_aabbs[o].maxX &&
                            mid.y >= obstacle_aabbs[o].minY &&
                            mid.y <= obstacle_aabbs[o].maxY &&
                            is_point_strictly_inside_obstacle(mid, obstacles[o].obstacleCorners, 1e-3f))
                        {
                            interior_obstacle_edges++;
                            break;
                        }
                    }
                }
            }
        }
        report.interior_obstacle_edges_count = interior_obstacle_edges;

        // Centroid walkability verification vs ground-truth obstacle geometry
        int centroid_mismatches = 0;
        for (int t = 0; t < triangles_count; t++)
        {
            if (nav_mesh.trianglesWalkability[t] != -2)
            {
                Float2 centroid = nav_mesh.allTriangleCentroids[t];
                bool near_boundary = false;
                bool gt_walkable = nav_mesh.worldBounds.IsInside(centroid) &&
                                   is_point_ground_truth_walkable(centroid, obstacles, obstacle_aabbs, 1e-4f, near_boundary);
                bool nav_walkable = (nav_mesh.trianglesWalkability[t] == -1);
                if (!near_boundary && gt_walkable != nav_walkable)
                {
                    centroid_mismatches++;
                    if (centroid_mismatches <= config.max_anomalies_per_category)
                    {
                        CorrectnessAnomaly anomaly;
                        anomaly.category = "walkability_mismatch";
                        anomaly.scene_name = scene_name;
                        anomaly.step = step;
                        anomaly.severity = 1.0f;
                        anomaly.detail = "triangle=" + to_string(t) +
                                         " centroid=(" + to_string(centroid.x) + "," + to_string(centroid.y) +
                                         ") nav_walkable=" + to_string(nav_walkable ? 1 : 0) +
                                         " ground_truth_walkable=" + to_string(gt_walkable ? 1 : 0);
                        anomalies.push_back(anomaly);
                    }
                }
            }
        }
        report.centroid_walkability_mismatches_count = centroid_mismatches;

        // Hull boundary consistency across allEdges
        int hull_mismatches = 0;
        int all_edges_count = nav_mesh.allEdges.size();
        int hull_refs_count = nav_mesh.hullEdgeTriangulationEdgeToObstacleIndices.size();
        for (int i = 0; i < all_edges_count; i++)
        {
            int e = nav_mesh.allEdges[i].index;
            if (e >= 0 && e < hull_refs_count)
            {
                int opposite = nav_mesh.delaunator.halfedges[e];
                bool expected_hull = false;
                if (opposite >= 0)
                {
                    int t0 = Delaunator::TriangleOfEdge(e);
                    int t1 = Delaunator::TriangleOfEdge(opposite);
                    bool w0 = (nav_mesh.trianglesWalkability[t0] == -1);
                    bool w1 = (nav_mesh.trianglesWalkability[t1] == -1);
                    bool o0 = (nav_mesh.trianglesWalkability[t0] >= 0);
                    bool o1 = (nav_mesh.trianglesWalkability[t1] >= 0);
                    expected_hull = (w0 && o1) || (w1 && o0);
                }
                bool recorded_hull = (nav_mesh.hullEdgeTriangulationEdgeToObstacleIndices[e] != -1);
                if (nav_mesh.use_halfedge_hull_storage && !recorded_hull && opposite >= 0 && opposite < hull_refs_count)
                {
                    recorded_hull = (nav_mesh.hullEdgeTriangulationEdgeToObstacleIndices[opposite] != -1);
                }
                if (expected_hull != recorded_hull)
                {
                    hull_mismatches++;
                }
            }
        }
        report.hull_boundary_mismatches_count = hull_mismatches;

        // Connected components & enclosed walkable pockets (BFS over walkable triangles)
        report.triangle_component_ids.resize(triangles_count, -1);
        vector<float> component_areas;
        vector<int> component_triangle_counts;
        vector<bool> component_touches_bounds;
        vector<Float2> component_sample_points;
        vector<int> bfs_queue;
        float bound_eps = 0.05f;
        float total_walkable_area = 0.0f;

        for (int t = 0; t < triangles_count; t++)
        {
            if (nav_mesh.trianglesWalkability[t] == -1 && report.triangle_component_ids[t] == -1)
            {
                int comp_id = component_areas.size();
                float comp_area = 0.0f;
                int comp_tris = 0;
                bool touches_bounds = false;
                Float2 sample_point = nav_mesh.allTriangleCentroids[t];

                report.triangle_component_ids[t] = comp_id;
                bfs_queue.clear();
                bfs_queue.push_back(t);
                int q_head = 0;
                int max_bfs_steps = (int)nav_mesh.trianglesWalkability.size() + 1;

                while (q_head < (int)bfs_queue.size())
                {
                    if (q_head >= max_bfs_steps)
                    {
                        Debug::log("DebugCorrectnessNavMesh BFS loop limit reached");
                        break;
                    }
                    int cur = bfs_queue[q_head];
                    q_head++;
                    comp_tris++;

                    int e0 = 3 * cur;
                    Float2 p0 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0]];
                    Float2 p1 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 1]];
                    Float2 p2 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 2]];
                    float tri_area = 0.5f * MathUtils::abs((p1 - p0).cross(p2 - p0));
                    comp_area += tri_area;

                    Float2 pts[3] = {p0, p1, p2};
                    for (int k = 0; k < 3; k++)
                    {
                        if (MathUtils::abs(pts[k].x - nav_mesh.worldBounds.minX) <= bound_eps ||
                            MathUtils::abs(pts[k].x - nav_mesh.worldBounds.maxX) <= bound_eps ||
                            MathUtils::abs(pts[k].y - nav_mesh.worldBounds.minY) <= bound_eps ||
                            MathUtils::abs(pts[k].y - nav_mesh.worldBounds.maxY) <= bound_eps)
                        {
                            touches_bounds = true;
                        }

                        int e = e0 + k;
                        int opposite = nav_mesh.delaunator.halfedges[e];
                        if (opposite == -1)
                        {
                            touches_bounds = true;
                        }
                        else
                        {
                            int opp_t = Delaunator::TriangleOfEdge(opposite);
                            if (nav_mesh.trianglesWalkability[opp_t] == -1 &&
                                report.triangle_component_ids[opp_t] == -1)
                            {
                                report.triangle_component_ids[opp_t] = comp_id;
                                bfs_queue.push_back(opp_t);
                            }
                        }
                    }
                }

                total_walkable_area += comp_area;
                component_areas.push_back(comp_area);
                component_triangle_counts.push_back(comp_tris);
                component_touches_bounds.push_back(touches_bounds);
                component_sample_points.push_back(sample_point);
            }
        }

        int components_count = component_areas.size();
        report.walkable_components_count = components_count;

        int main_comp = -1;
        float main_area = -1.0f;
        for (int c = 0; c < components_count; c++)
        {
            if (component_touches_bounds[c] && component_areas[c] > main_area)
            {
                main_area = component_areas[c];
                main_comp = c;
            }
        }
        if (main_comp == -1)
        {
            for (int c = 0; c < components_count; c++)
            {
                if (component_areas[c] > main_area)
                {
                    main_area = component_areas[c];
                    main_comp = c;
                }
            }
        }
        report.main_component_id = main_comp;

        if (total_walkable_area > 0.0f && main_comp != -1)
        {
            report.largest_component_area_fraction = component_areas[main_comp] / total_walkable_area;
        }
        else
        {
            report.largest_component_area_fraction = 1.0f;
        }

        int pockets_count = 0;
        int pockets_tris = 0;
        float pockets_area = 0.0f;
        for (int c = 0; c < components_count; c++)
        {
            if (c != main_comp && !component_touches_bounds[c])
            {
                pockets_count++;
                pockets_tris += component_triangle_counts[c];
                pockets_area += component_areas[c];
                CorrectnessAnomaly anomaly;
                anomaly.category = "enclosed_pocket";
                anomaly.scene_name = scene_name;
                anomaly.step = step;
                anomaly.severity = component_areas[c];
                anomaly.detail = "component_id=" + to_string(c) +
                                 " triangles=" + to_string(component_triangle_counts[c]) +
                                 " area=" + to_string(component_areas[c]) +
                                 " sample=(" + to_string(component_sample_points[c].x) + "," +
                                 to_string(component_sample_points[c].y) + ")";
                anomalies.push_back(anomaly);
            }
        }
        report.enclosed_pockets_count = pockets_count;
        report.enclosed_pockets_triangle_count = pockets_tris;
        report.enclosed_pockets_area = pockets_area;

        // Initial agent placement vs pockets & reachability
        if (report.nav_mesh_builds_analyzed == 1)
        {
            int agents_count = agents.size();
            int spawned_unwalkable = 0;
            int trapped_in_pockets = 0;
            int unreachable_dests = 0;
            for (int i = 0; i < agents_count; i++)
            {
                int type_idx = agents[i].agentTypeIndex;
                if (type_idx >= 0 && type_idx < (int)agent_types.size() && !agent_types[type_idx].isStatic)
                {
                    Float2 pos = agent_positions[i];
                    int tri_start = nav_mesh.FindWalkableTriangleForPoint(pos);
                    if (tri_start == -1 || nav_mesh.trianglesWalkability[tri_start] != -1)
                    {
                        spawned_unwalkable++;
                    }
                    else
                    {
                        int comp_start = report.triangle_component_ids[tri_start];
                        if (comp_start != -1 && comp_start != main_comp && !component_touches_bounds[comp_start])
                        {
                            trapped_in_pockets++;
                        }

                        if (agents[i].followingPath || agents[i].destinationUpdateNeeded || agents[i].searchPathLater)
                        {
                            int tri_dest = nav_mesh.FindWalkableTriangleForPoint(agents[i].destination);
                            if (tri_dest == -1 || nav_mesh.trianglesWalkability[tri_dest] != -1)
                            {
                                unreachable_dests++;
                            }
                            else if (report.triangle_component_ids[tri_dest] != comp_start)
                            {
                                unreachable_dests++;
                            }
                        }
                    }
                }
            }
            report.agents_spawned_in_unwalkable_count = spawned_unwalkable;
            report.trapped_agents_in_pockets_count = trapped_in_pockets;
            report.unreachable_destinations_count = unreachable_dests;
        }
    }
}
