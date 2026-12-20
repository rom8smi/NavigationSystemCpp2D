#include "debug_correctness_pathfinding.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/random.hpp"
#include "rts/debug/debug.hpp"
#include <algorithm>

namespace rts
{
    DebugCorrectnessPathfinding::DebugCorrectnessPathfinding()
    {
        theta_base_nodes_count = 0;
        built_for_nav_mesh_build_count = -1;
    }

    void DebugCorrectnessPathfinding::reset_scene_samples()
    {
        suboptimality_samples.clear();
        bloat_samples.clear();
        built_for_nav_mesh_build_count = -1;
    }

    void DebugCorrectnessPathfinding::build_for_nav_mesh(NavMesh &nav_mesh, int nav_mesh_build_count)
    {
        nav_mesh.EnsureLegacyDerivedArrays();
        built_for_nav_mesh_build_count = nav_mesh_build_count;
        scratch_pathfinding.CreateNodes(nav_mesh);

        theta_open_set.Clear(theta_nodes);
        theta_nodes.clear();
        theta_closed_set.clear();
        theta_touched_nodes.clear();
        theta_node_positions.clear();
        theta_neighbours.clear();

        int points_count = nav_mesh.allPoints.size();
        theta_base_nodes_count = points_count;

        for (int i = 0; i < points_count; i++)
        {
            theta_nodes.push_back(PathfindingNode{
                .gCost = 0.0f,
                .hCost = 0.0f,
                .parent = -1,
                .heapIndex = -1,
                .isInClosedSet = false});
            theta_node_positions.push_back(nav_mesh.allPoints[i]);
            theta_neighbours.push_back(vector<int>());
        }

        int edges_count = nav_mesh.allEdges.size();
        for (int i = 0; i < edges_count; i++)
        {
            int e = nav_mesh.allEdges[i].index;
            if (nav_mesh.edgesWalkability[e])
            {
                int p = nav_mesh.allEdges[i].p;
                int q = nav_mesh.allEdges[i].q;
                theta_neighbours[p].push_back(q);
                theta_neighbours[q].push_back(p);
            }
        }

        for (int i = 0; i < 2; i++)
        {
            theta_nodes.push_back(PathfindingNode{
                .gCost = 0.0f,
                .hCost = 0.0f,
                .parent = -1,
                .heapIndex = -1,
                .isInClosedSet = false});
            theta_node_positions.push_back(Float2(0.0f, 0.0f));
            theta_neighbours.push_back(vector<int>());
        }
    }

    float DebugCorrectnessPathfinding::find_theta_star_length(
        Float2 start_pos,
        Float2 target_pos,
        NavMesh &nav_mesh,
        bool &out_success)
    {
        out_success = false;
        if (theta_base_nodes_count == 0)
        {
            return 0.0f;
        }

        int start_tri = nav_mesh.FindWalkableTriangleForPoint(start_pos);
        int target_tri = nav_mesh.FindWalkableTriangleForPoint(target_pos);
        if (start_tri == -1 || target_tri == -1 ||
            nav_mesh.trianglesWalkability[start_tri] != -1 ||
            nav_mesh.trianglesWalkability[target_tri] != -1)
        {
            return 0.0f;
        }

        float direct_dist_sqr = (target_pos - start_pos).length_squared();
        if (direct_dist_sqr < 1e-6f)
        {
            out_success = true;
            return 0.0f;
        }

        if (start_tri == target_tri || nav_mesh.CanPointsBeReachedInStraightLine(start_pos, target_pos))
        {
            out_success = true;
            return MathUtils::sqrt(direct_dist_sqr);
        }

        int start_node = theta_base_nodes_count;
        int target_node = theta_base_nodes_count + 1;

        theta_node_positions[start_node] = start_pos;
        theta_node_positions[target_node] = target_pos;
        theta_neighbours[start_node].clear();
        theta_neighbours[target_node].clear();

        int added_target_corners[3] = {-1, -1, -1};
        int start_e0 = 3 * start_tri;
        int target_e0 = 3 * target_tri;
        for (int k = 0; k < 3; k++)
        {
            int ps = nav_mesh.delaunator.triangles[start_e0 + k];
            if (ps >= 0 && ps < theta_base_nodes_count)
            {
                theta_neighbours[start_node].push_back(ps);
            }

            int pt = nav_mesh.delaunator.triangles[target_e0 + k];
            if (pt >= 0 && pt < theta_base_nodes_count)
            {
                theta_neighbours[pt].push_back(target_node);
                added_target_corners[k] = pt;
            }
        }

        theta_closed_set.clear();
        theta_touched_nodes.clear();

        theta_nodes[start_node].gCost = 0.0f;
        theta_nodes[start_node].hCost = MathUtils::sqrt(direct_dist_sqr);
        theta_nodes[start_node].parent = start_node;
        theta_nodes[start_node].isInClosedSet = false;
        theta_touched_nodes.push_back(start_node);
        theta_open_set.Add(start_node, theta_nodes);

        int max_theta_iterations = (int)theta_nodes.size() * 4 + 64;
        int theta_iterations = 0;

        while (theta_open_set.count > 0)
        {
            if (theta_iterations >= max_theta_iterations)
            {
                Debug::log("DebugCorrectnessPathfinding theta* loop limit reached");
                break;
            }
            theta_iterations++;

            int current = theta_open_set.RemoveFirst(theta_nodes);
            theta_nodes[current].isInClosedSet = true;
            theta_closed_set.push_back(current);

            if (current == target_node)
            {
                out_success = true;
                break;
            }

            int nbrs_count = theta_neighbours[current].size();
            for (int i = 0; i < nbrs_count; i++)
            {
                int neighbour = theta_neighbours[current][i];
                if (!theta_nodes[neighbour].isInClosedSet)
                {
                    int candidate_parent = current;
                    int grand_parent = theta_nodes[current].parent;
                    if (grand_parent != -1 && grand_parent != current)
                    {
                        Float2 grand_pos = theta_node_positions[grand_parent];
                        Float2 nbr_pos = theta_node_positions[neighbour];
                        if ((nbr_pos - grand_pos).length_squared() < 1e-8f ||
                            nav_mesh.CanPointsBeReachedInStraightLine(grand_pos, nbr_pos))
                        {
                            candidate_parent = grand_parent;
                        }
                    }

                    float edge_len = (theta_node_positions[neighbour] - theta_node_positions[candidate_parent]).length();
                    float new_g = theta_nodes[candidate_parent].gCost + edge_len;

                    if (theta_nodes[neighbour].heapIndex == -1 || new_g < theta_nodes[neighbour].gCost)
                    {
                        if (theta_nodes[neighbour].heapIndex == -1)
                        {
                            theta_touched_nodes.push_back(neighbour);
                        }
                        theta_nodes[neighbour].gCost = new_g;
                        theta_nodes[neighbour].hCost = (theta_node_positions[target_node] - theta_node_positions[neighbour]).length();
                        theta_nodes[neighbour].parent = candidate_parent;

                        if (theta_nodes[neighbour].heapIndex == -1)
                        {
                            theta_open_set.Add(neighbour, theta_nodes);
                        }
                        else
                        {
                            theta_open_set.UpdateItem(neighbour, theta_nodes);
                        }
                    }
                }
            }
        }

        float total_length = out_success ? theta_nodes[target_node].gCost : 0.0f;

        // Clean up dynamic target node links on target triangle corners
        for (int k = 0; k < 3; k++)
        {
            int pt = added_target_corners[k];
            if (pt >= 0 && theta_neighbours[pt].size() > 0)
            {
                theta_neighbours[pt].pop_back();
            }
        }
        theta_neighbours[start_node].clear();
        theta_neighbours[target_node].clear();

        theta_open_set.Clear(theta_nodes);
        int touched_count = theta_touched_nodes.size();
        for (int i = 0; i < touched_count; i++)
        {
            int node_idx = theta_touched_nodes[i];
            theta_nodes[node_idx].gCost = 0.0f;
            theta_nodes[node_idx].hCost = 0.0f;
            theta_nodes[node_idx].parent = -1;
            theta_nodes[node_idx].heapIndex = -1;
            theta_nodes[node_idx].isInClosedSet = false;
        }
        theta_closed_set.clear();
        theta_touched_nodes.clear();

        return total_length;
    }

    bool DebugCorrectnessPathfinding::compute_raw_midpoint_length(
        Float2 start_pos,
        Float2 target_pos,
        NavMesh &nav_mesh,
        float &out_raw_length)
    {
        out_raw_length = 0.0f;
        if (scratch_pathfinding.nodesCount == 0 ||
            (int)scratch_pathfinding.nodeEdgeRefs.size() != nav_mesh.delaunator.trianglesLen)
        {
            return false;
        }

        int start_node = scratch_pathfinding.nodesCount;
        int target_node = scratch_pathfinding.nodesCount + 1;

        int start_tri = scratch_pathfinding.UpdatePositionNodeEdges(start_pos, nav_mesh, start_node);
        int target_tri = scratch_pathfinding.UpdatePositionNodeEdges(target_pos, nav_mesh, target_node);

        if (start_tri == -1 || target_tri == -1)
        {
            scratch_pathfinding.ClearPathSearch();
            return false;
        }

        if (start_tri == target_tri)
        {
            scratch_pathfinding.ClearPathSearch();
            out_raw_length = (target_pos - start_pos).length();
            return true;
        }

        bool found = false;
        scratch_pathfinding.openSet.Add(start_node, scratch_pathfinding.nodes);

        int max_raw_iterations = (int)scratch_pathfinding.nodes.size() * 4 + 64;
        int raw_iterations = 0;

        while (scratch_pathfinding.openSet.count > 0)
        {
            if (raw_iterations >= max_raw_iterations)
            {
                Debug::log("DebugCorrectnessPathfinding raw midpoint loop limit reached");
                break;
            }
            raw_iterations++;

            int current_node = scratch_pathfinding.openSet.RemoveFirst(scratch_pathfinding.nodes);
            scratch_pathfinding.nodes[current_node].isInClosedSet = true;
            scratch_pathfinding.closedSet.push_back(current_node);

            if (current_node == target_node)
            {
                found = true;
                break;
            }

            int nbrs_count = scratch_pathfinding.edge_node_neighbour_counts[current_node];
            int offset = current_node * scratch_pathfinding.edge_node_neighbour_stride;
            for (int i = 0; i < nbrs_count; i++)
            {
                int neighbour = scratch_pathfinding.edge_node_neighbours[offset + i];
                if (!scratch_pathfinding.nodes[neighbour].isInClosedSet)
                {
                    float new_g = scratch_pathfinding.nodes[current_node].gCost +
                                  scratch_pathfinding.GetDistance(current_node, neighbour);
                    if (new_g < scratch_pathfinding.nodes[neighbour].gCost ||
                        scratch_pathfinding.nodes[neighbour].heapIndex == -1)
                    {
                        scratch_pathfinding.nodes[neighbour].gCost = new_g;
                        scratch_pathfinding.nodes[neighbour].hCost = scratch_pathfinding.GetDistance(neighbour, target_node);
                        scratch_pathfinding.nodes[neighbour].parent = current_node;

                        if (scratch_pathfinding.nodes[neighbour].heapIndex == -1)
                        {
                            scratch_pathfinding.openSet.Add(neighbour, scratch_pathfinding.nodes);
                        }
                        else
                        {
                            scratch_pathfinding.openSet.UpdateItem(neighbour, scratch_pathfinding.nodes);
                        }
                    }
                }
            }
        }

        if (found)
        {
            int cur_node = target_node;
            int nodes_count = (int)scratch_pathfinding.nodes.size();
            int max_steps = nodes_count + 1;
            int steps = 0;
            float raw_len = 0.0f;
            Float2 prev_pos = scratch_pathfinding.nodePositions[cur_node];
            while (cur_node != start_node)
            {
                if (cur_node < 0 || cur_node >= nodes_count || steps >= max_steps)
                {
                    Debug::log("DebugCorrectnessPathfinding raw retrace loop limit or invalid parent reached");
                    break;
                }
                steps++;
                cur_node = scratch_pathfinding.nodes[cur_node].parent;
                if (cur_node >= 0 && cur_node < nodes_count)
                {
                    Float2 cur_pos = scratch_pathfinding.nodePositions[cur_node];
                    raw_len += (cur_pos - prev_pos).length();
                    prev_pos = cur_pos;
                }
            }
            out_raw_length = raw_len;
        }

        int raw_closed_count = scratch_pathfinding.closedSet.size();
        for (int i = 0; i < raw_closed_count; i++)
        {
            int node_idx = scratch_pathfinding.closedSet[i];
            scratch_pathfinding.nodes[node_idx].gCost = 0.0f;
            scratch_pathfinding.nodes[node_idx].hCost = 0.0f;
            scratch_pathfinding.nodes[node_idx].parent = -1;
            scratch_pathfinding.nodes[node_idx].heapIndex = -1;
            scratch_pathfinding.nodes[node_idx].isInClosedSet = false;
        }
        scratch_pathfinding.openSet.Clear(scratch_pathfinding.nodes);
        scratch_pathfinding.closedSet.clear();
        scratch_pathfinding.ClearPathSearch();
        return found;
    }

    bool DebugCorrectnessPathfinding::has_unwalkable_segment(
        Float2 start_pos,
        vector<Float2> &waypoints,
        NavMesh &nav_mesh)
    {
        Float2 prev = start_pos;
        int waypoints_count = waypoints.size();
        for (int i = 0; i < waypoints_count; i++)
        {
            Float2 cur = waypoints[i];
            if ((cur - prev).length_squared() > 1e-6f)
            {
                Float2 s1 = prev + (cur - prev) * 0.25f;
                Float2 s2 = prev + (cur - prev) * 0.50f;
                Float2 s3 = prev + (cur - prev) * 0.75f;
                if (nav_mesh.FindUnwalkableTriangleForPoint(s1) != -1 ||
                    nav_mesh.FindUnwalkableTriangleForPoint(s2) != -1 ||
                    nav_mesh.FindUnwalkableTriangleForPoint(s3) != -1)
                {
                    return true;
                }
            }
            prev = cur;
        }
        return false;
    }

    bool DebugCorrectnessPathfinding::has_boundary_detour_waypoint(
        Float2 start_pos,
        Float2 target_pos,
        vector<Float2> &waypoints,
        NavMesh &nav_mesh)
    {
        int wp_count = waypoints.size();
        int bound_count = nav_mesh.totalNumberOfWorldBoundCorners;
        if (wp_count < 2 || bound_count <= 0)
        {
            return false;
        }

        float min_x = nav_mesh.worldBounds.minX;
        float max_x = nav_mesh.worldBounds.maxX;
        float min_y = nav_mesh.worldBounds.minY;
        float max_y = nav_mesh.worldBounds.maxY;
        float border_eps = 0.05f;

        int interior_count = wp_count - 1;
        for (int i = 0; i < interior_count; i++)
        {
            Float2 wp = waypoints[i];
            if ((wp - start_pos).length_squared() > 0.0025f &&
                (wp - target_pos).length_squared() > 0.0025f)
            {
                for (int b = 0; b < bound_count; b++)
                {
                    if ((wp - nav_mesh.allPoints[b]).length_squared() <= 1e-6f)
                    {
                        bool same_border_edge = false;
                        if (MathUtils::abs(wp.x - min_x) <= border_eps &&
                            (MathUtils::abs(start_pos.x - min_x) <= border_eps || MathUtils::abs(target_pos.x - min_x) <= border_eps))
                        {
                            same_border_edge = true;
                        }
                        if (MathUtils::abs(wp.x - max_x) <= border_eps &&
                            (MathUtils::abs(start_pos.x - max_x) <= border_eps || MathUtils::abs(target_pos.x - max_x) <= border_eps))
                        {
                            same_border_edge = true;
                        }
                        if (MathUtils::abs(wp.y - min_y) <= border_eps &&
                            (MathUtils::abs(start_pos.y - min_y) <= border_eps || MathUtils::abs(target_pos.y - min_y) <= border_eps))
                        {
                            same_border_edge = true;
                        }
                        if (MathUtils::abs(wp.y - max_y) <= border_eps &&
                            (MathUtils::abs(start_pos.y - max_y) <= border_eps || MathUtils::abs(target_pos.y - max_y) <= border_eps))
                        {
                            same_border_edge = true;
                        }
                        if (!same_border_edge)
                        {
                            return true;
                        }
                    }
                }
            }
        }

        return false;
    }

    float DebugCorrectnessPathfinding::calculate_polyline_length_from_start(
        Float2 start_pos,
        vector<Float2> &waypoints)
    {
        int waypoints_count = waypoints.size();
        if (waypoints_count == 0)
        {
            return 0.0f;
        }

        float length = (waypoints[0] - start_pos).length();
        for (int i = 1; i < waypoints_count; i++)
        {
            length += (waypoints[i] - waypoints[i - 1]).length();
        }
        return length;
    }

    void DebugCorrectnessPathfinding::evaluate_query(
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
        vector<CorrectnessAnomaly> &anomalies)
    {
        if (built_for_nav_mesh_build_count != nav_mesh_build_count)
        {
            build_for_nav_mesh(nav_mesh, nav_mesh_build_count);
        }

        uint64_t saved_random_seed = nav_mesh.random.seed;

        bool actual_success = false;
        vector<Float2> actual_waypoints;
        Float2 resolved_target = target_pos;

        if (has_provided_waypoints && provided_waypoints.size() > 0)
        {
            actual_success = true;
            actual_waypoints = provided_waypoints;
            resolved_target = actual_waypoints[actual_waypoints.size() - 1];
        }
        else if (!has_provided_waypoints)
        {
            Path p = scratch_pathfinding.FindPath(start_pos, target_pos, nav_mesh);
            actual_success = p.success;
            actual_waypoints = p.waypoints;
            if (actual_success && actual_waypoints.size() > 0)
            {
                resolved_target = actual_waypoints[actual_waypoints.size() - 1];
            }
        }

        if (is_live_agent)
        {
            report.live_paths_checked++;
        }

        if (actual_success && actual_waypoints.size() > 0)
        {
            if (has_unwalkable_segment(start_pos, actual_waypoints, nav_mesh))
            {
                report.unwalkable_segment_violations_count++;
                if (anomalies.size() < 2000)
                {
                    CorrectnessAnomaly anomaly;
                    anomaly.category = "path_unwalkable_segment";
                    anomaly.scene_name = scene_name;
                    anomaly.step = step;
                    anomaly.severity = 10.0f;
                    anomaly.detail = string(is_live_agent ? "live agent=" + to_string(agent_index) : "static_probe") +
                                     " start=(" + to_string(start_pos.x) + "," + to_string(start_pos.y) +
                                     ") target=(" + to_string(resolved_target.x) + "," + to_string(resolved_target.y) + ")";
                    anomalies.push_back(anomaly);
                }
            }

            if (has_boundary_detour_waypoint(start_pos, resolved_target, actual_waypoints, nav_mesh))
            {
                report.boundary_detour_waypoints_count++;
                if (anomalies.size() < 2000)
                {
                    CorrectnessAnomaly anomaly;
                    anomaly.category = "path_boundary_detour";
                    anomaly.scene_name = scene_name;
                    anomaly.step = step;
                    anomaly.severity = 8.0f;
                    anomaly.detail = string(is_live_agent ? "live agent=" + to_string(agent_index) : "static_probe") +
                                     " start=(" + to_string(start_pos.x) + "," + to_string(start_pos.y) +
                                     ") target=(" + to_string(resolved_target.x) + "," + to_string(resolved_target.y) + ")";
                    anomalies.push_back(anomaly);
                }
            }

            float actual_length = calculate_polyline_length_from_start(start_pos, actual_waypoints);
            bool theta_success = false;
            float theta_length = find_theta_star_length(start_pos, resolved_target, nav_mesh, theta_success);

            float raw_length = actual_length;
            compute_raw_midpoint_length(start_pos, resolved_target, nav_mesh, raw_length);

            if (theta_success && actual_length > 1e-4f && theta_length > 1e-4f)
            {
                report.total_paths_evaluated++;
                float l_opt = MathUtils::min(actual_length, theta_length);
                float suboptimality_ratio = actual_length / l_opt;
                suboptimality_samples.push_back(suboptimality_ratio);

                float bloat_ratio = raw_length / actual_length;
                if (bloat_ratio < 1.0f)
                {
                    bloat_ratio = 1.0f;
                }
                bloat_samples.push_back(bloat_ratio);

                if (suboptimality_ratio > 1.05f)
                {
                    report.paths_over_5_percent_suboptimal++;
                }
                if (suboptimality_ratio > 1.15f)
                {
                    report.paths_over_15_percent_suboptimal++;
                }

                if (suboptimality_ratio > 1.05f)
                {
                    CorrectnessAnomaly anomaly;
                    anomaly.category = "path_suboptimal";
                    anomaly.scene_name = scene_name;
                    anomaly.step = step;
                    anomaly.severity = suboptimality_ratio;
                    anomaly.detail = string(is_live_agent ? "agent=" + to_string(agent_index) : "static_probe") +
                                     " ratio=" + to_string(suboptimality_ratio) +
                                     " L_actual=" + to_string(actual_length) +
                                     " L_theta=" + to_string(theta_length) +
                                     " L_raw=" + to_string(raw_length) +
                                     " bloat=" + to_string(bloat_ratio) +
                                     " start=(" + to_string(start_pos.x) + "," + to_string(start_pos.y) +
                                     ") target=(" + to_string(resolved_target.x) + "," + to_string(resolved_target.y) +
                                     ") waypoints=" + to_string(actual_waypoints.size());
                    anomalies.push_back(anomaly);
                }
            }
        }

        nav_mesh.random.seed = saved_random_seed;
    }

    void DebugCorrectnessPathfinding::run_static_probes(
        NavMesh &nav_mesh,
        int nav_mesh_build_count,
        const CorrectnessNavMeshReport &nav_mesh_report,
        const CorrectnessConfig &config,
        const string &scene_name,
        int step,
        CorrectnessPathfindingReport &report,
        vector<CorrectnessAnomaly> &anomalies)
    {
        if (built_for_nav_mesh_build_count != nav_mesh_build_count)
        {
            build_for_nav_mesh(nav_mesh, nav_mesh_build_count);
        }

        int walkable_tris_count = nav_mesh.walkableTriangles.size();
        if (walkable_tris_count < 2 || config.max_static_path_probes <= 0)
        {
            return;
        }

        Random probe_rng;
        probe_rng.seed = 987654321ULL;

        int probes_target = MathUtils::min(config.max_static_path_probes, walkable_tris_count);
        for (int p = 0; p < probes_target; p++)
        {
            int idx_a = probe_rng.next_int(0, walkable_tris_count - 1);
            int idx_b = probe_rng.next_int(0, walkable_tris_count - 1);
            if (idx_a == idx_b)
            {
                idx_b = (idx_a + 1) % walkable_tris_count;
            }

            int tri_a = nav_mesh.walkableTriangles[idx_a];
            int tri_b = nav_mesh.walkableTriangles[idx_b];
            Float2 pos_a = nav_mesh.allTriangleCentroids[tri_a];
            Float2 pos_b = nav_mesh.allTriangleCentroids[tri_b];

            int comp_a = tri_a < (int)nav_mesh_report.triangle_component_ids.size()
                             ? nav_mesh_report.triangle_component_ids[tri_a]
                             : -1;
            int comp_b = tri_b < (int)nav_mesh_report.triangle_component_ids.size()
                             ? nav_mesh_report.triangle_component_ids[tri_b]
                             : -1;
            bool same_component = (comp_a != -1 && comp_a == comp_b);

            if (same_component)
            {
                report.static_probes_total++;
                report.static_probes_reachable++;

                uint64_t saved_seed = nav_mesh.random.seed;
                Path path = scratch_pathfinding.FindPath(pos_a, pos_b, nav_mesh);
                nav_mesh.random.seed = saved_seed;

                if (path.success)
                {
                    report.static_probes_succeeded++;
                    evaluate_query(
                        pos_a,
                        pos_b,
                        false,
                        -1,
                        true,
                        path.waypoints,
                        nav_mesh,
                        nav_mesh_build_count,
                        config,
                        scene_name,
                        step,
                        report,
                        anomalies);
                }
                else
                {
                    report.static_probes_failed_reachable++;
                    CorrectnessAnomaly anomaly;
                    anomaly.category = "path_reachable_failed";
                    anomaly.scene_name = scene_name;
                    anomaly.step = step;
                    anomaly.severity = (pos_b - pos_a).length();
                    anomaly.detail = "same_component=" + to_string(comp_a) +
                                     " start=(" + to_string(pos_a.x) + "," + to_string(pos_a.y) +
                                     ") target=(" + to_string(pos_b.x) + "," + to_string(pos_b.y) + ")";
                    anomalies.push_back(anomaly);
                }
            }
        }
    }

    float DebugCorrectnessPathfinding::compute_percentile(vector<float> &values, float percentile_01)
    {
        int count = values.size();
        if (count == 0)
        {
            return 0.0f;
        }
        vector<float> sorted_values = values;
        sort(sorted_values.begin(), sorted_values.end());
        int idx = MathUtils::round_to_int(percentile_01 * (float)(count - 1));
        idx = MathUtils::clamp(idx, 0, count - 1);
        return sorted_values[idx];
    }

    void DebugCorrectnessPathfinding::finalize_report(CorrectnessPathfindingReport &report)
    {
        int sub_count = suboptimality_samples.size();
        if (sub_count > 0)
        {
            double sum = 0.0;
            float max_val = 0.0f;
            for (int i = 0; i < sub_count; i++)
            {
                sum += suboptimality_samples[i];
                max_val = MathUtils::max(max_val, suboptimality_samples[i]);
            }
            report.suboptimality_ratio_mean = (float)(sum / (double)sub_count);
            report.suboptimality_ratio_p95 = compute_percentile(suboptimality_samples, 0.95f);
            report.suboptimality_ratio_max = max_val;
        }

        int bloat_count = bloat_samples.size();
        if (bloat_count > 0)
        {
            double sum = 0.0;
            float max_val = 0.0f;
            for (int i = 0; i < bloat_count; i++)
            {
                sum += bloat_samples[i];
                max_val = MathUtils::max(max_val, bloat_samples[i]);
            }
            report.midpoint_bloat_ratio_mean = (float)(sum / (double)bloat_count);
            report.midpoint_bloat_ratio_p95 = compute_percentile(bloat_samples, 0.95f);
            report.midpoint_bloat_ratio_max = max_val;
        }
    }
}
