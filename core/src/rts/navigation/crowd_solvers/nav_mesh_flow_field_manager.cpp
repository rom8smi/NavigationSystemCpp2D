#include "nav_mesh_flow_field_manager.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    NavMeshFlowFieldManager::NavMeshFlowFieldManager()
    {
        max_flow_fields = 32;
        flow_field_min_group_size = 4;
        congestion_refresh_interval = 45;
        max_new_builds_per_step = 4;
        max_refresh_builds_per_step = 1;
        congestion_weight = 0.35f;
        max_congestion_multiplier = 1.00f;

        last_nav_mesh_build_version = -1;
        current_step = 0;
        current_stamp = 0;
        heap_size = 0;
    }

    void NavMeshFlowFieldManager::Reset()
    {
        last_nav_mesh_build_version = -1;
        current_step = 0;
        current_stamp = 0;
        heap_size = 0;

        int fields_count = flow_fields.size();
        for (int i = 0; i < fields_count; i++)
        {
            flow_fields[i].Clear();
        }

        int slots_count = triangle_to_field_slot.size();
        for (int i = 0; i < slots_count; i++)
        {
            triangle_to_field_slot[i] = -1;
        }

        touched_triangles.clear();
        goal_triangle_touched.clear();
        goal_slot_by_agent.clear();
        agent_goal_triangle.clear();
        agent_resolved_goal.clear();
        agent_goal_clamped.clear();
    }

    void NavMeshFlowFieldManager::SyncWithNavMesh(NavMesh &nav_mesh)
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        if (last_nav_mesh_build_version != nav_mesh.build_version ||
            (int)triangle_to_field_slot.size() != triangles_count)
        {
            if ((int)flow_fields.size() != max_flow_fields)
            {
                flow_fields.resize(max_flow_fields);
            }
            for (int i = 0; i < max_flow_fields; i++)
            {
                flow_fields[i].Clear();
            }

            triangle_to_field_slot.resize(triangles_count);
            triangle_area.resize(triangles_count);
            triangle_agent_count.resize(triangles_count);
            triangle_congestion.resize(triangles_count);
            goal_triangle_agent_counts.resize(triangles_count);
            goal_triangle_representative_agent.resize(triangles_count);

            int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
            for (int t = 0; t < triangles_count; t++)
            {
                triangle_to_field_slot[t] = -1;
                triangle_agent_count[t] = 0;
                triangle_congestion[t] = 0.0f;
                goal_triangle_agent_counts[t] = 0;
                goal_triangle_representative_agent[t] = -1;

                float area = 1.0f;
                int e0 = 3 * t;
                if (e0 + 2 < delaunator_triangles_count)
                {
                    Float2 p0 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0]];
                    Float2 p1 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 1]];
                    Float2 p2 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 2]];
                    area = 0.5f * MathUtils::abs((p1 - p0).cross(p2 - p0));
                    if (area < 1.0f)
                    {
                        area = 1.0f;
                    }
                }
                triangle_area[t] = area;
            }

            touched_triangles.clear();
            goal_triangle_touched.clear();
            last_nav_mesh_build_version = nav_mesh.build_version;
        }
    }

    void NavMeshFlowFieldManager::HeapClear(int triangles_count)
    {
        int prev_stamps_count = visited_stamps.size();
        if (prev_stamps_count < triangles_count)
        {
            visited_stamps.resize(triangles_count);
            for (int i = prev_stamps_count; i < triangles_count; i++)
            {
                visited_stamps[i] = 0;
            }
        }
        if ((int)heap_positions.size() < triangles_count)
        {
            heap_positions.resize(triangles_count);
        }
        if ((int)heap_triangles.size() < triangles_count)
        {
            heap_triangles.resize(triangles_count);
            heap_costs.resize(triangles_count);
        }

        current_stamp++;
        if (current_stamp <= 0 || current_stamp > 1000000000)
        {
            int stamps_count = visited_stamps.size();
            for (int i = 0; i < stamps_count; i++)
            {
                visited_stamps[i] = 0;
            }
            current_stamp = 1;
        }

        heap_size = 0;
    }

    void NavMeshFlowFieldManager::HeapPushOrDecrease(int tri, float cost)
    {
        int idx = -1;
        if (visited_stamps[tri] != current_stamp)
        {
            visited_stamps[tri] = current_stamp;
            idx = heap_size;
            heap_size++;
            heap_triangles[idx] = tri;
            heap_costs[idx] = cost;
            heap_positions[tri] = idx;
        }
        else
        {
            idx = heap_positions[tri];
            if (idx >= 0 && idx < heap_size && cost < heap_costs[idx])
            {
                heap_costs[idx] = cost;
            }
            else
            {
                return;
            }
        }

        int max_iters = heap_size + 8;
        int iters = 0;
        while (idx > 0)
        {
            if (iters >= max_iters)
            {
                Debug::log("NavMeshFlowFieldManager::HeapPushOrDecrease exceeded max iterations.");
                break;
            }
            iters++;

            int parent = (idx - 1) >> 1;
            if (heap_costs[idx] < heap_costs[parent])
            {
                int tri_idx = heap_triangles[idx];
                int tri_parent = heap_triangles[parent];
                float cost_idx = heap_costs[idx];
                float cost_parent = heap_costs[parent];

                heap_triangles[idx] = tri_parent;
                heap_costs[idx] = cost_parent;
                heap_positions[tri_parent] = idx;

                heap_triangles[parent] = tri_idx;
                heap_costs[parent] = cost_idx;
                heap_positions[tri_idx] = parent;

                idx = parent;
            }
            else
            {
                break;
            }
        }
    }

    int NavMeshFlowFieldManager::HeapPopMin()
    {
        if (heap_size <= 0)
        {
            return -1;
        }

        int top = heap_triangles[0];
        heap_positions[top] = -1;
        heap_size--;

        if (heap_size > 0)
        {
            int moved_tri = heap_triangles[heap_size];
            float moved_cost = heap_costs[heap_size];
            heap_triangles[0] = moved_tri;
            heap_costs[0] = moved_cost;
            heap_positions[moved_tri] = 0;

            int idx = 0;
            int max_iters = heap_size + 8;
            int iters = 0;
            while (true)
            {
                if (iters >= max_iters)
                {
                    Debug::log("NavMeshFlowFieldManager::HeapPopMin exceeded max iterations.");
                    break;
                }
                iters++;

                int left = (idx << 1) + 1;
                if (left >= heap_size)
                {
                    break;
                }

                int smallest = left;
                int right = left + 1;
                if (right < heap_size && heap_costs[right] < heap_costs[left])
                {
                    smallest = right;
                }

                if (heap_costs[smallest] < heap_costs[idx])
                {
                    int tri_idx = heap_triangles[idx];
                    int tri_small = heap_triangles[smallest];
                    float cost_idx = heap_costs[idx];
                    float cost_small = heap_costs[smallest];

                    heap_triangles[idx] = tri_small;
                    heap_costs[idx] = cost_small;
                    heap_positions[tri_small] = idx;

                    heap_triangles[smallest] = tri_idx;
                    heap_costs[smallest] = cost_idx;
                    heap_positions[tri_idx] = smallest;

                    idx = smallest;
                }
                else
                {
                    break;
                }
            }
        }

        return top;
    }

    float NavMeshFlowFieldManager::Orient2D(const Float2 &a, const Float2 &b, const Float2 &c)
    {
        Float2 ba = b - a;
        Float2 ca = c - a;
        return ba.cross(ca);
    }

    Float2 NavMeshFlowFieldManager::ComputeInsetPortalPoint(
        const Float2 &a,
        const Float2 &b,
        const Float2 &anchor,
        float inset_max)
    {
        Float2 diff = b - a;
        float len_sqr = diff.length_squared();
        if (len_sqr <= 1e-10f)
        {
            return a;
        }

        float len = MathUtils::sqrt(len_sqr);
        Float2 dir = diff * (1.0f / len);
        float t = (anchor - a).dot(dir);
        float inset = MathUtils::min(inset_max, 0.25f * len);
        float clamped_t = MathUtils::clamp(t, inset, len - inset);
        return a + dir * clamped_t;
    }

    Float2 NavMeshFlowFieldManager::ComputeInsetCornerTarget(
        const Float2 &corner_pos,
        int other_vertex,
        NavMesh &nav_mesh)
    {
        if (other_vertex >= 0 && other_vertex < (int)nav_mesh.allPoints.size())
        {
            Float2 inset_dir = nav_mesh.allPoints[other_vertex] - corner_pos;
            float inset_len_sqr = inset_dir.length_squared();
            if (inset_len_sqr > 1e-8f)
            {
                float inset_len = MathUtils::sqrt(inset_len_sqr);
                float inset = MathUtils::min(0.25f, 0.20f * inset_len);
                return corner_pos + inset_dir * (inset / inset_len);
            }
        }
        return corner_pos;
    }

    void NavMeshFlowFieldManager::BuildFlowField(
        int slot,
        int goal_triangle,
        const Float2 &goal_position,
        bool goal_is_clamped,
        NavMesh &nav_mesh)
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        int halfedges_count = nav_mesh.delaunator.halfedges.size();
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();

        if (goal_triangle < 0 ||
            goal_triangle >= triangles_count ||
            nav_mesh.trianglesWalkability[goal_triangle] != -1)
        {
            flow_fields[slot].Clear();
            return;
        }

        int old_goal_tri = flow_fields[slot].goal_triangle;
        if (old_goal_tri >= 0 &&
            old_goal_tri < triangles_count &&
            triangle_to_field_slot[old_goal_tri] == slot)
        {
            triangle_to_field_slot[old_goal_tri] = -1;
        }

        flow_fields[slot].triangle_cost.resize(triangles_count);
        flow_fields[slot].triangle_next_halfedge.resize(triangles_count);
        flow_fields[slot].triangle_next_triangle.resize(triangles_count);
        flow_fields[slot].triangle_portal_point.resize(triangles_count);

        for (int t = 0; t < triangles_count; t++)
        {
            flow_fields[slot].triangle_cost[t] = 1e30f;
            flow_fields[slot].triangle_next_halfedge[t] = -1;
            flow_fields[slot].triangle_next_triangle[t] = -1;
        }

        flow_fields[slot].goal_triangle = goal_triangle;
        flow_fields[slot].goal_position = goal_position;
        flow_fields[slot].goal_is_clamped = goal_is_clamped;
        flow_fields[slot].nav_mesh_build_version = nav_mesh.build_version;
        flow_fields[slot].last_rebuilt_step = current_step;
        triangle_to_field_slot[goal_triangle] = slot;

        flow_fields[slot].triangle_cost[goal_triangle] = 0.0f;
        flow_fields[slot].triangle_portal_point[goal_triangle] = goal_position;

        HeapClear(triangles_count);
        HeapPushOrDecrease(goal_triangle, 0.0f);

        int max_iters = triangles_count * 4 + 64;
        int iters = 0;
        while (heap_size > 0)
        {
            if (iters >= max_iters)
            {
                Debug::log("NavMeshFlowFieldManager::BuildFlowField exceeded max Dijkstra iterations.");
                break;
            }
            iters++;

            int u = HeapPopMin();
            if (u < 0)
            {
                break;
            }

            float cost_u = flow_fields[slot].triangle_cost[u];
            Float2 anchor_u = flow_fields[slot].triangle_portal_point[u];

            for (int k = 0; k < 3; k++)
            {
                int e = 3 * u + k;
                if (e < halfedges_count)
                {
                    int opp = nav_mesh.delaunator.halfedges[e];
                    if (opp >= 0)
                    {
                        int v = Delaunator::TriangleOfEdge(opp);
                        if (v >= 0 && v < triangles_count && nav_mesh.trianglesWalkability[v] == -1)
                        {
                            int opp_next = Delaunator::NextHalfedge(opp);
                            if (opp < delaunator_triangles_count && opp_next < delaunator_triangles_count)
                            {
                                Float2 pt_a = nav_mesh.allPoints[nav_mesh.delaunator.triangles[opp]];
                                Float2 pt_b = nav_mesh.allPoints[nav_mesh.delaunator.triangles[opp_next]];
                                Float2 portal_pt = ComputeInsetPortalPoint(pt_a, pt_b, anchor_u, 0.25f);
                                float step_dist = MathUtils::max((portal_pt - anchor_u).length(), 0.01f);
                                float weighted_step = step_dist * (1.0f + triangle_congestion[v]);
                                float candidate_cost = cost_u + weighted_step;

                                if (candidate_cost < flow_fields[slot].triangle_cost[v])
                                {
                                    flow_fields[slot].triangle_cost[v] = candidate_cost;
                                    flow_fields[slot].triangle_next_halfedge[v] = opp;
                                    flow_fields[slot].triangle_next_triangle[v] = u;
                                    flow_fields[slot].triangle_portal_point[v] = portal_pt;
                                    HeapPushOrDecrease(v, candidate_cost);
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    void NavMeshFlowFieldManager::PrepareFlowFields(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        NavMesh &nav_mesh)
    {
        SyncWithNavMesh(nav_mesh);

        int triangles_count = nav_mesh.trianglesWalkability.size();
        int agents_count = agents.size();

        goal_slot_by_agent.resize(agents_count);
        agent_goal_triangle.resize(agents_count);
        agent_resolved_goal.resize(agents_count);
        agent_goal_clamped.resize(agents_count);

        for (int i = 0; i < agents_count; i++)
        {
            goal_slot_by_agent[i] = -1;
            agent_goal_triangle[i] = -1;
            agent_goal_clamped[i] = 0;
        }

        if (triangles_count == 0 || agents_count == 0)
        {
            return;
        }

        current_step++;

        int prev_touched_count = touched_triangles.size();
        for (int k = 0; k < prev_touched_count; k++)
        {
            int t = touched_triangles[k];
            if (t >= 0 && t < triangles_count)
            {
                triangle_agent_count[t] = 0;
                triangle_congestion[t] = 0.0f;
            }
        }
        touched_triangles.clear();

        int prev_goal_touched_count = goal_triangle_touched.size();
        for (int k = 0; k < prev_goal_touched_count; k++)
        {
            int gt = goal_triangle_touched[k];
            if (gt >= 0 && gt < triangles_count)
            {
                goal_triangle_agent_counts[gt] = 0;
                goal_triangle_representative_agent[gt] = -1;
            }
        }
        goal_triangle_touched.clear();

        for (int s = 0; s < max_flow_fields; s++)
        {
            flow_fields[s].active_agents_count = 0;
        }

        for (int i = 0; i < agents_count; i++)
        {
            if (agents[i].speed > 0.0f)
            {
                int cur_tri = agents[i].current_triangle;
                if (cur_tri < 0 || cur_tri >= triangles_count || nav_mesh.trianglesWalkability[cur_tri] != -1)
                {
                    cur_tri = nav_mesh.FindWalkableTriangleForPoint(agent_positions[i]);
                    agents[i].current_triangle = cur_tri;
                }

                if (cur_tri >= 0 && cur_tri < triangles_count && nav_mesh.trianglesWalkability[cur_tri] == -1)
                {
                    if (triangle_agent_count[cur_tri] == 0)
                    {
                        touched_triangles.push_back(cur_tri);
                    }
                    triangle_agent_count[cur_tri]++;
                }

                if (agents[i].followingPath || agents[i].destinationUpdateNeeded || agents[i].searchPathLater)
                {
                    Float2 goal_pos = agents[i].destination;
                    bool goal_clamped = false;
                    int goal_tri = nav_mesh.FindWalkableTriangleForPoint(goal_pos);
                    if (goal_tri == -1)
                    {
                        GetNearestWalkablePositionResult moved = nav_mesh.TryMoveToWalkableArea(goal_pos);
                        if (moved.wasMoved)
                        {
                            goal_pos = moved.position;
                            goal_clamped = true;
                            goal_tri = nav_mesh.FindWalkableTriangleForPoint(goal_pos);
                        }
                    }

                    agent_goal_triangle[i] = goal_tri;
                    agent_resolved_goal[i] = goal_pos;
                    agent_goal_clamped[i] = goal_clamped ? 1 : 0;

                    if (goal_tri >= 0 && goal_tri < triangles_count)
                    {
                        if (goal_triangle_agent_counts[goal_tri] == 0)
                        {
                            goal_triangle_touched.push_back(goal_tri);
                            goal_triangle_representative_agent[goal_tri] = i;
                        }
                        goal_triangle_agent_counts[goal_tri]++;
                    }
                }
            }
        }

        int touched_count = touched_triangles.size();
        for (int k = 0; k < touched_count; k++)
        {
            int t = touched_triangles[k];
            float raw_density = (float)triangle_agent_count[t] / MathUtils::max(triangle_area[t], 1.0f);
            triangle_congestion[t] = MathUtils::min(
                max_congestion_multiplier,
                raw_density * congestion_weight * 2.0f);
        }

        int goal_touched_count = goal_triangle_touched.size();
        int new_builds = 0;
        int refresh_builds = 0;
        for (int k = 0; k < goal_touched_count; k++)
        {
            int gt = goal_triangle_touched[k];
            int group_count = goal_triangle_agent_counts[gt];
            if (group_count >= flow_field_min_group_size)
            {
                int slot = triangle_to_field_slot[gt];
                if (slot >= 0 &&
                    slot < max_flow_fields &&
                    flow_fields[slot].goal_triangle == gt &&
                    flow_fields[slot].nav_mesh_build_version == nav_mesh.build_version)
                {
                    flow_fields[slot].last_used_step = current_step;
                    flow_fields[slot].active_agents_count = group_count;
                    if ((current_step - flow_fields[slot].last_rebuilt_step) >= congestion_refresh_interval &&
                        refresh_builds < max_refresh_builds_per_step)
                    {
                        int rep = goal_triangle_representative_agent[gt];
                        BuildFlowField(slot, gt, agent_resolved_goal[rep], agent_goal_clamped[rep] != 0, nav_mesh);
                        flow_fields[slot].last_used_step = current_step;
                        flow_fields[slot].active_agents_count = group_count;
                        refresh_builds++;
                    }
                }
                else if (new_builds < max_new_builds_per_step)
                {
                    int best_slot = -1;
                    int oldest_step = current_step + 1;
                    for (int s = 0; s < max_flow_fields; s++)
                    {
                        if (flow_fields[s].goal_triangle == -1)
                        {
                            best_slot = s;
                            break;
                        }
                    }
                    if (best_slot == -1)
                    {
                        for (int s = 0; s < max_flow_fields; s++)
                        {
                            if (flow_fields[s].active_agents_count == 0 &&
                                flow_fields[s].last_used_step < oldest_step)
                            {
                                oldest_step = flow_fields[s].last_used_step;
                                best_slot = s;
                            }
                        }
                    }
                    if (best_slot == -1)
                    {
                        for (int s = 0; s < max_flow_fields; s++)
                        {
                            if (flow_fields[s].last_used_step < oldest_step)
                            {
                                oldest_step = flow_fields[s].last_used_step;
                                best_slot = s;
                            }
                        }
                    }

                    if (best_slot != -1)
                    {
                        int rep = goal_triangle_representative_agent[gt];
                        BuildFlowField(best_slot, gt, agent_resolved_goal[rep], agent_goal_clamped[rep] != 0, nav_mesh);
                        flow_fields[best_slot].last_used_step = current_step;
                        flow_fields[best_slot].active_agents_count = group_count;
                        new_builds++;
                    }
                }
            }
        }

        for (int i = 0; i < agents_count; i++)
        {
            int gt = agent_goal_triangle[i];
            if (gt >= 0 && gt < triangles_count)
            {
                int slot = triangle_to_field_slot[gt];
                if (slot >= 0 &&
                    slot < max_flow_fields &&
                    flow_fields[slot].goal_triangle == gt &&
                    flow_fields[slot].nav_mesh_build_version == nav_mesh.build_version)
                {
                    int cur_tri = agents[i].current_triangle;
                    if (cur_tri >= 0 &&
                        cur_tri < triangles_count &&
                        flow_fields[slot].triangle_cost[cur_tri] < 1e20f)
                    {
                        goal_slot_by_agent[i] = slot;
                        agents[i].followingPath = true;
                        agents[i].destinationUpdateNeeded = false;
                        agents[i].searchPathLater = false;
                        agents[i].pathMovementFailuresCount = 0;
                    }
                }
            }
        }
    }

    Float2 NavMeshFlowFieldManager::ComputeMesoSteerTarget(
        int agent_index,
        const Float2 &position,
        Agent &agent,
        NavMesh &nav_mesh,
        bool &out_reached_goal)
    {
        out_reached_goal = false;
        int slot = goal_slot_by_agent[agent_index];
        Float2 final_goal = agent_resolved_goal[agent_index];

        float stop_distance_sqr = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
        if ((final_goal - position).length_squared() < stop_distance_sqr)
        {
            out_reached_goal = true;
            return final_goal;
        }

        int cur_tri = agent.current_triangle;
        int triangles_count = flow_fields[slot].triangle_next_triangle.size();
        if (cur_tri < 0 ||
            cur_tri >= triangles_count ||
            cur_tri == flow_fields[slot].goal_triangle ||
            flow_fields[slot].triangle_next_triangle[cur_tri] == -1)
        {
            return final_goal;
        }

        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        Float2 apex = position;
        bool has_left = false;
        bool has_right = false;
        int left_vertex = -1;
        int right_vertex = -1;
        int left_other_vertex = -1;
        int right_other_vertex = -1;
        Float2 funnel_left = position;
        Float2 funnel_right = position;

        int walk_tri = cur_tri;
        Float2 end_target = final_goal;
        const int max_hops = 24;

        for (int hop = 0; hop < max_hops; hop++)
        {
            int exit_halfedge = flow_fields[slot].triangle_next_halfedge[walk_tri];
            int next_tri = flow_fields[slot].triangle_next_triangle[walk_tri];
            if (exit_halfedge < 0 || next_tri < 0)
            {
                end_target = final_goal;
                break;
            }

            end_target = flow_fields[slot].triangle_portal_point[walk_tri];

            int next_half = Delaunator::NextHalfedge(exit_halfedge);
            int third_half = Delaunator::NextHalfedge(next_half);
            if (exit_halfedge >= delaunator_triangles_count ||
                next_half >= delaunator_triangles_count ||
                third_half >= delaunator_triangles_count)
            {
                break;
            }

            int p = nav_mesh.delaunator.triangles[exit_halfedge];
            int q = nav_mesh.delaunator.triangles[next_half];
            int third = nav_mesh.delaunator.triangles[third_half];

            Float2 point_p = nav_mesh.allPoints[p];
            Float2 point_q = nav_mesh.allPoints[q];
            Float2 point_third = nav_mesh.allPoints[third];

            int cur_left_v = p;
            int cur_right_v = q;
            Float2 cur_left_pos = point_p;
            Float2 cur_right_pos = point_q;
            if ((point_p - point_third).cross(point_q - point_third) <= 0.0f)
            {
                cur_left_v = q;
                cur_right_v = p;
                cur_left_pos = point_q;
                cur_right_pos = point_p;
            }

            bool apex_rebased = false;
            bool right_tightening = (!has_right) || (Orient2D(apex, funnel_right, cur_right_pos) <= 0.0f);
            if (right_tightening)
            {
                bool same_as_left = has_left && (cur_right_v == left_vertex);
                if (!has_left || same_as_left || Orient2D(apex, funnel_left, cur_right_pos) >= 0.0f)
                {
                    has_right = true;
                    right_vertex = cur_right_v;
                    right_other_vertex = cur_left_v;
                    funnel_right = cur_right_pos;
                }
                else
                {
                    Float2 corner_target = ComputeInsetCornerTarget(funnel_left, left_other_vertex, nav_mesh);

                    if ((corner_target - position).length_squared() > 1e-4f)
                    {
                        return corner_target;
                    }

                    apex = funnel_left;
                    has_left = false;
                    has_right = false;
                    apex_rebased = true;
                }
            }

            if (!apex_rebased)
            {
                bool left_tightening = (!has_left) || (Orient2D(apex, funnel_left, cur_left_pos) >= 0.0f);
                if (left_tightening)
                {
                    bool same_as_right = has_right && (cur_left_v == right_vertex);
                    if (!has_right || same_as_right || Orient2D(apex, funnel_right, cur_left_pos) <= 0.0f)
                    {
                        has_left = true;
                        left_vertex = cur_left_v;
                        left_other_vertex = cur_right_v;
                        funnel_left = cur_left_pos;
                    }
                    else
                    {
                        Float2 corner_target = ComputeInsetCornerTarget(funnel_right, right_other_vertex, nav_mesh);

                        if ((corner_target - position).length_squared() > 1e-4f)
                        {
                            return corner_target;
                        }

                        apex = funnel_right;
                        has_left = false;
                        has_right = false;
                    }
                }
            }

            walk_tri = next_tri;
        }

        if (has_left && Orient2D(apex, funnel_left, end_target) < 0.0f)
        {
            Float2 corner_target = ComputeInsetCornerTarget(funnel_left, left_other_vertex, nav_mesh);
            if ((corner_target - position).length_squared() > 1e-4f)
            {
                return corner_target;
            }
        }

        if (has_right && Orient2D(apex, funnel_right, end_target) > 0.0f)
        {
            Float2 corner_target = ComputeInsetCornerTarget(funnel_right, right_other_vertex, nav_mesh);
            if ((corner_target - position).length_squared() > 1e-4f)
            {
                return corner_target;
            }
        }

        if ((end_target - position).length_squared() <= 1e-4f)
        {
            return flow_fields[slot].triangle_portal_point[cur_tri];
        }

        return end_target;
    }
}
