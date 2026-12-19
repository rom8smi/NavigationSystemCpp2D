#include "nav_mesh_flow_field_manager.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    NavMeshFlowFieldManager::NavMeshFlowFieldManager()
    {
        max_flow_fields = 64;
        flow_field_min_group_size = 12;
        flow_field_keep_group_size = 6;
        congestion_refresh_interval = 90;
        congestion_refresh_min_group_size = 20;
        max_new_builds_per_step = 1;
        max_refresh_builds_per_step = 1;
        congestion_weight = 0.35f;
        max_congestion_multiplier = 1.00f;
        goal_cluster_cell_size = 8.0f;

        has_synced_nav_mesh = false;
        current_step = 0;
        macro_discovery_interval = 6;
        last_macro_discovery_step = -1000;
        last_prepared_agents_count = -1;
        macro_region_graph_dirty = true;
        halfedge_lengths_dirty = true;
        vertex_obstacle_flags_dirty = true;
        current_stamp = 0;
        current_source_stamp = 0;
        current_refresh_stamp = 0;
        macro_regions_count = 0;
        current_macro_source_stamp = 0;
        current_macro_corridor_stamp = 0;
        goal_cluster_bucket_count = 256;
        dest_cell_bucket_count = 512;
        heap_size = 0;

        goal_cluster_bucket_heads.resize(goal_cluster_bucket_count);
        for (int b = 0; b < goal_cluster_bucket_count; b++)
        {
            goal_cluster_bucket_heads[b] = -1;
        }
        dest_cell_bucket_heads.resize(dest_cell_bucket_count);
        for (int b = 0; b < dest_cell_bucket_count; b++)
        {
            dest_cell_bucket_heads[b] = -1;
        }
    }

    void NavMeshFlowFieldManager::Reset()
    {
        has_synced_nav_mesh = false;
        current_step = 0;
        last_macro_discovery_step = -1000;
        last_prepared_agents_count = -1;
        macro_region_graph_dirty = true;
        halfedge_lengths_dirty = true;
        vertex_obstacle_flags_dirty = true;
        current_stamp = 0;
        current_source_stamp = 0;
        current_refresh_stamp = 0;
        macro_regions_count = 0;
        current_macro_source_stamp = 0;
        current_macro_corridor_stamp = 0;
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

        int first_agent_count = goal_triangle_first_agent.size();
        for (int i = 0; i < first_agent_count; i++)
        {
            goal_triangle_first_agent[i] = -1;
        }

        int source_stamps_count = source_target_stamps.size();
        for (int i = 0; i < source_stamps_count; i++)
        {
            source_target_stamps[i] = 0;
        }

        int visited_stamps_count = visited_stamps.size();
        for (int i = 0; i < visited_stamps_count; i++)
        {
            visited_stamps[i] = 0;
        }

        int heap_positions_count = heap_positions.size();
        for (int i = 0; i < heap_positions_count; i++)
        {
            heap_positions[i] = -1;
        }

        int touched_buckets_count = goal_cluster_touched_buckets.size();
        for (int i = 0; i < touched_buckets_count; i++)
        {
            int b = goal_cluster_touched_buckets[i];
            if (b >= 0 && b < goal_cluster_bucket_count)
            {
                goal_cluster_bucket_heads[b] = -1;
            }
        }
        goal_cluster_touched_buckets.clear();
        goal_cluster_entry_cell_x.clear();
        goal_cluster_entry_cell_y.clear();
        goal_cluster_entry_region.clear();
        goal_cluster_entry_anchor_tri.clear();
        goal_cluster_entry_anchor_pos.clear();
        goal_cluster_entry_next.clear();

        int dest_touched_buckets_count = dest_cell_touched_buckets.size();
        for (int i = 0; i < dest_touched_buckets_count; i++)
        {
            int b = dest_cell_touched_buckets[i];
            if (b >= 0 && b < dest_cell_bucket_count)
            {
                dest_cell_bucket_heads[b] = -1;
            }
        }
        dest_cell_touched_buckets.clear();
        dest_cell_x.clear();
        dest_cell_y.clear();
        dest_cell_count.clear();
        dest_cell_first_agent.clear();
        dest_cell_next_entry.clear();
        agent_next_in_dest_cell.clear();

        touched_triangles.clear();
        diffused_touched_triangles.clear();
        diffused_touched_marks.clear();
        triangle_occupancy.clear();
        triangle_diffused_congestion.clear();
        triangle_smoothed_congestion.clear();
        triangle_smoothed_congestion_step.clear();
        refresh_prev_next_triangle.clear();
        refresh_prev_stamps.clear();
        halfedge_length.clear();
        vertex_is_obstacle_corner.clear();
        vertex_congestion_sum.clear();
        vertex_congestion_count.clear();
        touched_vertices.clear();

        triangle_macro_region.clear();
        macro_region_centroid.clear();
        macro_region_area.clear();
        macro_region_occupancy.clear();
        macro_region_congestion.clear();
        macro_region_smoothed_congestion.clear();
        macro_region_smoothed_step.clear();
        touched_macro_regions.clear();
        macro_edge_starts.clear();
        macro_edge_targets.clear();
        macro_edge_lengths.clear();
        macro_dist.clear();
        macro_parent.clear();
        macro_source_stamps.clear();
        macro_corridor_stamps.clear();
        macro_bfs_queue.clear();
        macro_source_region_list.clear();

        raw_goal_triangle_touched.clear();
        raw_goal_triangle_representative.clear();
        raw_goal_triangle_cluster_anchor.clear();

        goal_triangle_touched.clear();
        goal_slot_by_agent.clear();
        agent_goal_triangle.clear();
        agent_own_goal_triangle.clear();
        agent_resolved_goal.clear();
        agent_goal_clamped.clear();
        agent_cached_dest_x.clear();
        agent_cached_dest_y.clear();
        agent_cached_goal_valid.clear();
        agent_cached_goal_triangle.clear();
        agent_cached_resolved_goal.clear();
        agent_cached_goal_clamped.clear();
        agent_was_flow_field.clear();
        agent_next_in_goal_group.clear();
        agent_meso_cache_tri.clear();
        agent_meso_cache_slot.clear();
        agent_meso_cache_rebuilt_step.clear();
        agent_meso_cache_valid.clear();
        agent_meso_cache_countdown.clear();
        agent_meso_cache_target.clear();
        agent_stuck_anchor_pos.clear();
        agent_stuck_steps.clear();
        agent_astar_fallback_until_step.clear();
        fast_attach_agents.clear();
        fast_attach_slots.clear();
        fast_detach_agents.clear();
        fast_detach_needs_repath.clear();
    }

    void NavMeshFlowFieldManager::OnAgentsRemoved()
    {
        last_prepared_agents_count = -1;
        goal_slot_by_agent.clear();
        agent_goal_triangle.clear();
        agent_own_goal_triangle.clear();
        agent_resolved_goal.clear();
        agent_goal_clamped.clear();
        agent_cached_goal_valid.clear();
        agent_was_flow_field.clear();
        agent_meso_cache_valid.clear();
    }

    void NavMeshFlowFieldManager::BuildMacroRegionGraph(NavMesh &nav_mesh)
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        int halfedges_count = nav_mesh.delaunator.halfedges.size();
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();

        macro_regions_count = 0;
        triangle_macro_region.resize(triangles_count);
        for (int t = 0; t < triangles_count; t++)
        {
            triangle_macro_region[t] = -1;
        }

        macro_region_centroid.clear();
        macro_region_area.clear();
        macro_region_occupancy.clear();
        macro_region_congestion.clear();
        touched_macro_regions.clear();
        macro_edge_starts.clear();
        macro_edge_targets.clear();
        macro_edge_lengths.clear();
        macro_dist.clear();
        macro_parent.clear();
        macro_source_stamps.clear();
        macro_corridor_stamps.clear();
        current_macro_source_stamp = 0;
        current_macro_corridor_stamp = 0;

        if (triangles_count < 800 || delaunator_triangles_count < 3 * triangles_count)
        {
            return;
        }

        int grid_cols = 16;
        int grid_rows = 16;
        if (nav_mesh.builder_mode == NavMeshBuilderMode::TILED_FIXED_POINT &&
            nav_mesh.tiled_fixed_point_builder.has_grid &&
            nav_mesh.tiled_fixed_point_builder.tile_cols > 0 &&
            nav_mesh.tiled_fixed_point_builder.tile_rows > 0)
        {
            grid_cols = nav_mesh.tiled_fixed_point_builder.tile_cols;
            grid_rows = nav_mesh.tiled_fixed_point_builder.tile_rows;
        }

        float inv_w = (float)grid_cols / MathUtils::max(nav_mesh.worldBounds.maxX - nav_mesh.worldBounds.minX, 1e-4f);
        float inv_h = (float)grid_rows / MathUtils::max(nav_mesh.worldBounds.maxY - nav_mesh.worldBounds.minY, 1e-4f);

        vector<Float2> tri_centroids;
        vector<int> tri_cell_id;
        tri_centroids.resize(triangles_count);
        tri_cell_id.resize(triangles_count);

        for (int t = 0; t < triangles_count; t++)
        {
            if (nav_mesh.trianglesWalkability[t] == -1)
            {
                int e0 = 3 * t;
                Float2 p0 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0]];
                Float2 p1 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 1]];
                Float2 p2 = nav_mesh.allPoints[nav_mesh.delaunator.triangles[e0 + 2]];
                Float2 centroid = Float2(
                    (p0.x + p1.x + p2.x) * (1.0f / 3.0f),
                    (p0.y + p1.y + p2.y) * (1.0f / 3.0f));
                tri_centroids[t] = centroid;

                int tx = MathUtils::clamp(MathUtils::floor((centroid.x - nav_mesh.worldBounds.minX) * inv_w), 0, grid_cols - 1);
                int ty = MathUtils::clamp(MathUtils::floor((centroid.y - nav_mesh.worldBounds.minY) * inv_h), 0, grid_rows - 1);
                tri_cell_id[t] = ty * grid_cols + tx;
            }
            else
            {
                tri_centroids[t] = Float2(0.0f, 0.0f);
                tri_cell_id[t] = -1;
            }
        }

        int max_bfs_iters = triangles_count + 1;
        for (int t = 0; t < triangles_count; t++)
        {
            if (nav_mesh.trianglesWalkability[t] == -1 && triangle_macro_region[t] == -1)
            {
                int region_id = macro_regions_count;
                macro_regions_count++;

                triangle_macro_region[t] = region_id;
                macro_bfs_queue.clear();
                macro_bfs_queue.push_back(t);

                int target_cell = tri_cell_id[t];
                Float2 weighted_pos_sum = Float2(0.0f, 0.0f);
                float area_sum = 0.0f;
                int head = 0;
                int bfs_iters = 0;

                while (head < (int)macro_bfs_queue.size())
                {
                    if (bfs_iters >= max_bfs_iters)
                    {
                        Debug::log("NavMeshFlowFieldManager::BuildMacroRegionGraph exceeded max BFS iterations.");
                        break;
                    }
                    bfs_iters++;

                    int u = macro_bfs_queue[head];
                    head++;

                    float a_u = triangle_area[u];
                    weighted_pos_sum += tri_centroids[u] * a_u;
                    area_sum += a_u;

                    for (int k = 0; k < 3; k++)
                    {
                        int e = 3 * u + k;
                        if (e < halfedges_count)
                        {
                            int opp = nav_mesh.delaunator.halfedges[e];
                            if (opp >= 0)
                            {
                                int v = Delaunator::TriangleOfEdge(opp);
                                if (v >= 0 &&
                                    v < triangles_count &&
                                    nav_mesh.trianglesWalkability[v] == -1 &&
                                    triangle_macro_region[v] == -1 &&
                                    tri_cell_id[v] == target_cell)
                                {
                                    triangle_macro_region[v] = region_id;
                                    macro_bfs_queue.push_back(v);
                                }
                            }
                        }
                    }
                }

                float safe_area = MathUtils::max(area_sum, 1.0f);
                Float2 region_centroid = area_sum > 1e-5f ? (weighted_pos_sum * (1.0f / area_sum)) : tri_centroids[t];
                macro_region_area.push_back(safe_area);
                macro_region_centroid.push_back(region_centroid);
            }
        }

        macro_region_occupancy.resize(macro_regions_count);
        macro_region_congestion.resize(macro_regions_count);
        macro_dist.resize(macro_regions_count);
        macro_parent.resize(macro_regions_count);
        macro_source_stamps.resize(macro_regions_count);
        macro_corridor_stamps.resize(macro_regions_count);

        for (int r = 0; r < macro_regions_count; r++)
        {
            macro_region_occupancy[r] = 0.0f;
            macro_region_congestion[r] = 0.0f;
            macro_dist[r] = 1e30f;
            macro_parent[r] = -1;
            macro_source_stamps[r] = 0;
            macro_corridor_stamps[r] = 0;
        }

        vector<int> region_tri_counts;
        vector<int> region_tri_starts;
        vector<int> region_tri_write_offsets;
        vector<int> region_tri_entries;
        region_tri_counts.resize(macro_regions_count);
        region_tri_starts.resize(macro_regions_count + 1);
        region_tri_write_offsets.resize(macro_regions_count);

        for (int r = 0; r < macro_regions_count; r++)
        {
            region_tri_counts[r] = 0;
        }
        for (int t = 0; t < triangles_count; t++)
        {
            int r = triangle_macro_region[t];
            if (r >= 0 && r < macro_regions_count)
            {
                region_tri_counts[r]++;
            }
        }

        int total_walkable_in_regions = 0;
        for (int r = 0; r < macro_regions_count; r++)
        {
            region_tri_starts[r] = total_walkable_in_regions;
            region_tri_write_offsets[r] = total_walkable_in_regions;
            total_walkable_in_regions += region_tri_counts[r];
        }
        region_tri_starts[macro_regions_count] = total_walkable_in_regions;
        region_tri_entries.resize(total_walkable_in_regions);

        for (int t = 0; t < triangles_count; t++)
        {
            int r = triangle_macro_region[t];
            if (r >= 0 && r < macro_regions_count)
            {
                int pos = region_tri_write_offsets[r];
                region_tri_entries[pos] = t;
                region_tri_write_offsets[r] = pos + 1;
            }
        }

        macro_edge_starts.resize(macro_regions_count + 1);
        for (int ra = 0; ra < macro_regions_count; ra++)
        {
            current_macro_source_stamp++;
            if (current_macro_source_stamp <= 0 || current_macro_source_stamp > 1000000000)
            {
                for (int r = 0; r < macro_regions_count; r++)
                {
                    macro_source_stamps[r] = 0;
                }
                current_macro_source_stamp = 1;
            }

            macro_edge_starts[ra] = macro_edge_targets.size();
            int start_idx = region_tri_starts[ra];
            int end_idx = region_tri_starts[ra + 1];
            for (int idx = start_idx; idx < end_idx; idx++)
            {
                int u = region_tri_entries[idx];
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
                                int rb = triangle_macro_region[v];
                                if (rb >= 0 && rb != ra && macro_source_stamps[rb] != current_macro_source_stamp)
                                {
                                    macro_source_stamps[rb] = current_macro_source_stamp;
                                    macro_edge_targets.push_back(rb);
                                    float edge_len = MathUtils::max((macro_region_centroid[rb] - macro_region_centroid[ra]).length(), 1.0f);
                                    macro_edge_lengths.push_back(edge_len);
                                }
                            }
                        }
                    }
                }
            }
        }
        macro_edge_starts[macro_regions_count] = macro_edge_targets.size();
    }

    void NavMeshFlowFieldManager::RebaseStepCounters()
    {
        int shift = current_step - 100000;
        if (shift <= 0)
        {
            return;
        }
        current_step -= shift;
        last_macro_discovery_step -= shift;
        if (last_macro_discovery_step < -1000)
        {
            last_macro_discovery_step = -1000;
        }
        int tri_steps_count = triangle_smoothed_congestion_step.size();
        for (int i = 0; i < tri_steps_count; i++)
        {
            int v = triangle_smoothed_congestion_step[i] - shift;
            triangle_smoothed_congestion_step[i] = v > 0 ? v : 0;
        }
        int region_steps_count = macro_region_smoothed_step.size();
        for (int i = 0; i < region_steps_count; i++)
        {
            int v = macro_region_smoothed_step[i] - shift;
            macro_region_smoothed_step[i] = v > 0 ? v : 0;
        }
        int meso_steps_count = agent_meso_cache_rebuilt_step.size();
        for (int i = 0; i < meso_steps_count; i++)
        {
            if (agent_meso_cache_rebuilt_step[i] >= 0)
            {
                int v = agent_meso_cache_rebuilt_step[i] - shift;
                agent_meso_cache_rebuilt_step[i] = v > 0 ? v : 0;
            }
        }
        int cooldown_count = agent_astar_fallback_until_step.size();
        for (int i = 0; i < cooldown_count; i++)
        {
            int v = agent_astar_fallback_until_step[i] - shift;
            agent_astar_fallback_until_step[i] = v > 0 ? v : 0;
        }
        int fields_count = flow_fields.size();
        for (int s = 0; s < fields_count; s++)
        {
            int used = flow_fields[s].last_used_step - shift;
            flow_fields[s].last_used_step = used > 0 ? used : 0;
            if (flow_fields[s].last_rebuilt_step >= 0)
            {
                int rebuilt = flow_fields[s].last_rebuilt_step - shift;
                flow_fields[s].last_rebuilt_step = rebuilt > 0 ? rebuilt : 0;
            }
            int next_refresh = flow_fields[s].next_allowed_refresh_step - shift;
            flow_fields[s].next_allowed_refresh_step = next_refresh > 0 ? next_refresh : 0;
        }
    }

    bool NavMeshFlowFieldManager::IsFlowFieldSyncedWithNavMesh(const NavMesh &nav_mesh) const
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        int slot_map_count = triangle_to_field_slot.size();
        return has_synced_nav_mesh && !nav_mesh.flow_field_needs_sync && slot_map_count == triangles_count;
    }

    void NavMeshFlowFieldManager::SyncWithNavMesh(NavMesh &nav_mesh)
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        if (!has_synced_nav_mesh ||
            nav_mesh.flow_field_needs_sync ||
            (int)triangle_to_field_slot.size() != triangles_count)
        {
            bool can_incremental =
                has_synced_nav_mesh &&
                nav_mesh.use_halfedge_hull_storage &&
                nav_mesh.last_update_was_incremental &&
                nav_mesh.flow_field_needs_sync &&
                nav_mesh.flow_field_can_incremental_sync &&
                (int)triangle_to_field_slot.size() > 0 &&
                (int)triangle_to_field_slot.size() <= triangles_count;

            if ((int)flow_fields.size() != max_flow_fields)
            {
                flow_fields.resize(max_flow_fields);
            }

            if (can_incremental)
            {
                for (int i = 0; i < max_flow_fields; i++)
                {
                    int gtri = flow_fields[i].goal_triangle;
                    if (gtri >= 0 && gtri < (int)triangle_to_field_slot.size())
                    {
                        triangle_to_field_slot[gtri] = -1;
                    }
                    flow_fields[i].Clear();
                }

                int old_count = triangle_to_field_slot.size();
                if (old_count < triangles_count)
                {
                    triangle_to_field_slot.resize(triangles_count, -1);
                    triangle_area.resize(triangles_count, 1.0f);
                    triangle_occupancy.resize(triangles_count, 0.0f);
                    triangle_congestion.resize(triangles_count, 0.0f);
                    triangle_diffused_congestion.resize(triangles_count, 0.0f);
                    triangle_smoothed_congestion.resize(triangles_count, 0.0f);
                    triangle_smoothed_congestion_step.resize(triangles_count, 0);
                    diffused_touched_marks.resize(triangles_count, 0);
                    refresh_prev_next_triangle.resize(triangles_count, -1);
                    refresh_prev_stamps.resize(triangles_count, 0);
                    raw_goal_triangle_representative.resize(triangles_count, -1);
                    raw_goal_triangle_cluster_anchor.resize(triangles_count, -1);
                    goal_triangle_agent_counts.resize(triangles_count, 0);
                    goal_triangle_representative_agent.resize(triangles_count, -1);
                    goal_triangle_first_agent.resize(triangles_count, -1);
                    source_target_stamps.resize(triangles_count, 0);
                }

                int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
                if (!halfedge_lengths_dirty && (int)halfedge_length.size() < delaunator_triangles_count)
                {
                    halfedge_length.resize(delaunator_triangles_count, 0.0f);
                }

                int rem_count = nav_mesh.tiled_fixed_point_builder.last_removed_triangles.size();
                for (int i = 0; i < rem_count; i++)
                {
                    int t = nav_mesh.tiled_fixed_point_builder.last_removed_triangles[i];
                    if (t >= 0 && t < triangles_count)
                    {
                        triangle_to_field_slot[t] = -1;
                        triangle_occupancy[t] = 0.0f;
                        triangle_congestion[t] = 0.0f;
                        triangle_diffused_congestion[t] = 0.0f;
                        triangle_smoothed_congestion[t] = 0.0f;
                        triangle_smoothed_congestion_step[t] = 0;
                        triangle_area[t] = 1.0f;
                    }
                }

                int add_count = nav_mesh.tiled_fixed_point_builder.last_added_triangles.size();
                for (int i = 0; i < add_count; i++)
                {
                    int t = nav_mesh.tiled_fixed_point_builder.last_added_triangles[i];
                    if (t >= 0 && t < triangles_count)
                    {
                        float area = 1.0f;
                        int e0 = 3 * t;
                        if (e0 + 2 < delaunator_triangles_count)
                        {
                            int i0 = nav_mesh.delaunator.triangles[e0];
                            int i1 = nav_mesh.delaunator.triangles[e0 + 1];
                            int i2 = nav_mesh.delaunator.triangles[e0 + 2];
                            if (i0 >= 0 && i1 >= 0 && i2 >= 0)
                            {
                                Float2 p0 = nav_mesh.allPoints[i0];
                                Float2 p1 = nav_mesh.allPoints[i1];
                                Float2 p2 = nav_mesh.allPoints[i2];
                                area = 0.5f * MathUtils::abs((p1 - p0).cross(p2 - p0));
                                if (area < 1.0f)
                                {
                                    area = 1.0f;
                                }
                                if (!halfedge_lengths_dirty)
                                {
                                    halfedge_length[e0] = (p1 - p0).length();
                                    halfedge_length[e0 + 1] = (p2 - p1).length();
                                    halfedge_length[e0 + 2] = (p0 - p2).length();
                                }
                            }
                        }
                        triangle_area[t] = area;
                    }
                }

                int tt_count = touched_triangles.size();
                for (int i = 0; i < tt_count; i++)
                {
                    int t = touched_triangles[i];
                    if (t >= 0 && t < triangles_count)
                    {
                        triangle_occupancy[t] = 0.0f;
                        triangle_congestion[t] = 0.0f;
                    }
                }
                touched_triangles.clear();

                int dt_count = diffused_touched_triangles.size();
                for (int i = 0; i < dt_count; i++)
                {
                    int t = diffused_touched_triangles[i];
                    if (t >= 0 && t < triangles_count)
                    {
                        triangle_diffused_congestion[t] = 0.0f;
                        diffused_touched_marks[t] = 0;
                    }
                }
                diffused_touched_triangles.clear();

                int rg_count = raw_goal_triangle_touched.size();
                for (int i = 0; i < rg_count; i++)
                {
                    int t = raw_goal_triangle_touched[i];
                    if (t >= 0 && t < triangles_count)
                    {
                        raw_goal_triangle_representative[t] = -1;
                        raw_goal_triangle_cluster_anchor[t] = -1;
                    }
                }
                raw_goal_triangle_touched.clear();

                int gt_count = goal_triangle_touched.size();
                for (int i = 0; i < gt_count; i++)
                {
                    int t = goal_triangle_touched[i];
                    if (t >= 0 && t < triangles_count)
                    {
                        goal_triangle_agent_counts[t] = 0;
                        goal_triangle_representative_agent[t] = -1;
                        goal_triangle_first_agent[t] = -1;
                    }
                }
                goal_triangle_touched.clear();
                touched_vertices.clear();

                macro_regions_count = 0;
                macro_region_graph_dirty = true;
                vertex_obstacle_flags_dirty = true;

                int cached_goals_count = agent_cached_goal_valid.size();
                for (int i = 0; i < cached_goals_count; i++)
                {
                    agent_cached_goal_valid[i] = 0;
                }
                int cached_meso_count = agent_meso_cache_valid.size();
                for (int i = 0; i < cached_meso_count; i++)
                {
                    agent_meso_cache_valid[i] = 0;
                }
                int slot_by_agent_count = goal_slot_by_agent.size();
                for (int i = 0; i < slot_by_agent_count; i++)
                {
                    goal_slot_by_agent[i] = -1;
                }

                has_synced_nav_mesh = true;
                nav_mesh.flow_field_needs_sync = false;
                nav_mesh.flow_field_can_incremental_sync = false;
                return;
            }

            for (int i = 0; i < max_flow_fields; i++)
            {
                flow_fields[i].Clear();
            }

            float world_span = MathUtils::max(
                nav_mesh.worldBounds.maxX - nav_mesh.worldBounds.minX,
                nav_mesh.worldBounds.maxY - nav_mesh.worldBounds.minY);
            goal_cluster_cell_size = MathUtils::clamp(world_span * 0.02f, 8.0f, 24.0f);

            triangle_to_field_slot.resize(triangles_count);
            triangle_area.resize(triangles_count);
            triangle_occupancy.resize(triangles_count);
            triangle_congestion.resize(triangles_count);
            triangle_diffused_congestion.resize(triangles_count);
            triangle_smoothed_congestion.resize(triangles_count);
            triangle_smoothed_congestion_step.resize(triangles_count);
            diffused_touched_marks.resize(triangles_count);
            refresh_prev_next_triangle.resize(triangles_count);
            refresh_prev_stamps.resize(triangles_count);
            raw_goal_triangle_representative.resize(triangles_count);
            raw_goal_triangle_cluster_anchor.resize(triangles_count);
            goal_triangle_agent_counts.resize(triangles_count);
            goal_triangle_representative_agent.resize(triangles_count);
            goal_triangle_first_agent.resize(triangles_count);
            source_target_stamps.resize(triangles_count);

            int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
            for (int t = 0; t < triangles_count; t++)
            {
                triangle_to_field_slot[t] = -1;
                triangle_occupancy[t] = 0.0f;
                triangle_congestion[t] = 0.0f;
                triangle_diffused_congestion[t] = 0.0f;
                triangle_smoothed_congestion[t] = 0.0f;
                triangle_smoothed_congestion_step[t] = 0;
                diffused_touched_marks[t] = 0;
                refresh_prev_next_triangle[t] = -1;
                refresh_prev_stamps[t] = 0;
                raw_goal_triangle_representative[t] = -1;
                raw_goal_triangle_cluster_anchor[t] = -1;
                goal_triangle_agent_counts[t] = 0;
                goal_triangle_representative_agent[t] = -1;
                goal_triangle_first_agent[t] = -1;
                source_target_stamps[t] = 0;

                float area = 1.0f;
                int e0 = 3 * t;
                if (e0 + 2 < delaunator_triangles_count)
                {
                    int i0 = nav_mesh.delaunator.triangles[e0];
                    int i1 = nav_mesh.delaunator.triangles[e0 + 1];
                    int i2 = nav_mesh.delaunator.triangles[e0 + 2];
                    if (i0 >= 0 && i1 >= 0 && i2 >= 0)
                    {
                        Float2 p0 = nav_mesh.allPoints[i0];
                        Float2 p1 = nav_mesh.allPoints[i1];
                        Float2 p2 = nav_mesh.allPoints[i2];
                        area = 0.5f * MathUtils::abs((p1 - p0).cross(p2 - p0));
                        if (area < 1.0f)
                        {
                            area = 1.0f;
                        }
                    }
                }
                triangle_area[t] = area;
            }

            macro_regions_count = 0;
            macro_region_graph_dirty = true;
            halfedge_lengths_dirty = true;
            vertex_obstacle_flags_dirty = true;

            int cached_goals_count = agent_cached_goal_valid.size();
            for (int i = 0; i < cached_goals_count; i++)
            {
                agent_cached_goal_valid[i] = 0;
            }
            int cached_meso_count = agent_meso_cache_valid.size();
            for (int i = 0; i < cached_meso_count; i++)
            {
                agent_meso_cache_valid[i] = 0;
            }
            int slot_by_agent_count = goal_slot_by_agent.size();
            for (int i = 0; i < slot_by_agent_count; i++)
            {
                goal_slot_by_agent[i] = -1;
            }

            current_source_stamp = 0;
            current_refresh_stamp = 0;
            touched_triangles.clear();
            diffused_touched_triangles.clear();
            touched_vertices.clear();
            raw_goal_triangle_touched.clear();
            goal_triangle_touched.clear();
            has_synced_nav_mesh = true;
            nav_mesh.flow_field_needs_sync = false;
            nav_mesh.flow_field_can_incremental_sync = false;
        }
    }

    void NavMeshFlowFieldManager::EnsureHalfedgeLengths(NavMesh &nav_mesh)
    {
        if (!halfedge_lengths_dirty)
        {
            return;
        }
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        halfedge_length.resize(delaunator_triangles_count);
        for (int e = 0; e < delaunator_triangles_count; e++)
        {
            int e_next = Delaunator::NextHalfedge(e);
            if (e_next < delaunator_triangles_count)
            {
                int ia = nav_mesh.delaunator.triangles[e];
                int ib = nav_mesh.delaunator.triangles[e_next];
                if (ia >= 0 && ib >= 0)
                {
                    Float2 pa = nav_mesh.allPoints[ia];
                    Float2 pb = nav_mesh.allPoints[ib];
                    halfedge_length[e] = (pb - pa).length();
                }
                else
                {
                    halfedge_length[e] = 0.0f;
                }
            }
            else
            {
                halfedge_length[e] = 0.0f;
            }
        }
        halfedge_lengths_dirty = false;
    }

    void NavMeshFlowFieldManager::EnsureMacroRegionGraph(NavMesh &nav_mesh)
    {
        if (!macro_region_graph_dirty)
        {
            return;
        }
        BuildMacroRegionGraph(nav_mesh);
        macro_region_smoothed_congestion.resize(macro_regions_count);
        macro_region_smoothed_step.resize(macro_regions_count);
        for (int r = 0; r < macro_regions_count; r++)
        {
            macro_region_smoothed_congestion[r] = 0.0f;
            macro_region_smoothed_step[r] = 0;
        }
        macro_region_graph_dirty = false;
    }

    void NavMeshFlowFieldManager::EnsureVertexObstacleFlags(NavMesh &nav_mesh)
    {
        if (!vertex_obstacle_flags_dirty)
        {
            return;
        }

        int points_count = nav_mesh.allPoints.size();
        vertex_is_obstacle_corner.resize(points_count);
        vertex_congestion_sum.resize(points_count);
        vertex_congestion_count.resize(points_count);
        for (int v = 0; v < points_count; v++)
        {
            vertex_is_obstacle_corner[v] = 0;
            vertex_congestion_sum[v] = 0.0f;
            vertex_congestion_count[v] = 0;
        }
        touched_vertices.clear();

        int triangles_count = nav_mesh.trianglesWalkability.size();
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int halfedges_count = nav_mesh.delaunator.halfedges.size();

        for (int t = 0; t < triangles_count; t++)
        {
            int e0 = 3 * t;
            if (e0 + 2 < delaunator_triangles_count)
            {
                if (nav_mesh.trianglesWalkability[t] >= 0)
                {
                    for (int k = 0; k < 3; k++)
                    {
                        int v = nav_mesh.delaunator.triangles[e0 + k];
                        if (v >= 0 && v < points_count)
                        {
                            vertex_is_obstacle_corner[v] = 1;
                        }
                    }
                }
                else if (nav_mesh.trianglesWalkability[t] == -1)
                {
                    for (int k = 0; k < 3; k++)
                    {
                        int e = e0 + k;
                        if (e < halfedges_count && nav_mesh.delaunator.halfedges[e] == -1)
                        {
                            int va = nav_mesh.delaunator.triangles[e];
                            if (va >= 0 && va < points_count)
                            {
                                vertex_is_obstacle_corner[va] = 1;
                            }
                            int e_next = Delaunator::NextHalfedge(e);
                            if (e_next < delaunator_triangles_count)
                            {
                                int vb = nav_mesh.delaunator.triangles[e_next];
                                if (vb >= 0 && vb < points_count)
                                {
                                    vertex_is_obstacle_corner[vb] = 1;
                                }
                            }
                        }
                    }
                }
            }
        }

        vertex_obstacle_flags_dirty = false;
    }

    float NavMeshFlowFieldManager::GetDecayedTriangleCongestion(int tri)
    {
        int size = triangle_smoothed_congestion.size();
        if (tri < 0 || tri >= size)
        {
            return 0.0f;
        }
        float val = triangle_smoothed_congestion[tri];
        if (val <= 0.001f)
        {
            return 0.0f;
        }
        int age = current_step - triangle_smoothed_congestion_step[tri];
        if (age > 0)
        {
            float decay = MathUtils::clamp(1.0f - 0.006f * (float)age, 0.0f, 1.0f);
            val *= decay;
        }
        return val;
    }

    float NavMeshFlowFieldManager::GetDecayedMacroCongestion(int region)
    {
        int size = macro_region_smoothed_congestion.size();
        if (region < 0 || region >= size)
        {
            return 0.0f;
        }
        float val = macro_region_smoothed_congestion[region];
        if (val <= 0.001f)
        {
            return 0.0f;
        }
        int age = current_step - macro_region_smoothed_step[region];
        if (age > 0)
        {
            float decay = MathUtils::clamp(1.0f - 0.006f * (float)age, 0.0f, 1.0f);
            val *= decay;
        }
        return val;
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
        float edge_len,
        const Float2 &anchor,
        float inset_max)
    {
        if (edge_len <= 1e-5f)
        {
            return a;
        }

        Float2 diff = b - a;
        Float2 dir = diff * (1.0f / edge_len);
        float t = (anchor - a).dot(dir);
        float inset = MathUtils::min(inset_max, 0.25f * edge_len);
        float clamped_t = MathUtils::clamp(t, inset, edge_len - inset);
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

    Float2 NavMeshFlowFieldManager::ComputeLaneInsetCornerTarget(
        const Float2 &position,
        const Float2 &apex,
        const Float2 &corner_pos,
        int other_vertex,
        bool is_obstacle_corner,
        bool has_opposite_ray,
        const Float2 &opposite_ray_pos,
        bool is_left_corner,
        const NavMesh &nav_mesh)
    {
        if (other_vertex >= 0 && other_vertex < (int)nav_mesh.allPoints.size())
        {
            Float2 edge = nav_mesh.allPoints[other_vertex] - corner_pos;
            float edge_len_sqr = edge.length_squared();
            if (edge_len_sqr > 1e-8f)
            {
                float edge_len = MathUtils::sqrt(edge_len_sqr);
                Float2 dir = edge * (1.0f / edge_len);
                float min_inset = MathUtils::min(0.30f, 0.20f * edge_len);
                float max_inset = is_obstacle_corner ? MathUtils::min(1.60f, 0.35f * edge_len) : (0.48f * edge_len);
                float lane_factor = is_obstacle_corner ? 0.30f : 0.85f;
                float proj_t = (position - corner_pos).dot(dir);
                float desired_t = MathUtils::clamp(proj_t * lane_factor, min_inset, max_inset);
                Float2 cand = corner_pos + dir * desired_t;

                float corner_side = Orient2D(apex, corner_pos, cand);
                bool behind_corner =
                    (is_left_corner && corner_side < 0.0f) ||
                    (!is_left_corner && corner_side > 0.0f);
                if (behind_corner)
                {
                    Float2 to_corner = corner_pos - apex;
                    float to_corner_len_sqr = to_corner.length_squared();
                    if (to_corner_len_sqr > 1e-8f)
                    {
                        float inv_len = 1.0f / MathUtils::sqrt(to_corner_len_sqr);
                        Float2 tc = to_corner * inv_len;
                        Float2 inward = is_left_corner ? Float2(-tc.y, tc.x) : Float2(tc.y, -tc.x);
                        float safe_inset = MathUtils::min(0.25f, min_inset);
                        cand = corner_pos + inward * safe_inset;
                        if (has_opposite_ray)
                        {
                            float opp_side = Orient2D(apex, opposite_ray_pos, cand);
                            if ((is_left_corner && opp_side > 0.0f) || (!is_left_corner && opp_side < 0.0f))
                            {
                                cand = corner_pos + inward * (0.25f * safe_inset);
                            }
                        }
                        return cand;
                    }
                    return corner_pos;
                }

                if (has_opposite_ray)
                {
                    float side = Orient2D(apex, opposite_ray_pos, cand);
                    if ((is_left_corner && side > 0.0f) || (!is_left_corner && side < 0.0f))
                    {
                        if (!is_obstacle_corner)
                        {
                            Float2 mid_cand = corner_pos + dir * (0.5f * (min_inset + desired_t));
                            float mid_side = Orient2D(apex, opposite_ray_pos, mid_cand);
                            if (!((is_left_corner && mid_side > 0.0f) || (!is_left_corner && mid_side < 0.0f)))
                            {
                                return mid_cand;
                            }
                        }
                        return corner_pos + dir * min_inset;
                    }
                }
                return cand;
            }
        }
        return corner_pos;
    }

    Float2 NavMeshFlowFieldManager::ComputeTriangleCentroid(int tri, const NavMesh &nav_mesh)
    {
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int points_count = nav_mesh.allPoints.size();
        int e0 = 3 * tri;
        if (tri >= 0 && e0 + 2 < delaunator_triangles_count)
        {
            int i0 = nav_mesh.delaunator.triangles[e0];
            int i1 = nav_mesh.delaunator.triangles[e0 + 1];
            int i2 = nav_mesh.delaunator.triangles[e0 + 2];
            if (i0 >= 0 && i0 < points_count &&
                i1 >= 0 && i1 < points_count &&
                i2 >= 0 && i2 < points_count)
            {
                return (nav_mesh.allPoints[i0] + nav_mesh.allPoints[i1] + nav_mesh.allPoints[i2]) * (1.0f / 3.0f);
            }
        }
        return Float2(0.0f, 0.0f);
    }

    Float2 NavMeshFlowFieldManager::ComputeTriangleExitMidpoint(int tri, int exit_halfedge, const NavMesh &nav_mesh)
    {
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int points_count = nav_mesh.allPoints.size();
        int next_half = Delaunator::NextHalfedge(exit_halfedge);
        if (exit_halfedge >= 0 &&
            exit_halfedge < delaunator_triangles_count &&
            next_half >= 0 &&
            next_half < delaunator_triangles_count)
        {
            int ia = nav_mesh.delaunator.triangles[exit_halfedge];
            int ib = nav_mesh.delaunator.triangles[next_half];
            if (ia >= 0 && ia < points_count && ib >= 0 && ib < points_count)
            {
                return (nav_mesh.allPoints[ia] + nav_mesh.allPoints[ib]) * 0.5f;
            }
        }
        return ComputeTriangleCentroid(tri, nav_mesh);
    }

    void NavMeshFlowFieldManager::BuildFlowField(
        int slot,
        int goal_triangle,
        const Float2 &goal_position,
        bool goal_is_clamped,
        int group_count,
        bool is_refresh,
        vector<Agent> &agents,
        NavMesh &nav_mesh)
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        int halfedges_count = nav_mesh.delaunator.halfedges.size();
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int regions_count = nav_mesh.triangle_walkable_region_ids.size();
        int goal_walkable_region =
            (goal_triangle >= 0 && goal_triangle < regions_count)
                ? nav_mesh.triangle_walkable_region_ids[goal_triangle]
                : -1;

        if (goal_triangle < 0 ||
            goal_triangle >= triangles_count ||
            nav_mesh.trianglesWalkability[goal_triangle] != -1)
        {
            flow_fields[slot].Clear();
            return;
        }

        EnsureHalfedgeLengths(nav_mesh);
        EnsureMacroRegionGraph(nav_mesh);
        EnsureVertexObstacleFlags(nav_mesh);

        float crowd_congestion_scale = MathUtils::interpolate_clamped((float)group_count, 12.0f, 220.0f, 0.35f, 1.30f);

        int prev_stamp = 0;
        if (is_refresh &&
            flow_fields[slot].goal_triangle == goal_triangle &&
            flow_fields[slot].is_built_for_current_nav_mesh)
        {
            prev_stamp = flow_fields[slot].field_stamp;
        }

        int old_goal_tri = flow_fields[slot].goal_triangle;
        if (old_goal_tri >= 0 &&
            old_goal_tri < triangles_count &&
            triangle_to_field_slot[old_goal_tri] == slot)
        {
            triangle_to_field_slot[old_goal_tri] = -1;
        }

        int prev_stamps_count = flow_fields[slot].triangle_stamp.size();
        if (prev_stamps_count < triangles_count)
        {
            flow_fields[slot].triangle_stamp.resize(triangles_count);
            for (int t = prev_stamps_count; t < triangles_count; t++)
            {
                flow_fields[slot].triangle_stamp[t] = 0;
            }
        }
        if ((int)flow_fields[slot].triangle_cost.size() < triangles_count)
        {
            flow_fields[slot].triangle_cost.resize(triangles_count);
            flow_fields[slot].triangle_next_halfedge.resize(triangles_count);
            flow_fields[slot].triangle_next_triangle.resize(triangles_count);
            flow_fields[slot].triangle_portal_point.resize(triangles_count);
            flow_fields[slot].triangle_built_congestion.resize(triangles_count);
        }

        flow_fields[slot].field_stamp++;
        if (flow_fields[slot].field_stamp <= 0 || flow_fields[slot].field_stamp > 1000000000)
        {
            int stamps_size = flow_fields[slot].triangle_stamp.size();
            for (int t = 0; t < stamps_size; t++)
            {
                flow_fields[slot].triangle_stamp[t] = 0;
            }
            flow_fields[slot].field_stamp = 1;
        }
        int stamp = flow_fields[slot].field_stamp;

        current_source_stamp++;
        if (current_source_stamp <= 0 || current_source_stamp > 1000000000)
        {
            int source_stamps_size = source_target_stamps.size();
            for (int t = 0; t < source_stamps_size; t++)
            {
                source_target_stamps[t] = 0;
            }
            current_source_stamp = 1;
        }

        current_macro_source_stamp++;
        if (current_macro_source_stamp <= 0 || current_macro_source_stamp > 1000000000)
        {
            for (int r = 0; r < macro_regions_count; r++)
            {
                macro_source_stamps[r] = 0;
            }
            current_macro_source_stamp = 1;
        }
        macro_source_region_list.clear();

        int agents_count = agents.size();
        int max_list_iters = agents_count + 1;
        int list_iters = 0;
        int uncovered_sources = 0;
        int uncovered_macro_sources = 0;
        int group_agent = goal_triangle_first_agent[goal_triangle];
        while (group_agent != -1)
        {
            if (list_iters >= max_list_iters)
            {
                Debug::log("NavMeshFlowFieldManager::BuildFlowField exceeded max group list iterations.");
                break;
            }
            list_iters++;

            int src_tri = agents[group_agent].current_triangle;
            bool same_walkable_region =
                (goal_walkable_region < 0) ||
                (src_tri >= 0 && src_tri < regions_count && nav_mesh.triangle_walkable_region_ids[src_tri] == goal_walkable_region);
            if (src_tri >= 0 &&
                src_tri < triangles_count &&
                nav_mesh.trianglesWalkability[src_tri] == -1 &&
                same_walkable_region)
            {
                if (source_target_stamps[src_tri] != current_source_stamp)
                {
                    source_target_stamps[src_tri] = current_source_stamp;
                    uncovered_sources++;
                }

                if (macro_regions_count > 0)
                {
                    int src_r = triangle_macro_region[src_tri];
                    if (src_r >= 0 &&
                        src_r < macro_regions_count &&
                        macro_source_stamps[src_r] != current_macro_source_stamp)
                    {
                        macro_source_stamps[src_r] = current_macro_source_stamp;
                        macro_source_region_list.push_back(src_r);
                        uncovered_macro_sources++;
                    }
                }
            }
            group_agent = agent_next_in_goal_group[group_agent];
        }

        if (uncovered_sources == 0)
        {
            flow_fields[slot].goal_triangle = goal_triangle;
            flow_fields[slot].goal_position = goal_position;
            flow_fields[slot].goal_is_clamped = goal_is_clamped;
            flow_fields[slot].is_built_for_current_nav_mesh = true;
            flow_fields[slot].last_rebuilt_step = current_step;
            triangle_to_field_slot[goal_triangle] = slot;

            flow_fields[slot].triangle_stamp[goal_triangle] = stamp;
            flow_fields[slot].triangle_cost[goal_triangle] = 0.0f;
            flow_fields[slot].triangle_next_halfedge[goal_triangle] = -1;
            flow_fields[slot].triangle_next_triangle[goal_triangle] = -1;
            flow_fields[slot].triangle_portal_point[goal_triangle] = goal_position;
            flow_fields[slot].triangle_built_congestion[goal_triangle] = 0.0f;
            flow_fields[slot].last_build_congestion_sum = 0.0f;
            flow_fields[slot].next_allowed_refresh_step = current_step + 90;
            flow_fields[slot].is_complete = false;
            return;
        }

        bool use_corridor_pruning = false;
        if (macro_regions_count > 0 && uncovered_macro_sources > 0)
        {
            int goal_region = triangle_macro_region[goal_triangle];
            if (goal_region >= 0 && goal_region < macro_regions_count)
            {
                HeapClear(macro_regions_count);
                macro_dist[goal_region] = 0.0f;
                macro_parent[goal_region] = -1;
                HeapPushOrDecrease(goal_region, 0.0f);

                float world_span = MathUtils::max(
                    nav_mesh.worldBounds.maxX - nav_mesh.worldBounds.minX,
                    nav_mesh.worldBounds.maxY - nav_mesh.worldBounds.minY);
                float cell_diag = MathUtils::max(world_span * 0.125f, 40.0f);
                bool has_stop_macro_cost = false;
                float stop_macro_cost = 1e30f;
                int max_macro_iters = macro_regions_count * 4 + 64;
                int macro_iters = 0;

                while (heap_size > 0)
                {
                    if (macro_iters >= max_macro_iters)
                    {
                        Debug::log("NavMeshFlowFieldManager::BuildFlowField exceeded max Macro Dijkstra iterations.");
                        break;
                    }
                    macro_iters++;

                    int u_reg = HeapPopMin();
                    if (u_reg < 0)
                    {
                        break;
                    }

                    float dist_u = macro_dist[u_reg];
                    if (has_stop_macro_cost && dist_u > stop_macro_cost)
                    {
                        break;
                    }

                    if (macro_source_stamps[u_reg] == current_macro_source_stamp)
                    {
                        macro_source_stamps[u_reg] = 0;
                        uncovered_macro_sources--;
                        if (uncovered_macro_sources <= 0)
                        {
                            has_stop_macro_cost = true;
                            stop_macro_cost = dist_u * 1.20f + cell_diag * 0.75f;
                        }
                    }

                    int edge_start = macro_edge_starts[u_reg];
                    int edge_end = macro_edge_starts[u_reg + 1];
                    for (int ei = edge_start; ei < edge_end; ei++)
                    {
                        int v_reg = macro_edge_targets[ei];
                        bool v_settled = (visited_stamps[v_reg] == current_stamp && heap_positions[v_reg] == -1);
                        if (!v_settled)
                        {
                            float edge_len = macro_edge_lengths[ei];
                            float macro_cong = GetDecayedMacroCongestion(v_reg) * crowd_congestion_scale;
                            float cand_cost = dist_u + edge_len * (1.0f + macro_cong);
                            bool v_unvisited = (visited_stamps[v_reg] != current_stamp);
                            if (v_unvisited || cand_cost < macro_dist[v_reg])
                            {
                                macro_dist[v_reg] = cand_cost;
                                macro_parent[v_reg] = u_reg;
                                HeapPushOrDecrease(v_reg, cand_cost);
                            }
                        }
                    }
                }

                if (uncovered_macro_sources == 0)
                {
                    current_macro_corridor_stamp++;
                    if (current_macro_corridor_stamp <= 0 || current_macro_corridor_stamp > 1000000000)
                    {
                        for (int r = 0; r < macro_regions_count; r++)
                        {
                            macro_corridor_stamps[r] = 0;
                        }
                        current_macro_corridor_stamp = 1;
                    }

                    macro_corridor_stamps[goal_region] = current_macro_corridor_stamp;
                    int goal_edge_start = macro_edge_starts[goal_region];
                    int goal_edge_end = macro_edge_starts[goal_region + 1];
                    for (int ei = goal_edge_start; ei < goal_edge_end; ei++)
                    {
                        macro_corridor_stamps[macro_edge_targets[ei]] = current_macro_corridor_stamp;
                    }

                    int sources_list_count = macro_source_region_list.size();
                    int max_trace_steps = macro_regions_count + 1;
                    for (int s = 0; s < sources_list_count; s++)
                    {
                        int r = macro_source_region_list[s];
                        int trace_steps = 0;
                        while (r != -1)
                        {
                            if (trace_steps >= max_trace_steps)
                            {
                                Debug::log("NavMeshFlowFieldManager::BuildFlowField exceeded max macro trace iterations.");
                                break;
                            }
                            trace_steps++;

                            macro_corridor_stamps[r] = current_macro_corridor_stamp;
                            int r_start = macro_edge_starts[r];
                            int r_end = macro_edge_starts[r + 1];
                            for (int ei = r_start; ei < r_end; ei++)
                            {
                                macro_corridor_stamps[macro_edge_targets[ei]] = current_macro_corridor_stamp;
                            }

                            if (r == goal_region)
                            {
                                break;
                            }
                            r = macro_parent[r];
                        }
                    }

                    use_corridor_pruning = true;
                }
            }
        }

        flow_fields[slot].goal_triangle = goal_triangle;
        flow_fields[slot].goal_position = goal_position;
        flow_fields[slot].goal_is_clamped = goal_is_clamped;
        flow_fields[slot].is_built_for_current_nav_mesh = true;
        flow_fields[slot].last_rebuilt_step = current_step;
        triangle_to_field_slot[goal_triangle] = slot;

        bool stopped_early = false;
        float built_congestion_sum = 0.0f;
        int compared_triangles = 0;
        int flipped_triangles = 0;
        if (prev_stamp > 0)
        {
            current_refresh_stamp++;
            if (current_refresh_stamp <= 0 || current_refresh_stamp > 1000000000)
            {
                int prev_stamps_size = refresh_prev_stamps.size();
                for (int t = 0; t < prev_stamps_size; t++)
                {
                    refresh_prev_stamps[t] = 0;
                }
                current_refresh_stamp = 1;
            }
        }
        const int max_attempts = use_corridor_pruning ? 2 : 1;

        for (int attempt = 0; attempt < max_attempts; attempt++)
        {
            if (attempt > 0)
            {
                use_corridor_pruning = false;
                flow_fields[slot].field_stamp++;
                if (flow_fields[slot].field_stamp <= 0 || flow_fields[slot].field_stamp > 1000000000)
                {
                    int stamps_size = flow_fields[slot].triangle_stamp.size();
                    for (int t = 0; t < stamps_size; t++)
                    {
                        flow_fields[slot].triangle_stamp[t] = 0;
                    }
                    flow_fields[slot].field_stamp = 1;
                }
                stamp = flow_fields[slot].field_stamp;

                current_source_stamp++;
                if (current_source_stamp <= 0 || current_source_stamp > 1000000000)
                {
                    int source_stamps_size = source_target_stamps.size();
                    for (int t = 0; t < source_stamps_size; t++)
                    {
                        source_target_stamps[t] = 0;
                    }
                    current_source_stamp = 1;
                }

                uncovered_sources = 0;
                list_iters = 0;
                group_agent = goal_triangle_first_agent[goal_triangle];
                while (group_agent != -1)
                {
                    if (list_iters >= max_list_iters)
                    {
                        Debug::log("NavMeshFlowFieldManager::BuildFlowField exceeded max retry group list iterations.");
                        break;
                    }
                    list_iters++;

                    int src_tri = agents[group_agent].current_triangle;
                    bool same_walkable_region =
                        (goal_walkable_region < 0) ||
                        (src_tri >= 0 && src_tri < regions_count && nav_mesh.triangle_walkable_region_ids[src_tri] == goal_walkable_region);
                    if (src_tri >= 0 &&
                        src_tri < triangles_count &&
                        nav_mesh.trianglesWalkability[src_tri] == -1 &&
                        same_walkable_region &&
                        source_target_stamps[src_tri] != current_source_stamp)
                    {
                        source_target_stamps[src_tri] = current_source_stamp;
                        uncovered_sources++;
                    }
                    group_agent = agent_next_in_goal_group[group_agent];
                }
            }

            flow_fields[slot].triangle_stamp[goal_triangle] = stamp;
            flow_fields[slot].triangle_cost[goal_triangle] = 0.0f;
            flow_fields[slot].triangle_next_halfedge[goal_triangle] = -1;
            flow_fields[slot].triangle_next_triangle[goal_triangle] = -1;
            flow_fields[slot].triangle_portal_point[goal_triangle] = goal_position;
            float goal_diff_cong = GetDecayedTriangleCongestion(goal_triangle);
            flow_fields[slot].triangle_built_congestion[goal_triangle] = goal_diff_cong;
            built_congestion_sum = goal_diff_cong;

            HeapClear(triangles_count);
            HeapPushOrDecrease(goal_triangle, 0.0f);

            compared_triangles = 0;
            flipped_triangles = 0;
            bool has_stop_cost = false;
            float stop_cost = 1e30f;
            stopped_early = false;
            int max_iters = triangles_count * 4 + 64;
            int iters = 0;
            while (heap_size > 0)
            {
                if (iters >= max_iters)
                {
                    Debug::log("NavMeshFlowFieldManager::BuildFlowField exceeded max Dijkstra iterations.");
                    stopped_early = true;
                    break;
                }
                iters++;

                int u = HeapPopMin();
                if (u < 0)
                {
                    break;
                }

                if (prev_stamp > 0 && refresh_prev_stamps[u] == current_refresh_stamp)
                {
                    compared_triangles++;
                    if (flow_fields[slot].triangle_next_triangle[u] != refresh_prev_next_triangle[u])
                    {
                        flipped_triangles++;
                    }
                }

                float cost_u = flow_fields[slot].triangle_cost[u];
                if (has_stop_cost && cost_u > stop_cost)
                {
                    stopped_early = true;
                    break;
                }

                if (source_target_stamps[u] == current_source_stamp)
                {
                    source_target_stamps[u] = 0;
                    uncovered_sources--;
                    if (uncovered_sources <= 0)
                    {
                        has_stop_cost = true;
                        stop_cost = cost_u * 1.15f + 20.0f;
                    }
                }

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
                                bool allowed_by_corridor = true;
                                if (use_corridor_pruning)
                                {
                                    int v_reg = triangle_macro_region[v];
                                    if (v_reg >= 0 && macro_corridor_stamps[v_reg] != current_macro_corridor_stamp)
                                    {
                                        allowed_by_corridor = false;
                                    }
                                }

                                bool v_settled = (visited_stamps[v] == current_stamp && heap_positions[v] == -1);
                                if (allowed_by_corridor && !v_settled)
                                {
                                    int opp_next = Delaunator::NextHalfedge(opp);
                                    if (opp < delaunator_triangles_count && opp_next < delaunator_triangles_count)
                                    {
                                        Float2 pt_a = nav_mesh.allPoints[nav_mesh.delaunator.triangles[opp]];
                                        Float2 pt_b = nav_mesh.allPoints[nav_mesh.delaunator.triangles[opp_next]];
                                        float edge_len = halfedge_length[opp];
                                        Float2 portal_pt = ComputeInsetPortalPoint(pt_a, pt_b, edge_len, anchor_u, 0.25f);
                                        float step_dist = MathUtils::max((portal_pt - anchor_u).length(), 0.01f);
                                        float diff_cong = GetDecayedTriangleCongestion(v);

                                        int prev_parent_v = -1;
                                        if (prev_stamp > 0)
                                        {
                                            if (refresh_prev_stamps[v] == current_refresh_stamp)
                                            {
                                                prev_parent_v = refresh_prev_next_triangle[v];
                                            }
                                            else
                                            {
                                                if (flow_fields[slot].triangle_stamp[v] == prev_stamp)
                                                {
                                                    prev_parent_v = flow_fields[slot].triangle_next_triangle[v];
                                                    refresh_prev_next_triangle[v] = prev_parent_v;
                                                    refresh_prev_stamps[v] = current_refresh_stamp;
                                                }
                                            }
                                        }

                                        float weighted_step = step_dist * (1.0f + diff_cong * crowd_congestion_scale);
                                        if (prev_parent_v != -1 && prev_parent_v == u)
                                        {
                                            weighted_step *= 0.88f;
                                        }
                                        float candidate_cost = cost_u + weighted_step;

                                        bool v_unset = (flow_fields[slot].triangle_stamp[v] != stamp);
                                        if (v_unset || candidate_cost < flow_fields[slot].triangle_cost[v])
                                        {
                                            if (v_unset)
                                            {
                                                built_congestion_sum += diff_cong;
                                            }
                                            flow_fields[slot].triangle_stamp[v] = stamp;
                                            flow_fields[slot].triangle_cost[v] = candidate_cost;
                                            flow_fields[slot].triangle_next_halfedge[v] = opp;
                                            flow_fields[slot].triangle_next_triangle[v] = u;
                                            flow_fields[slot].triangle_portal_point[v] = portal_pt;
                                            flow_fields[slot].triangle_built_congestion[v] = diff_cong;
                                            HeapPushOrDecrease(v, candidate_cost);
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (!use_corridor_pruning || uncovered_sources <= 0)
            {
                break;
            }
        }

        flow_fields[slot].last_build_congestion_sum = built_congestion_sum;
        flow_fields[slot].is_complete = (!stopped_early && !use_corridor_pruning);

        int effective_refresh_interval = 90;
        if (group_count >= 120)
        {
            effective_refresh_interval = 60;
        }
        else
        {
            if (group_count < 40)
            {
                effective_refresh_interval = 135;
            }
        }
        if (is_refresh && compared_triangles > 0 && (flipped_triangles * 10 >= compared_triangles))
        {
            flow_fields[slot].next_allowed_refresh_step = current_step + 180;
        }
        else
        {
            flow_fields[slot].next_allowed_refresh_step = current_step + effective_refresh_interval;
        }
    }

    void NavMeshFlowFieldManager::ComputeDiffusedAndMacroCongestion(const vector<Agent> &agents, NavMesh &nav_mesh)
    {
        EnsureMacroRegionGraph(nav_mesh);
        EnsureVertexObstacleFlags(nav_mesh);

        int triangles_count = nav_mesh.trianglesWalkability.size();
        int halfedges_count = nav_mesh.delaunator.halfedges.size();

        int prev_touched_count = touched_triangles.size();
        for (int k = 0; k < prev_touched_count; k++)
        {
            int t = touched_triangles[k];
            if (t >= 0 && t < triangles_count)
            {
                triangle_occupancy[t] = 0.0f;
                triangle_congestion[t] = 0.0f;
            }
        }
        touched_triangles.clear();

        int agents_count = agents.size();
        int slots_size = goal_slot_by_agent.size();
        for (int i = 0; i < agents_count; i++)
        {
            if (agents[i].speed > 0.0f)
            {
                int cur_tri = agents[i].current_triangle;
                if (cur_tri >= 0 &&
                    cur_tri < triangles_count &&
                    nav_mesh.trianglesWalkability[cur_tri] == -1)
                {
                    int slot = (i < slots_size) ? goal_slot_by_agent[i] : -1;
                    bool has_valid_slot =
                        agents[i].followingPath &&
                        slot >= 0 &&
                        slot < max_flow_fields &&
                        flow_fields[slot].is_built_for_current_nav_mesh &&
                        flow_fields[slot].goal_triangle != -1;
                    if (has_valid_slot)
                    {
                        if (triangle_occupancy[cur_tri] == 0.0f)
                        {
                            touched_triangles.push_back(cur_tri);
                        }
                        triangle_occupancy[cur_tri] += 0.65f;

                        if (flow_fields[slot].IsTriangleCovered(cur_tri))
                        {
                            int next1 = flow_fields[slot].triangle_next_triangle[cur_tri];
                            if (next1 >= 0 && next1 < triangles_count && nav_mesh.trianglesWalkability[next1] == -1)
                            {
                                if (triangle_occupancy[next1] == 0.0f)
                                {
                                    touched_triangles.push_back(next1);
                                }
                                triangle_occupancy[next1] += 0.30f;

                                if (flow_fields[slot].IsTriangleCovered(next1))
                                {
                                    int next2 = flow_fields[slot].triangle_next_triangle[next1];
                                    if (next2 >= 0 && next2 < triangles_count && nav_mesh.trianglesWalkability[next2] == -1)
                                    {
                                        if (triangle_occupancy[next2] == 0.0f)
                                        {
                                            touched_triangles.push_back(next2);
                                        }
                                        triangle_occupancy[next2] += 0.15f;
                                    }
                                }
                            }
                        }
                    }
                    else
                    {
                        if (triangle_occupancy[cur_tri] == 0.0f)
                        {
                            touched_triangles.push_back(cur_tri);
                        }
                        triangle_occupancy[cur_tri] += 1.0f;
                    }
                }
            }
        }

        int prev_diffused_count = diffused_touched_triangles.size();
        for (int k = 0; k < prev_diffused_count; k++)
        {
            int t = diffused_touched_triangles[k];
            if (t >= 0 && t < triangles_count)
            {
                triangle_diffused_congestion[t] = 0.0f;
                diffused_touched_marks[t] = 0;
            }
        }
        diffused_touched_triangles.clear();

        int prev_macro_touched_count = touched_macro_regions.size();
        for (int k = 0; k < prev_macro_touched_count; k++)
        {
            int r = touched_macro_regions[k];
            if (r >= 0 && r < macro_regions_count)
            {
                macro_region_occupancy[r] = 0.0f;
                macro_region_congestion[r] = 0.0f;
            }
        }
        touched_macro_regions.clear();

        int touched_count = touched_triangles.size();
        for (int k = 0; k < touched_count; k++)
        {
            int t = touched_triangles[k];
            float raw_density = triangle_occupancy[t] / MathUtils::max(triangle_area[t], 1.0f);
            float cong = MathUtils::min(
                max_congestion_multiplier,
                raw_density * congestion_weight * 2.0f);
            triangle_congestion[t] = cong;

            if (diffused_touched_marks[t] == 0)
            {
                diffused_touched_marks[t] = 1;
                diffused_touched_triangles.push_back(t);
            }
            triangle_diffused_congestion[t] = MathUtils::min(
                max_congestion_multiplier,
                triangle_diffused_congestion[t] + 0.60f * cong);

            int edge_base = 3 * t;
            if (edge_base + 2 < halfedges_count)
            {
                for (int e = 0; e < 3; e++)
                {
                    int opp = nav_mesh.delaunator.halfedges[edge_base + e];
                    if (opp >= 0)
                    {
                        int nb1 = Delaunator::TriangleOfEdge(opp);
                        if (nb1 >= 0 && nb1 < triangles_count && nav_mesh.trianglesWalkability[nb1] == -1)
                        {
                            if (diffused_touched_marks[nb1] == 0)
                            {
                                diffused_touched_marks[nb1] = 1;
                                diffused_touched_triangles.push_back(nb1);
                            }
                            triangle_diffused_congestion[nb1] = MathUtils::min(
                                max_congestion_multiplier,
                                triangle_diffused_congestion[nb1] + 0.16f * cong);

                            if (cong > 0.25f)
                            {
                                int nb1_edge_base = 3 * nb1;
                                if (nb1_edge_base + 2 < halfedges_count)
                                {
                                    for (int e2 = 0; e2 < 3; e2++)
                                    {
                                        int opp2 = nav_mesh.delaunator.halfedges[nb1_edge_base + e2];
                                        if (opp2 >= 0)
                                        {
                                            int nb2 = Delaunator::TriangleOfEdge(opp2);
                                            if (nb2 >= 0 &&
                                                nb2 < triangles_count &&
                                                nb2 != t &&
                                                nb2 != nb1 &&
                                                nav_mesh.trianglesWalkability[nb2] == -1)
                                            {
                                                if (diffused_touched_marks[nb2] == 0)
                                                {
                                                    diffused_touched_marks[nb2] = 1;
                                                    diffused_touched_triangles.push_back(nb2);
                                                }
                                                triangle_diffused_congestion[nb2] = MathUtils::min(
                                                    max_congestion_multiplier,
                                                    triangle_diffused_congestion[nb2] + 0.06f * cong);
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            if (macro_regions_count > 0)
            {
                int r = triangle_macro_region[t];
                if (r >= 0 && r < macro_regions_count)
                {
                    if (macro_region_occupancy[r] == 0.0f)
                    {
                        touched_macro_regions.push_back(r);
                    }
                    macro_region_occupancy[r] += triangle_occupancy[t];
                }
            }
        }

        int new_diffused_count = diffused_touched_triangles.size();
        int points_count = nav_mesh.allPoints.size();
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int vertex_sums_count = vertex_congestion_sum.size();

        for (int k = 0; k < new_diffused_count; k++)
        {
            int t = diffused_touched_triangles[k];
            int e0 = 3 * t;
            if (e0 + 2 < delaunator_triangles_count)
            {
                float t_cong = triangle_diffused_congestion[t];
                for (int c = 0; c < 3; c++)
                {
                    int v = nav_mesh.delaunator.triangles[e0 + c];
                    if (v >= 0 && v < points_count && v < vertex_sums_count)
                    {
                        if (vertex_congestion_count[v] == 0)
                        {
                            touched_vertices.push_back(v);
                        }
                        vertex_congestion_sum[v] += t_cong;
                        vertex_congestion_count[v]++;
                    }
                }
            }
        }

        for (int k = 0; k < new_diffused_count; k++)
        {
            int t = diffused_touched_triangles[k];
            int e0 = 3 * t;
            if (e0 + 2 < delaunator_triangles_count)
            {
                float v_sum = 0.0f;
                int v_valid = 0;
                for (int c = 0; c < 3; c++)
                {
                    int v = nav_mesh.delaunator.triangles[e0 + c];
                    if (v >= 0 && v < points_count && v < vertex_sums_count && vertex_congestion_count[v] > 0)
                    {
                        v_sum += vertex_congestion_sum[v] / (float)vertex_congestion_count[v];
                        v_valid++;
                    }
                }
                if (v_valid > 0)
                {
                    float v_avg = v_sum / (float)v_valid;
                    float blended_v = 0.55f * triangle_diffused_congestion[t] + 0.45f * v_avg;
                    triangle_diffused_congestion[t] = MathUtils::min(max_congestion_multiplier, blended_v);
                }
            }
        }

        int touched_vertices_count = touched_vertices.size();
        for (int k = 0; k < touched_vertices_count; k++)
        {
            int v = touched_vertices[k];
            if (v >= 0 && v < vertex_sums_count)
            {
                vertex_congestion_sum[v] = 0.0f;
                vertex_congestion_count[v] = 0;
            }
        }
        touched_vertices.clear();

        for (int k = 0; k < new_diffused_count; k++)
        {
            int t = diffused_touched_triangles[k];
            float prev_s = GetDecayedTriangleCongestion(t);
            float blended = prev_s * 0.60f + triangle_diffused_congestion[t] * 0.40f;
            triangle_smoothed_congestion[t] = MathUtils::min(max_congestion_multiplier, blended);
            triangle_smoothed_congestion_step[t] = current_step;
        }

        int macro_touched_count = touched_macro_regions.size();
        for (int k = 0; k < macro_touched_count; k++)
        {
            int r = touched_macro_regions[k];
            float raw_reg_density = macro_region_occupancy[r] / MathUtils::max(macro_region_area[r], 1.0f);
            float raw_macro_cong = MathUtils::min(
                max_congestion_multiplier,
                raw_reg_density * congestion_weight * 2.0f);
            macro_region_congestion[r] = raw_macro_cong;

            float prev_ms = GetDecayedMacroCongestion(r);
            float blended_m = prev_ms * 0.60f + raw_macro_cong * 0.40f;
            macro_region_smoothed_congestion[r] = MathUtils::min(max_congestion_multiplier, blended_m);
            macro_region_smoothed_step[r] = current_step;
        }
    }

    void NavMeshFlowFieldManager::PrepareFlowFields(
        vector<Agent> &agents,
        vector<Float2> &agent_positions,
        NavMesh &nav_mesh)
    {
        int triangles_count = nav_mesh.trianglesWalkability.size();
        bool nav_mesh_changed =
            (!has_synced_nav_mesh) ||
            nav_mesh.flow_field_needs_sync ||
            ((int)triangle_to_field_slot.size() != triangles_count);

        SyncWithNavMesh(nav_mesh);

        int halfedges_count = nav_mesh.delaunator.halfedges.size();
        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int regions_count = nav_mesh.triangle_walkable_region_ids.size();
        int agents_count = agents.size();

        if (triangles_count == 0 || agents_count == 0)
        {
            goal_slot_by_agent.resize(agents_count);
            for (int i = 0; i < agents_count; i++)
            {
                goal_slot_by_agent[i] = -1;
            }
            return;
        }

        current_step++;
        if (current_step >= 1000000000)
        {
            RebaseStepCounters();
        }

        if (!nav_mesh_changed &&
            last_prepared_agents_count > 0 &&
            agents_count > last_prepared_agents_count)
        {
            int prev_size = agent_cached_goal_valid.size();
            goal_slot_by_agent.resize(agents_count);
            agent_goal_triangle.resize(agents_count);
            agent_own_goal_triangle.resize(agents_count);
            agent_resolved_goal.resize(agents_count);
            agent_goal_clamped.resize(agents_count);
            agent_cached_dest_x.resize(agents_count);
            agent_cached_dest_y.resize(agents_count);
            agent_cached_goal_valid.resize(agents_count);
            agent_cached_goal_triangle.resize(agents_count);
            agent_cached_resolved_goal.resize(agents_count);
            agent_cached_goal_clamped.resize(agents_count);
            agent_was_flow_field.resize(agents_count);
            agent_next_in_goal_group.resize(agents_count);
            agent_next_in_dest_cell.resize(agents_count);
            agent_meso_cache_tri.resize(agents_count);
            agent_meso_cache_slot.resize(agents_count);
            agent_meso_cache_rebuilt_step.resize(agents_count);
            agent_meso_cache_valid.resize(agents_count);
            agent_meso_cache_countdown.resize(agents_count);
            agent_meso_cache_target.resize(agents_count);
            agent_stuck_anchor_pos.resize(agents_count);
            agent_stuck_steps.resize(agents_count);
            agent_astar_fallback_until_step.resize(agents_count);

            for (int k = prev_size; k < agents_count; k++)
            {
                goal_slot_by_agent[k] = -1;
                agent_goal_triangle[k] = -1;
                agent_own_goal_triangle[k] = -1;
                agent_resolved_goal[k] = Float2(0.0f, 0.0f);
                agent_goal_clamped[k] = 0;
                agent_cached_dest_x[k] = 0.0f;
                agent_cached_dest_y[k] = 0.0f;
                agent_cached_goal_valid[k] = 0;
                agent_cached_goal_triangle[k] = -1;
                agent_cached_resolved_goal[k] = Float2(0.0f, 0.0f);
                agent_cached_goal_clamped[k] = 0;
                agent_was_flow_field[k] = 0;
                agent_next_in_goal_group[k] = -1;
                agent_next_in_dest_cell[k] = -1;
                agent_meso_cache_tri[k] = -1;
                agent_meso_cache_slot[k] = -1;
                agent_meso_cache_rebuilt_step[k] = -1;
                agent_meso_cache_valid[k] = 0;
                agent_meso_cache_countdown[k] = 0;
                agent_meso_cache_target[k] = Float2(0.0f, 0.0f);
                agent_stuck_anchor_pos[k] = Float2(0.0f, 0.0f);
                agent_stuck_steps[k] = 0;
                agent_astar_fallback_until_step[k] = 0;
            }
            last_prepared_agents_count = agents_count;
        }

        bool need_full_discovery =
            nav_mesh_changed ||
            (agents_count != last_prepared_agents_count) ||
            ((current_step - last_macro_discovery_step) >= macro_discovery_interval);

        if (!need_full_discovery)
        {
            fast_attach_agents.clear();
            fast_attach_slots.clear();
            fast_detach_agents.clear();
            fast_detach_needs_repath.clear();

            bool has_active_flow_fields = false;
            for (int s = 0; s < max_flow_fields; s++)
            {
                if (flow_fields[s].goal_triangle != -1 &&
                    flow_fields[s].is_built_for_current_nav_mesh)
                {
                    has_active_flow_fields = true;
                    break;
                }
            }

            int unmatched_new_orders = 0;
            int cooldown_size = agent_astar_fallback_until_step.size();
            for (int i = 0; i < agents_count; i++)
            {
                int slot = goal_slot_by_agent[i];
                bool in_astar_cooldown = (i < cooldown_size && current_step < agent_astar_fallback_until_step[i]);
                if (agents[i].speed <= 0.0f ||
                    (!agents[i].followingPath && !agents[i].destinationUpdateNeeded && !agents[i].searchPathLater))
                {
                    if (slot != -1)
                    {
                        fast_detach_agents.push_back(i);
                        fast_detach_needs_repath.push_back(0);
                    }
                }
                else if (in_astar_cooldown)
                {
                    if (slot != -1)
                    {
                        fast_detach_agents.push_back(i);
                        fast_detach_needs_repath.push_back(agents[i].followingPath ? 1 : 0);
                    }
                }
                else if (slot == -1 && !agents[i].destinationUpdateNeeded)
                {
                }
                else
                {
                    bool dest_changed =
                        agents[i].destinationUpdateNeeded ||
                        (slot != -1 &&
                         (agent_cached_dest_x[i] != agents[i].destination.x ||
                          agent_cached_dest_y[i] != agents[i].destination.y));

                    if (!dest_changed)
                    {
                        if (slot != -1)
                        {
                            int cur_tri = agents[i].current_triangle;
                            bool covered =
                                cur_tri >= 0 &&
                                cur_tri < triangles_count &&
                                flow_fields[slot].IsTriangleCovered(cur_tri);
                            if (!covered)
                            {
                                int found_tri = -1;
                                if (cur_tri >= 0 && cur_tri < triangles_count)
                                {
                                    int edge_base = 3 * cur_tri;
                                    if (edge_base + 2 < halfedges_count && edge_base + 2 < delaunator_triangles_count)
                                    {
                                        for (int e = 0; e < 3; e++)
                                        {
                                            int opp = nav_mesh.delaunator.halfedges[edge_base + e];
                                            if (opp >= 0)
                                            {
                                                int adj_tri = Delaunator::TriangleOfEdge(opp);
                                                if (adj_tri >= 0 &&
                                                    adj_tri < triangles_count &&
                                                    nav_mesh.trianglesWalkability[adj_tri] == -1 &&
                                                    nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], adj_tri))
                                                {
                                                    found_tri = adj_tri;
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                }
                                if (found_tri == -1)
                                {
                                    found_tri = nav_mesh.FindWalkableTriangleForPoint(agent_positions[i]);
                                }
                                agents[i].current_triangle = found_tri;
                                cur_tri = found_tri;
                                covered =
                                    cur_tri >= 0 &&
                                    cur_tri < triangles_count &&
                                    flow_fields[slot].IsTriangleCovered(cur_tri);
                                if (!covered)
                                {
                                    fast_detach_agents.push_back(i);
                                    fast_detach_needs_repath.push_back(1);
                                }
                            }
                        }
                    }
                    else
                    {
                        if (!has_active_flow_fields)
                        {
                            if (slot != -1)
                            {
                                fast_detach_agents.push_back(i);
                                fast_detach_needs_repath.push_back(agents[i].followingPath ? 1 : 0);
                            }
                            unmatched_new_orders++;
                            if (unmatched_new_orders >= flow_field_min_group_size * 2)
                            {
                                need_full_discovery = true;
                                break;
                            }
                        }
                        else
                        {
                            int cur_tri = agents[i].current_triangle;
                            bool cur_tri_valid =
                                cur_tri >= 0 &&
                                cur_tri < triangles_count &&
                                nav_mesh.trianglesWalkability[cur_tri] == -1 &&
                                nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], cur_tri);
                            if (!cur_tri_valid)
                            {
                                int found_tri = -1;
                                if (cur_tri >= 0 && cur_tri < triangles_count)
                                {
                                    int edge_base = 3 * cur_tri;
                                    if (edge_base + 2 < halfedges_count && edge_base + 2 < delaunator_triangles_count)
                                    {
                                        for (int e = 0; e < 3; e++)
                                        {
                                            int opp = nav_mesh.delaunator.halfedges[edge_base + e];
                                            if (opp >= 0)
                                            {
                                                int adj_tri = Delaunator::TriangleOfEdge(opp);
                                                if (adj_tri >= 0 &&
                                                    adj_tri < triangles_count &&
                                                    nav_mesh.trianglesWalkability[adj_tri] == -1 &&
                                                    nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], adj_tri))
                                                {
                                                    found_tri = adj_tri;
                                                    break;
                                                }
                                            }
                                        }
                                    }
                                }
                                if (found_tri == -1)
                                {
                                    found_tri = nav_mesh.FindWalkableTriangleForPoint(agent_positions[i]);
                                }
                                agents[i].current_triangle = found_tri;
                                cur_tri = found_tri;
                            }

                            Float2 raw_dest = agents[i].destination;
                            Float2 goal_pos = raw_dest;
                            bool goal_clamped = false;
                            int goal_tri = -1;
                            if (agent_cached_goal_valid[i] != 0 &&
                                agent_cached_dest_x[i] == raw_dest.x &&
                                agent_cached_dest_y[i] == raw_dest.y)
                            {
                                goal_tri = agent_cached_goal_triangle[i];
                                goal_pos = agent_cached_resolved_goal[i];
                                goal_clamped = agent_cached_goal_clamped[i] != 0;
                            }
                            else
                            {
                                goal_tri = nav_mesh.FindWalkableTriangleForPoint(goal_pos);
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
                                agent_cached_dest_x[i] = raw_dest.x;
                                agent_cached_dest_y[i] = raw_dest.y;
                                agent_cached_goal_valid[i] = 1;
                                agent_cached_goal_triangle[i] = goal_tri;
                                agent_cached_resolved_goal[i] = goal_pos;
                                agent_cached_goal_clamped[i] = goal_clamped ? 1 : 0;
                            }

                            int matched_slot = -1;
                            if (goal_tri >= 0 && goal_tri < triangles_count && cur_tri >= 0 && cur_tri < triangles_count)
                            {
                                int cand_slot = triangle_to_field_slot[goal_tri];
                                if (cand_slot >= 0 &&
                                    cand_slot < max_flow_fields &&
                                    flow_fields[cand_slot].goal_triangle == goal_tri &&
                                    flow_fields[cand_slot].is_built_for_current_nav_mesh &&
                                    flow_fields[cand_slot].IsTriangleCovered(cur_tri))
                                {
                                    matched_slot = cand_slot;
                                }
                                else
                                {
                                    int g_edge_base = 3 * goal_tri;
                                    if (g_edge_base + 2 < halfedges_count)
                                    {
                                        for (int e = 0; e < 3; e++)
                                        {
                                            int opp = nav_mesh.delaunator.halfedges[g_edge_base + e];
                                            if (opp >= 0)
                                            {
                                                int adj_gt = Delaunator::TriangleOfEdge(opp);
                                                if (adj_gt >= 0 && adj_gt < triangles_count)
                                                {
                                                    int adj_slot = triangle_to_field_slot[adj_gt];
                                                    if (adj_slot >= 0 &&
                                                        adj_slot < max_flow_fields &&
                                                        flow_fields[adj_slot].goal_triangle == adj_gt &&
                                                        flow_fields[adj_slot].is_built_for_current_nav_mesh &&
                                                        flow_fields[adj_slot].IsTriangleCovered(cur_tri))
                                                    {
                                                        matched_slot = adj_slot;
                                                        break;
                                                    }
                                                }
                                            }
                                        }
                                    }
                                }
                            }

                            if (matched_slot != -1)
                            {
                                fast_attach_agents.push_back(i);
                                fast_attach_slots.push_back(matched_slot);
                            }
                            else
                            {
                                if (slot != -1)
                                {
                                    fast_detach_agents.push_back(i);
                                    fast_detach_needs_repath.push_back(agents[i].followingPath ? 1 : 0);
                                }
                                unmatched_new_orders++;
                                if (unmatched_new_orders >= flow_field_min_group_size * 2)
                                {
                                    need_full_discovery = true;
                                    break;
                                }
                            }
                        }
                    }
                }
            }

            if (!need_full_discovery)
            {
                int detach_count = fast_detach_agents.size();
                for (int k = 0; k < detach_count; k++)
                {
                    int idx = fast_detach_agents[k];
                    goal_slot_by_agent[idx] = -1;
                    agent_was_flow_field[idx] = 0;
                    if (fast_detach_needs_repath[k] != 0)
                    {
                        agents[idx].destinationUpdateNeeded = true;
                    }
                    int wp_count = agents[idx].waypoints.size();
                    if (agents[idx].followingPath &&
                        (wp_count == 0 || agents[idx].currentWaypointIndex < 0 || agents[idx].currentWaypointIndex >= wp_count))
                    {
                        agents[idx].followingPath = false;
                    }
                }

                int attach_count = fast_attach_agents.size();
                for (int k = 0; k < attach_count; k++)
                {
                    int idx = fast_attach_agents[k];
                    int matched_slot = fast_attach_slots[k];
                    int prev_slot = goal_slot_by_agent[idx];
                    goal_slot_by_agent[idx] = matched_slot;
                    agent_own_goal_triangle[idx] = agent_cached_goal_triangle[idx];
                    agent_goal_triangle[idx] = flow_fields[matched_slot].goal_triangle;
                    agent_resolved_goal[idx] = agent_cached_resolved_goal[idx];
                    agent_goal_clamped[idx] = agent_cached_goal_clamped[idx];
                    agents[idx].followingPath = true;
                    agents[idx].destinationUpdateNeeded = false;
                    agents[idx].searchPathLater = false;
                    agents[idx].pathMovementFailuresCount = 0;
                    agent_was_flow_field[idx] = 1;
                    if (prev_slot == -1)
                    {
                        agent_stuck_anchor_pos[idx] = agent_positions[idx];
                        agent_stuck_steps[idx] = 0;
                    }
                    flow_fields[matched_slot].last_used_step = current_step;
                }
                return;
            }
        }

        bool agent_indices_shifted = (last_prepared_agents_count >= 0 && agents_count < last_prepared_agents_count);
        last_macro_discovery_step = current_step;
        last_prepared_agents_count = agents_count;

        int prev_agents_count = agent_cached_goal_valid.size();

        goal_slot_by_agent.resize(agents_count);
        agent_goal_triangle.resize(agents_count);
        agent_own_goal_triangle.resize(agents_count);
        agent_resolved_goal.resize(agents_count);
        agent_goal_clamped.resize(agents_count);
        agent_cached_dest_x.resize(agents_count);
        agent_cached_dest_y.resize(agents_count);
        agent_cached_goal_valid.resize(agents_count);
        agent_cached_goal_triangle.resize(agents_count);
        agent_cached_resolved_goal.resize(agents_count);
        agent_cached_goal_clamped.resize(agents_count);
        agent_was_flow_field.resize(agents_count);
        agent_next_in_goal_group.resize(agents_count);
        agent_next_in_dest_cell.resize(agents_count);
        agent_meso_cache_tri.resize(agents_count);
        agent_meso_cache_slot.resize(agents_count);
        agent_meso_cache_rebuilt_step.resize(agents_count);
        agent_meso_cache_valid.resize(agents_count);
        agent_meso_cache_countdown.resize(agents_count);
        agent_meso_cache_target.resize(agents_count);
        agent_stuck_anchor_pos.resize(agents_count);
        agent_stuck_steps.resize(agents_count);
        agent_astar_fallback_until_step.resize(agents_count);

        for (int k = prev_agents_count; k < agents_count; k++)
        {
            goal_slot_by_agent[k] = -1;
            agent_cached_dest_x[k] = 0.0f;
            agent_cached_dest_y[k] = 0.0f;
            agent_cached_goal_valid[k] = 0;
            agent_cached_goal_triangle[k] = -1;
            agent_cached_resolved_goal[k] = Float2(0.0f, 0.0f);
            agent_cached_goal_clamped[k] = 0;
            agent_was_flow_field[k] = 0;
            agent_next_in_dest_cell[k] = -1;
            agent_meso_cache_tri[k] = -1;
            agent_meso_cache_slot[k] = -1;
            agent_meso_cache_rebuilt_step[k] = -1;
            agent_meso_cache_valid[k] = 0;
            agent_meso_cache_countdown[k] = 0;
            agent_meso_cache_target[k] = Float2(0.0f, 0.0f);
            agent_stuck_anchor_pos[k] = Float2(0.0f, 0.0f);
            agent_stuck_steps[k] = 0;
            agent_astar_fallback_until_step[k] = 0;
        }

        if (nav_mesh_changed || agent_indices_shifted)
        {
            for (int k = 0; k < agents_count; k++)
            {
                goal_slot_by_agent[k] = -1;
                if (agent_indices_shifted)
                {
                    agent_stuck_steps[k] = 0;
                    agent_astar_fallback_until_step[k] = 0;
                }
            }
        }

        int prev_dest_touched = dest_cell_touched_buckets.size();
        for (int k = 0; k < prev_dest_touched; k++)
        {
            int b = dest_cell_touched_buckets[k];
            if (b >= 0 && b < dest_cell_bucket_count)
            {
                dest_cell_bucket_heads[b] = -1;
            }
        }
        dest_cell_touched_buckets.clear();
        dest_cell_x.clear();
        dest_cell_y.clear();
        dest_cell_count.clear();
        dest_cell_first_agent.clear();
        dest_cell_next_entry.clear();

        int prev_raw_goal_count = raw_goal_triangle_touched.size();
        for (int k = 0; k < prev_raw_goal_count; k++)
        {
            int rgt = raw_goal_triangle_touched[k];
            if (rgt >= 0 && rgt < triangles_count)
            {
                raw_goal_triangle_representative[rgt] = -1;
                raw_goal_triangle_cluster_anchor[rgt] = -1;
            }
        }
        raw_goal_triangle_touched.clear();

        int prev_goal_touched_count = goal_triangle_touched.size();
        for (int k = 0; k < prev_goal_touched_count; k++)
        {
            int gt = goal_triangle_touched[k];
            if (gt >= 0 && gt < triangles_count)
            {
                goal_triangle_agent_counts[gt] = 0;
                goal_triangle_representative_agent[gt] = -1;
                goal_triangle_first_agent[gt] = -1;
            }
        }
        goal_triangle_touched.clear();

        for (int s = 0; s < max_flow_fields; s++)
        {
            flow_fields[s].active_agents_count = 0;
        }

        float inv_dest_cell = 1.0f / MathUtils::max(goal_cluster_cell_size, 1.0f);
        int dest_bucket_mask = dest_cell_bucket_count - 1;
        int max_dest_cell_iters = agents_count + 1;

        for (int i = 0; i < agents_count; i++)
        {
            agent_goal_triangle[i] = -1;
            agent_own_goal_triangle[i] = -1;
            agent_goal_clamped[i] = 0;
            agent_next_in_goal_group[i] = -1;
            agent_next_in_dest_cell[i] = -1;

            if (agents[i].speed > 0.0f &&
                current_step >= agent_astar_fallback_until_step[i] &&
                (agents[i].followingPath || agents[i].destinationUpdateNeeded || agents[i].searchPathLater))
            {
                Float2 raw_dest = agents[i].destination;
                int matched_anchor_gt = -1;
                int matched_own_gt = -1;

                if (agent_cached_goal_valid[i] != 0 &&
                    agent_cached_dest_x[i] == raw_dest.x &&
                    agent_cached_dest_y[i] == raw_dest.y)
                {
                    int cached_gt = agent_cached_goal_triangle[i];
                    int prev_slot = goal_slot_by_agent[i];
                    if (prev_slot >= 0 &&
                        prev_slot < max_flow_fields &&
                        flow_fields[prev_slot].is_built_for_current_nav_mesh)
                    {
                        int prev_gt = flow_fields[prev_slot].goal_triangle;
                        if (prev_gt >= 0 &&
                            prev_gt < triangles_count &&
                            triangle_to_field_slot[prev_gt] == prev_slot)
                        {
                            matched_anchor_gt = prev_gt;
                            matched_own_gt = (cached_gt >= 0 && cached_gt < triangles_count) ? cached_gt : prev_gt;
                        }
                    }

                    if (matched_anchor_gt == -1 && cached_gt >= 0 && cached_gt < triangles_count)
                    {
                        int direct_slot = triangle_to_field_slot[cached_gt];
                        if (direct_slot >= 0 &&
                            direct_slot < max_flow_fields &&
                            flow_fields[direct_slot].goal_triangle == cached_gt &&
                            flow_fields[direct_slot].is_built_for_current_nav_mesh)
                        {
                            matched_anchor_gt = cached_gt;
                            matched_own_gt = cached_gt;
                        }
                    }
                }

                if (matched_anchor_gt != -1)
                {
                    int cur_tri = agents[i].current_triangle;
                    bool cur_tri_valid =
                        cur_tri >= 0 &&
                        cur_tri < triangles_count &&
                        nav_mesh.trianglesWalkability[cur_tri] == -1;
                    if (cur_tri_valid && (agents[i].destinationUpdateNeeded || agents[i].wall_contact_steps > 0))
                    {
                        cur_tri_valid = nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], cur_tri);
                    }

                    if (!cur_tri_valid)
                    {
                        int found_tri = -1;
                        if (cur_tri >= 0 && cur_tri < triangles_count)
                        {
                            int edge_base = 3 * cur_tri;
                            if (edge_base + 2 < halfedges_count && edge_base + 2 < delaunator_triangles_count)
                            {
                                for (int k = 0; k < 3; k++)
                                {
                                    int opp = nav_mesh.delaunator.halfedges[edge_base + k];
                                    if (opp >= 0)
                                    {
                                        int adj_tri = Delaunator::TriangleOfEdge(opp);
                                        if (adj_tri >= 0 &&
                                            adj_tri < triangles_count &&
                                            nav_mesh.trianglesWalkability[adj_tri] == -1 &&
                                            nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], adj_tri))
                                        {
                                            found_tri = adj_tri;
                                            break;
                                        }
                                    }
                                }
                            }
                        }

                        if (found_tri == -1)
                        {
                            found_tri = nav_mesh.FindWalkableTriangleForPoint(agent_positions[i]);
                        }
                        cur_tri = found_tri;
                        agents[i].current_triangle = cur_tri;
                    }

                    agent_own_goal_triangle[i] = matched_own_gt;
                    agent_goal_triangle[i] = matched_anchor_gt;
                    agent_resolved_goal[i] = agent_cached_resolved_goal[i];
                    agent_goal_clamped[i] = agent_cached_goal_clamped[i];

                    if (goal_triangle_agent_counts[matched_anchor_gt] == 0)
                    {
                        goal_triangle_touched.push_back(matched_anchor_gt);
                        goal_triangle_representative_agent[matched_anchor_gt] = i;
                    }
                    goal_triangle_agent_counts[matched_anchor_gt]++;
                    agent_next_in_goal_group[i] = goal_triangle_first_agent[matched_anchor_gt];
                    goal_triangle_first_agent[matched_anchor_gt] = i;
                }
                else
                {
                    int cx = MathUtils::floor(raw_dest.x * inv_dest_cell);
                    int cy = MathUtils::floor(raw_dest.y * inv_dest_cell);
                    int hash_val = (cx * 73856093) ^ (cy * 19349663);
                    int bucket = hash_val & dest_bucket_mask;

                    int found_cell = -1;
                    int entry_idx = dest_cell_bucket_heads[bucket];
                    int cell_iters = 0;
                    while (entry_idx != -1)
                    {
                        if (cell_iters >= max_dest_cell_iters)
                        {
                            Debug::log("NavMeshFlowFieldManager::PrepareFlowFields exceeded max dest cell chain iterations.");
                            break;
                        }
                        cell_iters++;

                        if (dest_cell_x[entry_idx] == cx && dest_cell_y[entry_idx] == cy)
                        {
                            found_cell = entry_idx;
                            break;
                        }
                        entry_idx = dest_cell_next_entry[entry_idx];
                    }

                    if (found_cell == -1)
                    {
                        if (dest_cell_bucket_heads[bucket] == -1)
                        {
                            dest_cell_touched_buckets.push_back(bucket);
                        }
                        found_cell = dest_cell_x.size();
                        dest_cell_x.push_back(cx);
                        dest_cell_y.push_back(cy);
                        dest_cell_count.push_back(0);
                        dest_cell_first_agent.push_back(-1);
                        dest_cell_next_entry.push_back(dest_cell_bucket_heads[bucket]);
                        dest_cell_bucket_heads[bucket] = found_cell;
                    }

                    dest_cell_count[found_cell]++;
                    agent_next_in_dest_cell[i] = dest_cell_first_agent[found_cell];
                    dest_cell_first_agent[found_cell] = i;
                }
            }
        }

        int dest_cells_count = dest_cell_x.size();
        int max_cell_walk_iters = agents_count + 1;
        for (int c = 0; c < dest_cells_count; c++)
        {
            if (dest_cell_count[c] >= flow_field_min_group_size)
            {
                int i = dest_cell_first_agent[c];
                int walk_iters = 0;
                while (i != -1)
                {
                    if (walk_iters >= max_cell_walk_iters)
                    {
                        Debug::log("NavMeshFlowFieldManager::PrepareFlowFields exceeded max dest cell agent iterations.");
                        break;
                    }
                    walk_iters++;

                    int cur_tri = agents[i].current_triangle;
                    bool cur_tri_valid =
                        cur_tri >= 0 &&
                        cur_tri < triangles_count &&
                        nav_mesh.trianglesWalkability[cur_tri] == -1;
                    if (cur_tri_valid && (agents[i].destinationUpdateNeeded || agents[i].wall_contact_steps > 0))
                    {
                        cur_tri_valid = nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], cur_tri);
                    }

                    if (!cur_tri_valid)
                    {
                        int found_tri = -1;
                        if (cur_tri >= 0 && cur_tri < triangles_count)
                        {
                            int edge_base = 3 * cur_tri;
                            if (edge_base + 2 < halfedges_count && edge_base + 2 < delaunator_triangles_count)
                            {
                                for (int k = 0; k < 3; k++)
                                {
                                    int opp = nav_mesh.delaunator.halfedges[edge_base + k];
                                    if (opp >= 0)
                                    {
                                        int adj_tri = Delaunator::TriangleOfEdge(opp);
                                        if (adj_tri >= 0 &&
                                            adj_tri < triangles_count &&
                                            nav_mesh.trianglesWalkability[adj_tri] == -1 &&
                                            nav_mesh.IsPointStrictlyInsideTriangle(agent_positions[i], adj_tri))
                                        {
                                            found_tri = adj_tri;
                                            break;
                                        }
                                    }
                                }
                            }
                        }

                        if (found_tri == -1)
                        {
                            found_tri = nav_mesh.FindWalkableTriangleForPoint(agent_positions[i]);
                        }
                        cur_tri = found_tri;
                        agents[i].current_triangle = cur_tri;
                    }

                    Float2 raw_dest = agents[i].destination;
                    Float2 goal_pos = raw_dest;
                    bool goal_clamped = false;
                    int goal_tri = -1;

                    if (agent_cached_goal_valid[i] != 0 &&
                        agent_cached_dest_x[i] == raw_dest.x &&
                        agent_cached_dest_y[i] == raw_dest.y)
                    {
                        goal_tri = agent_cached_goal_triangle[i];
                        goal_pos = agent_cached_resolved_goal[i];
                        goal_clamped = agent_cached_goal_clamped[i] != 0;
                    }
                    else
                    {
                        goal_tri = nav_mesh.FindWalkableTriangleForPoint(goal_pos);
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

                        agent_cached_dest_x[i] = raw_dest.x;
                        agent_cached_dest_y[i] = raw_dest.y;
                        agent_cached_goal_valid[i] = 1;
                        agent_cached_goal_triangle[i] = goal_tri;
                        agent_cached_resolved_goal[i] = goal_pos;
                        agent_cached_goal_clamped[i] = goal_clamped ? 1 : 0;
                    }

                    agent_own_goal_triangle[i] = goal_tri;
                    agent_resolved_goal[i] = goal_pos;
                    agent_goal_clamped[i] = goal_clamped ? 1 : 0;

                    if (goal_tri >= 0 && goal_tri < triangles_count)
                    {
                        if (raw_goal_triangle_representative[goal_tri] == -1)
                        {
                            raw_goal_triangle_touched.push_back(goal_tri);
                            raw_goal_triangle_representative[goal_tri] = i;
                        }
                    }

                    i = agent_next_in_dest_cell[i];
                }
            }
        }

        int prev_cluster_touched = goal_cluster_touched_buckets.size();
        for (int k = 0; k < prev_cluster_touched; k++)
        {
            int b = goal_cluster_touched_buckets[k];
            if (b >= 0 && b < goal_cluster_bucket_count)
            {
                goal_cluster_bucket_heads[b] = -1;
            }
        }
        goal_cluster_touched_buckets.clear();
        goal_cluster_entry_cell_x.clear();
        goal_cluster_entry_cell_y.clear();
        goal_cluster_entry_region.clear();
        goal_cluster_entry_anchor_tri.clear();
        goal_cluster_entry_anchor_pos.clear();
        goal_cluster_entry_next.clear();

        int raw_goals_count = raw_goal_triangle_touched.size();
        int bucket_mask = goal_cluster_bucket_count - 1;
        int max_cluster_iters = raw_goals_count + 1;
        float inv_cluster_cell = 1.0f / MathUtils::max(goal_cluster_cell_size, 1.0f);

        for (int k = 0; k < raw_goals_count; k++)
        {
            int raw_gt = raw_goal_triangle_touched[k];
            int rep = raw_goal_triangle_representative[raw_gt];
            Float2 pos = agent_resolved_goal[rep];
            int region_id = (raw_gt >= 0 && raw_gt < regions_count) ? nav_mesh.triangle_walkable_region_ids[raw_gt] : 0;
            int cx = MathUtils::floor(pos.x * inv_cluster_cell);
            int cy = MathUtils::floor(pos.y * inv_cluster_cell);
            int hash_val = (cx * 73856093) ^ (cy * 19349663) ^ (region_id * 83492791);
            int bucket = hash_val & bucket_mask;

            int matched_anchor = -1;
            int entry_idx = goal_cluster_bucket_heads[bucket];
            int cluster_iters = 0;
            while (entry_idx != -1)
            {
                if (cluster_iters >= max_cluster_iters)
                {
                    Debug::log("NavMeshFlowFieldManager::PrepareFlowFields exceeded max cluster chain iterations.");
                    break;
                }
                cluster_iters++;

                if (goal_cluster_entry_cell_x[entry_idx] == cx &&
                    goal_cluster_entry_cell_y[entry_idx] == cy &&
                    goal_cluster_entry_region[entry_idx] == region_id)
                {
                    int anchor_tri = goal_cluster_entry_anchor_tri[entry_idx];
                    Float2 anchor_pos = goal_cluster_entry_anchor_pos[entry_idx];
                    bool is_safe = (raw_gt == anchor_tri);
                    if (!is_safe)
                    {
                        int edge_base = 3 * raw_gt;
                        if (edge_base + 2 < halfedges_count)
                        {
                            for (int e = 0; e < 3; e++)
                            {
                                int opp = nav_mesh.delaunator.halfedges[edge_base + e];
                                if (opp >= 0 && Delaunator::TriangleOfEdge(opp) == anchor_tri)
                                {
                                    is_safe = true;
                                    break;
                                }
                            }
                        }
                    }
                    if (is_safe)
                    {
                        matched_anchor = anchor_tri;
                        break;
                    }
                }
                entry_idx = goal_cluster_entry_next[entry_idx];
            }

            if (matched_anchor != -1)
            {
                raw_goal_triangle_cluster_anchor[raw_gt] = matched_anchor;
            }
            else
            {
                if (goal_cluster_bucket_heads[bucket] == -1)
                {
                    goal_cluster_touched_buckets.push_back(bucket);
                }
                int new_idx = goal_cluster_entry_anchor_tri.size();
                goal_cluster_entry_cell_x.push_back(cx);
                goal_cluster_entry_cell_y.push_back(cy);
                goal_cluster_entry_region.push_back(region_id);
                goal_cluster_entry_anchor_tri.push_back(raw_gt);
                goal_cluster_entry_anchor_pos.push_back(pos);
                goal_cluster_entry_next.push_back(goal_cluster_bucket_heads[bucket]);
                goal_cluster_bucket_heads[bucket] = new_idx;
                raw_goal_triangle_cluster_anchor[raw_gt] = raw_gt;
            }
        }

        for (int c = 0; c < dest_cells_count; c++)
        {
            if (dest_cell_count[c] >= flow_field_min_group_size)
            {
                int i = dest_cell_first_agent[c];
                int walk_iters = 0;
                while (i != -1)
                {
                    if (walk_iters >= max_cell_walk_iters)
                    {
                        Debug::log("NavMeshFlowFieldManager::PrepareFlowFields exceeded max goal group cell iterations.");
                        break;
                    }
                    walk_iters++;

                    int own_gt = agent_own_goal_triangle[i];
                    if (own_gt >= 0 && own_gt < triangles_count)
                    {
                        int anchor_gt = raw_goal_triangle_cluster_anchor[own_gt];
                        if (anchor_gt < 0 || anchor_gt >= triangles_count)
                        {
                            anchor_gt = own_gt;
                        }
                        agent_goal_triangle[i] = anchor_gt;

                        if (goal_triangle_agent_counts[anchor_gt] == 0)
                        {
                            goal_triangle_touched.push_back(anchor_gt);
                            goal_triangle_representative_agent[anchor_gt] = raw_goal_triangle_representative[anchor_gt];
                            if (goal_triangle_representative_agent[anchor_gt] == -1)
                            {
                                goal_triangle_representative_agent[anchor_gt] = i;
                            }
                        }
                        goal_triangle_agent_counts[anchor_gt]++;
                        agent_next_in_goal_group[i] = goal_triangle_first_agent[anchor_gt];
                        goal_triangle_first_agent[anchor_gt] = i;
                    }

                    i = agent_next_in_dest_cell[i];
                }
            }
        }

        bool congestion_ready = false;
        int goal_touched_count = goal_triangle_touched.size();
        int new_builds = 0;
        int new_build_limit = max_new_builds_per_step;
        if (nav_mesh_changed)
        {
            new_build_limit = (triangles_count <= 1024)
                ? MathUtils::max(max_new_builds_per_step, 4)
                : MathUtils::max(max_new_builds_per_step, 2);
        }
        int refresh_builds = 0;
        int max_group_iters = agents_count + 1;
        for (int k = 0; k < goal_touched_count; k++)
        {
            int gt = goal_triangle_touched[k];
            int group_count = goal_triangle_agent_counts[gt];
            int slot = triangle_to_field_slot[gt];
            bool has_valid_slot =
                slot >= 0 &&
                slot < max_flow_fields &&
                flow_fields[slot].goal_triangle == gt &&
                flow_fields[slot].is_built_for_current_nav_mesh;

            if (has_valid_slot)
            {
                flow_fields[slot].active_agents_count = group_count;
                if (group_count > 0)
                {
                    flow_fields[slot].last_used_step = current_step;
                }

                if (group_count >= flow_field_keep_group_size)
                {
                    bool rebuilt_for_coverage = false;
                    if (!flow_fields[slot].is_complete &&
                        (current_step - flow_fields[slot].last_rebuilt_step) >= 18 &&
                        new_builds < new_build_limit)
                    {
                        int uncovered_agents = 0;
                        int goal_walkable_region =
                            (gt >= 0 && gt < regions_count)
                                ? nav_mesh.triangle_walkable_region_ids[gt]
                                : -1;
                        int list_iters = 0;
                        int group_agent = goal_triangle_first_agent[gt];
                        while (group_agent != -1)
                        {
                            if (list_iters >= max_group_iters)
                            {
                                Debug::log("NavMeshFlowFieldManager::PrepareFlowFields exceeded max group list iterations.");
                                break;
                            }
                            list_iters++;

                            int src_tri = agents[group_agent].current_triangle;
                            bool same_walkable_region =
                                (goal_walkable_region < 0) ||
                                (src_tri >= 0 && src_tri < regions_count && nav_mesh.triangle_walkable_region_ids[src_tri] == goal_walkable_region);
                            if (src_tri >= 0 &&
                                src_tri < triangles_count &&
                                nav_mesh.trianglesWalkability[src_tri] == -1 &&
                                same_walkable_region &&
                                !flow_fields[slot].IsTriangleCovered(src_tri))
                            {
                                uncovered_agents++;
                                if (uncovered_agents >= flow_field_keep_group_size)
                                {
                                    break;
                                }
                            }
                            group_agent = agent_next_in_goal_group[group_agent];
                        }

                        if (uncovered_agents >= flow_field_keep_group_size)
                        {
                            if (!congestion_ready)
                            {
                                ComputeDiffusedAndMacroCongestion(agents, nav_mesh);
                                congestion_ready = true;
                            }
                            int rep = goal_triangle_representative_agent[gt];
                            BuildFlowField(slot, gt, agent_resolved_goal[rep], agent_goal_clamped[rep] != 0, group_count, true, agents, nav_mesh);
                            flow_fields[slot].last_used_step = current_step;
                            flow_fields[slot].active_agents_count = group_count;
                            new_builds++;
                            rebuilt_for_coverage = true;
                        }
                    }

                    if (!rebuilt_for_coverage &&
                        group_count >= congestion_refresh_min_group_size &&
                        current_step >= flow_fields[slot].next_allowed_refresh_step &&
                        refresh_builds < max_refresh_builds_per_step)
                    {
                        if (!congestion_ready)
                        {
                            ComputeDiffusedAndMacroCongestion(agents, nav_mesh);
                            congestion_ready = true;
                        }
                        int diffused_touched_count = diffused_touched_triangles.size();
                        float cur_cong_sum = 0.0f;
                        float max_delta = 0.0f;
                        int built_cong_size = flow_fields[slot].triangle_built_congestion.size();
                        for (int dt_idx = 0; dt_idx < diffused_touched_count; dt_idx++)
                        {
                            int t = diffused_touched_triangles[dt_idx];
                            if (flow_fields[slot].IsTriangleCovered(t))
                            {
                                float cur_c = GetDecayedTriangleCongestion(t);
                                cur_cong_sum += cur_c;
                                if (t < built_cong_size)
                                {
                                    float delta_c = MathUtils::abs(cur_c - flow_fields[slot].triangle_built_congestion[t]);
                                    if (delta_c > max_delta)
                                    {
                                        max_delta = delta_c;
                                    }
                                }
                            }
                        }

                        if (max_delta < 0.14f &&
                            MathUtils::abs(cur_cong_sum - flow_fields[slot].last_build_congestion_sum) < 0.45f)
                        {
                            flow_fields[slot].last_rebuilt_step = current_step;
                            flow_fields[slot].next_allowed_refresh_step = current_step + 45;
                        }
                        else
                        {
                            int rep = goal_triangle_representative_agent[gt];
                            BuildFlowField(slot, gt, agent_resolved_goal[rep], agent_goal_clamped[rep] != 0, group_count, true, agents, nav_mesh);
                            flow_fields[slot].last_used_step = current_step;
                            flow_fields[slot].active_agents_count = group_count;
                            refresh_builds++;
                        }
                    }
                }
            }
            else
            {
                if (group_count >= flow_field_min_group_size && new_builds < new_build_limit)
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
                        if (!congestion_ready)
                        {
                            ComputeDiffusedAndMacroCongestion(agents, nav_mesh);
                            congestion_ready = true;
                        }
                        int rep = goal_triangle_representative_agent[gt];
                        BuildFlowField(best_slot, gt, agent_resolved_goal[rep], agent_goal_clamped[rep] != 0, group_count, false, agents, nav_mesh);
                        flow_fields[best_slot].last_used_step = current_step;
                        flow_fields[best_slot].active_agents_count = group_count;
                        new_builds++;
                    }
                }
            }
        }

        for (int i = 0; i < agents_count; i++)
        {
            int assigned_slot = -1;
            int gt = agent_goal_triangle[i];
            if (gt >= 0 && gt < triangles_count)
            {
                int slot = triangle_to_field_slot[gt];
                if (slot >= 0 &&
                    slot < max_flow_fields &&
                    flow_fields[slot].goal_triangle == gt &&
                    flow_fields[slot].is_built_for_current_nav_mesh)
                {
                    int cur_tri = agents[i].current_triangle;
                    if (cur_tri >= 0 &&
                        cur_tri < triangles_count &&
                        flow_fields[slot].IsTriangleCovered(cur_tri))
                    {
                        assigned_slot = slot;
                        if (goal_slot_by_agent[i] != assigned_slot)
                        {
                            agent_stuck_anchor_pos[i] = agent_positions[i];
                            agent_stuck_steps[i] = 0;
                        }
                        agents[i].followingPath = true;
                        agents[i].destinationUpdateNeeded = false;
                        agents[i].searchPathLater = false;
                        agents[i].pathMovementFailuresCount = 0;
                    }
                }
            }

            goal_slot_by_agent[i] = assigned_slot;
            if (assigned_slot == -1 &&
                agent_was_flow_field[i] != 0 &&
                agents[i].followingPath)
            {
                agents[i].destinationUpdateNeeded = true;
                int wp_count = agents[i].waypoints.size();
                if (wp_count == 0 || agents[i].currentWaypointIndex < 0 || agents[i].currentWaypointIndex >= wp_count)
                {
                    agents[i].followingPath = false;
                }
            }
            agent_was_flow_field[i] = (assigned_slot != -1) ? 1 : 0;
        }
    }

    Float2 NavMeshFlowFieldManager::ComputeMesoSteerTarget(
        int agent_index,
        const Float2 &position,
        Agent &agent,
        NavMesh &nav_mesh,
        bool &out_reached_goal,
        bool &out_request_astar_fallback)
    {
        out_reached_goal = false;
        out_request_astar_fallback = false;
        int slot = goal_slot_by_agent[agent_index];
        Float2 final_goal = agent_resolved_goal[agent_index];
        int own_goal_tri = agent_own_goal_triangle[agent_index];

        float stop_distance_sqr = MathUtils::interpolate_clamped(agent.density, 0.0f, 1.0f, 0.01f, 1.5f);
        if ((final_goal - position).length_squared() < stop_distance_sqr)
        {
            out_reached_goal = true;
            return final_goal;
        }

        int cur_tri = agent.current_triangle;
        int flow_triangles_count = flow_fields[slot].triangle_next_triangle.size();
        int nav_triangles_count = nav_mesh.trianglesWalkability.size();
        int triangles_count = MathUtils::min(flow_triangles_count, nav_triangles_count);

        if (agent.wall_contact_steps >= 2)
        {
            int prev_cur_tri = cur_tri;
            bool cur_tri_valid =
                cur_tri >= 0 &&
                cur_tri < triangles_count &&
                nav_mesh.trianglesWalkability[cur_tri] == -1 &&
                nav_mesh.IsPointStrictlyInsideTriangle(position, cur_tri);
            if (!cur_tri_valid)
            {
                int found_tri = nav_mesh.FindWalkableTriangleForPoint(position);
                if (found_tri >= 0 && found_tri < triangles_count)
                {
                    cur_tri = found_tri;
                    agent.current_triangle = cur_tri;
                }
                else if (prev_cur_tri >= 0 &&
                         prev_cur_tri < triangles_count &&
                         nav_mesh.trianglesWalkability[prev_cur_tri] == -1 &&
                         flow_fields[slot].IsTriangleCovered(prev_cur_tri))
                {
                    agent_meso_cache_countdown[agent_index] = 0;
                    return ComputeTriangleCentroid(prev_cur_tri, nav_mesh);
                }
                else
                {
                    cur_tri = found_tri;
                    agent.current_triangle = cur_tri;
                }
            }
            if (cur_tri < 0 || cur_tri >= triangles_count || !flow_fields[slot].IsTriangleCovered(cur_tri))
            {
                if (agent_index >= 0 && agent_index < (int)agent_astar_fallback_until_step.size())
                {
                    agent_astar_fallback_until_step[agent_index] = current_step + 120;
                }
                if (agent_index >= 0 && agent_index < (int)agent_stuck_steps.size())
                {
                    agent_stuck_steps[agent_index] = 0;
                }
                agent_meso_cache_countdown[agent_index] = 0;
                out_request_astar_fallback = true;
                return final_goal;
            }
        }

        bool in_goal_triangle =
            (cur_tri == own_goal_tri) ||
            (own_goal_tri < 0 && cur_tri == flow_fields[slot].goal_triangle);

        if (agent_index >= 0 && agent_index < (int)agent_stuck_steps.size())
        {
            if (in_goal_triangle || (position - agent_stuck_anchor_pos[agent_index]).length_squared() > 0.25f)
            {
                agent_stuck_anchor_pos[agent_index] = position;
                agent_stuck_steps[agent_index] = 0;
            }
            else if (agent.density < 0.75f)
            {
                agent_stuck_steps[agent_index]++;
            }
            else if (agent_stuck_steps[agent_index] > 0)
            {
                agent_stuck_steps[agent_index]--;
            }

            int stuck = agent_stuck_steps[agent_index];
            if (!in_goal_triangle &&
                agent.density < 0.75f &&
                ((agent.wall_contact_steps > 0 && stuck >= 90) || stuck >= 150))
            {
                agent_meso_cache_countdown[agent_index] = 0;
                agent_stuck_steps[agent_index] = 0;
                agent_astar_fallback_until_step[agent_index] = current_step + 180;
                out_request_astar_fallback = true;
                return final_goal;
            }

            if (!in_goal_triangle &&
                agent.density < 0.75f &&
                ((agent.wall_contact_steps > 0 && stuck >= 30) || stuck >= 90))
            {
                agent_meso_cache_countdown[agent_index] = 0;
                int prev_cur_tri = cur_tri;
                bool tri_valid =
                    cur_tri >= 0 &&
                    cur_tri < triangles_count &&
                    nav_mesh.trianglesWalkability[cur_tri] == -1 &&
                    nav_mesh.IsPointStrictlyInsideTriangle(position, cur_tri);
                if (!tri_valid)
                {
                    int found_tri = nav_mesh.FindWalkableTriangleForPoint(position);
                    if (found_tri >= 0 && found_tri < triangles_count)
                    {
                        cur_tri = found_tri;
                        agent.current_triangle = cur_tri;
                    }
                    else if (prev_cur_tri >= 0 &&
                             prev_cur_tri < triangles_count &&
                             nav_mesh.trianglesWalkability[prev_cur_tri] == -1 &&
                             flow_fields[slot].IsTriangleCovered(prev_cur_tri))
                    {
                        return ComputeTriangleCentroid(prev_cur_tri, nav_mesh);
                    }
                    else
                    {
                        cur_tri = found_tri;
                        agent.current_triangle = cur_tri;
                    }
                }
                if (cur_tri < 0 || cur_tri >= triangles_count || !flow_fields[slot].IsTriangleCovered(cur_tri))
                {
                    agent_stuck_steps[agent_index] = 0;
                    agent_astar_fallback_until_step[agent_index] = current_step + 180;
                    out_request_astar_fallback = true;
                    return final_goal;
                }

                if (cur_tri != own_goal_tri &&
                    cur_tri != flow_fields[slot].goal_triangle &&
                    flow_fields[slot].triangle_next_triangle[cur_tri] >= 0)
                {
                    int exit_he = flow_fields[slot].triangle_next_halfedge[cur_tri];
                    int next_t = flow_fields[slot].triangle_next_triangle[cur_tri];
                    Float2 exit_mid = ComputeTriangleExitMidpoint(cur_tri, exit_he, nav_mesh);
                    if ((exit_mid - position).length_squared() < 0.09f || stuck >= 50)
                    {
                        Float2 next_centroid = ComputeTriangleCentroid(next_t, nav_mesh);
                        if ((next_centroid - position).length_squared() > 0.01f &&
                            nav_mesh.CanPointsBeReachedInStraightLine(position, next_centroid))
                        {
                            return next_centroid;
                        }
                    }
                    if ((exit_mid - position).length_squared() >= 0.01f)
                    {
                        return exit_mid;
                    }
                    return ComputeTriangleCentroid(cur_tri, nav_mesh);
                }
            }
        }

        if (cur_tri == flow_fields[slot].goal_triangle &&
            own_goal_tri >= 0 &&
            cur_tri != own_goal_tri &&
            agent.wall_contact_steps >= 3)
        {
            agent_astar_fallback_until_step[agent_index] = current_step + 120;
            out_request_astar_fallback = true;
            return final_goal;
        }

        if (cur_tri < 0 ||
            cur_tri >= triangles_count ||
            cur_tri == own_goal_tri ||
            cur_tri == flow_fields[slot].goal_triangle ||
            !flow_fields[slot].IsTriangleCovered(cur_tri) ||
            flow_fields[slot].triangle_next_triangle[cur_tri] == -1)
        {
            return final_goal;
        }

        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();

        if (own_goal_tri >= 0 &&
            flow_fields[slot].triangle_next_triangle[cur_tri] == own_goal_tri)
        {
            int first_halfedge = flow_fields[slot].triangle_next_halfedge[cur_tri];
            int first_next = Delaunator::NextHalfedge(first_halfedge);
            int first_third = Delaunator::NextHalfedge(first_next);
            if (first_halfedge >= 0 &&
                first_halfedge < delaunator_triangles_count &&
                first_next < delaunator_triangles_count &&
                first_third < delaunator_triangles_count)
            {
                Float2 fp = nav_mesh.allPoints[nav_mesh.delaunator.triangles[first_halfedge]];
                Float2 fq = nav_mesh.allPoints[nav_mesh.delaunator.triangles[first_next]];
                Float2 ft = nav_mesh.allPoints[nav_mesh.delaunator.triangles[first_third]];
                float f_orient = (fp - ft).cross(fq - ft);
                Float2 f_left = f_orient < 0.0f ? fq : fp;
                Float2 f_right = f_orient < 0.0f ? fp : fq;
                if (f_orient != 0.0f &&
                    Orient2D(position, f_left, final_goal) >= 0.0f &&
                    Orient2D(position, f_right, final_goal) <= 0.0f)
                {
                    Float2 shortcut_target = final_goal;
                    if (agent.wall_contact_steps >= 2)
                    {
                        Float2 to_target = shortcut_target - position;
                        float to_target_len_sqr = to_target.length_squared();
                        if (to_target_len_sqr > 0.25f)
                        {
                            float to_target_len = MathUtils::sqrt(to_target_len_sqr);
                            float pull_distance = MathUtils::min(0.05f, to_target_len * 0.25f);
                            Float2 pulled_target = shortcut_target - to_target * (pull_distance / to_target_len);
                            if (!nav_mesh.CanPointsBeReachedInStraightLine(position, pulled_target))
                            {
                                shortcut_target = ComputeTriangleExitMidpoint(cur_tri, first_halfedge, nav_mesh);
                            }
                        }
                    }
                    return shortcut_target;
                }
            }
        }

        if (agent.wall_contact_steps == 0 &&
            agent_meso_cache_countdown[agent_index] > 0 &&
            agent_meso_cache_slot[agent_index] == slot &&
            agent_meso_cache_rebuilt_step[agent_index] == flow_fields[slot].last_rebuilt_step &&
            agent_meso_cache_valid[agent_index] != 0)
        {
            int cached_tri = agent_meso_cache_tri[agent_index];
            bool tri_matches = (cached_tri == cur_tri);
            if (!tri_matches &&
                cached_tri >= 0 &&
                cached_tri < triangles_count &&
                flow_fields[slot].IsTriangleCovered(cached_tri))
            {
                int next1 = flow_fields[slot].triangle_next_triangle[cached_tri];
                if (next1 == cur_tri)
                {
                    tri_matches = true;
                    agent_meso_cache_tri[agent_index] = cur_tri;
                }
                else
                {
                    if (next1 >= 0 &&
                        next1 < triangles_count &&
                        flow_fields[slot].IsTriangleCovered(next1) &&
                        flow_fields[slot].triangle_next_triangle[next1] == cur_tri)
                    {
                        tri_matches = true;
                        agent_meso_cache_tri[agent_index] = cur_tri;
                    }
                }
            }

            if (tri_matches)
            {
                Float2 cached_target = agent_meso_cache_target[agent_index];
                if ((cached_target - position).length_squared() > 9.0f)
                {
                    agent_meso_cache_countdown[agent_index]--;
                    return cached_target;
                }
            }
        }

        Float2 apex = position;
        bool has_left = false;
        bool has_right = false;
        int left_vertex = -1;
        int right_vertex = -1;
        int left_other_vertex = -1;
        int right_other_vertex = -1;
        int left_next_tri = -1;
        int right_next_tri = -1;
        Float2 funnel_left = position;
        Float2 funnel_right = position;

        bool has_last_portal = false;
        Float2 last_portal_left = position;
        Float2 last_portal_right = position;
        bool reached_goal_in_funnel = false;

        int walk_tri = cur_tri;
        Float2 end_target = final_goal;
        Float2 result_target = final_goal;
        bool has_result = false;
        int forward_hops = 0;
        int vertex_flags_count = vertex_is_obstacle_corner.size();
        const int max_hops = 24;
        const int max_loop_iters = 48;

        for (int iter = 0; iter < max_loop_iters; iter++)
        {
            if (walk_tri == own_goal_tri)
            {
                end_target = final_goal;
                reached_goal_in_funnel = true;
                break;
            }

            if (forward_hops >= max_hops || !flow_fields[slot].IsTriangleCovered(walk_tri))
            {
                break;
            }

            int exit_halfedge = flow_fields[slot].triangle_next_halfedge[walk_tri];
            int next_tri = flow_fields[slot].triangle_next_triangle[walk_tri];
            if (exit_halfedge < 0 || next_tri < 0)
            {
                end_target = final_goal;
                reached_goal_in_funnel = true;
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

            float orient_pq = (point_p - point_third).cross(point_q - point_third);
            if (orient_pq == 0.0f)
            {
                break;
            }

            int cur_left_v = p;
            int cur_right_v = q;
            Float2 cur_left_pos = point_p;
            Float2 cur_right_pos = point_q;
            if (orient_pq < 0.0f)
            {
                cur_left_v = q;
                cur_right_v = p;
                cur_left_pos = point_q;
                cur_right_pos = point_p;
            }

            has_last_portal = true;
            last_portal_left = cur_left_pos;
            last_portal_right = cur_right_pos;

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
                    right_next_tri = next_tri;
                    funnel_right = cur_right_pos;
                }
                else
                {
                    bool left_is_obstacle =
                        (left_vertex < 0 || left_vertex >= vertex_flags_count || vertex_is_obstacle_corner[left_vertex] != 0);
                    Float2 corner_target = ComputeLaneInsetCornerTarget(
                        position,
                        apex,
                        funnel_left,
                        left_other_vertex,
                        left_is_obstacle,
                        has_right,
                        funnel_right,
                        true,
                        nav_mesh);

                    if ((corner_target - position).length_squared() > 0.01f)
                    {
                        result_target = corner_target;
                        has_result = true;
                        break;
                    }

                    apex = funnel_left;
                    has_left = false;
                    has_right = false;
                    walk_tri = left_next_tri;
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
                        left_next_tri = next_tri;
                        funnel_left = cur_left_pos;
                    }
                    else
                    {
                        bool right_is_obstacle =
                            (right_vertex < 0 || right_vertex >= vertex_flags_count || vertex_is_obstacle_corner[right_vertex] != 0);
                        Float2 corner_target = ComputeLaneInsetCornerTarget(
                            position,
                            apex,
                            funnel_right,
                            right_other_vertex,
                            right_is_obstacle,
                            has_left,
                            funnel_left,
                            false,
                            nav_mesh);

                        if ((corner_target - position).length_squared() > 0.01f)
                        {
                            result_target = corner_target;
                            has_result = true;
                            break;
                        }

                        apex = funnel_right;
                        has_left = false;
                        has_right = false;
                        walk_tri = right_next_tri;
                        apex_rebased = true;
                    }
                }
            }

            if (!apex_rebased)
            {
                walk_tri = next_tri;
                forward_hops++;
            }
        }

        if (!has_result && !reached_goal_in_funnel && has_last_portal)
        {
            Float2 portal_diff = last_portal_right - last_portal_left;
            float portal_len_sqr = portal_diff.length_squared();
            if (portal_len_sqr > 1e-8f)
            {
                float portal_len = MathUtils::sqrt(portal_len_sqr);
                Float2 portal_dir = portal_diff * (1.0f / portal_len);
                float inset = MathUtils::min(0.45f, 0.20f * portal_len);
                float proj_t = (position - last_portal_left).dot(portal_dir);
                float clamped_t = MathUtils::clamp(proj_t, inset, portal_len - inset);
                Float2 proj = last_portal_left + portal_dir * clamped_t;

                bool inside_left = !has_left || (Orient2D(apex, funnel_left, proj) >= 0.0f);
                bool inside_right = !has_right || (Orient2D(apex, funnel_right, proj) <= 0.0f);
                if (inside_left && inside_right)
                {
                    end_target = proj;
                }
            }
        }

        if (!has_result)
        {
            if (has_left && Orient2D(apex, funnel_left, end_target) < 0.0f)
            {
                bool left_is_obstacle =
                    (left_vertex < 0 || left_vertex >= vertex_flags_count || vertex_is_obstacle_corner[left_vertex] != 0);
                Float2 corner_target = ComputeLaneInsetCornerTarget(
                    position,
                    apex,
                    funnel_left,
                    left_other_vertex,
                    left_is_obstacle,
                    has_right,
                    funnel_right,
                    true,
                    nav_mesh);
                if ((corner_target - position).length_squared() > 0.01f)
                {
                    result_target = corner_target;
                    has_result = true;
                }
            }
        }

        if (!has_result)
        {
            if (has_right && Orient2D(apex, funnel_right, end_target) > 0.0f)
            {
                bool right_is_obstacle =
                    (right_vertex < 0 || right_vertex >= vertex_flags_count || vertex_is_obstacle_corner[right_vertex] != 0);
                Float2 corner_target = ComputeLaneInsetCornerTarget(
                    position,
                    apex,
                    funnel_right,
                    right_other_vertex,
                    right_is_obstacle,
                    has_left,
                    funnel_left,
                    false,
                    nav_mesh);
                if ((corner_target - position).length_squared() > 0.01f)
                {
                    result_target = corner_target;
                    has_result = true;
                }
            }
        }

        if (!has_result)
        {
            if ((end_target - position).length_squared() <= 1e-4f)
            {
                result_target = flow_fields[slot].triangle_portal_point[cur_tri];
            }
            else
            {
                result_target = end_target;
            }
        }

        if (agent.wall_contact_steps >= 2)
        {
            Float2 to_target = result_target - position;
            float to_target_len_sqr = to_target.length_squared();
            if (to_target_len_sqr > 0.25f)
            {
                float to_target_len = MathUtils::sqrt(to_target_len_sqr);
                float pull_distance = MathUtils::min(0.05f, to_target_len * 0.25f);
                Float2 pulled_target = result_target - to_target * (pull_distance / to_target_len);
                if (!nav_mesh.CanPointsBeReachedInStraightLine(position, pulled_target))
                {
                    result_target = ComputeTriangleExitMidpoint(
                        cur_tri,
                        flow_fields[slot].triangle_next_halfedge[cur_tri],
                        nav_mesh);
                }
            }
        }

        if (agent.wall_contact_steps == 0)
        {
            float target_dist_sqr = (result_target - position).length_squared();
            int cache_steps = 0;
            if (target_dist_sqr > 36.0f)
            {
                cache_steps = 8 + (agent_index & 7);
            }
            else if (target_dist_sqr > 9.0f)
            {
                cache_steps = 4 + (agent_index & 3);
            }

            if (cache_steps > 0)
            {
                agent_meso_cache_tri[agent_index] = cur_tri;
                agent_meso_cache_slot[agent_index] = slot;
                agent_meso_cache_rebuilt_step[agent_index] = flow_fields[slot].last_rebuilt_step;
                agent_meso_cache_valid[agent_index] = 1;
                agent_meso_cache_target[agent_index] = result_target;
                agent_meso_cache_countdown[agent_index] = cache_steps;
            }
            else
            {
                agent_meso_cache_countdown[agent_index] = 0;
            }
        }
        else
        {
            agent_meso_cache_countdown[agent_index] = 0;
        }

        return result_target;
    }

    bool NavMeshFlowFieldManager::TraceFlowFieldPath(
        int agent_index,
        const Float2 &position,
        const Agent &agent,
        const NavMesh &nav_mesh,
        vector<Float2> &out_waypoints) const
    {
        out_waypoints.clear();

        int slots_count = goal_slot_by_agent.size();
        if (agent_index < 0 || agent_index >= slots_count)
        {
            return false;
        }

        int slot = goal_slot_by_agent[agent_index];
        int fields_count = flow_fields.size();
        if (slot < 0 || slot >= fields_count)
        {
            return false;
        }

        if (!has_synced_nav_mesh ||
            nav_mesh.flow_field_needs_sync ||
            !flow_fields[slot].is_built_for_current_nav_mesh)
        {
            return false;
        }

        int cached_dest_x_count = agent_cached_dest_x.size();
        int cached_dest_y_count = agent_cached_dest_y.size();
        if (agent_index >= cached_dest_x_count ||
            agent_index >= cached_dest_y_count ||
            agent_cached_dest_x[agent_index] != agent.destination.x ||
            agent_cached_dest_y[agent_index] != agent.destination.y)
        {
            return false;
        }

        Float2 final_goal = agent_resolved_goal[agent_index];
        int own_goal_tri = agent_own_goal_triangle[agent_index];
        int cur_tri = agent.current_triangle;
        int flow_triangles_count = flow_fields[slot].triangle_next_triangle.size();
        int nav_triangles_count = nav_mesh.trianglesWalkability.size();
        int triangles_count = MathUtils::min(flow_triangles_count, nav_triangles_count);

        if (cur_tri >= 0 &&
            cur_tri < triangles_count &&
            (cur_tri == own_goal_tri || (own_goal_tri < 0 && cur_tri == flow_fields[slot].goal_triangle)))
        {
            out_waypoints.push_back(final_goal);
            return true;
        }

        if (cur_tri < 0 ||
            cur_tri >= triangles_count ||
            !flow_fields[slot].IsTriangleCovered(cur_tri) ||
            flow_fields[slot].triangle_next_triangle[cur_tri] == -1)
        {
            return false;
        }

        int delaunator_triangles_count = nav_mesh.delaunator.triangles.size();
        int points_count = nav_mesh.allPoints.size();
        int vertex_flags_count = vertex_is_obstacle_corner.size();

        Float2 apex = position;
        Float2 prev_emitted = position;
        bool has_left = false;
        bool has_right = false;
        int left_vertex = -1;
        int right_vertex = -1;
        int left_other_vertex = -1;
        int right_other_vertex = -1;
        int left_next_tri = -1;
        int right_next_tri = -1;
        Float2 funnel_left = position;
        Float2 funnel_right = position;

        int walk_tri = cur_tri;
        const int max_trace_iters = 512;
        const int max_waypoints = 64;

        for (int iter = 0; iter < max_trace_iters; iter++)
        {
            if ((int)out_waypoints.size() >= max_waypoints)
            {
                break;
            }
            if (walk_tri == own_goal_tri || !flow_fields[slot].IsTriangleCovered(walk_tri))
            {
                break;
            }

            int exit_halfedge = flow_fields[slot].triangle_next_halfedge[walk_tri];
            int next_tri = flow_fields[slot].triangle_next_triangle[walk_tri];
            if (exit_halfedge < 0 || next_tri < 0)
            {
                break;
            }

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
            if (p < 0 || p >= points_count || q < 0 || q >= points_count || third < 0 || third >= points_count)
            {
                break;
            }

            Float2 point_p = nav_mesh.allPoints[p];
            Float2 point_q = nav_mesh.allPoints[q];
            Float2 point_third = nav_mesh.allPoints[third];

            float orient_pq = (point_p - point_third).cross(point_q - point_third);
            if (orient_pq == 0.0f)
            {
                break;
            }

            int cur_left_v = p;
            int cur_right_v = q;
            Float2 cur_left_pos = point_p;
            Float2 cur_right_pos = point_q;
            if (orient_pq < 0.0f)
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
                    right_next_tri = next_tri;
                    funnel_right = cur_right_pos;
                }
                else
                {
                    bool left_is_obstacle =
                        (left_vertex < 0 || left_vertex >= vertex_flags_count || vertex_is_obstacle_corner[left_vertex] != 0);
                    Float2 corner_target = ComputeLaneInsetCornerTarget(
                        prev_emitted,
                        apex,
                        funnel_left,
                        left_other_vertex,
                        left_is_obstacle,
                        has_right,
                        funnel_right,
                        true,
                        nav_mesh);
                    if ((corner_target - prev_emitted).length_squared() > 0.01f)
                    {
                        out_waypoints.push_back(corner_target);
                        prev_emitted = corner_target;
                    }

                    apex = funnel_left;
                    has_left = false;
                    has_right = false;
                    walk_tri = left_next_tri;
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
                        left_next_tri = next_tri;
                        funnel_left = cur_left_pos;
                    }
                    else
                    {
                        bool right_is_obstacle =
                            (right_vertex < 0 || right_vertex >= vertex_flags_count || vertex_is_obstacle_corner[right_vertex] != 0);
                        Float2 corner_target = ComputeLaneInsetCornerTarget(
                            prev_emitted,
                            apex,
                            funnel_right,
                            right_other_vertex,
                            right_is_obstacle,
                            has_left,
                            funnel_left,
                            false,
                            nav_mesh);
                        if ((corner_target - prev_emitted).length_squared() > 0.01f)
                        {
                            out_waypoints.push_back(corner_target);
                            prev_emitted = corner_target;
                        }

                        apex = funnel_right;
                        has_left = false;
                        has_right = false;
                        walk_tri = right_next_tri;
                        apex_rebased = true;
                    }
                }
            }

            if (!apex_rebased)
            {
                walk_tri = next_tri;
            }
        }

        if ((int)out_waypoints.size() < max_waypoints)
        {
            if (has_left && Orient2D(apex, funnel_left, final_goal) < 0.0f)
            {
                bool left_is_obstacle =
                    (left_vertex < 0 || left_vertex >= vertex_flags_count || vertex_is_obstacle_corner[left_vertex] != 0);
                Float2 corner_target = ComputeLaneInsetCornerTarget(
                    prev_emitted,
                    apex,
                    funnel_left,
                    left_other_vertex,
                    left_is_obstacle,
                    has_right,
                    funnel_right,
                    true,
                    nav_mesh);
                if ((corner_target - prev_emitted).length_squared() > 0.01f)
                {
                    out_waypoints.push_back(corner_target);
                }
            }
            else if (has_right && Orient2D(apex, funnel_right, final_goal) > 0.0f)
            {
                bool right_is_obstacle =
                    (right_vertex < 0 || right_vertex >= vertex_flags_count || vertex_is_obstacle_corner[right_vertex] != 0);
                Float2 corner_target = ComputeLaneInsetCornerTarget(
                    prev_emitted,
                    apex,
                    funnel_right,
                    right_other_vertex,
                    right_is_obstacle,
                    has_left,
                    funnel_left,
                    false,
                    nav_mesh);
                if ((corner_target - prev_emitted).length_squared() > 0.01f)
                {
                    out_waypoints.push_back(corner_target);
                }
            }
        }

        int wp_size = out_waypoints.size();
        if (wp_size == 0 || (final_goal - out_waypoints[wp_size - 1]).length_squared() > 0.01f)
        {
            out_waypoints.push_back(final_goal);
        }
        return true;
    }
}
