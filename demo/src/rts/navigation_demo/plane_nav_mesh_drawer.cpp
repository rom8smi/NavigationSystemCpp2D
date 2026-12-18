#include "plane_nav_mesh_drawer.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/math/heap_sort.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/navigation/nav_mesh_builder_mode.hpp"

namespace rts
{
    PlaneNavMeshDrawer::PlaneNavMeshDrawer()
    {
        create_nav_mesh_drawers = false;
        create_obstacle_drawers = false;
        is_visible = true;

        walkable_mesh_color = Rgba(0.0f, 0.2f, 0.4f, 1.0f);
        unwalkable_mesh_color = Rgba(0.4f, 0.2f, 0.0f, 1.0f);
        obstacles_mesh_color = Rgba(0.6f, 0.6f, 0.0f, 1.0f);

        line_width = 0.5f;
    }

    void PlaneNavMeshDrawer::create_walkable_mesh_drawer(float terrain_size, int resolution, NavMesh &navMesh, GodotWorld &godot_world)
    {
        if (!create_nav_mesh_drawers)
        {
            return;
        }

        reset_walkable_mesh_drawer(godot_world);

        Mesh final_mesh;
        float half_width = 0.5f * line_width;

        vector<DelaunatorEdge> edges = navMesh.delaunator.GetEdges();
        int edges_count = edges.size();
        int walk_count = navMesh.edgesWalkability.size();
        for (int i = 0; i < edges_count; i++)
        {
            int edgeIndex = edges[i].index;

            if (edgeIndex >= 0 && edgeIndex < walk_count && navMesh.edgesWalkability[edgeIndex])
            {
                int p = edges[i].p;
                int q = edges[i].q;
                append_flat_line_quad(final_mesh, navMesh.allPoints[p], navMesh.allPoints[q], half_width, 0.05f);
            }
        }

        if (final_mesh.vertices.size() > 0)
        {
            int mesh_instance_index = godot_world.create_colored_mesh_instance(final_mesh, walkable_mesh_color);
            if (!is_visible)
            {
                godot_world.set_mesh_instance_visible(mesh_instance_index, false);
            }
            walkable_mesh.push_back(mesh_instance_index);
        }
        final_mesh.clear();
    }

    void PlaneNavMeshDrawer::create_unwalkable_mesh_drawer(float terrain_size, int resolution, NavMesh &navMesh, GodotWorld &godot_world)
    {
        if (!create_nav_mesh_drawers)
        {
            return;
        }

        reset_unwalkable_mesh_drawer(godot_world);

        Mesh final_mesh;
        float half_width = 0.5f * line_width;

        vector<DelaunatorEdge> edges = navMesh.delaunator.GetEdges();
        int edges_count = edges.size();
        int walk_count = navMesh.edgesWalkability.size();
        for (int i = 0; i < edges_count; i++)
        {
            int edgeIndex = edges[i].index;

            if (edgeIndex >= 0 && edgeIndex < walk_count && !navMesh.edgesWalkability[edgeIndex])
            {
                int p = edges[i].p;
                int q = edges[i].q;
                append_flat_line_quad(final_mesh, navMesh.allPoints[p], navMesh.allPoints[q], half_width, 0.1f);
            }
        }

        if (final_mesh.vertices.size() > 0)
        {
            int mesh_instance_index = godot_world.create_colored_mesh_instance(final_mesh, unwalkable_mesh_color);
            if (!is_visible)
            {
                godot_world.set_mesh_instance_visible(mesh_instance_index, false);
            }
            unwalkable_mesh.push_back(mesh_instance_index);
        }
        final_mesh.clear();
    }

    void PlaneNavMeshDrawer::create_obstacles_mesh_drawer(float terrain_size, int resolution, vector<Obstacle> &obstacles, GodotWorld &godot_world)
    {
        if (!create_obstacle_drawers)
        {
            return;
        }

        reset_obstacles_mesh_drawer(godot_world);

        Mesh final_mesh;
        float half_width = 0.5f * line_width;

        int obstacles_count = obstacles.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            int obstacle_corners_size = obstacles[i].obstacleCorners.size();

            for (int j = 0; j < obstacle_corners_size; j++)
            {
                int j_next = j + 1;
                if (j == obstacle_corners_size - 1)
                {
                    j_next = 0;
                }

                append_flat_line_quad(
                    final_mesh,
                    obstacles[i].obstacleCorners[j],
                    obstacles[i].obstacleCorners[j_next],
                    half_width,
                    0.15f);
            }
        }

        if (final_mesh.vertices.size() > 0)
        {
            int mesh_instance_index = godot_world.create_colored_mesh_instance(final_mesh, obstacles_mesh_color);
            if (!is_visible)
            {
                godot_world.set_mesh_instance_visible(mesh_instance_index, false);
            }
            obstacles_mesh.push_back(mesh_instance_index);
        }
        final_mesh.clear();
    }

    void PlaneNavMeshDrawer::create_tile_state_drawers(NavMesh &navMesh, float world_span, GodotWorld &godot_world)
    {
        reset_tile_state_drawers(godot_world);

        if (!create_nav_mesh_drawers ||
            navMesh.builder_mode != NavMeshBuilderMode::TILED_FIXED_POINT ||
            !navMesh.tiled_fixed_point_builder.has_grid)
        {
            return;
        }

        int tiles_count = navMesh.tiled_fixed_point_builder.tiles.size();
        if (tiles_count == 0)
        {
            return;
        }

        int geom_dirty_count = navMesh.tiled_fixed_point_builder.tile_geom_dirty.size();
        int walk_dirty_count = navMesh.tiled_fixed_point_builder.tile_walk_dirty.size();
        float border_width = MathUtils::max(0.35f, world_span * 0.0035f);
        float half_border = border_width * 0.5f;
        float fill_inset = MathUtils::max(0.15f, border_width * 0.5f);

        Mesh dirty_fill;
        Mesh walk_fill;
        Mesh reused_fill;
        Mesh dirty_border;
        Mesh walk_border;
        Mesh reused_border;

        for (int t = 0; t < tiles_count; t++)
        {
            Aabb tb = navMesh.tiled_fixed_point_builder.tiles[t].bounds;
            bool is_dirty = (t < geom_dirty_count && navMesh.tiled_fixed_point_builder.tile_geom_dirty[t] != 0);
            bool is_walk = (!is_dirty && t < walk_dirty_count && navMesh.tiled_fixed_point_builder.tile_walk_dirty[t] != 0);

            float fill_min_x = tb.minX + fill_inset;
            float fill_max_x = tb.maxX - fill_inset;
            float fill_min_y = tb.minY + fill_inset;
            float fill_max_y = tb.maxY - fill_inset;

            Float2 c0 = Float2(tb.minX + half_border, tb.minY + half_border);
            Float2 c1 = Float2(tb.maxX - half_border, tb.minY + half_border);
            Float2 c2 = Float2(tb.maxX - half_border, tb.maxY - half_border);
            Float2 c3 = Float2(tb.minX + half_border, tb.maxY - half_border);

            if (is_dirty)
            {
                append_flat_rect_quad(dirty_fill, fill_min_x, fill_max_x, fill_min_y, fill_max_y, 0.02f);
                append_flat_line_quad(dirty_border, c0, c1, half_border, 0.04f);
                append_flat_line_quad(dirty_border, c1, c2, half_border, 0.04f);
                append_flat_line_quad(dirty_border, c2, c3, half_border, 0.04f);
                append_flat_line_quad(dirty_border, c3, c0, half_border, 0.04f);
            }
            else if (is_walk)
            {
                append_flat_rect_quad(walk_fill, fill_min_x, fill_max_x, fill_min_y, fill_max_y, 0.02f);
                append_flat_line_quad(walk_border, c0, c1, half_border, 0.04f);
                append_flat_line_quad(walk_border, c1, c2, half_border, 0.04f);
                append_flat_line_quad(walk_border, c2, c3, half_border, 0.04f);
                append_flat_line_quad(walk_border, c3, c0, half_border, 0.04f);
            }
            else
            {
                append_flat_rect_quad(reused_fill, fill_min_x, fill_max_x, fill_min_y, fill_max_y, 0.02f);
                append_flat_line_quad(reused_border, c0, c1, half_border, 0.04f);
                append_flat_line_quad(reused_border, c1, c2, half_border, 0.04f);
                append_flat_line_quad(reused_border, c2, c3, half_border, 0.04f);
                append_flat_line_quad(reused_border, c3, c0, half_border, 0.04f);
            }
        }

        add_translucent_mesh_instance(reused_fill, Rgba(0.15f, 0.82f, 0.35f, 0.09f), godot_world);
        add_translucent_mesh_instance(walk_fill, Rgba(0.08f, 0.85f, 0.98f, 0.24f), godot_world);
        add_translucent_mesh_instance(dirty_fill, Rgba(1.0f, 0.58f, 0.08f, 0.24f), godot_world);
        add_translucent_mesh_instance(reused_border, Rgba(0.22f, 0.78f, 0.38f, 0.55f), godot_world);
        add_translucent_mesh_instance(walk_border, Rgba(0.10f, 0.90f, 1.0f, 0.92f), godot_world);
        add_translucent_mesh_instance(dirty_border, Rgba(1.0f, 0.65f, 0.08f, 0.90f), godot_world);
    }

    void PlaneNavMeshDrawer::add_translucent_mesh_instance(Mesh &mesh, const Rgba &color, GodotWorld &godot_world)
    {
        if (mesh.vertices.size() == 0)
        {
            return;
        }
        int mesh_index = godot_world.create_rts_mesh(mesh);
        int material_index = godot_world.create_standard_material(color, true, true, false, false, false);
        int mesh_instance_index = godot_world.create_mesh_instance(mesh_index);
        godot_world.set_mesh_instance_material_override(mesh_instance_index, material_index);
        if (!is_visible)
        {
            godot_world.set_mesh_instance_visible(mesh_instance_index, false);
        }
        tile_state_meshes.push_back(mesh_instance_index);
        mesh.clear();
    }

    void PlaneNavMeshDrawer::append_flat_line_quad(Mesh &target_mesh, const Float2 &p1, const Float2 &p2, float half_width, float y_offset)
    {
        float dx = p2.x - p1.x;
        float dy = p2.y - p1.y;
        float len_sqr = dx * dx + dy * dy;
        if (len_sqr < 0.000001f)
        {
            return;
        }
        float inv_len = 1.0f / MathUtils::sqrt(len_sqr);
        float px = -dy * inv_len * half_width;
        float py = dx * inv_len * half_width;

        int v_base = target_mesh.vertices.size();
        target_mesh.vertices.push_back(Float3(p1.x + px, y_offset, p1.y + py));
        target_mesh.vertices.push_back(Float3(p1.x - px, y_offset, p1.y - py));
        target_mesh.vertices.push_back(Float3(p2.x + px, y_offset, p2.y + py));
        target_mesh.vertices.push_back(Float3(p2.x - px, y_offset, p2.y - py));

        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));
        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));
        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));
        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));

        target_mesh.triangles.push_back(v_base);
        target_mesh.triangles.push_back(v_base + 1);
        target_mesh.triangles.push_back(v_base + 3);
        target_mesh.triangles.push_back(v_base);
        target_mesh.triangles.push_back(v_base + 3);
        target_mesh.triangles.push_back(v_base + 2);
    }

    void PlaneNavMeshDrawer::append_flat_rect_quad(Mesh &target_mesh, float min_x, float max_x, float min_y, float max_y, float y_offset)
    {
        if (max_x <= min_x || max_y <= min_y)
        {
            return;
        }
        int v_base = target_mesh.vertices.size();
        target_mesh.vertices.push_back(Float3(min_x, y_offset, min_y));
        target_mesh.vertices.push_back(Float3(max_x, y_offset, min_y));
        target_mesh.vertices.push_back(Float3(min_x, y_offset, max_y));
        target_mesh.vertices.push_back(Float3(max_x, y_offset, max_y));

        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));
        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));
        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));
        target_mesh.uvs.push_back(Float2(0.0f, 0.0f));

        target_mesh.triangles.push_back(v_base);
        target_mesh.triangles.push_back(v_base + 1);
        target_mesh.triangles.push_back(v_base + 3);
        target_mesh.triangles.push_back(v_base);
        target_mesh.triangles.push_back(v_base + 3);
        target_mesh.triangles.push_back(v_base + 2);
    }

    Mesh PlaneNavMeshDrawer::merge_line_meshes(vector<Mesh> &line_meshes)
    {
        Mesh final_mesh;
        int line_meshes_count = line_meshes.size();
        for (int i = 0; i < line_meshes_count; i++)
        {
            int triangles_start = final_mesh.vertices.size();

            int vertices_count = line_meshes[i].vertices.size();
            for (int j = 0; j < vertices_count; j++)
            {
                final_mesh.vertices.push_back(line_meshes[i].vertices[j]);
            }
            int uvs_count = line_meshes[i].uvs.size();
            for (int j = 0; j < uvs_count; j++)
            {
                final_mesh.uvs.push_back(line_meshes[i].uvs[j]);
            }
            int triangles_count = line_meshes[i].triangles.size();
            for (int j = 0; j < triangles_count; j++)
            {
                final_mesh.triangles.push_back(line_meshes[i].triangles[j] + triangles_start);
            }
        }

        return final_mesh;
    }

    Mesh PlaneNavMeshDrawer::create_drawer_line(float terrain_size, int resolution, vector<Float2> &points, float y_offset)
    {
        float cell_size = terrain_size / resolution;
        int terrain_resolution = resolution;

        for (int i = 0; i <= terrain_resolution; i++)
        {
            Float2 p1 = Float2(i * cell_size, 0.0f);
            Float2 p2 = Float2(i * cell_size, terrain_size);

            LineSegmentsIntersectionResult result = VectorUtils::LineSegmentsIntersection(points[0], points[1], p1, p2);
            if (result.intersects)
            {
                points.push_back(result.intersection);
            }
        }

        for (int i = 0; i <= terrain_resolution; i++)
        {
            Float2 p1 = Float2(0.0f, i * cell_size);
            Float2 p2 = Float2(terrain_size, i * cell_size);

            LineSegmentsIntersectionResult result = VectorUtils::LineSegmentsIntersection(points[0], points[1], p1, p2);
            if (result.intersects)
            {
                points.push_back(result.intersection);
            }
        }

        vector<float> distances_from_start;
        vector<int> distances_from_start_sorting_indices;

        int points_count = points.size();
        distances_from_start.resize(points_count);
        distances_from_start_sorting_indices.resize(points_count);

        for (int i = 0; i < points_count; i++)
        {
            distances_from_start[i] = (points[i] - points[0]).length();
            distances_from_start_sorting_indices[i] = i;
        }

        HeapSort::Sort(distances_from_start_sorting_indices, distances_from_start);

        vector<Float2> sorted_points;
        sorted_points.resize(points_count);

        for (int i = 0; i < points_count; i++)
        {
            sorted_points[i] = points[distances_from_start_sorting_indices[i]];
        }

        int sorted_points_count = sorted_points.size();
        for (int i = 0; i < sorted_points_count - 1; i++)
        {
            float distance_sqr = (sorted_points[i] - sorted_points[i + 1]).length_squared();

            if (distance_sqr < 0.0001f)
            {
                sorted_points.erase(sorted_points.begin() + i);
                sorted_points_count--;
                i--;
            }
        }

        vector<Float3> mesh_points;
        vector<Float2> mesh_uvs;
        vector<int> mesh_triangles;

        for (int i = 0; i < sorted_points_count - 1; i++)
        {
            Float2 p1 = sorted_points[i];
            Float2 p2 = sorted_points[i + 1];

            Float2 dir = (p2 - p1).normalized();
            Float2 perp = VectorUtils::PerpendicularCounterClockwise(dir) * 0.5f * line_width;

            Float2 left = p1 - perp;
            Float2 right = p1 + perp;

            float right_y = y_offset;
            float left_y = y_offset;

            mesh_points.push_back(Float3(right.x, right_y, right.y));
            mesh_points.push_back(Float3(left.x, left_y, left.y));

            mesh_uvs.push_back(Float2(0.0f, 0.0f));
            mesh_uvs.push_back(Float2(0.0f, 0.0f));

            mesh_triangles.push_back(2 * i);
            mesh_triangles.push_back(2 * i + 1);
            mesh_triangles.push_back(2 * i + 3);

            mesh_triangles.push_back(2 * i);
            mesh_triangles.push_back(2 * i + 3);
            mesh_triangles.push_back(2 * i + 2);

            if (i + 1 == sorted_points_count - 1)
            {
                left = p2 - perp;
                right = p2 + perp;

                right_y = y_offset;
                left_y = y_offset;

                mesh_points.push_back(Float3(right.x, right_y, right.y));
                mesh_points.push_back(Float3(left.x, left_y, left.y));

                mesh_uvs.push_back(Float2(0.0f, 0.0f));
                mesh_uvs.push_back(Float2(0.0f, 0.0f));
            }
        }

        return Mesh{
            .vertices = mesh_points,
            .uvs = mesh_uvs,
            .triangles = mesh_triangles};
    }

    void PlaneNavMeshDrawer::reset(GodotWorld &godot_world)
    {
        reset_walkable_mesh_drawer(godot_world);
        reset_unwalkable_mesh_drawer(godot_world);
        reset_obstacles_mesh_drawer(godot_world);
        reset_tile_state_drawers(godot_world);
    }

    void PlaneNavMeshDrawer::set_visible(GodotWorld &godot_world, bool visible)
    {
        is_visible = visible;

        int walkable_count = walkable_mesh.size();
        for (int i = 0; i < walkable_count; i++)
        {
            godot_world.set_mesh_instance_visible(walkable_mesh[i], visible);
        }

        int unwalkable_count = unwalkable_mesh.size();
        for (int i = 0; i < unwalkable_count; i++)
        {
            godot_world.set_mesh_instance_visible(unwalkable_mesh[i], visible);
        }

        int obstacles_count = obstacles_mesh.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            godot_world.set_mesh_instance_visible(obstacles_mesh[i], visible);
        }

        int tile_state_count = tile_state_meshes.size();
        for (int i = 0; i < tile_state_count; i++)
        {
            godot_world.set_mesh_instance_visible(tile_state_meshes[i], visible);
        }
    }

    void PlaneNavMeshDrawer::reset_walkable_mesh_drawer(GodotWorld &godot_world)
    {
        int walkable_count = walkable_mesh.size();
        for (int i = 0; i < walkable_count; i++)
        {
            godot_world.destroy_mesh_instance(walkable_mesh[i]);
        }
        walkable_mesh.clear();
    }

    void PlaneNavMeshDrawer::reset_unwalkable_mesh_drawer(GodotWorld &godot_world)
    {
        int unwalkable_count = unwalkable_mesh.size();
        for (int i = 0; i < unwalkable_count; i++)
        {
            godot_world.destroy_mesh_instance(unwalkable_mesh[i]);
        }
        unwalkable_mesh.clear();
    }

    void PlaneNavMeshDrawer::reset_obstacles_mesh_drawer(GodotWorld &godot_world)
    {
        int obstacles_count = obstacles_mesh.size();
        for (int i = 0; i < obstacles_count; i++)
        {
            godot_world.destroy_mesh_instance(obstacles_mesh[i]);
        }
        obstacles_mesh.clear();
    }

    void PlaneNavMeshDrawer::reset_tile_state_drawers(GodotWorld &godot_world)
    {
        int tile_state_count = tile_state_meshes.size();
        for (int i = 0; i < tile_state_count; i++)
        {
            godot_world.destroy_mesh_instance(tile_state_meshes[i]);
        }
        tile_state_meshes.clear();
    }
}
