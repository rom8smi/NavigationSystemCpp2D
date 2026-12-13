#include "plane_nav_mesh_drawer.hpp"
#include "rts/math/vector_utils.hpp"
#include "rts/math/heap_sort.hpp"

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

        vector<Mesh> line_meshes;

        vector<DelaunatorEdge> edges = navMesh.delaunator.GetEdges();
        int edges_count = edges.size();
        for (int i = 0; i < edges_count; i++)
        {
            int edgeIndex = edges[i].index;

            if (navMesh.edgesWalkability[edgeIndex])
            {
                int p = edges[i].p;
                int q = edges[i].q;

                vector<Float2> line{
                    navMesh.allPoints[p],
                    navMesh.allPoints[q]};

                line_meshes.push_back(create_drawer_line(terrain_size, resolution, line, 0.05f));
            }
        }

        Mesh final_mesh = merge_line_meshes(line_meshes);

        int line_meshes_count = line_meshes.size();
        for (int i = 0; i < line_meshes_count; i++)
        {
            line_meshes[i].clear();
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

        vector<Mesh> line_meshes;

        vector<DelaunatorEdge> edges = navMesh.delaunator.GetEdges();
        int edges_count = edges.size();
        for (int i = 0; i < edges_count; i++)
        {
            int edgeIndex = edges[i].index;

            if (!navMesh.edgesWalkability[edgeIndex])
            {
                int p = edges[i].p;
                int q = edges[i].q;

                vector<Float2> line{
                    navMesh.allPoints[p],
                    navMesh.allPoints[q]};

                line_meshes.push_back(create_drawer_line(terrain_size, resolution, line, 0.1f));
            }
        }

        Mesh final_mesh = merge_line_meshes(line_meshes);

        int line_meshes_count = line_meshes.size();
        for (int i = 0; i < line_meshes_count; i++)
        {
            line_meshes[i].clear();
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

        vector<Mesh> line_meshes;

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

                vector<Float2> line{
                    obstacles[i].obstacleCorners[j],
                    obstacles[i].obstacleCorners[j_next]};

                line_meshes.push_back(create_drawer_line(terrain_size, resolution, line, 0.15f));
            }
        }

        Mesh final_mesh = merge_line_meshes(line_meshes);

        int line_meshes_count = line_meshes.size();
        for (int i = 0; i < line_meshes_count; i++)
        {
            line_meshes[i].clear();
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
}
