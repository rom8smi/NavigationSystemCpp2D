#ifndef PLANE_NAV_MESH_DRAWER_HPP
#define PLANE_NAV_MESH_DRAWER_HPP

#include "rts/math/float2.hpp"
#include "rts/mesh/mesh.hpp"
#include "rts/godot_wrapper/godot_world.hpp"
#include "rts/navigation/nav_mesh.hpp"
#include <vector>

using namespace std;

namespace rts
{
    struct PlaneNavMeshDrawer
    {
        vector<int> walkable_mesh;
        vector<int> unwalkable_mesh;
        vector<int> obstacles_mesh;
        vector<int> tile_state_meshes;
        bool create_nav_mesh_drawers;
        bool create_obstacle_drawers;
        bool is_visible;
        Rgba walkable_mesh_color;
        Rgba unwalkable_mesh_color;
        Rgba obstacles_mesh_color;
        float line_width;

        PlaneNavMeshDrawer();
        void create_walkable_mesh_drawer(float terrain_size, int resolution, NavMesh &navMesh, GodotWorld &godot_world);
        void create_unwalkable_mesh_drawer(float terrain_size, int resolution, NavMesh &navMesh, GodotWorld &godot_world);
        void create_obstacles_mesh_drawer(float terrain_size, int resolution, vector<Obstacle> &obstacles, GodotWorld &godot_world);
        void create_tile_state_drawers(NavMesh &navMesh, float world_span, GodotWorld &godot_world);
        void add_translucent_mesh_instance(Mesh &mesh, const Rgba &color, GodotWorld &godot_world);
        static void append_flat_line_quad(Mesh &target_mesh, const Float2 &p1, const Float2 &p2, float half_width, float y_offset);
        static void append_flat_rect_quad(Mesh &target_mesh, float min_x, float max_x, float min_y, float max_y, float y_offset);
        Mesh merge_line_meshes(vector<Mesh> &line_meshes);
        Mesh create_drawer_line(float terrain_size, int resolution, vector<Float2> &points, float y_offset);
        void reset(GodotWorld &godot_world);
        void set_visible(GodotWorld &godot_world, bool visible);
        void reset_walkable_mesh_drawer(GodotWorld &godot_world);
        void reset_unwalkable_mesh_drawer(GodotWorld &godot_world);
        void reset_obstacles_mesh_drawer(GodotWorld &godot_world);
        void reset_tile_state_drawers(GodotWorld &godot_world);
    };
}

#endif
