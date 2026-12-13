#include "rts/godot_wrapper/godot_world.hpp"

namespace rts
{
    GodotWorld::GodotWorld()
    {
        main_component.node = nullptr;
        scenario = 1;
        terrain_mesh_instance_index = -1;
        camera_position = Float3();
        camera_rotation = Float3();
        camera_perspective = true;
        camera_fov = 60.0f;
        camera_size = 100.0f;
        camera_near = 0.05f;
        camera_far = 4000.0f;
        next_mesh_index = 0;
        next_material_index = 0;
    }

    void GodotWorld::create_world()
    {
        scenario = 1;
    }

    void GodotWorld::create_terrain(Mesh &terrain_mesh)
    {
        if (terrain_mesh_instance_index == -1)
        {
            terrain_mesh_instance_index = create_rts_mesh(terrain_mesh);
        }
    }

    void GodotWorld::create_debug_gizmo_cubes(vector<Float3> &positions)
    {
    }

    void GodotWorld::update_camera_transform()
    {
    }

    void GodotWorld::set_camera_position(const Float3 &position)
    {
        camera_position = position;
    }

    void GodotWorld::set_camera_rotation(const Float3 &rotation)
    {
        camera_rotation = rotation;
    }

    void GodotWorld::set_camera_size(float size)
    {
        camera_size = size;
    }

    Float3 GodotWorld::screen_to_world_position(const Float2 &screen_position)
    {
        return Float3(0.0f, 0.0f, 0.0f);
    }

    Float2 GodotWorld::screen_to_world_xz(const Float2 &screen_position)
    {
        return Float2(0.0f, 0.0f);
    }

    Float2 GodotWorld::world_to_screen_position(const Float3 &world_position)
    {
        return Float2(0.0f, 0.0f);
    }

    void GodotWorld::apply_scene(const Scene &scene)
    {
        camera_perspective = scene.perspective_camera;
        camera_fov = scene.camera_fov;
        camera_size = scene.camera_size;
    }

    int GodotWorld::create_quad_mesh_xz(float size_x, float size_z, bool invert)
    {
        int mesh_index = next_mesh_index;
        next_mesh_index++;
        return mesh_index;
    }

    int GodotWorld::create_box_mesh(const Float3 &size)
    {
        int mesh_index = next_mesh_index;
        next_mesh_index++;
        return mesh_index;
    }

    int GodotWorld::create_capsule_mesh(float radius, float height)
    {
        int mesh_index = next_mesh_index;
        next_mesh_index++;
        return mesh_index;
    }

    int GodotWorld::create_rts_mesh(Mesh &rts_mesh)
    {
        int mesh_index = next_mesh_index;
        next_mesh_index++;
        return mesh_index;
    }

    int GodotWorld::get_mesh_rid(int mesh_index)
    {
        return mesh_index + 1;
    }

    int GodotWorld::create_standard_material(
        const Rgba &albedo,
        bool unshaded,
        bool alpha_transparency,
        bool vertex_color_albedo,
        bool billboard_enabled,
        bool billboard_keep_scale)
    {
        int material_index = next_material_index;
        next_material_index++;
        return material_index;
    }

    int GodotWorld::get_material_rid(int material_index)
    {
        return material_index + 1;
    }

    int GodotWorld::create_mesh_instance(int mesh_index)
    {
        int instance_index = mesh_instance_positions.size();
        mesh_instance_positions.push_back(Float3());
        mesh_instance_rotations.push_back(Float3());
        mesh_instance_alive.push_back(true);
        return instance_index;
    }

    int GodotWorld::create_colored_mesh_instance(Mesh &rts_mesh, const Rgba &color)
    {
        return create_mesh_instance(0);
    }

    void GodotWorld::update_mesh_instance_transform(int instance_index)
    {
    }

    void GodotWorld::set_mesh_instance_position(int instance_index, const Float3 &position)
    {
        if (instance_index >= 0 && instance_index < (int)mesh_instance_positions.size())
        {
            mesh_instance_positions[instance_index] = position;
        }
    }

    void GodotWorld::set_mesh_instance_rotation(int instance_index, const Float3 &radians)
    {
        if (instance_index >= 0 && instance_index < (int)mesh_instance_rotations.size())
        {
            mesh_instance_rotations[instance_index] = radians;
        }
    }

    void GodotWorld::set_mesh_instance_visible(int instance_index, bool visible)
    {
    }

    void GodotWorld::set_mesh_instance_material_override(int instance_index, int material_index)
    {
    }

    void GodotWorld::destroy_mesh_instance(int instance_index)
    {
        if (instance_index >= 0 && instance_index < (int)mesh_instance_alive.size())
        {
            mesh_instance_alive[instance_index] = false;
        }
    }
}
