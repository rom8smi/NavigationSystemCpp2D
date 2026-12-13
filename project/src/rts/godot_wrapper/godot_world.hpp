#ifndef GODOT_WORLD_HPP
#define GODOT_WORLD_HPP

#ifndef RTS_HEADLESS
#include <godot_cpp/classes/material.hpp>
#include <godot_cpp/classes/mesh.hpp>
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/procedural_sky_material.hpp>
#include <godot_cpp/classes/standard_material3d.hpp>
#include <godot_cpp/variant/projection.hpp>
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/transform3d.hpp>
#endif
#include <vector>
#include "godot_node_wrapper.hpp"
#include "rts/math/float2.hpp"
#include "rts/math/float3.hpp"
#include "rts/math/rgba.hpp"
#include "rts/mesh/mesh.hpp"
#include "rts/scene/scene.hpp"

#ifndef RTS_HEADLESS
using namespace godot;
#endif
using namespace std;

namespace rts
{
    struct GodotWorld
    {
        GodotNodeWrapper main_component;
#ifndef RTS_HEADLESS
        RID main_viewport;
        RID scenario;
        bool owns_scenario;
        RID camera;
        RID sky;
        RID environment;
        RID directional_light;
        RID directional_light_instance;
        Ref<ProceduralSkyMaterial> procedural_sky_material;
        int terrain_mesh_instance_index;

        Float3 camera_position;
        Float3 camera_rotation;
        bool camera_perspective;
        float camera_fov;
        float camera_size;
        float camera_near;
        float camera_far;

        vector<Ref<godot::Mesh>> meshes;
        vector<Ref<godot::Material>> kept_materials;
        vector<RID> material_rids;

        vector<RID> mesh_instance_rids;
        vector<Float3> mesh_instance_positions;
        vector<Float3> mesh_instance_rotations;
        vector<bool> mesh_instance_alive;

        GodotWorld();
        GodotWorld(Node *p_main_component);
#else
        int scenario;
        int terrain_mesh_instance_index;

        Float3 camera_position;
        Float3 camera_rotation;
        bool camera_perspective;
        float camera_fov;
        float camera_size;
        float camera_near;
        float camera_far;

        int next_mesh_index;
        int next_material_index;

        vector<Float3> mesh_instance_positions;
        vector<Float3> mesh_instance_rotations;
        vector<bool> mesh_instance_alive;

        GodotWorld();
#endif
        void create_world();
        void create_terrain(Mesh &terrain_mesh);
        void create_debug_gizmo_cubes(vector<Float3> &positions);

        void update_camera_transform();
#ifndef RTS_HEADLESS
        Projection get_camera_projection();
        Transform3D get_camera_transform();
#endif
        void set_camera_position(const Float3 &position);
        void set_camera_rotation(const Float3 &rotation);
        void set_camera_size(float size);
        Float3 screen_to_world_position(const Float2 &screen_position);
        Float2 screen_to_world_xz(const Float2 &screen_position);
        Float2 world_to_screen_position(const Float3 &world_position);
        void apply_scene(const Scene &scene);

        int create_quad_mesh_xz(float size_x, float size_z, bool invert);
        int create_box_mesh(const Float3 &size);
        int create_capsule_mesh(float radius, float height);
        int create_rts_mesh(Mesh &rts_mesh);
#ifndef RTS_HEADLESS
        RID get_mesh_rid(int mesh_index);
#else
        int get_mesh_rid(int mesh_index);
#endif

#ifndef RTS_HEADLESS
        int register_material(const Ref<godot::Material> &material);
#endif
        int create_standard_material(
            const Rgba &albedo,
            bool unshaded,
            bool alpha_transparency,
            bool vertex_color_albedo,
            bool billboard_enabled,
            bool billboard_keep_scale);
#ifndef RTS_HEADLESS
        RID get_material_rid(int material_index);
#else
        int get_material_rid(int material_index);
#endif

        int create_mesh_instance(int mesh_index);
        int create_colored_mesh_instance(Mesh &rts_mesh, const Rgba &color);
        void update_mesh_instance_transform(int instance_index);
        void set_mesh_instance_position(int instance_index, const Float3 &position);
        void set_mesh_instance_rotation(int instance_index, const Float3 &radians);
        void set_mesh_instance_visible(int instance_index, bool visible);
        void set_mesh_instance_material_override(int instance_index, int material_index);
        void destroy_mesh_instance(int instance_index);
    };
}

#endif
