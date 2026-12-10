#ifndef MULTIMESHES_SYSTEM_HPP
#define MULTIMESHES_SYSTEM_HPP

#include <vector>
#include "multimesh.hpp"
#include "rts/godot_wrapper/godot_multimesh_renderer.hpp"
#include "rts/godot_wrapper/godot_world.hpp"
#include "rts/math/float3.hpp"

using namespace std;

namespace NavigationSystemCode
{
    struct MultimeshesSystem
    {
        GodotMultimeshRenderer renderer;
        vector<Multimesh> multimeshes;
        vector<bool> should_compile_shader;

        void ready();
        int add_multimesh(const Multimesh &multimesh, bool p_should_compile_shader);
        int create_multimesh(
            GodotWorld &godot_world,
            int mesh_index,
            bool use_colors,
            bool use_custom_data,
            int instance_count_max_offset,
            bool p_should_compile_shader);
        int register_material(GodotWorld &godot_world, int world_material_index);
        void set_material_override(GodotWorld &godot_world, int multimesh_index, int material_index);
        void set_registered_material_override(int multimesh_index, int registered_material_index);
        void set_custom_aabb(int multimesh_index, const Float3 &position, const Float3 &size);
        void set_lod_bias(int multimesh_index, float bias);
        void set_ignore_culling(int multimesh_index, bool ignore);
        void set_instance_count(int multimesh_index, int count);
        void set_buffer(int multimesh_index);
        void remove_at(int multimesh_index, int index);
        void remove_by_mask(int multimesh_index, const vector<int> &mask, bool copy_old_values);
        void create_shader_compile_instances(int multimesh_index, bool use_visible_position);
        void remove_shader_compile_instances(int multimesh_index);
        void set_visible(int multimesh_index, bool visible);
        void reset(int multimesh_index);
    };
}

#endif
