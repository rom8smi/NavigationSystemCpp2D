#include "multimeshes_system.hpp"

namespace NavigationSystemCode
{
    void MultimeshesSystem::ready()
    {
        renderer.free_all();
        multimeshes.clear();
        should_compile_shader.clear();
    }

    int MultimeshesSystem::add_multimesh(const Multimesh &multimesh, bool p_should_compile_shader)
    {
        int index = multimeshes.size();
        multimeshes.push_back(multimesh);
        should_compile_shader.push_back(p_should_compile_shader);
        return index;
    }

    int MultimeshesSystem::create_multimesh(
        GodotWorld &godot_world,
        int mesh_index,
        bool use_colors,
        bool use_custom_data,
        int instance_count_max_offset,
        bool p_should_compile_shader)
    {
        int renderer_index = renderer.create_multimesh(godot_world.scenario, godot_world.get_mesh_rid(mesh_index));

        Multimesh multimesh;
        multimesh.init(renderer_index, use_colors, use_custom_data, instance_count_max_offset);

        return add_multimesh(multimesh, p_should_compile_shader);
    }

    int MultimeshesSystem::register_material(GodotWorld &godot_world, int world_material_index)
    {
        return renderer.register_material(godot_world.get_material_rid(world_material_index));
    }

    void MultimeshesSystem::set_material_override(GodotWorld &godot_world, int multimesh_index, int material_index)
    {
        renderer.set_material_override(
            multimeshes[multimesh_index].renderer_index,
            godot_world.get_material_rid(material_index));
    }

    void MultimeshesSystem::set_registered_material_override(int multimesh_index, int registered_material_index)
    {
        renderer.set_material_override_by_index(
            multimeshes[multimesh_index].renderer_index,
            registered_material_index);
    }

    void MultimeshesSystem::set_custom_aabb(int multimesh_index, const Float3 &position, const Float3 &size)
    {
        renderer.set_custom_aabb(multimeshes[multimesh_index].renderer_index, position, size);
    }

    void MultimeshesSystem::set_lod_bias(int multimesh_index, float bias)
    {
        renderer.set_lod_bias(multimeshes[multimesh_index].renderer_index, bias);
    }

    void MultimeshesSystem::set_ignore_culling(int multimesh_index, bool ignore)
    {
        renderer.set_ignore_culling(multimeshes[multimesh_index].renderer_index, ignore);
    }

    void MultimeshesSystem::set_instance_count(int multimesh_index, int count)
    {
        multimeshes[multimesh_index].set_instance_count(renderer, count);
    }

    void MultimeshesSystem::set_buffer(int multimesh_index)
    {
        multimeshes[multimesh_index].set_buffer(renderer);
    }

    void MultimeshesSystem::remove_at(int multimesh_index, int index)
    {
        multimeshes[multimesh_index].remove_at(renderer, index);
    }

    void MultimeshesSystem::remove_by_mask(int multimesh_index, const vector<int> &mask, bool copy_old_values)
    {
        multimeshes[multimesh_index].remove_by_mask(renderer, mask, copy_old_values);
    }

    void MultimeshesSystem::create_shader_compile_instances(int multimesh_index, bool use_visible_position)
    {
        multimeshes[multimesh_index].create_shader_compile_instances(renderer, use_visible_position);
    }

    void MultimeshesSystem::remove_shader_compile_instances(int multimesh_index)
    {
        multimeshes[multimesh_index].remove_shader_compile_instances(renderer);
    }

    void MultimeshesSystem::set_visible(int multimesh_index, bool visible)
    {
        multimeshes[multimesh_index].set_visible(renderer, visible);
    }

    void MultimeshesSystem::reset(int multimesh_index)
    {
        multimeshes[multimesh_index].reset(renderer);
    }
}
