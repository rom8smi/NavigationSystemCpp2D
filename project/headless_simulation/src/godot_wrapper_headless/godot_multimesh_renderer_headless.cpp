#include "rts/godot_wrapper/godot_multimesh_renderer.hpp"

namespace rts
{
    GodotMultimeshRenderer::GodotMultimeshRenderer()
    {
        next_renderer_index = 0;
        next_material_index = 0;
    }

    int GodotMultimeshRenderer::create_multimesh(int scenario_rid, int mesh_rid)
    {
        int renderer_index = next_renderer_index;
        next_renderer_index++;
        return renderer_index;
    }

    void GodotMultimeshRenderer::allocate_data(int renderer_index, int instance_count, bool use_colors, bool use_custom_data)
    {
    }

    void GodotMultimeshRenderer::set_visible_instances(int renderer_index, int visible_count)
    {
    }

    void GodotMultimeshRenderer::set_buffer(int renderer_index, const vector<float> &buffer)
    {
    }

    int GodotMultimeshRenderer::register_material(int material_rid)
    {
        int material_index = next_material_index;
        next_material_index++;
        return material_index;
    }

    void GodotMultimeshRenderer::set_material_override(int renderer_index, int material_rid)
    {
    }

    void GodotMultimeshRenderer::set_material_override_by_index(int renderer_index, int material_index)
    {
    }

    void GodotMultimeshRenderer::set_custom_aabb(int renderer_index, const Float3 &position, const Float3 &size)
    {
    }

    void GodotMultimeshRenderer::set_lod_bias(int renderer_index, float bias)
    {
    }

    void GodotMultimeshRenderer::set_ignore_culling(int renderer_index, bool ignore)
    {
    }

    void GodotMultimeshRenderer::set_visible(int renderer_index, bool visible)
    {
    }

    void GodotMultimeshRenderer::free_all()
    {
        next_renderer_index = 0;
        next_material_index = 0;
    }
}
