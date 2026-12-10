#include "godot_multimesh_renderer.hpp"
#include <cstring>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/variant/aabb.hpp>
#include <godot_cpp/variant/vector3.hpp>

namespace NavigationSystemCode
{
    int GodotMultimeshRenderer::create_multimesh(const RID &scenario_rid, const RID &mesh_rid)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();

        RID multimesh_rid = rendering_server->multimesh_create();
        rendering_server->multimesh_set_mesh(multimesh_rid, mesh_rid);

        RID instance_rid = rendering_server->instance_create2(multimesh_rid, scenario_rid);

        int renderer_index = multimesh_rids.size();
        multimesh_rids.push_back(multimesh_rid);
        instance_rids.push_back(instance_rid);
        upload_buffers.push_back(PackedFloat32Array());

        return renderer_index;
    }

    void GodotMultimeshRenderer::allocate_data(int renderer_index, int instance_count, bool use_colors, bool use_custom_data)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->multimesh_allocate_data(
            multimesh_rids[renderer_index],
            instance_count,
            RenderingServer::MULTIMESH_TRANSFORM_3D,
            use_colors,
            use_custom_data,
            false);
    }

    void GodotMultimeshRenderer::set_visible_instances(int renderer_index, int visible_count)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->multimesh_set_visible_instances(multimesh_rids[renderer_index], visible_count);
    }

    void GodotMultimeshRenderer::set_buffer(int renderer_index, const vector<float> &buffer)
    {
        int buffer_size = buffer.size();
        if (buffer_size == 0)
        {
            return;
        }

        if (upload_buffers[renderer_index].size() != buffer_size)
        {
            upload_buffers[renderer_index].resize(buffer_size);
        }

        memcpy(upload_buffers[renderer_index].ptrw(), buffer.data(), (size_t)buffer_size * sizeof(float));

        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->multimesh_set_buffer(multimesh_rids[renderer_index], upload_buffers[renderer_index]);
    }

    int GodotMultimeshRenderer::register_material(const RID &material_rid)
    {
        int material_index = material_rids.size();
        material_rids.push_back(material_rid);
        return material_index;
    }

    void GodotMultimeshRenderer::set_material_override(int renderer_index, const RID &material_rid)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_geometry_set_material_override(instance_rids[renderer_index], material_rid);
    }

    void GodotMultimeshRenderer::set_material_override_by_index(int renderer_index, int material_index)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_geometry_set_material_override(instance_rids[renderer_index], material_rids[material_index]);
    }

    void GodotMultimeshRenderer::set_custom_aabb(int renderer_index, const Float3 &position, const Float3 &size)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_set_custom_aabb(
            instance_rids[renderer_index],
            AABB(Vector3(position.x, position.y, position.z), Vector3(size.x, size.y, size.z)));
    }

    void GodotMultimeshRenderer::set_lod_bias(int renderer_index, float bias)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_geometry_set_lod_bias(instance_rids[renderer_index], bias);
    }

    void GodotMultimeshRenderer::set_ignore_culling(int renderer_index, bool ignore)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_set_ignore_culling(instance_rids[renderer_index], ignore);
    }

    void GodotMultimeshRenderer::set_visible(int renderer_index, bool visible)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_set_visible(instance_rids[renderer_index], visible);
    }

    void GodotMultimeshRenderer::free_all()
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();

        int instances_count = instance_rids.size();
        for (int i = 0; i < instances_count; i++)
        {
            if (instance_rids[i].is_valid())
            {
                rendering_server->free_rid(instance_rids[i]);
            }
        }

        int multimeshes_count = multimesh_rids.size();
        for (int i = 0; i < multimeshes_count; i++)
        {
            if (multimesh_rids[i].is_valid())
            {
                rendering_server->free_rid(multimesh_rids[i]);
            }
        }

        instance_rids.clear();
        multimesh_rids.clear();
        material_rids.clear();
        upload_buffers.clear();
    }
}
