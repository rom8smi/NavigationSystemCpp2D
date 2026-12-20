#ifndef GODOT_MULTIMESH_RENDERER_HPP
#define GODOT_MULTIMESH_RENDERER_HPP

#ifndef RTS_HEADLESS
#include <godot_cpp/variant/rid.hpp>
#include <godot_cpp/variant/packed_float32_array.hpp>
#endif
#include <vector>
#include "rts/math/float3.hpp"

#ifndef RTS_HEADLESS
using namespace godot;
#endif
using namespace std;

namespace rts
{
    struct GodotMultimeshRenderer
    {
#ifndef RTS_HEADLESS
        vector<RID> multimesh_rids;
        vector<RID> instance_rids;
        vector<RID> material_rids;
        vector<PackedFloat32Array> upload_buffers;

        int create_multimesh(const RID &scenario_rid, const RID &mesh_rid);
#else
        int next_renderer_index;
        int next_material_index;

        GodotMultimeshRenderer();
        int create_multimesh(int scenario_rid, int mesh_rid);
#endif
        void allocate_data(int renderer_index, int instance_count, bool use_colors, bool use_custom_data);
        void set_visible_instances(int renderer_index, int visible_count);
        void set_buffer(int renderer_index, const vector<float> &buffer);
#ifndef RTS_HEADLESS
        int register_material(const RID &material_rid);
        void set_material_override(int renderer_index, const RID &material_rid);
#else
        int register_material(int material_rid);
        void set_material_override(int renderer_index, int material_rid);
#endif
        void set_material_override_by_index(int renderer_index, int material_index);
        void set_custom_aabb(int renderer_index, const Float3 &position, const Float3 &size);
        void set_lod_bias(int renderer_index, float bias);
        void set_ignore_culling(int renderer_index, bool ignore);
        void set_visible(int renderer_index, bool visible);
        void free_all();
    };
}

#endif
