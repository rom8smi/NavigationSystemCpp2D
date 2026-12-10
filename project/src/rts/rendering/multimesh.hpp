#ifndef MULTIMESH_HPP
#define MULTIMESH_HPP

#include <vector>
#include "rts/math/float3.hpp"
#include "rts/math/float_3x3.hpp"
#include "rts/math/rgba.hpp"
#include "rts/godot_wrapper/godot_multimesh_renderer.hpp"

using namespace std;

namespace NavigationSystemCode
{
    struct Multimesh
    {
        int renderer_index;
        int start_index;
        int update_count;
        bool use_colors;
        bool use_custom_data;
        int total_instance_count;
        int instance_count;
        int buffer_count;
        int total_buffer_count;
        vector<float> buffer;
        int buffer_chunk_size;
        bool buffer_dirty;
        int instance_count_max_offset;

        Multimesh();
        void init(int p_renderer_index, bool p_use_colors, bool p_use_custom_data, int p_instance_count_max_offset);
        void set_use_colors(bool value);
        void set_use_custom_data(bool value);
        int get_used_instance_count();
        void set_instance_count(GodotMultimeshRenderer &renderer, int count);
        void update_instance_position(int index, const Float3 &position);
        void add_to_instance_position_y(int index, float dy);
        void update_instance_basis(int index, const Float3x3 &basis);
        void update_instance_position_basis(int index, const Float3 &position, const Float3x3 &basis);
        void update_instance_color(int index, const Rgba &color);
        void update_instance_color_alpha(int index, float alpha);
        void update_instance_custom_data(int index, const Rgba &custom_data);
        void update_instance_custom_data_alpha(int index, float custom_data_alpha);
        void add_instance_to_buffer();
        void clear_buffer();
        void resize_buffer(int size);
        void set_buffer(GodotMultimeshRenderer &renderer);
        void update_buffer_chunk_size();
        void remove_at(GodotMultimeshRenderer &renderer, int index);
        void remove_by_mask(GodotMultimeshRenderer &renderer, const vector<int> &mask, bool copy_old_values);
        int get_instance_count_max_offset(int new_count);
        void create_shader_compile_instances(GodotMultimeshRenderer &renderer, bool use_visible_position);
        void remove_shader_compile_instances(GodotMultimeshRenderer &renderer);
        void set_visible(GodotMultimeshRenderer &renderer, bool visible);
        void reset(GodotMultimeshRenderer &renderer);
    };
}

#endif
