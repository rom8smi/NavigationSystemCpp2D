#include "multimesh.hpp"

namespace NavigationSystemCode
{
    Multimesh::Multimesh()
    {
        renderer_index = -1;
        start_index = 0;
        update_count = 0;
        use_colors = false;
        use_custom_data = false;
        total_instance_count = 0;
        instance_count = 0;
        buffer_count = 0;
        total_buffer_count = 0;
        buffer_chunk_size = 12;
        buffer_dirty = false;
        instance_count_max_offset = 10;
    }

    void Multimesh::init(int p_renderer_index, bool p_use_colors, bool p_use_custom_data, int p_instance_count_max_offset)
    {
        renderer_index = p_renderer_index;
        use_colors = p_use_colors;
        use_custom_data = p_use_custom_data;
        instance_count_max_offset = p_instance_count_max_offset;
        instance_count = 0;
        update_buffer_chunk_size();
    }

    void Multimesh::set_use_colors(bool value)
    {
        use_colors = value;
        update_buffer_chunk_size();
    }

    void Multimesh::set_use_custom_data(bool value)
    {
        use_custom_data = value;
        update_buffer_chunk_size();
    }

    int Multimesh::get_used_instance_count()
    {
        return instance_count - start_index;
    }

    void Multimesh::set_instance_count(GodotMultimeshRenderer &renderer, int count)
    {
        instance_count = start_index + count;
        int old_total_instance_count = total_instance_count;
        total_instance_count = get_instance_count_max_offset(instance_count);

        if (old_total_instance_count != total_instance_count)
        {
            renderer.allocate_data(renderer_index, total_instance_count, use_colors, use_custom_data);
        }
        renderer.set_visible_instances(renderer_index, instance_count);
    }

    void Multimesh::update_instance_position(int index, const Float3 &position)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;

        buffer[start_offset + 3] = position.x;
        buffer[start_offset + 7] = position.y;
        buffer[start_offset + 11] = position.z;
        buffer_dirty = true;
    }

    void Multimesh::add_to_instance_position_y(int index, float dy)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;
        buffer[start_offset + 7] += dy;
        buffer_dirty = true;
    }

    void Multimesh::update_instance_basis(int index, const Float3x3 &basis)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;

        buffer[start_offset] = basis.xx;
        buffer[start_offset + 1] = basis.xy;
        buffer[start_offset + 2] = basis.xz;

        buffer[start_offset + 4] = basis.yx;
        buffer[start_offset + 5] = basis.yy;
        buffer[start_offset + 6] = basis.yz;

        buffer[start_offset + 8] = basis.zx;
        buffer[start_offset + 9] = basis.zy;
        buffer[start_offset + 10] = basis.zz;

        buffer_dirty = true;
    }

    void Multimesh::update_instance_position_basis(int index, const Float3 &position, const Float3x3 &basis)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;

        buffer[start_offset] = basis.xx;
        buffer[start_offset + 1] = basis.xy;
        buffer[start_offset + 2] = basis.xz;
        buffer[start_offset + 3] = position.x;

        buffer[start_offset + 4] = basis.yx;
        buffer[start_offset + 5] = basis.yy;
        buffer[start_offset + 6] = basis.yz;
        buffer[start_offset + 7] = position.y;

        buffer[start_offset + 8] = basis.zx;
        buffer[start_offset + 9] = basis.zy;
        buffer[start_offset + 10] = basis.zz;
        buffer[start_offset + 11] = position.z;

        buffer_dirty = true;
    }

    void Multimesh::update_instance_color(int index, const Rgba &color)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;

        buffer[start_offset + 12] = color.r;
        buffer[start_offset + 13] = color.g;
        buffer[start_offset + 14] = color.b;
        buffer[start_offset + 15] = color.a;

        buffer_dirty = true;
    }

    void Multimesh::update_instance_color_alpha(int index, float alpha)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;
        buffer[start_offset + 15] = alpha;
        buffer_dirty = true;
    }

    void Multimesh::update_instance_custom_data(int index, const Rgba &custom_data)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;

        buffer[start_offset + 16] = custom_data.r;
        buffer[start_offset + 17] = custom_data.g;
        buffer[start_offset + 18] = custom_data.b;
        buffer[start_offset + 19] = custom_data.a;

        buffer_dirty = true;
    }

    void Multimesh::update_instance_custom_data_alpha(int index, float custom_data_alpha)
    {
        int start_offset = (start_index + index) * buffer_chunk_size;
        buffer[start_offset + 19] = custom_data_alpha;
        buffer_dirty = true;
    }

    void Multimesh::add_instance_to_buffer()
    {
        int old_buffer_count = buffer_count;
        resize_buffer(old_buffer_count + buffer_chunk_size);

        for (int i = 0; i < buffer_chunk_size; i++)
        {
            buffer[old_buffer_count + i] = 0.0f;
        }
        buffer_dirty = true;
    }

    void Multimesh::clear_buffer()
    {
        resize_buffer(start_index * buffer_chunk_size);
        buffer_dirty = true;
    }

    void Multimesh::resize_buffer(int size)
    {
        buffer_count = size;
        int old_total_buffer_count = total_buffer_count;
        total_buffer_count = get_instance_count_max_offset(buffer_count / buffer_chunk_size) * buffer_chunk_size;

        if (old_total_buffer_count != total_buffer_count)
        {
            buffer.resize(total_buffer_count);
        }
    }

    void Multimesh::set_buffer(GodotMultimeshRenderer &renderer)
    {
        if (instance_count > 0)
        {
            renderer.set_buffer(renderer_index, buffer);
        }
        buffer_dirty = false;
    }

    void Multimesh::update_buffer_chunk_size()
    {
        buffer_chunk_size = 12;
        if (use_colors)
        {
            buffer_chunk_size += 4;
        }
        if (use_custom_data)
        {
            buffer_chunk_size += 4;
        }
    }

    void Multimesh::remove_at(GodotMultimeshRenderer &renderer, int index)
    {
        int new_index = 0;
        int used_instance_count = get_used_instance_count();

        for (int i = 0; i < used_instance_count; i++)
        {
            int old_instance_index = i + start_index;
            int new_instance_index = new_index + start_index;

            if (i != index)
            {
                int buffer_start_old = old_instance_index * buffer_chunk_size;
                int buffer_start_new = new_instance_index * buffer_chunk_size;

                for (int j = 0; j < buffer_chunk_size; j++)
                {
                    buffer[buffer_start_new + j] = buffer[buffer_start_old + j];
                }

                new_index++;
            }
        }

        resize_buffer((new_index + start_index) * buffer_chunk_size);
        set_instance_count(renderer, new_index);
    }

    void Multimesh::remove_by_mask(GodotMultimeshRenderer &renderer, const vector<int> &mask, bool copy_old_values)
    {
        int new_index = 0;
        int used_instance_count = get_used_instance_count();

        for (int i = 0; i < used_instance_count; i++)
        {
            int old_instance_index = i + start_index;
            int new_instance_index = new_index + start_index;

            if (mask[i] != -1)
            {
                if (copy_old_values)
                {
                    int buffer_start_old = old_instance_index * buffer_chunk_size;
                    int buffer_start_new = new_instance_index * buffer_chunk_size;

                    for (int j = 0; j < buffer_chunk_size; j++)
                    {
                        buffer[buffer_start_new + j] = buffer[buffer_start_old + j];
                    }
                }

                new_index++;
            }
        }

        resize_buffer((new_index + start_index) * buffer_chunk_size);
        set_instance_count(renderer, new_index);
    }

    int Multimesh::get_instance_count_max_offset(int new_count)
    {
        int result = ((int)((1.0f * (new_count - 1)) / instance_count_max_offset) + 1) * instance_count_max_offset;
        return result;
    }

    void Multimesh::create_shader_compile_instances(GodotMultimeshRenderer &renderer, bool use_visible_position)
    {
        Float3 position;
        if (use_visible_position)
        {
            position = Float3(1404.0f, 70.0f, 1484.0f);
        }
        else
        {
            position = Float3(1004.0f, 70.0f, 1484.0f);
        }

        set_instance_count(renderer, 1);
        clear_buffer();
        add_instance_to_buffer();

        Float3x3 basis;
        Float3 euler_rotation = Float3(0.0f, 0.0f, 0.0f);
        basis.set_euler(euler_rotation);

        update_instance_position_basis(0, position, basis);

        if (use_colors)
        {
            Rgba color = Rgba(1.0f, 1.0f, 1.0f, 1.0f);
            update_instance_color(0, color);
        }

        if (use_custom_data)
        {
            Rgba custom_data = Rgba(1.0f, 1.0f, 1.0f, 0.0f);
            update_instance_custom_data(0, custom_data);
        }

        set_buffer(renderer);
        start_index = 1;
        update_count = 0;
    }

    void Multimesh::remove_shader_compile_instances(GodotMultimeshRenderer &renderer)
    {
        if (update_count < 2)
        {
            update_count++;
        }
        else if (start_index > 0)
        {
            int start_offset = start_index * buffer_chunk_size;
            int new_buffer_size = instance_count * buffer_chunk_size - start_offset;

            for (int i = 0; i < new_buffer_size; i++)
            {
                buffer[i] = buffer[i + start_offset];
            }

            resize_buffer(new_buffer_size);
            int old_start_index = start_index;
            start_index = 0;
            set_instance_count(renderer, instance_count - old_start_index);

            set_buffer(renderer);
        }
    }

    void Multimesh::set_visible(GodotMultimeshRenderer &renderer, bool visible)
    {
        renderer.set_visible(renderer_index, visible);
    }

    void Multimesh::reset(GodotMultimeshRenderer &renderer)
    {
        resize_buffer(start_index * buffer_chunk_size);
        set_instance_count(renderer, 0);
    }
}
