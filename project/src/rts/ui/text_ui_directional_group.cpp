#include "text_ui_directional_group.hpp"

namespace NavigationSystemCode
{
    void TextUIDirectionalGroup::create(GodotUIRenderer &ui_renderer, int p_ui_elements_count)
    {
        ui_elements_count = p_ui_elements_count;
        ui_elements.resize(ui_elements_count);

        for (int i = 0; i < ui_elements_count; i++)
        {
            ui_elements[i].create(ui_renderer);
        }
    }

    void TextUIDirectionalGroup::set_positions(GodotUIRenderer &ui_renderer, Float2 &begin, Float2 &size, Float2 &gap)
    {
        int element_index = 0;

        for (int i = 0; i < ui_elements_count; i++)
        {
            if (is_element_visible(i))
            {
                Float2 ui_element_begin = begin + gap * element_index;
                Float2 ui_element_end = ui_element_begin + size;

                ui_elements[i].set_begin(ui_renderer, ui_element_begin);
                ui_elements[i].set_end(ui_renderer, ui_element_end);

                element_index++;
            }
        }
    }

    void TextUIDirectionalGroup::set_text(GodotUIRenderer &ui_renderer, const string &text, int index)
    {
        ui_elements[index].set_text(ui_renderer, text);
    }

    void TextUIDirectionalGroup::set_font_size(GodotUIRenderer &ui_renderer, int font_size)
    {
        for (int i = 0; i < ui_elements_count; i++)
        {
            ui_elements[i].set_font_size(ui_renderer, font_size);
        }
    }

    void TextUIDirectionalGroup::set_text_color(GodotUIRenderer &ui_renderer, Rgba &rgba)
    {
        for (int i = 0; i < ui_elements_count; i++)
        {
            set_element_text_color(ui_renderer, i, rgba);
        }
    }

    void TextUIDirectionalGroup::set_element_text_color(GodotUIRenderer &ui_renderer, int index, Rgba &rgba)
    {
        ui_elements[index].set_text_color(ui_renderer, rgba);
    }

    void TextUIDirectionalGroup::set_use_text_bbcode(GodotUIRenderer &ui_renderer, bool value)
    {
        for (int i = 0; i < ui_elements_count; i++)
        {
            ui_elements[i].set_use_text_bbcode(ui_renderer, value);
        }
    }

    void TextUIDirectionalGroup::set_vertical_alignment_center(GodotUIRenderer &ui_renderer)
    {
        for (int i = 0; i < ui_elements_count; i++)
        {
            ui_elements[i].set_vertical_alignment_center(ui_renderer);
        }
    }

    void TextUIDirectionalGroup::set_visible(GodotUIRenderer &ui_renderer, bool visible)
    {
        for (int i = 0; i < ui_elements_count; i++)
        {
            set_element_visible(ui_renderer, i, visible);
        }
    }

    void TextUIDirectionalGroup::set_element_visible(GodotUIRenderer &ui_renderer, int index, bool visible)
    {
        ui_elements[index].set_visible(ui_renderer, visible);
    }

    bool TextUIDirectionalGroup::is_element_visible(int index)
    {
        return ui_elements[index].is_visible;
    }
}
