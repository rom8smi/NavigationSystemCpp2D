#ifndef TEXT_UI_DIRECTIONAL_GROUP_HPP
#define TEXT_UI_DIRECTIONAL_GROUP_HPP

#include <vector>
#include "ui_rich_text_label.hpp"

namespace NavigationSystemCode
{
    struct TextUIDirectionalGroup
    {
        vector<UIRichTextLabel> ui_elements;
        int ui_elements_count;

        void create(GodotUIRenderer &ui_renderer, int p_ui_elements_count);
        void set_positions(GodotUIRenderer &ui_renderer, Float2 &begin, Float2 &size, Float2 &gap);
        void set_text(GodotUIRenderer &ui_renderer, const string &text, int index);
        void set_font_size(GodotUIRenderer &ui_renderer, int font_size);
        void set_text_color(GodotUIRenderer &ui_renderer, Rgba &rgba);
        void set_element_text_color(GodotUIRenderer &ui_renderer, int index, Rgba &rgba);
        void set_use_text_bbcode(GodotUIRenderer &ui_renderer, bool value);
        void set_vertical_alignment_center(GodotUIRenderer &ui_renderer);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible);
        void set_element_visible(GodotUIRenderer &ui_renderer, int index, bool visible);
        bool is_element_visible(int index);
    };
}

#endif
