#ifndef COLOR_RECT_UI_DIRECTIONAL_GROUP_HPP
#define COLOR_RECT_UI_DIRECTIONAL_GROUP_HPP

#include <vector>
#include "ui_color_rect.hpp"

namespace NavigationSystemCode
{
    struct ColorRectUIDirectionalGroup
    {
        vector<UIColorRect> ui_elements;
        int ui_elements_count;

        void create(GodotUIRenderer &ui_renderer, int p_ui_elements_count);
        void set_positions(GodotUIRenderer &ui_renderer, Float2 &begin, Float2 &size, Float2 &gap);
        void set_color(GodotUIRenderer &ui_renderer, Rgba &rgba);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible);
        void set_element_visible(GodotUIRenderer &ui_renderer, int index, bool visible);
        bool is_element_visible(int index);
    };
}

#endif
