#ifndef NAVIGATION_SYSTEM_UI_COLOR_RECT_HPP
#define NAVIGATION_SYSTEM_UI_COLOR_RECT_HPP

#include "rts/godot_wrapper/godot_ui_renderer.hpp"
#include "rts/math/float2.hpp"
#include "rts/math/rgba.hpp"
#include <string>

using namespace std;

namespace NavigationSystemCode
{
    struct UIColorRect
    {
        int canvas_item_index;
        Float2 begin;
        Float2 end;
        Rgba color;
        bool is_visible;

        void create(GodotUIRenderer &ui_renderer);
        void set_begin(GodotUIRenderer &ui_renderer, const Float2 &p_begin);
        void set_end(GodotUIRenderer &ui_renderer, const Float2 &p_end);
        void set_bounds(GodotUIRenderer &ui_renderer, const Float2 &p_begin, const Float2 &p_end);
        void set_color(GodotUIRenderer &ui_renderer, const Rgba &rgba);
        void set_name(const string &name);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible);
        void redraw(GodotUIRenderer &ui_renderer);
    };
}

#endif
