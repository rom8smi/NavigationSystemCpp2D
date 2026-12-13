#ifndef NAVIGATION_SYSTEM_UI_SLIDER_HPP
#define NAVIGATION_SYSTEM_UI_SLIDER_HPP

#include <string>
#include "rts/math/float2.hpp"
#include "rts/input/mouse_motion.hpp"
#include "ui_color_rect.hpp"
#include "ui_rich_text_label.hpp"

using namespace std;

namespace rts
{
    struct UISlider
    {
        UIColorRect background_rect;
        UIColorRect track_rect;
        UIColorRect fill_rect;
        int handle_canvas_item_index;
        Rgba handle_color;
        UIRichTextLabel label;

        Float2 begin;
        Float2 end;
        float track_left;
        float track_right;
        float track_center_y;
        float track_height;
        float handle_width;
        float handle_height;

        int min_step;
        int max_step;
        int current_step;
        bool is_visible;
        bool is_dragging;
        bool previous_mouse_pressed;

        UISlider();
        void create(
            GodotUIRenderer &ui_renderer,
            int p_min_step,
            int p_max_step,
            int p_initial_step);
        void set_bounds(
            GodotUIRenderer &ui_renderer,
            const Float2 &p_begin,
            const Float2 &p_end,
            int font_size);
        void set_label(GodotUIRenderer &ui_renderer, const string &text);
        void set_step(GodotUIRenderer &ui_renderer, int step);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible);
        bool is_hovered(const Float2 &mouse_position);
        bool is_interacting(const Float2 &mouse_position);
        bool process(GodotUIRenderer &ui_renderer, const MouseMotion &mouse_motion);
        void update_handle_visuals(GodotUIRenderer &ui_renderer);
    };
}

#endif
