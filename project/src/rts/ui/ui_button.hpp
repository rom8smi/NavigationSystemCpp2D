#ifndef NAVIGATION_SYSTEM_UI_BUTTON_HPP
#define NAVIGATION_SYSTEM_UI_BUTTON_HPP

#include "rts/math/float2.hpp"
#include "rts/input/mouse_motion.hpp"

namespace NavigationSystemCode
{
    struct UIButton
    {
        bool previous_pressed;
        bool previous_mouse_pressed;
        bool just_became_visible;
        Float2 begin;
        Float2 end;
        bool is_visible;

        void create();
        void set_begin(const Float2 &p_begin);
        void set_end(const Float2 &p_end);
        void set_bounds(const Float2 &p_begin, const Float2 &p_end);
        void set_visible(bool visible);
        void process(const MouseMotion &mouse_motion, int &press_mode);
        bool is_hovered(const Float2 &mouse_position);
    };
}

#endif
