#ifndef NAVIGATION_SYSTEM_MOUSE_MOTION_HPP
#define NAVIGATION_SYSTEM_MOUSE_MOTION_HPP

#include "rts/math/float2.hpp"

namespace rts
{
    struct MouseMotion
    {
        Float2 screen_position;
        bool left_mouse_button_pressed;
        bool right_mouse_button_pressed;
        bool middle_mouse_button_pressed;
        float wheel_delta;

        MouseMotion();
        void set_position(const Float2 &position);
        void set_left_mouse_button_pressed(bool pressed);
        void set_right_mouse_button_pressed(bool pressed);
        void set_middle_mouse_button_pressed(bool pressed);
        void add_wheel_delta(float delta);
        void clear_wheel_delta();
    };
}

#endif
