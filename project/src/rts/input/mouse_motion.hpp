#ifndef NAVIGATION_SYSTEM_MOUSE_MOTION_HPP
#define NAVIGATION_SYSTEM_MOUSE_MOTION_HPP

#include "rts/math/float2.hpp"

namespace NavigationSystemCode
{
    struct MouseMotion
    {
        Float2 screen_position;
        bool left_mouse_button_pressed;

        MouseMotion();
        void set_position(const Float2 &position);
        void set_left_mouse_button_pressed(bool pressed);
    };
}

#endif
