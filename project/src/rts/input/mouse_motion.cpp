#include "mouse_motion.hpp"

namespace NavigationSystemCode
{
    MouseMotion::MouseMotion()
    {
        screen_position = Float2();
        left_mouse_button_pressed = false;
    }

    void MouseMotion::set_position(const Float2 &position)
    {
        screen_position = position;
    }

    void MouseMotion::set_left_mouse_button_pressed(bool pressed)
    {
        left_mouse_button_pressed = pressed;
    }
}
