#include "mouse_motion.hpp"

namespace rts
{
    MouseMotion::MouseMotion()
    {
        screen_position = Float2();
        left_mouse_button_pressed = false;
        right_mouse_button_pressed = false;
        middle_mouse_button_pressed = false;
        wheel_delta = 0.0f;
    }

    void MouseMotion::set_position(const Float2 &position)
    {
        screen_position = position;
    }

    void MouseMotion::set_left_mouse_button_pressed(bool pressed)
    {
        left_mouse_button_pressed = pressed;
    }

    void MouseMotion::set_right_mouse_button_pressed(bool pressed)
    {
        right_mouse_button_pressed = pressed;
    }

    void MouseMotion::set_middle_mouse_button_pressed(bool pressed)
    {
        middle_mouse_button_pressed = pressed;
    }

    void MouseMotion::add_wheel_delta(float delta)
    {
        wheel_delta += delta;
    }

    void MouseMotion::clear_wheel_delta()
    {
        wheel_delta = 0.0f;
    }
}
