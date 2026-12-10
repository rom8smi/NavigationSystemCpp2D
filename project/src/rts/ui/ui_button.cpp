#include "ui_button.hpp"
#include "ui_button_press_mode.hpp"

namespace NavigationSystemCode
{
    void UIButton::create()
    {
        previous_pressed = false;
        previous_mouse_pressed = false;
        just_became_visible = false;
        begin = Float2(0.0f, 0.0f);
        end = Float2(0.0f, 0.0f);
        is_visible = true;
    }

    void UIButton::set_begin(const Float2 &p_begin)
    {
        begin = p_begin;
    }

    void UIButton::set_end(const Float2 &p_end)
    {
        end = p_end;
    }

    void UIButton::set_bounds(const Float2 &p_begin, const Float2 &p_end)
    {
        begin = p_begin;
        end = p_end;
    }

    void UIButton::set_visible(bool visible)
    {
        if (visible && !is_visible)
        {
            just_became_visible = true;
        }
        is_visible = visible;
        if (!visible)
        {
            previous_pressed = false;
            just_became_visible = false;
        }
    }

    void UIButton::process(const MouseMotion &mouse_motion, int &press_mode)
    {
        if (just_became_visible)
        {
            just_became_visible = false;
            if (mouse_motion.left_mouse_button_pressed)
            {
                previous_mouse_pressed = true;
            }
        }

        bool pressed = false;
        if (is_visible && mouse_motion.left_mouse_button_pressed)
        {
            if (!previous_mouse_pressed)
            {
                pressed = is_hovered(mouse_motion.screen_position);
            }
            else if (previous_pressed)
            {
                pressed = is_hovered(mouse_motion.screen_position);
            }
        }

        if (!previous_pressed && pressed)
        {
            press_mode = UIButtonPressMode::PRESSED_DOWN;
        }
        else if (previous_pressed && !pressed)
        {
            press_mode = UIButtonPressMode::PRESSED_UP;
        }
        else if (pressed)
        {
            press_mode = UIButtonPressMode::PRESSED;
        }
        else
        {
            press_mode = UIButtonPressMode::UNPRESSED;
        }

        previous_pressed = pressed;
        previous_mouse_pressed = mouse_motion.left_mouse_button_pressed;
    }

    bool UIButton::is_hovered(const Float2 &mouse_position)
    {
        if (is_visible)
        {
            float mouse_x = mouse_position.x;
            float mouse_y = mouse_position.y;

            if (mouse_x > begin.x && mouse_x < end.x && mouse_y > begin.y && mouse_y < end.y)
            {
                return true;
            }
        }
        return false;
    }
}
