#include "ui_slider.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/math/rgba_presets.hpp"

namespace rts
{
    UISlider::UISlider()
    {
        begin = Float2(0.0f, 0.0f);
        end = Float2(0.0f, 0.0f);
        track_left = 0.0f;
        track_right = 0.0f;
        track_center_y = 0.0f;
        track_height = 4.0f;
        handle_width = 10.0f;
        handle_height = 12.0f;
        min_step = 0;
        max_step = 1;
        current_step = 0;
        is_visible = true;
        is_dragging = false;
        previous_mouse_pressed = false;
    }

    void UISlider::create(
        GodotUIRenderer &ui_renderer,
        int p_min_step,
        int p_max_step,
        int p_initial_step)
    {
        min_step = p_min_step;
        max_step = p_max_step;
        if (max_step <= min_step)
        {
            max_step = min_step + 1;
        }
        current_step = MathUtils::clamp(p_initial_step, min_step, max_step);
        is_visible = true;
        is_dragging = false;
        previous_mouse_pressed = false;

        background_rect.create(ui_renderer);
        background_rect.set_color(ui_renderer, Rgba(0.8f, 0.8f, 0.8f, 1.0f));

        track_rect.create(ui_renderer);
        track_rect.set_color(ui_renderer, Rgba(0.45f, 0.45f, 0.45f, 1.0f));

        fill_rect.create(ui_renderer);
        fill_rect.set_color(ui_renderer, Rgba(0.35f, 0.62f, 0.92f, 1.0f));

        handle_rect.create(ui_renderer);
        handle_rect.set_color(ui_renderer, Rgba(0.2f, 0.35f, 0.55f, 1.0f));

        label.create(ui_renderer);
        label.set_use_text_bbcode(ui_renderer, true);
        label.set_vertical_alignment_center(ui_renderer);
        label.set_text_color(ui_renderer, RgbaPresets::black());
    }

    void UISlider::set_bounds(
        GodotUIRenderer &ui_renderer,
        const Float2 &p_begin,
        const Float2 &p_end,
        int font_size)
    {
        begin = p_begin;
        end = p_end;

        float width = end.x - begin.x;
        float height = end.y - begin.y;

        background_rect.set_bounds(ui_renderer, begin, end);

        Float2 label_end = Float2(end.x, begin.y + 0.5f * height);
        label.set_bounds(ui_renderer, begin, label_end);
        label.set_font_size(ui_renderer, font_size);

        float pad_x = 0.06f * width;
        track_left = begin.x + pad_x;
        track_right = end.x - pad_x;
        if (track_right < track_left + 1.0f)
        {
            track_right = track_left + 1.0f;
        }

        track_center_y = begin.y + 0.75f * height;
        track_height = MathUtils::max(4.0f, 0.14f * height);
        float knob_size = MathUtils::max(12.0f, 0.36f * height);
        handle_width = knob_size;
        handle_height = knob_size;

        float half_track_h = 0.5f * track_height;
        track_rect.set_bounds(
            ui_renderer,
            Float2(track_left, track_center_y - half_track_h),
            Float2(track_right, track_center_y + half_track_h));

        update_handle_visuals(ui_renderer);
    }

    void UISlider::set_label(GodotUIRenderer &ui_renderer, const string &text)
    {
        label.set_text(ui_renderer, text);
    }

    void UISlider::set_step(GodotUIRenderer &ui_renderer, int step)
    {
        current_step = MathUtils::clamp(step, min_step, max_step);
        update_handle_visuals(ui_renderer);
    }

    void UISlider::set_visible(GodotUIRenderer &ui_renderer, bool visible)
    {
        is_visible = visible;
        background_rect.set_visible(ui_renderer, visible);
        track_rect.set_visible(ui_renderer, visible);
        fill_rect.set_visible(ui_renderer, visible);
        handle_rect.set_visible(ui_renderer, visible);
        label.set_visible(ui_renderer, visible);

        if (!visible)
        {
            is_dragging = false;
        }
    }

    bool UISlider::is_hovered(const Float2 &mouse_position)
    {
        if (!is_visible)
        {
            return false;
        }

        return mouse_position.x >= begin.x &&
               mouse_position.x <= end.x &&
               mouse_position.y >= begin.y &&
               mouse_position.y <= end.y;
    }

    bool UISlider::is_interacting(const Float2 &mouse_position)
    {
        if (!is_visible)
        {
            return false;
        }

        return is_dragging || is_hovered(mouse_position);
    }

    bool UISlider::process(GodotUIRenderer &ui_renderer, const MouseMotion &mouse_motion)
    {
        if (!is_visible)
        {
            previous_mouse_pressed = mouse_motion.left_mouse_button_pressed;
            is_dragging = false;
            return false;
        }

        bool changed = false;

        if (!previous_mouse_pressed &&
            mouse_motion.left_mouse_button_pressed &&
            is_hovered(mouse_motion.screen_position))
        {
            is_dragging = true;
        }

        if (!mouse_motion.left_mouse_button_pressed)
        {
            is_dragging = false;
        }

        if (is_dragging)
        {
            float span = track_right - track_left;
            if (span > 0.001f)
            {
                float t = MathUtils::clamp01((mouse_motion.screen_position.x - track_left) / span);
                int new_step = min_step + MathUtils::round_to_int(t * (float)(max_step - min_step));
                new_step = MathUtils::clamp(new_step, min_step, max_step);
                if (new_step != current_step)
                {
                    set_step(ui_renderer, new_step);
                    changed = true;
                }
            }
        }
        else if (is_hovered(mouse_motion.screen_position))
        {
            if (mouse_motion.wheel_delta > 0.001f || mouse_motion.wheel_delta < -0.001f)
            {
                int delta_step = mouse_motion.wheel_delta > 0.0f ? 1 : -1;
                int new_step = MathUtils::clamp(current_step + delta_step, min_step, max_step);
                if (new_step != current_step)
                {
                    set_step(ui_renderer, new_step);
                    changed = true;
                }
            }
        }

        previous_mouse_pressed = mouse_motion.left_mouse_button_pressed;
        return changed;
    }

    void UISlider::update_handle_visuals(GodotUIRenderer &ui_renderer)
    {
        float denom = (float)(max_step - min_step);
        float t = 0.0f;
        if (denom > 0.0f)
        {
            t = MathUtils::clamp01((float)(current_step - min_step) / denom);
        }

        float handle_x = track_left + t * (track_right - track_left);
        float half_track_h = 0.5f * track_height;
        float half_handle_w = 0.5f * handle_width;
        float half_handle_h = 0.5f * handle_height;

        fill_rect.set_bounds(
            ui_renderer,
            Float2(track_left, track_center_y - half_track_h),
            Float2(handle_x, track_center_y + half_track_h));

        handle_rect.set_bounds(
            ui_renderer,
            Float2(handle_x - half_handle_w, track_center_y - half_handle_h),
            Float2(handle_x + half_handle_w, track_center_y + half_handle_h));
    }
}
