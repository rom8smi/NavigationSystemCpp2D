#include "ui_color_rect.hpp"
#include "rts/math/math_utils.hpp"

namespace NavigationSystemCode
{
    void UIColorRect::create(GodotUIRenderer &ui_renderer)
    {
        canvas_item_index = ui_renderer.create_canvas_item();
        begin = Float2(0.0f, 0.0f);
        end = Float2(0.0f, 0.0f);
        color = Rgba(1.0f, 1.0f, 1.0f, 1.0f);
        is_visible = true;
    }

    void UIColorRect::set_begin(GodotUIRenderer &ui_renderer, const Float2 &p_begin)
    {
        begin = p_begin;
        redraw(ui_renderer);
    }

    void UIColorRect::set_end(GodotUIRenderer &ui_renderer, const Float2 &p_end)
    {
        end = p_end;
        redraw(ui_renderer);
    }

    void UIColorRect::set_bounds(GodotUIRenderer &ui_renderer, const Float2 &p_begin, const Float2 &p_end)
    {
        if (MathUtils::abs(begin.x - p_begin.x) <= 0.01f &&
            MathUtils::abs(begin.y - p_begin.y) <= 0.01f &&
            MathUtils::abs(end.x - p_end.x) <= 0.01f &&
            MathUtils::abs(end.y - p_end.y) <= 0.01f)
        {
            return;
        }
        begin = p_begin;
        end = p_end;
        redraw(ui_renderer);
    }

    void UIColorRect::set_color(GodotUIRenderer &ui_renderer, const Rgba &rgba)
    {
        color = rgba;
        redraw(ui_renderer);
    }

    void UIColorRect::set_name(const string &name)
    {
    }

    void UIColorRect::set_visible(GodotUIRenderer &ui_renderer, bool visible)
    {
        is_visible = visible;
        ui_renderer.set_canvas_item_visible(canvas_item_index, visible);
    }

    void UIColorRect::redraw(GodotUIRenderer &ui_renderer)
    {
        ui_renderer.draw_rect(canvas_item_index, begin, end, color);
    }
}
