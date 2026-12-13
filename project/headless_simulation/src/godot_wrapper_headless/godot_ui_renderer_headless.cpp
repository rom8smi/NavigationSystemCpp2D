#include "rts/godot_wrapper/godot_ui_renderer.hpp"

namespace rts
{
    GodotUIRenderer::GodotUIRenderer()
    {
        next_draw_index = 0;
        next_canvas_item_index = 0;
        next_text_paragraph_index = 0;
    }

    void GodotUIRenderer::create(void *p_main_component)
    {
    }

    int GodotUIRenderer::create_canvas_item()
    {
        int canvas_item_index = next_canvas_item_index;
        next_canvas_item_index++;
        return canvas_item_index;
    }

    void GodotUIRenderer::set_canvas_item_visible(int canvas_item_index, bool visible)
    {
    }

    void GodotUIRenderer::clear_canvas_item(int canvas_item_index)
    {
    }

    void GodotUIRenderer::draw_rect(
        int canvas_item_index,
        const Float2 &begin,
        const Float2 &end,
        const Rgba &color)
    {
    }

    void GodotUIRenderer::draw_circle(
        int canvas_item_index,
        const Float2 &center,
        float radius,
        const Rgba &color)
    {
    }

    int GodotUIRenderer::create_text_paragraph()
    {
        int paragraph_index = next_text_paragraph_index;
        next_text_paragraph_index++;
        return paragraph_index;
    }

    int GodotUIRenderer::get_text_content_height(int paragraph_index)
    {
        return 0;
    }

    void GodotUIRenderer::draw_text(
        int canvas_item_index,
        int layout_paragraph_index,
        int draw_paragraph_index,
        const Float2 &begin,
        const Float2 &end,
        const string &text,
        const string &drawn_text,
        int font_size,
        const Rgba &color,
        int horizontal_alignment,
        int vertical_alignment)
    {
    }
}
