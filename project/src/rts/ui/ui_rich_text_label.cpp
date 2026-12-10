#include "ui_rich_text_label.hpp"
#include "rts/math/math_utils.hpp"

namespace NavigationSystemCode
{
    void UIRichTextLabel::create(GodotUIRenderer &ui_renderer)
    {
        canvas_item_index = ui_renderer.create_canvas_item();
        layout_paragraph_index = ui_renderer.create_text_paragraph();
        draw_paragraph_index = ui_renderer.create_text_paragraph();
        begin = Float2(0.0f, 0.0f);
        end = Float2(0.0f, 0.0f);
        text = "";
        text_color = Rgba(1.0f, 1.0f, 1.0f, 1.0f);
        font_size = 16;
        visible_characters = -1;
        use_bbcode = false;
        horizontal_alignment = GodotUIRenderer::ALIGN_LEFT;
        vertical_alignment = GodotUIRenderer::ALIGN_TOP;
        is_visible = true;
    }

    void UIRichTextLabel::set_begin(GodotUIRenderer &ui_renderer, const Float2 &p_begin)
    {
        begin = p_begin;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_end(GodotUIRenderer &ui_renderer, const Float2 &p_end)
    {
        end = p_end;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_bounds(GodotUIRenderer &ui_renderer, const Float2 &p_begin, const Float2 &p_end)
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
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_text(GodotUIRenderer &ui_renderer, const string &p_text)
    {
        text = p_text;
        rebuild_and_redraw(ui_renderer);
    }

    int UIRichTextLabel::get_content_height(GodotUIRenderer &ui_renderer)
    {
        return ui_renderer.get_text_content_height(layout_paragraph_index);
    }

    void UIRichTextLabel::set_visible_characters(GodotUIRenderer &ui_renderer, int character_count)
    {
        visible_characters = character_count;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_font_size(GodotUIRenderer &ui_renderer, int p_font_size)
    {
        if (p_font_size > 0)
        {
            font_size = p_font_size;
        }
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_text_color(GodotUIRenderer &ui_renderer, const Rgba &rgba)
    {
        text_color = rgba;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_use_text_bbcode(GodotUIRenderer &ui_renderer, bool value)
    {
        use_bbcode = value;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_vertical_alignment_top(GodotUIRenderer &ui_renderer)
    {
        vertical_alignment = GodotUIRenderer::ALIGN_TOP;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_vertical_alignment_center(GodotUIRenderer &ui_renderer)
    {
        vertical_alignment = GodotUIRenderer::ALIGN_VERTICAL_CENTER;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_horizontal_alignment_left(GodotUIRenderer &ui_renderer)
    {
        horizontal_alignment = GodotUIRenderer::ALIGN_LEFT;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_horizontal_alignment_center(GodotUIRenderer &ui_renderer)
    {
        horizontal_alignment = GodotUIRenderer::ALIGN_CENTER;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_horizontal_alignment_right(GodotUIRenderer &ui_renderer)
    {
        horizontal_alignment = GodotUIRenderer::ALIGN_RIGHT;
        rebuild_and_redraw(ui_renderer);
    }

    void UIRichTextLabel::set_visible(GodotUIRenderer &ui_renderer, bool visible)
    {
        is_visible = visible;
        ui_renderer.set_canvas_item_visible(canvas_item_index, visible);
    }

    string UIRichTextLabel::parse_bbcode_alignment(
        const string &input,
        bool use_bbcode,
        int default_alignment,
        int &out_alignment)
    {
        out_alignment = default_alignment;
        if (!use_bbcode)
        {
            return input;
        }

        string center_open = "[center]";
        string center_close = "[/center]";
        if (input.size() >= center_open.size() + center_close.size() &&
            input.compare(0, center_open.size(), center_open) == 0 &&
            input.compare(input.size() - center_close.size(), center_close.size(), center_close) == 0)
        {
            out_alignment = GodotUIRenderer::ALIGN_CENTER;
            return input.substr(center_open.size(), input.size() - center_open.size() - center_close.size());
        }

        string right_open = "[right]";
        string right_close = "[/right]";
        if (input.size() >= right_open.size() + right_close.size() &&
            input.compare(0, right_open.size(), right_open) == 0 &&
            input.compare(input.size() - right_close.size(), right_close.size(), right_close) == 0)
        {
            out_alignment = GodotUIRenderer::ALIGN_RIGHT;
            return input.substr(right_open.size(), input.size() - right_open.size() - right_close.size());
        }

        return input;
    }

    void UIRichTextLabel::rebuild_and_redraw(GodotUIRenderer &ui_renderer)
    {
        int resolved_alignment = horizontal_alignment;
        string clean_text = parse_bbcode_alignment(text, use_bbcode, horizontal_alignment, resolved_alignment);

        string drawn_text = clean_text;
        if (visible_characters == 0)
        {
            drawn_text = "";
        }
        else if (visible_characters > 0 && visible_characters < (int)clean_text.size())
        {
            drawn_text = clean_text.substr(0, visible_characters);
        }

        ui_renderer.draw_text(
            canvas_item_index,
            layout_paragraph_index,
            draw_paragraph_index,
            begin,
            end,
            clean_text,
            drawn_text,
            font_size,
            text_color,
            resolved_alignment,
            vertical_alignment);
    }
}
