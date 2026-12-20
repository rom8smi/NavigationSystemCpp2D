#include "godot_ui_renderer.hpp"
#include "godot_utils.hpp"
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/text_server.hpp>
#include <godot_cpp/classes/theme_db.hpp>
#include <godot_cpp/variant/rect2.hpp>

namespace rts
{
    void GodotUIRenderer::create(Node *p_main_component)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        canvas_items.clear();
        text_paragraphs.clear();

        canvas = rendering_server->canvas_create();
        RID viewport_rid = p_main_component->get_viewport()->get_viewport_rid();
        rendering_server->viewport_attach_canvas(viewport_rid, canvas);
        rendering_server->viewport_set_canvas_stacking(viewport_rid, canvas, 1, 0);
        next_draw_index = 0;
    }

    int GodotUIRenderer::create_canvas_item()
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        RID item = rendering_server->canvas_item_create();
        rendering_server->canvas_item_set_parent(item, canvas);
        rendering_server->canvas_item_set_draw_index(item, next_draw_index);
        next_draw_index++;

        int index = canvas_items.size();
        canvas_items.push_back(item);
        return index;
    }

    void GodotUIRenderer::set_canvas_item_visible(int canvas_item_index, bool visible)
    {
        if (canvas_item_index < 0 || canvas_item_index >= (int)canvas_items.size())
        {
            return;
        }
        RenderingServer::get_singleton()->canvas_item_set_visible(canvas_items[canvas_item_index], visible);
    }

    void GodotUIRenderer::clear_canvas_item(int canvas_item_index)
    {
        if (canvas_item_index < 0 || canvas_item_index >= (int)canvas_items.size())
        {
            return;
        }
        RenderingServer::get_singleton()->canvas_item_clear(canvas_items[canvas_item_index]);
    }

    void GodotUIRenderer::draw_rect(
        int canvas_item_index,
        const Float2 &begin,
        const Float2 &end,
        const Rgba &color)
    {
        if (canvas_item_index < 0 || canvas_item_index >= (int)canvas_items.size())
        {
            return;
        }

        RenderingServer *rendering_server = RenderingServer::get_singleton();
        RID item = canvas_items[canvas_item_index];
        rendering_server->canvas_item_clear(item);

        float width = end.x - begin.x;
        float height = end.y - begin.y;
        if (width > 0.0f && height > 0.0f)
        {
            Rect2 rect(begin.x, begin.y, width, height);
            rendering_server->canvas_item_add_rect(item, rect, GodotUtils::to_color(color), false);
        }
    }

    void GodotUIRenderer::draw_circle(
        int canvas_item_index,
        const Float2 &center,
        float radius,
        const Rgba &color)
    {
        if (canvas_item_index < 0 || canvas_item_index >= (int)canvas_items.size())
        {
            return;
        }

        RenderingServer *rendering_server = RenderingServer::get_singleton();
        RID item = canvas_items[canvas_item_index];
        rendering_server->canvas_item_clear(item);

        if (radius > 0.0f)
        {
            rendering_server->canvas_item_add_circle(
                item,
                Vector2(center.x, center.y),
                radius,
                GodotUtils::to_color(color),
                true);
        }
    }

    int GodotUIRenderer::create_text_paragraph()
    {
        Ref<TextParagraph> paragraph;
        paragraph.instantiate();
        int index = text_paragraphs.size();
        text_paragraphs.push_back(paragraph);
        return index;
    }

    HorizontalAlignment GodotUIRenderer::to_godot_horizontal_alignment(int alignment)
    {
        if (alignment == ALIGN_CENTER)
        {
            return HorizontalAlignment::HORIZONTAL_ALIGNMENT_CENTER;
        }
        if (alignment == ALIGN_RIGHT)
        {
            return HorizontalAlignment::HORIZONTAL_ALIGNMENT_RIGHT;
        }
        return HorizontalAlignment::HORIZONTAL_ALIGNMENT_LEFT;
    }

    int GodotUIRenderer::get_text_content_height(int paragraph_index)
    {
        if (paragraph_index < 0 || paragraph_index >= (int)text_paragraphs.size())
        {
            return 0;
        }

        return (int)(text_paragraphs[paragraph_index]->get_size().y + 0.999f);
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
        if (canvas_item_index < 0 || canvas_item_index >= (int)canvas_items.size() ||
            layout_paragraph_index < 0 || layout_paragraph_index >= (int)text_paragraphs.size() ||
            draw_paragraph_index < 0 || draw_paragraph_index >= (int)text_paragraphs.size())
        {
            return;
        }

        RenderingServer *rendering_server = RenderingServer::get_singleton();
        RID item = canvas_items[canvas_item_index];
        rendering_server->canvas_item_clear(item);

        Ref<Font> resolved_font = ThemeDB::get_singleton()->get_fallback_font();
        float width = end.x - begin.x;
        float height = end.y - begin.y;
        float layout_width = width;
        if (layout_width <= 0.0f)
        {
            layout_width = 1.0f;
        }

        HorizontalAlignment godot_alignment = to_godot_horizontal_alignment(horizontal_alignment);

        text_paragraphs[layout_paragraph_index]->clear();
        text_paragraphs[layout_paragraph_index]->set_alignment(godot_alignment);
        text_paragraphs[layout_paragraph_index]->set_break_flags(TextServer::BREAK_WORD_BOUND | TextServer::BREAK_MANDATORY);
        text_paragraphs[layout_paragraph_index]->set_width(layout_width);
        if (resolved_font.is_valid() && text.size() > 0)
        {
            text_paragraphs[layout_paragraph_index]->add_string(text.c_str(), resolved_font, font_size);
        }

        if (width <= 0.0f || height <= 0.0f || font_size <= 0 || !resolved_font.is_valid() || drawn_text.size() == 0)
        {
            return;
        }

        text_paragraphs[draw_paragraph_index]->clear();
        text_paragraphs[draw_paragraph_index]->set_alignment(godot_alignment);
        text_paragraphs[draw_paragraph_index]->set_break_flags(TextServer::BREAK_WORD_BOUND | TextServer::BREAK_MANDATORY);
        text_paragraphs[draw_paragraph_index]->set_width(layout_width);
        text_paragraphs[draw_paragraph_index]->add_string(drawn_text.c_str(), resolved_font, font_size);

        float content_height = text_paragraphs[layout_paragraph_index]->get_size().y;
        float draw_y = begin.y;
        if (vertical_alignment == ALIGN_VERTICAL_CENTER)
        {
            draw_y = begin.y + 0.5f * (height - content_height);
        }

        rendering_server->canvas_item_set_clip(item, true);
        rendering_server->canvas_item_set_custom_rect(item, true, Rect2(begin.x, begin.y, width, height));
        text_paragraphs[draw_paragraph_index]->draw(item, Vector2(begin.x, draw_y), GodotUtils::to_color(color));
    }
}
