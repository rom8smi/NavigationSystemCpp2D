#ifndef NAVIGATION_SYSTEM_UI_RICH_TEXT_LABEL_HPP
#define NAVIGATION_SYSTEM_UI_RICH_TEXT_LABEL_HPP

#include "rts/godot_wrapper/godot_ui_renderer.hpp"
#include "rts/math/float2.hpp"
#include "rts/math/rgba.hpp"
#include <string>

using namespace std;

namespace NavigationSystemCode
{
    struct UIRichTextLabel
    {
        int canvas_item_index;
        int layout_paragraph_index;
        int draw_paragraph_index;
        Float2 begin;
        Float2 end;
        string text;
        Rgba text_color;
        int font_size;
        int visible_characters;
        bool use_bbcode;
        int horizontal_alignment;
        int vertical_alignment;
        bool is_visible;

        void create(GodotUIRenderer &ui_renderer);
        void set_begin(GodotUIRenderer &ui_renderer, const Float2 &p_begin);
        void set_end(GodotUIRenderer &ui_renderer, const Float2 &p_end);
        void set_bounds(GodotUIRenderer &ui_renderer, const Float2 &p_begin, const Float2 &p_end);
        void set_text(GodotUIRenderer &ui_renderer, const string &p_text);
        int get_content_height(GodotUIRenderer &ui_renderer);
        void set_visible_characters(GodotUIRenderer &ui_renderer, int character_count);
        void set_font_size(GodotUIRenderer &ui_renderer, int p_font_size);
        void set_text_color(GodotUIRenderer &ui_renderer, const Rgba &rgba);
        void set_use_text_bbcode(GodotUIRenderer &ui_renderer, bool value);
        void set_vertical_alignment_top(GodotUIRenderer &ui_renderer);
        void set_vertical_alignment_center(GodotUIRenderer &ui_renderer);
        void set_horizontal_alignment_left(GodotUIRenderer &ui_renderer);
        void set_horizontal_alignment_center(GodotUIRenderer &ui_renderer);
        void set_horizontal_alignment_right(GodotUIRenderer &ui_renderer);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible);
        void rebuild_and_redraw(GodotUIRenderer &ui_renderer);
        static string parse_bbcode_alignment(const string &input, bool use_bbcode, int default_alignment, int &out_alignment);
    };
}

#endif
