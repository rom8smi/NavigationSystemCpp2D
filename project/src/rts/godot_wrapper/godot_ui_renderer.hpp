#ifndef NAVIGATION_SYSTEM_GODOT_UI_RENDERER_HPP
#define NAVIGATION_SYSTEM_GODOT_UI_RENDERER_HPP

#ifndef RTS_HEADLESS
#include <godot_cpp/classes/node.hpp>
#include <godot_cpp/classes/font.hpp>
#include <godot_cpp/classes/text_paragraph.hpp>
#include <godot_cpp/variant/rid.hpp>
#endif
#include <vector>
#include <string>
#include "rts/math/float2.hpp"
#include "rts/math/rgba.hpp"

#ifndef RTS_HEADLESS
using namespace godot;
#endif
using namespace std;

namespace rts
{
    struct GodotUIRenderer
    {
        static const int ALIGN_LEFT = 0;
        static const int ALIGN_CENTER = 1;
        static const int ALIGN_RIGHT = 2;

        static const int ALIGN_TOP = 0;
        static const int ALIGN_VERTICAL_CENTER = 1;

#ifndef RTS_HEADLESS
        RID canvas;
        int next_draw_index;
        vector<RID> canvas_items;
        vector<Ref<TextParagraph>> text_paragraphs;

        void create(Node *p_main_component);
#else
        int next_draw_index;
        int next_canvas_item_index;
        int next_text_paragraph_index;

        GodotUIRenderer();
        void create(void *p_main_component);
#endif
        int create_canvas_item();
        void set_canvas_item_visible(int canvas_item_index, bool visible);
        void clear_canvas_item(int canvas_item_index);
        void draw_rect(
            int canvas_item_index,
            const Float2 &begin,
            const Float2 &end,
            const Rgba &color);
        void draw_circle(
            int canvas_item_index,
            const Float2 &center,
            float radius,
            const Rgba &color);
        int create_text_paragraph();
        int get_text_content_height(int paragraph_index);
        void draw_text(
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
            int vertical_alignment);

#ifndef RTS_HEADLESS
        static HorizontalAlignment to_godot_horizontal_alignment(int alignment);
#endif
    };
}

#endif
