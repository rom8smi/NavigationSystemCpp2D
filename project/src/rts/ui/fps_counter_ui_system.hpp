#ifndef FPS_COUNTER_UI_SYSTEM_HPP
#define FPS_COUNTER_UI_SYSTEM_HPP

#include "ui_rich_text_label.hpp"
#include "rts/math/float2.hpp"

namespace rts
{
    struct FPSCounterUISystem
    {
        UIRichTextLabel fps_counter_label;
        bool is_visible;
        
        void create(GodotUIRenderer &ui_renderer);
        void update(GodotUIRenderer &ui_renderer, float delta);
        void set_visible(GodotUIRenderer &ui_renderer, bool visible);
    };
}

#endif
