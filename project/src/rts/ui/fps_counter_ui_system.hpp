#ifndef FPS_COUNTER_UI_SYSTEM_HPP
#define FPS_COUNTER_UI_SYSTEM_HPP

#include "ui_rich_text_label.hpp"
#include "rts/math/float2.hpp"

namespace NavigationSystemCode
{
    struct FPSCounterUISystem
    {
        UIRichTextLabel fps_counter_label;
        
        void create(GodotUIRenderer &ui_renderer);
        void process(GodotUIRenderer &ui_renderer, float delta);
    };
}

#endif
