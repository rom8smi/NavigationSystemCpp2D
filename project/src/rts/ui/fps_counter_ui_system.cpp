#include "fps_counter_ui_system.hpp"

namespace rts
{
    void FPSCounterUISystem::create(GodotUIRenderer &ui_renderer)
    {
        fps_counter_label.create(ui_renderer);

        Float2 begin = Float2(0.0f, 0.0f);
        Float2 end = Float2(150.0f, 50.0f);
        string text = "";

        fps_counter_label.set_begin(ui_renderer, begin);
        fps_counter_label.set_end(ui_renderer, end);
        fps_counter_label.set_text(ui_renderer, text);
        fps_counter_label.set_font_size(ui_renderer, 32);
        is_visible = true;
    }

    void FPSCounterUISystem::update(GodotUIRenderer &ui_renderer, float delta)
    {
        if (!is_visible)
        {
            return;
        }

        float fps = 1.0f / delta;
        int fps_int = fps;
        
        string s = to_string(fps_int) + " FPS";
        fps_counter_label.set_text(ui_renderer, s);
    }

    void FPSCounterUISystem::set_visible(GodotUIRenderer &ui_renderer, bool visible)
    {
        is_visible = visible;
        fps_counter_label.set_visible(ui_renderer, visible);
    }
}
