#ifndef UI_SYSTEM_HPP
#define UI_SYSTEM_HPP

#include "rts/godot_wrapper/godot_ui_renderer.hpp"
#include "fps_counter_ui_system.hpp"
#include "navigation_tests_ui_system.hpp"

namespace rts
{
    struct UISystem
    {
        GodotUIRenderer ui_renderer;
        FPSCounterUISystem fps_counter_ui_system;
        NavigationTestsUISystem navigation_tests_ui_system;

        void create(
            GodotNodeWrapper &p_main_component,
            GodotScreenSystem &godot_screen_system,
            GodotWorld &godot_world);
        void process(
            GodotScreenSystem &godot_screen_system,
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            NavigationTestsSystem &navigation_tests_system,
            MultimeshesSystem &multimeshes_system,
            const MouseMotion &mouse_motion,
            bool &is_paused,
            bool &control_selected_agents,
            bool &show_paths,
            bool &show_nav_mesh,
            float &game_speed,
            float delta);
        void apply_scene(
            Scene &scene,
            GodotScreenSystem &godot_screen_system);
        bool is_pointer_over_ui(const Float2 &screen_position);
    };
}

#endif
