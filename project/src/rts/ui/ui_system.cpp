#include "ui_system.hpp"
#include "rts/godot_wrapper/godot_utils.hpp"
#include <string>
#include "rts/debug/debug.hpp"

using namespace std;

namespace rts
{
    void UISystem::create(
        GodotNodeWrapper &p_main_component,
        GodotScreenSystem &godot_screen_system,
        GodotWorld &godot_world)
    {
        ui_renderer.create(p_main_component.node);
        fps_counter_ui_system.create(ui_renderer);
        navigation_tests_ui_system.create(ui_renderer, godot_screen_system);
    }

    void UISystem::process(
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
        float delta)
    {
        fps_counter_ui_system.process(ui_renderer, delta);

        navigation_tests_ui_system.process(
            ui_renderer,
            navigation_tests_system,
            godot_screen_system,
            navigation_system,
            godot_world,
            multimeshes_system,
            mouse_motion,
            is_paused,
            control_selected_agents,
            show_paths,
            show_nav_mesh,
            game_speed);
    }

    void UISystem::apply_scene(
        Scene &scene,
        GodotScreenSystem &godot_screen_system)
    {
        navigation_tests_ui_system.set_visible(ui_renderer, scene.run_navigation_tests, godot_screen_system);
    }

    bool UISystem::is_pointer_over_ui(const Float2 &screen_position)
    {
        return navigation_tests_ui_system.is_pointer_over_ui(screen_position);
    }
}
