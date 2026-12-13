#ifndef MAIN_SYSTEM_HPP
#define MAIN_SYSTEM_HPP

#include "rts/scene/scene_system.hpp"
#include "rts/rendering/multimeshes_system.hpp"
#include "rts/godot_wrapper/godot_world.hpp"
#include "rts/navigation/navigation_system.hpp"
#include "rts/navigation_demo/demo_camera_controller.hpp"
#include "rts/navigation_demo/demo_interaction_system.hpp"
#include "rts/ui/ui_system.hpp"
#include "rts/input/mouse_motion.hpp"
#include "rts/input/input_state.hpp"

namespace rts
{
	struct MainSystem
	{
        SceneSystem scene_system;
        MultimeshesSystem multimeshes_system;
		GodotWorld godot_world;
		UISystem ui_system;
		GodotScreenSystem godot_screen_system;
		NavigationSystem navigation_system;
		NavigationTestsSystem navigation_tests_system;
        DemoCameraController demo_camera_controller;
        DemoInteractionSystem demo_interaction_system;
        MouseMotion mouse_motion;
        InputState input_state;
        bool is_headless;
        float game_speed;

		MainSystem();
		MainSystem(GodotWorld p_godot_world);

		void ready();
		void process(float delta);
        void input_mouse_position(const Float2 &position);
        void input_left_mouse_button(bool pressed);
        void input_right_mouse_button(bool pressed);
        void input_middle_mouse_button(bool pressed);
        void input_mouse_wheel(float delta);
        void input_key(int key_code, bool pressed);

        void set_from_loaded_scene();
        void reset();
    };
}

#endif
