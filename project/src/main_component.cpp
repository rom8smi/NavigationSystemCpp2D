#include "main_component.hpp"
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
#include <godot_cpp/classes/input_event_key.hpp>
#include "rts/godot_wrapper/godot_utils.hpp"

void MainComponent::_bind_methods()
{
}

void MainComponent::_ready()
{
	if (Engine::get_singleton()->is_editor_hint() == false)
	{
		main_system = MainSystem(GodotWorld(this));
		f_updates = 0.0f;
		updates_per_frame = 1.0f;

		main_system.ready();
	}
}

void MainComponent::_process(double delta)
{
	if (Engine::get_singleton()->is_editor_hint() == false)
	{
		f_updates += updates_per_frame;

		if (f_updates >= 1.0f)
		{
			int i_updates = (int)f_updates;

			for (int i = 0; i < i_updates; i++)
			{
				process_inner(delta);
			}

			f_updates -= i_updates;
		}
	}
}

void MainComponent::process_inner(double delta)
{
	main_system.process(delta);
}

void MainComponent::_input(const Ref<InputEvent> &event)
{
	if (Engine::get_singleton()->is_editor_hint() == false)
	{
		if (event->is_class("InputEventMouseMotion"))
		{
			Ref<InputEventMouseMotion> motion_event = static_cast<Ref<InputEventMouseMotion>>(event);
			main_system.input_mouse_position(GodotUtils::to_float2(motion_event->get_position()));
		}
		else if (event->is_class("InputEventMouseButton"))
		{
			Ref<InputEventMouseButton> button_event = static_cast<Ref<InputEventMouseButton>>(event);
			int button_index = button_event->get_button_index();
			bool pressed = button_event->is_pressed();
			if (button_index == 1)
			{
				main_system.input_left_mouse_button(pressed);
			}
			else if (button_index == 2)
			{
				main_system.input_right_mouse_button(pressed);
			}
			else if (button_index == 3)
			{
				main_system.input_middle_mouse_button(pressed);
			}
			else if (button_index == 4 && pressed)
			{
				main_system.input_mouse_wheel(1.0f);
			}
			else if (button_index == 5 && pressed)
			{
				main_system.input_mouse_wheel(-1.0f);
			}
		}
		else if (event->is_class("InputEventKey"))
		{
			Ref<InputEventKey> key_event = static_cast<Ref<InputEventKey>>(event);
			Key key_code = key_event->get_keycode();
			bool pressed = key_event->is_pressed();
			if (key_code == godot::Key::KEY_W)
			{
				main_system.input_key(InputState::KEY_CODE_W, pressed);
			}
			else if (key_code == godot::Key::KEY_A)
			{
				main_system.input_key(InputState::KEY_CODE_A, pressed);
			}
			else if (key_code == godot::Key::KEY_S)
			{
				main_system.input_key(InputState::KEY_CODE_S, pressed);
			}
			else if (key_code == godot::Key::KEY_D)
			{
				main_system.input_key(InputState::KEY_CODE_D, pressed);
			}
			else if (key_code == godot::Key::KEY_LEFT)
			{
				main_system.input_key(InputState::KEY_CODE_LEFT, pressed);
			}
			else if (key_code == godot::Key::KEY_UP)
			{
				main_system.input_key(InputState::KEY_CODE_UP, pressed);
			}
			else if (key_code == godot::Key::KEY_RIGHT)
			{
				main_system.input_key(InputState::KEY_CODE_RIGHT, pressed);
			}
			else if (key_code == godot::Key::KEY_DOWN)
			{
				main_system.input_key(InputState::KEY_CODE_DOWN, pressed);
			}
			else if (key_code == godot::Key::KEY_SHIFT)
			{
				main_system.input_key(InputState::KEY_CODE_SHIFT, pressed);
			}
		}
	}
}
