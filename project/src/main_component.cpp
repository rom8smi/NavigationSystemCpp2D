#include "main_component.hpp"
#include <godot_cpp/classes/engine.hpp>
#include <godot_cpp/classes/input_event_mouse_button.hpp>
#include <godot_cpp/classes/input_event_mouse_motion.hpp>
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
			if (button_event->get_button_index() == 1)
			{
				main_system.input_left_mouse_button(button_event->is_pressed());
			}
		}
	}
}
