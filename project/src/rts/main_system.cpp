#include "main_system.hpp"
#include "rts/math/math_utils.hpp"
#include "rts/debug/debug.hpp"

namespace rts
{
    MainSystem::MainSystem() {}

    MainSystem::MainSystem(GodotWorld p_godot_world)
    {
        godot_world = p_godot_world;
        Debug::clear();
    }

    void MainSystem::ready()
    {
        scene_system.load_navigation_tests_scene();

        godot_screen_system.ready(godot_world);
        godot_world.create_world();
        multimeshes_system.ready();

        vector<AgentType> agent_types{
            // 0 Test1
            AgentType{
                .radius = 1.0f,
                .isStatic = false,
                .speed = 2.5f,
                .softLocalAvoidance = false},
            // 1 Test2
            AgentType{
                .radius = 2.5f,
                .isStatic = false,
                .speed = 1.5f,
                .softLocalAvoidance = false},
            // 2 Test3
            AgentType{
                .radius = 2.5f,
                .isStatic = false,
                .speed = 4.0f,
                .softLocalAvoidance = false},
            // 3 Test4
            AgentType{
                .radius = 1.0f,
                .isStatic = false,
                .speed = 2.0f,
                .softLocalAvoidance = false},
            // 4 Test5
            AgentType{
                .radius = 2.5f,
                .isStatic = false,
                .speed = 3.0f,
                .softLocalAvoidance = false},
            // 5 Test agent small
            AgentType{
                .radius = 0.5f,
                .isStatic = false,
                .speed = 5.0f,
                .softLocalAvoidance = false},
            // 6 Test agent large
            AgentType{
                .radius = 0.7f,
                .isStatic = false,
                .speed = 5.0f,
                .softLocalAvoidance = false},
            // 7 Test agent medium
            AgentType{
                .radius = 0.6f,
                .isStatic = false,
                .speed = 5.0f,
                .softLocalAvoidance = false},
            // 8 Test circular obstacle
            AgentType{
                .radius = 2.0f,
                .isStatic = true,
                .speed = 0.0f,
                .softLocalAvoidance = false},
            // 9 Test6
            AgentType{
                .radius = 1.0f,
                .isStatic = true,
                .speed = 0.0f,
                .softLocalAvoidance = true}};

#ifdef DEBUG_ENABLED
        navigation_system.ready(agent_types, true);
#else
        navigation_system.ready(agent_types, false);
#endif

        ui_system.create(
            godot_world.main_component,
            godot_screen_system,
            godot_world);
        navigation_tests_system.ready(godot_world, multimeshes_system);

        set_from_loaded_scene();
    }

    void MainSystem::process(float delta)
    {
        godot_screen_system.process(godot_world);

        navigation_system.process(
            delta);

        navigation_tests_system.process(navigation_system, godot_world, multimeshes_system, delta);

        ui_system.process(
            godot_screen_system,
            navigation_system,
            godot_world,
            navigation_tests_system,
            multimeshes_system,
            mouse_motion,
            delta);
    }

    void MainSystem::input_mouse_position(const Float2 &position)
    {
        mouse_motion.set_position(position);
    }

    void MainSystem::input_left_mouse_button(bool pressed)
    {
        mouse_motion.set_left_mouse_button_pressed(pressed);
    }

    void MainSystem::set_from_loaded_scene()
    {
        godot_world.set_camera_position(scene_system.scene.camera_position);

        godot_world.set_camera_rotation(scene_system.scene.camera_rotation);
        godot_world.apply_scene(scene_system.scene);

        ui_system.apply_scene(
            scene_system.scene,
            godot_screen_system);

        navigation_tests_system.apply_scene(navigation_system, godot_world, multimeshes_system, scene_system.scene);
    }

    void MainSystem::reset()
    {
        navigation_system.reset();
    }
}
