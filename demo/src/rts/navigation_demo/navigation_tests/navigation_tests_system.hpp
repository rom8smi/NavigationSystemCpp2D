#ifndef NAVIGATION_TESTS_SYSTEM_HPP
#define NAVIGATION_TESTS_SYSTEM_HPP

#include "rts/navigation/navigation_system.hpp"
#include "manual_obstacle_spawner.hpp"
#include "manual_agent_rectangular_spawner.hpp"
#include "navigation_tests_scene.hpp"
#include "dynamic_gate_state.hpp"
#include "dynamic_agent_state.hpp"
#include "dynamic_agent_pending_respawn.hpp"
#include "rts/navigation_demo/plane_nav_mesh_drawer.hpp"
#include "rts/scene/scene.hpp"
#include "rts/godot_wrapper/godot_world.hpp"
#include "rts/rendering/multimeshes_system.hpp"

using namespace std;

namespace rts
{
    struct NavigationTestsSystem
    {
        bool run_navigation_tests;
        int capsule_mesh_index;
        int box_mesh_index;
        int agents_multimesh_index;
        int obstacles_multimesh_index;
        Random random;
        PlaneNavMeshDrawer plane_nav_mesh_drawer;
        Rgba obstacle_color;
        Rgba gate_closed_color;
        Rgba gate_open_color;
        vector<DynamicGateState> dynamic_gates;
        Random dynamic_agent_random;
        vector<DynamicAgentState> dynamic_agent_states;
        vector<DynamicAgentPendingRespawn> dynamic_agent_pending_respawns;
        NavigationTestsScene navigation_tests_scene;
        int plane_mesh_instance_index;

        bool is_nav_mesh_visible;
        bool is_obstacles_visible;
        int current_scene_index;
        int number_of_agents;
        int agent_type_offset;
        float scene_scale;
        bool scene_just_loaded;
        bool scene_just_rescaled;
        float last_rescale_linear_ratio;
        bool had_agent_removals;
        vector<int> last_agent_removals_new_indices;
        vector<Rgba> agent_colors;
        vector<int> agent_group_ids;
        vector<int> group_base_counts;
        vector<Float2> last_synced_agent_positions;
        bool agents_multimesh_dirty;
        int static_obstacles_offset;
        int static_obstacle_meshes_offset;
        Float2 streaming_camera_center;

        void start(GodotWorld &godot_world, MultimeshesSystem &multimeshes_system, int p_agent_type_offset);
        int create_standard_multimesh(
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            int mesh_index);
        void update(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            float delta);
        void sync_agents_to_multimesh(
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system);
        void update_random_dynamic_obstacles(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            float delta);
        bool try_create_random_obstacle(
            const Float2 &min,
            const Float2 &max,
            const Float2 &min_size,
            const Float2 &max_size,
            bool randomize_rotation,
            bool consider_intersection,
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            Float2 &out_center,
            Float3 &out_size,
            float &out_rotation);
        void update_dynamic_gates(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            float delta);
        void update_gate_mesh(
            MultimeshesSystem &multimeshes_system,
            const DynamicGateState &gate);
        static uint64_t hash_streaming_tile_seed(
            int world_tile_x,
            int world_tile_y,
            uint64_t base_seed);
        void sync_streaming_tile_obstacles(
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system);
        Float2 sample_dynamic_spawn_position(
            const DynamicAgentSpawnerDefinition &spawner_definition,
            float agent_radius,
            NavMesh &nav_mesh);
        Float2 sample_dynamic_destination(
            const DynamicAgentSpawnerDefinition &spawner_definition);
        void spawn_dynamic_agent(
            int spawner_index,
            int group_id,
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system);
        void create_all_dynamic_agents(
            int dynamic_group_base,
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system);
        void remove_agents_by_mask(
            const vector<int> &new_indices,
            int new_count,
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system);
        void update_dynamic_agents(
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system,
            float delta);
        void apply_scene(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            const Scene &scene);
        void create_all(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system);
        void create_plane_mesh(GodotWorld &godot_world, const Aabb &world_bounds);
        void create_obstacle_meshes(MultimeshesSystem &multimeshes_system);
        void add_visible_obstacle(
            MultimeshesSystem &multimeshes_system,
            const Float2 &position_xz,
            float rotation,
            const Float3 &scale);
        int add_visible_obstacle_with_color(
            MultimeshesSystem &multimeshes_system,
            const Float2 &position_xz,
            float rotation,
            const Float3 &scale,
            const Rgba &color);
        void create_navmesh_obstacles(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world);
        void create_random_obstacles(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system);
        bool try_add_obstacle(
            const Float2 &center,
            const Float3 &size,
            float margin,
            float rotation,
            bool is_walkable,
            bool consider_intersection,
            NavigationSystem &navigation_system);
        void add_obstacle(
            Obstacle &obstacle,
            Obstacle &unextended_obstacle,
            NavigationSystem &navigation_system);
        void refresh_navmesh(NavigationSystem &navigation_system, GodotWorld &godot_world);
        void refresh_navmesh_walkability(NavigationSystem &navigation_system, GodotWorld &godot_world);
        void create_all_nav_mesh_drawers(NavigationSystem &navigation_system, GodotWorld &godot_world);
        void set_nav_mesh_visible(GodotWorld &godot_world, bool visible);
        void set_obstacles_visible(MultimeshesSystem &multimeshes_system, bool visible);
        void record_group_base_counts();
        void create_all_agents(NavigationSystem &navigation_system, MultimeshesSystem &multimeshes_system);
        void create_rectangular_spawner_agents(
            ManualAgentRectangularSpawner &manual_agent_rectangular_spawner,
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system,
            int number_to_spawn,
            int group_id);
        void create_circular_spawner_agents(
            ManualAgentCircularSpawner &manual_agent_circular_spawner,
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system,
            int group_id);
        void create_agent(
            const Float2 &position_xz,
            const Float3 &scale,
            const Rgba &color,
            int agent_type,
            float speed,
            int group_id,
            NavigationSystem &navigation_system,
            MultimeshesSystem &multimeshes_system);
        void rescale_current_scene(
            float new_scale,
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            vector<int> &selected_agents);
        static Float2 clamp_point_to_bounds(const Float2 &point, const Aabb &bounds, float margin);
        static Float2 pick_walkable_offset_position(
            const Float2 &base_pos,
            const Float2 &offset,
            bool parent_walkable,
            const Aabb &bounds,
            float margin,
            NavMesh &nav_mesh);
        void set_scene_to_load(
            int scene_index,
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system);
        void reset(
            NavigationSystem &navigation_system,
            GodotWorld &godot_world,
            MultimeshesSystem &multimeshes_system,
            bool reset_plane_nav_mesh_drawer);
    };
}

#endif
