#include "godot_world.hpp"
#include <godot_cpp/classes/base_material3d.hpp>
#include <godot_cpp/classes/rendering_server.hpp>
#include <godot_cpp/classes/viewport.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/variant/basis.hpp>
#include <godot_cpp/variant/color.hpp>
#include <godot_cpp/variant/rect2.hpp>
#include <godot_cpp/variant/vector2.hpp>
#include <godot_cpp/variant/vector3.hpp>
#include <godot_cpp/variant/vector4.hpp>
#include "godot_mesh_utils.hpp"
#include "godot_utils.hpp"
#include "rts/math/angle_utils.hpp"

namespace rts
{
    GodotWorld::GodotWorld()
    {
        owns_scenario = false;
        terrain_mesh_instance_index = -1;
        camera_position = Float3(0.0f, 0.0f, 0.0f);
        camera_rotation = Float3(0.0f, 0.0f, 0.0f);
        camera_perspective = true;
        camera_fov = 60.0f;
        camera_size = 1.0f;
        camera_near = 0.05f;
        camera_far = 10000.0f;
    }

    GodotWorld::GodotWorld(Node *p_main_component)
    {
        main_component.node = p_main_component;
        owns_scenario = false;
        terrain_mesh_instance_index = -1;
        camera_position = Float3(0.0f, 0.0f, 0.0f);
        camera_rotation = Float3(0.0f, 0.0f, 0.0f);
        camera_perspective = true;
        camera_fov = 60.0f;
        camera_size = 1.0f;
        camera_near = 0.05f;
        camera_far = 10000.0f;
    }

    void GodotWorld::create_world()
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();

        Viewport *viewport = main_component.node->get_viewport();
        main_viewport = viewport->get_viewport_rid();

        Ref<World3D> world_3d = viewport->find_world_3d();
        if (world_3d.is_valid())
        {
            scenario = world_3d->get_scenario();
            owns_scenario = false;
        }
        else
        {
            scenario = rendering_server->scenario_create();
            rendering_server->viewport_set_scenario(main_viewport, scenario);
            owns_scenario = true;
        }

        camera = rendering_server->camera_create();
        rendering_server->camera_set_perspective(camera, camera_fov, camera_near, camera_far);
        rendering_server->viewport_attach_camera(main_viewport, camera);

        procedural_sky_material.instantiate();

        sky = rendering_server->sky_create();
        rendering_server->sky_set_material(sky, procedural_sky_material->get_rid());

        environment = rendering_server->environment_create();
        rendering_server->environment_set_background(environment, RenderingServer::ENV_BG_SKY);
        rendering_server->environment_set_sky(environment, sky);
        rendering_server->environment_set_ambient_light(
            environment,
            Color(0.0f, 0.0f, 0.0f, 1.0f),
            RenderingServer::ENV_AMBIENT_SOURCE_BG,
            1.0f,
            1.0f,
            RenderingServer::ENV_REFLECTION_SOURCE_BG);
        rendering_server->camera_set_environment(camera, environment);

        directional_light = rendering_server->directional_light_create();
        directional_light_instance = rendering_server->instance_create2(directional_light, scenario);
        Basis sun_basis = Basis::from_euler(
            Vector3(AngleUtils::degrees_to_radians(-45.0f), AngleUtils::degrees_to_radians(180.0f), 0.0f),
            EulerOrder::EULER_ORDER_YXZ);
        rendering_server->instance_set_transform(
            directional_light_instance,
            Transform3D(sun_basis, Vector3(0.0f, 0.0f, 0.0f)));
    }

    void GodotWorld::create_terrain(Mesh &terrain_mesh)
    {
        if (terrain_mesh_instance_index != -1)
        {
            destroy_mesh_instance(terrain_mesh_instance_index);
            terrain_mesh_instance_index = -1;
        }

        Rgba color = Rgba(0.25f, 0.4f, 0.15f, 1.0f);
        terrain_mesh_instance_index = create_colored_mesh_instance(terrain_mesh, color);
        terrain_mesh.clear();
    }

    void GodotWorld::create_debug_gizmo_cubes(vector<Float3> &positions)
    {
        int box_mesh_index = create_box_mesh(Float3(1.0f, 1.0f, 1.0f));
        int material_index = create_standard_material(
            Rgba(1.0f, 1.0f, 1.0f, 1.0f),
            false,
            false,
            false,
            false,
            false);

        int positions_count = positions.size();
        for (int i = 0; i < positions_count; i++)
        {
            int instance_index = create_mesh_instance(box_mesh_index);
            set_mesh_instance_material_override(instance_index, material_index);
            set_mesh_instance_position(instance_index, positions[i]);
        }
    }

    void GodotWorld::update_camera_transform()
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->camera_set_transform(camera, get_camera_transform());
    }

    Transform3D GodotWorld::get_camera_transform()
    {
        Basis basis = Basis::from_euler(
            Vector3(camera_rotation.x, camera_rotation.y, camera_rotation.z),
            EulerOrder::EULER_ORDER_YXZ);
        return Transform3D(basis, Vector3(camera_position.x, camera_position.y, camera_position.z));
    }

    Projection GodotWorld::get_camera_projection()
    {
        Vector2 viewport_size = main_component.node->get_viewport()->get_visible_rect().size;
        float aspect = 1.0f;
        if (viewport_size.y > 0.0f)
        {
            aspect = viewport_size.x / viewport_size.y;
        }

        if (camera_perspective)
        {
            return Projection::create_perspective(camera_fov, aspect, camera_near, camera_far, false);
        }

        return Projection::create_orthogonal_aspect(camera_size, aspect, camera_near, camera_far, false);
    }

    void GodotWorld::set_camera_position(const Float3 &position)
    {
        camera_position = position;
        update_camera_transform();
    }

    void GodotWorld::set_camera_rotation(const Float3 &rotation)
    {
        camera_rotation = rotation;
        update_camera_transform();
    }

    void GodotWorld::set_camera_size(float size)
    {
        camera_size = size;
        if (!camera_perspective)
        {
            RenderingServer::get_singleton()->camera_set_orthogonal(camera, camera_size, camera_near, camera_far);
        }
    }

    Float3 GodotWorld::screen_to_world_position(const Float2 &screen_position)
    {
        Transform3D camera_transform = get_camera_transform();

        if (!camera_perspective)
        {
            Vector3 direction = -camera_transform.basis.get_column(2);
            direction.normalize();
            return GodotUtils::to_float3(direction);
        }

        Rect2 visible_rect = main_component.node->get_viewport()->get_visible_rect();
        Vector2 viewport_size = visible_rect.size;
        if (viewport_size.x <= 0.0f || viewport_size.y <= 0.0f)
        {
            return Float3(0.0f, 0.0f, -1.0f);
        }

        Projection projection = get_camera_projection();
        Vector2 half_extents = projection.get_viewport_half_extents();
        Vector2 local_screen = Vector2(screen_position.x, screen_position.y) - visible_rect.position;
        float ndc_x = (local_screen.x / viewport_size.x) * 2.0f - 1.0f;
        float ndc_y = 1.0f - (local_screen.y / viewport_size.y) * 2.0f;

        Vector3 local_direction = Vector3(ndc_x * half_extents.x, ndc_y * half_extents.y, -camera_near);
        Vector3 world_direction = camera_transform.basis.xform(local_direction);
        world_direction.normalize();
        return GodotUtils::to_float3(world_direction);
    }

    Float2 GodotWorld::screen_to_world_xz(const Float2 &screen_position)
    {
        Rect2 visible_rect = main_component.node->get_viewport()->get_visible_rect();
        Vector2 viewport_size = visible_rect.size;
        if (viewport_size.x <= 0.0f || viewport_size.y <= 0.0f)
        {
            return Float2(0.0f, 0.0f);
        }

        Transform3D camera_transform = get_camera_transform();
        Projection projection = get_camera_projection();
        Vector2 half_extents = projection.get_viewport_half_extents();
        Vector2 local_screen = Vector2(screen_position.x, screen_position.y) - visible_rect.position;
        float ndc_x = (local_screen.x / viewport_size.x) * 2.0f - 1.0f;
        float ndc_y = 1.0f - (local_screen.y / viewport_size.y) * 2.0f;

        Vector3 ray_origin;
        Vector3 ray_direction;

        if (camera_perspective)
        {
            ray_origin = Vector3(camera_position.x, camera_position.y, camera_position.z);
            Vector3 local_direction = Vector3(ndc_x * half_extents.x, ndc_y * half_extents.y, -camera_near);
            ray_direction = camera_transform.basis.xform(local_direction);
            ray_direction.normalize();
        }
        else
        {
            ray_origin = camera_transform.xform(Vector3(ndc_x * half_extents.x, ndc_y * half_extents.y, 0.0f));
            ray_direction = -camera_transform.basis.get_column(2);
            ray_direction.normalize();
        }

        if (ray_direction.y > 0.00001f || ray_direction.y < -0.00001f)
        {
            float t = -ray_origin.y / ray_direction.y;
            Vector3 hit = ray_origin + ray_direction * t;
            return Float2(hit.x, hit.z);
        }

        return Float2(0.0f, 0.0f);
    }

    Float2 GodotWorld::world_to_screen_position(const Float3 &world_position)
    {
        Rect2 visible_rect = main_component.node->get_viewport()->get_visible_rect();
        Vector2 viewport_size = visible_rect.size;
        Transform3D camera_transform = get_camera_transform();
        Projection projection = get_camera_projection();

        Vector3 local_point = camera_transform.affine_inverse().xform(GodotUtils::to_vector3(world_position));
        Vector4 clip = projection.xform(Vector4(local_point.x, local_point.y, local_point.z, 1.0f));
        if (clip.w == 0.0f)
        {
            return Float2(0.0f, 0.0f);
        }

        float ndc_x = clip.x / clip.w;
        float ndc_y = clip.y / clip.w;

        float screen_x = visible_rect.position.x + (ndc_x * 0.5f + 0.5f) * viewport_size.x;
        float screen_y = visible_rect.position.y + (-ndc_y * 0.5f + 0.5f) * viewport_size.y;
        return Float2(screen_x, screen_y);
    }

    void GodotWorld::apply_scene(const Scene &scene)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();

        camera_perspective = scene.perspective_camera;
        camera_fov = scene.camera_fov;
        camera_size = scene.camera_size;

        if (scene.perspective_camera)
        {
            rendering_server->camera_set_perspective(camera, camera_fov, camera_near, camera_far);
        }
        else
        {
            rendering_server->camera_set_orthogonal(camera, camera_size, camera_near, camera_far);
        }

        if (terrain_mesh_instance_index != -1)
        {
            set_mesh_instance_visible(terrain_mesh_instance_index, scene.show_terrain);
        }
    }

    int GodotWorld::create_quad_mesh_xz(float size_x, float size_z, bool invert)
    {
        Ref<godot::Mesh> mesh = GodotMeshUtils::get_quad_mesh_xz(size_x, size_z, invert);
        int mesh_index = meshes.size();
        meshes.push_back(mesh);
        return mesh_index;
    }

    int GodotWorld::create_box_mesh(const Float3 &size)
    {
        Ref<godot::Mesh> mesh = GodotMeshUtils::create_box_mesh(size);
        int mesh_index = meshes.size();
        meshes.push_back(mesh);
        return mesh_index;
    }

    int GodotWorld::create_capsule_mesh(float radius, float height)
    {
        Ref<godot::Mesh> mesh = GodotMeshUtils::create_capsule_mesh(radius, height);
        int mesh_index = meshes.size();
        meshes.push_back(mesh);
        return mesh_index;
    }

    int GodotWorld::create_rts_mesh(Mesh &rts_mesh)
    {
        Ref<godot::Mesh> mesh = GodotMeshUtils::rts_mesh_to_godot_mesh(rts_mesh);
        int mesh_index = meshes.size();
        meshes.push_back(mesh);
        return mesh_index;
    }

    RID GodotWorld::get_mesh_rid(int mesh_index)
    {
        return meshes[mesh_index]->get_rid();
    }

    int GodotWorld::register_material(const Ref<godot::Material> &material)
    {
        int material_index = material_rids.size();
        kept_materials.push_back(material);
        material_rids.push_back(material->get_rid());
        return material_index;
    }

    int GodotWorld::create_standard_material(
        const Rgba &albedo,
        bool unshaded,
        bool alpha_transparency,
        bool vertex_color_albedo,
        bool billboard_enabled,
        bool billboard_keep_scale)
    {
        Ref<StandardMaterial3D> material;
        material.instantiate();
        material->set_albedo(Color(albedo.r, albedo.g, albedo.b, albedo.a));

        if (unshaded)
        {
            material->set_shading_mode(BaseMaterial3D::ShadingMode::SHADING_MODE_UNSHADED);
        }
        if (alpha_transparency)
        {
            material->set_transparency(BaseMaterial3D::Transparency::TRANSPARENCY_ALPHA);
        }
        if (vertex_color_albedo)
        {
            material->set_flag(BaseMaterial3D::Flags::FLAG_ALBEDO_FROM_VERTEX_COLOR, true);
        }
        if (billboard_enabled)
        {
            material->set_billboard_mode(BaseMaterial3D::BillboardMode::BILLBOARD_ENABLED);
        }
        if (billboard_keep_scale)
        {
            material->set_flag(BaseMaterial3D::Flags::FLAG_BILLBOARD_KEEP_SCALE, true);
        }

        return register_material(material);
    }

    RID GodotWorld::get_material_rid(int material_index)
    {
        return material_rids[material_index];
    }

    int GodotWorld::create_mesh_instance(int mesh_index)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        RID instance_rid = rendering_server->instance_create2(meshes[mesh_index]->get_rid(), scenario);

        int instance_index = mesh_instance_rids.size();
        mesh_instance_rids.push_back(instance_rid);
        mesh_instance_positions.push_back(Float3(0.0f, 0.0f, 0.0f));
        mesh_instance_rotations.push_back(Float3(0.0f, 0.0f, 0.0f));
        mesh_instance_alive.push_back(true);
        return instance_index;
    }

    int GodotWorld::create_colored_mesh_instance(Mesh &rts_mesh, const Rgba &color)
    {
        int mesh_index = create_rts_mesh(rts_mesh);
        int material_index = create_standard_material(color, false, false, false, false, false);
        int instance_index = create_mesh_instance(mesh_index);
        set_mesh_instance_material_override(instance_index, material_index);
        return instance_index;
    }

    void GodotWorld::update_mesh_instance_transform(int instance_index)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        Float3 rotation = mesh_instance_rotations[instance_index];
        Float3 position = mesh_instance_positions[instance_index];
        Basis basis = Basis::from_euler(
            Vector3(rotation.x, rotation.y, rotation.z),
            EulerOrder::EULER_ORDER_YXZ);
        rendering_server->instance_set_transform(
            mesh_instance_rids[instance_index],
            Transform3D(basis, Vector3(position.x, position.y, position.z)));
    }

    void GodotWorld::set_mesh_instance_position(int instance_index, const Float3 &position)
    {
        mesh_instance_positions[instance_index] = position;
        update_mesh_instance_transform(instance_index);
    }

    void GodotWorld::set_mesh_instance_rotation(int instance_index, const Float3 &radians)
    {
        mesh_instance_rotations[instance_index] = radians;
        update_mesh_instance_transform(instance_index);
    }

    void GodotWorld::set_mesh_instance_visible(int instance_index, bool visible)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_set_visible(mesh_instance_rids[instance_index], visible);
    }

    void GodotWorld::set_mesh_instance_material_override(int instance_index, int material_index)
    {
        RenderingServer *rendering_server = RenderingServer::get_singleton();
        rendering_server->instance_geometry_set_material_override(
            mesh_instance_rids[instance_index],
            material_rids[material_index]);
    }

    void GodotWorld::destroy_mesh_instance(int instance_index)
    {
        if (instance_index < 0 || instance_index >= (int)mesh_instance_rids.size())
        {
            return;
        }

        if (mesh_instance_alive[instance_index] && mesh_instance_rids[instance_index].is_valid())
        {
            RenderingServer::get_singleton()->free_rid(mesh_instance_rids[instance_index]);
            mesh_instance_rids[instance_index] = RID();
            mesh_instance_alive[instance_index] = false;
        }
    }
}
