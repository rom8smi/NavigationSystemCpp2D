#include "debug_correctness_navigation_system.hpp"
#include <algorithm>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <unordered_map>

namespace rts
{
    DebugCorrectnessNavigationSystem::DebugCorrectnessNavigationSystem()
    {
        config = CorrectnessConfig::create_default();
        last_observed_nav_mesh_build_count = 0;
        last_analyzed_nav_mesh_step = 0;
        last_step_number = 0;
        is_time_series_open = false;
    }

    void DebugCorrectnessNavigationSystem::start(
        const CorrectnessConfig &p_config,
        int p_initial_nav_mesh_build_count)
    {
        config = p_config;
        if (config.agent_analysis_step_interval <= 0)
        {
            config.agent_analysis_step_interval = 1;
        }
        if (config.nav_mesh_reanalysis_min_steps <= 0)
        {
            config.nav_mesh_reanalysis_min_steps = 1;
        }
        if (config.live_path_check_step_interval <= 0)
        {
            config.live_path_check_step_interval = 1;
        }
        if (config.time_series_sample_interval <= 0)
        {
            config.time_series_sample_interval = 10;
        }
        if (config.max_anomalies_per_category <= 0)
        {
            config.max_anomalies_per_category = 20;
        }

        scene_results.clear();
        scene_anomalies.clear();
        all_top_anomalies.clear();
        last_observed_nav_mesh_build_count = p_initial_nav_mesh_build_count;

        time_series_file.open(config.time_series_file_name);
        time_series_file.write("# scene_index scene_name step sim_time dynamic_agents overlap_frac severe_overlap_frac mean_pen_ratio mean_closing_ratio shaking_frac frozen_frac arrival_frac unwalkable_agents\n");
        is_time_series_open = true;
    }

    void DebugCorrectnessNavigationSystem::on_scene_started(
        const string &scene_name,
        int scene_index,
        NavigationSystem &navigation_system)
    {
        current_scene_result = CorrectnessSceneResult();
        current_scene_result.scene_name = scene_name;
        current_scene_result.scene_index = scene_index;
        scene_anomalies.clear();

        pathfinding_analyzer.reset_scene_samples();
        agents_analyzer.reset_scene();
        last_observed_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
        last_analyzed_nav_mesh_step = 0;
        last_step_number = 0;

        DebugCorrectnessNavMesh::analyze(
            navigation_system.navMesh,
            navigation_system.obstacles,
            navigation_system.agents,
            navigation_system.agentPositions,
            navigation_system.agentTypes,
            config,
            scene_name,
            0,
            false,
            current_scene_result.nav_mesh,
            scene_anomalies);

        pathfinding_analyzer.build_for_nav_mesh(navigation_system.navMesh, navigation_system.nav_mesh_build_count);
        pathfinding_analyzer.run_static_probes(
            navigation_system.navMesh,
            navigation_system.nav_mesh_build_count,
            current_scene_result.nav_mesh,
            config,
            scene_name,
            0,
            current_scene_result.pathfinding,
            scene_anomalies);
    }

    void DebugCorrectnessNavigationSystem::after_step(
        NavigationSystem &navigation_system,
        int step,
        float delta)
    {
        last_step_number = step;
        if (navigation_system.nav_mesh_build_count != last_observed_nav_mesh_build_count &&
            (step - last_analyzed_nav_mesh_step) >= config.nav_mesh_reanalysis_min_steps)
        {
            last_observed_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
            last_analyzed_nav_mesh_step = step;
            DebugCorrectnessNavMesh::analyze(
                navigation_system.navMesh,
                navigation_system.obstacles,
                navigation_system.agents,
                navigation_system.agentPositions,
                navigation_system.agentTypes,
                config,
                current_scene_result.scene_name,
                step,
                true,
                current_scene_result.nav_mesh,
                scene_anomalies);
            pathfinding_analyzer.build_for_nav_mesh(navigation_system.navMesh, navigation_system.nav_mesh_build_count);
            if (config.static_probes_on_rebuild > 0)
            {
                CorrectnessConfig probe_config = config;
                probe_config.max_static_path_probes = config.static_probes_on_rebuild;
                pathfinding_analyzer.run_static_probes(
                    navigation_system.navMesh,
                    navigation_system.nav_mesh_build_count,
                    current_scene_result.nav_mesh,
                    probe_config,
                    current_scene_result.scene_name,
                    step,
                    current_scene_result.pathfinding,
                    scene_anomalies);
            }
        }

        int step_stride = config.agent_analysis_step_interval > 0 ? config.agent_analysis_step_interval : 1;
        bool should_sample_agents = (step == 1 || (step % step_stride) == 0);
        if (!should_sample_agents)
        {
            return;
        }

        CorrectnessStepSnapshot snapshot;
        agents_analyzer.sample_step(
            navigation_system,
            pathfinding_analyzer,
            config,
            current_scene_result.scene_name,
            step,
            step_stride,
            delta,
            current_scene_result.pathfinding,
            scene_anomalies,
            snapshot);

        int compaction_threshold = config.max_anomalies_per_category * 40;
        if ((int)scene_anomalies.size() > compaction_threshold)
        {
            vector<CorrectnessAnomaly> compacted;
            trim_top_anomalies_by_category(scene_anomalies, config.max_anomalies_per_category, compacted);
            scene_anomalies = compacted;
        }

        if (is_time_series_open &&
            (step == 1 || (step % config.time_series_sample_interval) == 0))
        {
            ostringstream line;
            line << std::fixed << std::setprecision(4);
            line << current_scene_result.scene_index << " "
                 << current_scene_result.scene_name << " "
                 << step << " "
                 << (step * delta) << " "
                 << snapshot.dynamic_agents << " "
                 << snapshot.overlap_agent_fraction << " "
                 << snapshot.severe_overlap_agent_fraction << " "
                 << snapshot.mean_penetration_ratio << " "
                 << snapshot.mean_closing_speed_ratio << " "
                 << snapshot.shaking_fraction << " "
                 << snapshot.frozen_fraction << " "
                 << snapshot.arrival_fraction << " "
                 << snapshot.unwalkable_agents << "\n";
            time_series_file.write(line.str());
        }
    }

    void DebugCorrectnessNavigationSystem::on_scene_finished(NavigationSystem &navigation_system)
    {
        if (navigation_system.nav_mesh_build_count != last_observed_nav_mesh_build_count)
        {
            last_observed_nav_mesh_build_count = navigation_system.nav_mesh_build_count;
            DebugCorrectnessNavMesh::analyze(
                navigation_system.navMesh,
                navigation_system.obstacles,
                navigation_system.agents,
                navigation_system.agentPositions,
                navigation_system.agentTypes,
                config,
                current_scene_result.scene_name,
                last_step_number,
                true,
                current_scene_result.nav_mesh,
                scene_anomalies);
            pathfinding_analyzer.build_for_nav_mesh(navigation_system.navMesh, navigation_system.nav_mesh_build_count);
            if (config.static_probes_on_rebuild > 0)
            {
                CorrectnessConfig probe_config = config;
                probe_config.max_static_path_probes = config.static_probes_on_rebuild;
                pathfinding_analyzer.run_static_probes(
                    navigation_system.navMesh,
                    navigation_system.nav_mesh_build_count,
                    current_scene_result.nav_mesh,
                    probe_config,
                    current_scene_result.scene_name,
                    last_step_number,
                    current_scene_result.pathfinding,
                    scene_anomalies);
            }
        }

        int step_stride = config.agent_analysis_step_interval > 0 ? config.agent_analysis_step_interval : 1;
        pathfinding_analyzer.finalize_report(current_scene_result.pathfinding);
        agents_analyzer.finalize_report(
            navigation_system,
            config,
            current_scene_result.scene_name,
            last_step_number,
            step_stride,
            scene_anomalies,
            current_scene_result.agents);

        vector<CorrectnessAnomaly> trimmed;
        trim_top_anomalies_by_category(scene_anomalies, config.max_anomalies_per_category, trimmed);
        int trimmed_count = trimmed.size();
        for (int i = 0; i < trimmed_count; i++)
        {
            all_top_anomalies.push_back(trimmed[i]);
        }
        scene_anomalies.clear();

        scene_results.push_back(current_scene_result);
    }

    void DebugCorrectnessNavigationSystem::trim_top_anomalies_by_category(
        vector<CorrectnessAnomaly> &source,
        int max_per_category,
        vector<CorrectnessAnomaly> &destination)
    {
        destination.clear();
        if (source.size() == 0 || max_per_category <= 0)
        {
            return;
        }

        vector<CorrectnessAnomaly> sorted_copy = source;
        sort(sorted_copy.begin(), sorted_copy.end(), [](const CorrectnessAnomaly &a, const CorrectnessAnomaly &b) {
            if (a.category != b.category)
            {
                return a.category < b.category;
            }
            if (a.severity != b.severity)
            {
                return a.severity > b.severity;
            }
            return a.step < b.step;
        });

        unordered_map<string, int> counts_by_category;
        int sorted_count = sorted_copy.size();
        for (int i = 0; i < sorted_count; i++)
        {
            int cur = counts_by_category[sorted_copy[i].category];
            if (cur < max_per_category)
            {
                counts_by_category[sorted_copy[i].category] = cur + 1;
                destination.push_back(sorted_copy[i]);
            }
        }
    }

    string DebugCorrectnessNavigationSystem::escape_json_string(const string &input)
    {
        ostringstream out;
        int count = input.size();
        for (int i = 0; i < count; i++)
        {
            char c = input[i];
            if (c == '\\')
            {
                out << "\\\\";
            }
            else if (c == '\"')
            {
                out << "\\\"";
            }
            else if (c == '\n')
            {
                out << "\\n";
            }
            else if (c == '\r')
            {
                out << "\\r";
            }
            else if (c == '\t')
            {
                out << "\\t";
            }
            else
            {
                out << c;
            }
        }
        return out.str();
    }

    void DebugCorrectnessNavigationSystem::write_summary_json()
    {
        ostringstream json;
        json << std::fixed << std::setprecision(6);
        json << "{\n";
        json << "  \"scenes_count\": " << scene_results.size() << ",\n";
        json << "  \"scenes\": [\n";

        int scenes_count = scene_results.size();
        for (int i = 0; i < scenes_count; i++)
        {
            if (i > 0)
            {
                json << ",\n";
            }
            json << "    {\n";
            json << "      \"scene\": \"" << escape_json_string(scene_results[i].scene_name) << "\",\n";
            json << "      \"scene_index\": " << scene_results[i].scene_index << ",\n";

            json << "      \"nav_mesh\": {\n";
            json << "        \"builds_analyzed\": " << scene_results[i].nav_mesh.nav_mesh_builds_analyzed << ",\n";
            json << "        \"all_points_count\": " << scene_results[i].nav_mesh.all_points_count << ",\n";
            json << "        \"all_triangles_count\": " << scene_results[i].nav_mesh.all_triangles_count << ",\n";
            json << "        \"walkable_triangles_count\": " << scene_results[i].nav_mesh.walkable_triangles_count << ",\n";
            json << "        \"unwalkable_triangles_count\": " << scene_results[i].nav_mesh.unwalkable_triangles_count << ",\n";
            json << "        \"obstacles_count\": " << scene_results[i].nav_mesh.obstacles_count << ",\n";
            json << "        \"failed_constrained_edges_count\": " << scene_results[i].nav_mesh.failed_constrained_edges_count << ",\n";
            json << "        \"total_failed_constrained_edges_across_builds\": " << scene_results[i].nav_mesh.total_failed_constrained_edges_across_builds << ",\n";
            json << "        \"duplicate_vertices_count\": " << scene_results[i].nav_mesh.duplicate_vertices_count << ",\n";
            json << "        \"degenerate_triangles_count\": " << scene_results[i].nav_mesh.degenerate_triangles_count << ",\n";
            json << "        \"sliver_triangles_count\": " << scene_results[i].nav_mesh.sliver_triangles_count << ",\n";
            json << "        \"min_triangle_angle_degrees\": " << scene_results[i].nav_mesh.min_triangle_angle_degrees << ",\n";
            json << "        \"overlapping_obstacle_pairs_count\": " << scene_results[i].nav_mesh.overlapping_obstacle_pairs_count << ",\n";
            json << "        \"interior_obstacle_edges_count\": " << scene_results[i].nav_mesh.interior_obstacle_edges_count << ",\n";
            json << "        \"centroid_walkability_mismatches_count\": " << scene_results[i].nav_mesh.centroid_walkability_mismatches_count << ",\n";
            json << "        \"hull_boundary_mismatches_count\": " << scene_results[i].nav_mesh.hull_boundary_mismatches_count << ",\n";
            json << "        \"walkable_components_count\": " << scene_results[i].nav_mesh.walkable_components_count << ",\n";
            json << "        \"enclosed_pockets_count\": " << scene_results[i].nav_mesh.enclosed_pockets_count << ",\n";
            json << "        \"enclosed_pockets_triangle_count\": " << scene_results[i].nav_mesh.enclosed_pockets_triangle_count << ",\n";
            json << "        \"enclosed_pockets_area\": " << scene_results[i].nav_mesh.enclosed_pockets_area << ",\n";
            json << "        \"largest_component_area_fraction\": " << scene_results[i].nav_mesh.largest_component_area_fraction << ",\n";
            json << "        \"trapped_agents_in_pockets_count\": " << scene_results[i].nav_mesh.trapped_agents_in_pockets_count << ",\n";
            json << "        \"unreachable_destinations_count\": " << scene_results[i].nav_mesh.unreachable_destinations_count << ",\n";
            json << "        \"agents_spawned_in_unwalkable_count\": " << scene_results[i].nav_mesh.agents_spawned_in_unwalkable_count << "\n";
            json << "      },\n";

            json << "      \"pathfinding\": {\n";
            json << "        \"static_probes_total\": " << scene_results[i].pathfinding.static_probes_total << ",\n";
            json << "        \"static_probes_reachable\": " << scene_results[i].pathfinding.static_probes_reachable << ",\n";
            json << "        \"static_probes_succeeded\": " << scene_results[i].pathfinding.static_probes_succeeded << ",\n";
            json << "        \"static_probes_failed_reachable\": " << scene_results[i].pathfinding.static_probes_failed_reachable << ",\n";
            json << "        \"live_paths_checked\": " << scene_results[i].pathfinding.live_paths_checked << ",\n";
            json << "        \"total_paths_evaluated\": " << scene_results[i].pathfinding.total_paths_evaluated << ",\n";
            json << "        \"unwalkable_segment_violations_count\": " << scene_results[i].pathfinding.unwalkable_segment_violations_count << ",\n";
            json << "        \"boundary_detour_waypoints_count\": " << scene_results[i].pathfinding.boundary_detour_waypoints_count << ",\n";
            json << "        \"suboptimality_ratio_mean\": " << scene_results[i].pathfinding.suboptimality_ratio_mean << ",\n";
            json << "        \"suboptimality_ratio_p95\": " << scene_results[i].pathfinding.suboptimality_ratio_p95 << ",\n";
            json << "        \"suboptimality_ratio_max\": " << scene_results[i].pathfinding.suboptimality_ratio_max << ",\n";
            json << "        \"paths_over_5_percent_suboptimal\": " << scene_results[i].pathfinding.paths_over_5_percent_suboptimal << ",\n";
            json << "        \"paths_over_15_percent_suboptimal\": " << scene_results[i].pathfinding.paths_over_15_percent_suboptimal << ",\n";
            json << "        \"midpoint_bloat_ratio_mean\": " << scene_results[i].pathfinding.midpoint_bloat_ratio_mean << ",\n";
            json << "        \"midpoint_bloat_ratio_p95\": " << scene_results[i].pathfinding.midpoint_bloat_ratio_p95 << ",\n";
            json << "        \"midpoint_bloat_ratio_max\": " << scene_results[i].pathfinding.midpoint_bloat_ratio_max << "\n";
            json << "      },\n";

            json << "      \"agents\": {\n";
            json << "        \"steps_observed\": " << scene_results[i].agents.steps_observed << ",\n";
            json << "        \"max_dynamic_agents\": " << scene_results[i].agents.max_dynamic_agents << ",\n";
            json << "        \"final_dynamic_agents\": " << scene_results[i].agents.final_dynamic_agents << ",\n";
            json << "        \"total_agent_step_samples\": " << scene_results[i].agents.total_agent_step_samples << ",\n";
            json << "        \"overlapping_pair_steps\": " << scene_results[i].agents.overlapping_pair_steps << ",\n";
            json << "        \"severe_overlap_pair_steps\": " << scene_results[i].agents.severe_overlap_pair_steps << ",\n";
            json << "        \"contact_onset_events\": " << scene_results[i].agents.contact_onset_events << ",\n";
            json << "        \"high_speed_impact_events\": " << scene_results[i].agents.high_speed_impact_events << ",\n";
            json << "        \"near_field_encounters\": " << scene_results[i].agents.near_field_encounters << ",\n";
            json << "        \"near_field_clean_passes\": " << scene_results[i].agents.near_field_clean_passes << ",\n";
            json << "        \"penetration_ratio_mean\": " << scene_results[i].agents.penetration_ratio_mean << ",\n";
            json << "        \"penetration_ratio_p95\": " << scene_results[i].agents.penetration_ratio_p95 << ",\n";
            json << "        \"penetration_ratio_max\": " << scene_results[i].agents.penetration_ratio_max << ",\n";
            json << "        \"closing_speed_ratio_mean\": " << scene_results[i].agents.closing_speed_ratio_mean << ",\n";
            json << "        \"closing_speed_ratio_p95\": " << scene_results[i].agents.closing_speed_ratio_p95 << ",\n";
            json << "        \"closing_speed_ratio_max\": " << scene_results[i].agents.closing_speed_ratio_max << ",\n";
            json << "        \"overlap_agent_step_fraction\": " << scene_results[i].agents.overlap_agent_step_fraction << ",\n";
            json << "        \"severe_overlap_agent_step_fraction\": " << scene_results[i].agents.severe_overlap_agent_step_fraction << ",\n";
            json << "        \"near_field_clean_pass_ratio\": " << scene_results[i].agents.near_field_clean_pass_ratio << ",\n";
            json << "        \"direction_reversal_rate\": " << scene_results[i].agents.direction_reversal_rate << ",\n";
            json << "        \"forward_motion_samples\": " << scene_results[i].agents.forward_motion_samples << ",\n";
            json << "        \"lateral_wobble_events\": " << scene_results[i].agents.lateral_wobble_events << ",\n";
            json << "        \"lateral_wobble_rate\": " << scene_results[i].agents.lateral_wobble_rate << ",\n";
            json << "        \"angular_jitter_deg_mean\": " << scene_results[i].agents.angular_jitter_deg_mean << ",\n";
            json << "        \"angular_jitter_deg_p95\": " << scene_results[i].agents.angular_jitter_deg_p95 << ",\n";
            json << "        \"displacement_efficiency_mean\": " << scene_results[i].agents.displacement_efficiency_mean << ",\n";
            json << "        \"displacement_efficiency_p10\": " << scene_results[i].agents.displacement_efficiency_p10 << ",\n";
            json << "        \"shaking_agent_step_fraction\": " << scene_results[i].agents.shaking_agent_step_fraction << ",\n";
            json << "        \"frozen_agent_step_fraction\": " << scene_results[i].agents.frozen_agent_step_fraction << ",\n";
            json << "        \"dense_crowd_forward_progress_ratio\": " << scene_results[i].agents.dense_crowd_forward_progress_ratio << ",\n";
            json << "        \"arrival_fraction\": " << scene_results[i].agents.arrival_fraction << ",\n";
            json << "        \"settled_fraction\": " << scene_results[i].agents.settled_fraction << ",\n";
            json << "        \"steps_to_50_percent_arrived\": " << scene_results[i].agents.steps_to_50_percent_arrived << ",\n";
            json << "        \"steps_to_90_percent_arrived\": " << scene_results[i].agents.steps_to_90_percent_arrived << ",\n";
            json << "        \"repath_failure_triggers\": " << scene_results[i].agents.repath_failure_triggers << ",\n";
            json << "        \"agents_in_unwalkable_triangle_steps\": " << scene_results[i].agents.agents_in_unwalkable_triangle_steps << ",\n";
            json << "        \"agents_in_unwalkable_on_spawn_steps\": " << scene_results[i].agents.agents_in_unwalkable_on_spawn_steps << ",\n";
            json << "        \"agents_in_unwalkable_after_nav_mesh_change_steps\": " << scene_results[i].agents.agents_in_unwalkable_after_nav_mesh_change_steps << ",\n";
            json << "        \"agents_in_unwalkable_wall_squeeze_steps\": " << scene_results[i].agents.agents_in_unwalkable_wall_squeeze_steps << ",\n";
            json << "        \"agents_outside_world_bounds_steps\": " << scene_results[i].agents.agents_outside_world_bounds_steps << ",\n";
            json << "        \"corner_stuck_agent_steps\": " << scene_results[i].agents.corner_stuck_agent_steps << ",\n";
            json << "        \"corner_stuck_agent_step_fraction\": " << scene_results[i].agents.corner_stuck_agent_step_fraction << ",\n";
            json << "        \"corner_stuck_episodes\": " << scene_results[i].agents.corner_stuck_episodes << ",\n";
            json << "        \"corner_stuck_duration_mean_steps\": " << scene_results[i].agents.corner_stuck_duration_mean_steps << ",\n";
            json << "        \"corner_stuck_duration_max_steps\": " << scene_results[i].agents.corner_stuck_duration_max_steps << ",\n";
            json << "        \"corner_stuck_resolved_by_repath\": " << scene_results[i].agents.corner_stuck_resolved_by_repath << ",\n";
            json << "        \"premature_path_cancellation_events\": " << scene_results[i].agents.premature_path_cancellation_events << ",\n";
            json << "        \"search_path_later_reachable_steps\": " << scene_results[i].agents.search_path_later_reachable_steps << ",\n";
            json << "        \"search_path_later_stuck_episodes\": " << scene_results[i].agents.search_path_later_stuck_episodes << "\n";
            json << "      }\n";
            json << "    }";
        }

        json << "\n  ]\n";
        json << "}\n";

        File summary_file;
        summary_file.open(config.summary_file_name);
        summary_file.write(json.str());
        summary_file.close();
    }

    void DebugCorrectnessNavigationSystem::write_anomalies_log()
    {
        File log_file;
        log_file.open(config.anomalies_file_name);
        log_file.write("# Navigation Correctness Top Anomalies (capped per category per scene)\n");

        int count = all_top_anomalies.size();
        for (int i = 0; i < count; i++)
        {
            ostringstream line;
            line << std::fixed << std::setprecision(4);
            line << "[" << all_top_anomalies[i].scene_name
                 << "][step=" << all_top_anomalies[i].step
                 << "][" << all_top_anomalies[i].category
                 << "][severity=" << all_top_anomalies[i].severity
                 << "] " << all_top_anomalies[i].detail << "\n";
            log_file.write(line.str());
        }
        log_file.close();
    }

    void DebugCorrectnessNavigationSystem::print_summary_table()
    {
        printf("\n=== Navigation Correctness Summary ===\n");
        printf("%-35s %5s %5s %6s %7s %6s %7s %7s %7s %7s %7s %7s %7s %7s %7s %6s %6s %6s\n",
               "Scene", "EdgeE", "Pockt", "SubMax", "BloatMn", "BndDet", "OvlpFr", "SevOvlp", "PenP95", "ClsSpd", "WoblFr", "ShakeFr", "FrozeFr", "ArrivFr", "Unwlk", "CrnrSt", "Cancel", "SplStk");
        printf("-------------------------------------------------------------------------------------------------------------------------------------------------------------------------\n");

        int scenes_count = scene_results.size();
        for (int i = 0; i < scenes_count; i++)
        {
            printf("%-35s %5d %5d %6.2f %7.2f %6d %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7.3f %7lld %6lld %6lld %6lld\n",
                   scene_results[i].scene_name.c_str(),
                   scene_results[i].nav_mesh.failed_constrained_edges_count,
                   scene_results[i].nav_mesh.enclosed_pockets_count,
                   scene_results[i].pathfinding.suboptimality_ratio_max,
                   scene_results[i].pathfinding.midpoint_bloat_ratio_mean,
                   scene_results[i].pathfinding.boundary_detour_waypoints_count,
                   scene_results[i].agents.overlap_agent_step_fraction,
                   scene_results[i].agents.severe_overlap_agent_step_fraction,
                   scene_results[i].agents.penetration_ratio_p95,
                   scene_results[i].agents.closing_speed_ratio_mean,
                   scene_results[i].agents.lateral_wobble_rate,
                   scene_results[i].agents.shaking_agent_step_fraction,
                   scene_results[i].agents.frozen_agent_step_fraction,
                   scene_results[i].agents.arrival_fraction,
                   (long long)scene_results[i].agents.agents_in_unwalkable_triangle_steps,
                   (long long)scene_results[i].agents.corner_stuck_episodes,
                   (long long)scene_results[i].agents.premature_path_cancellation_events,
                   (long long)scene_results[i].agents.search_path_later_stuck_episodes);
        }
        fflush(stdout);
    }

    void DebugCorrectnessNavigationSystem::finish()
    {
        if (is_time_series_open)
        {
            time_series_file.close();
            is_time_series_open = false;
        }
        write_summary_json();
        write_anomalies_log();
        print_summary_table();
    }
}
