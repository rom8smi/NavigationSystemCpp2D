#ifndef RTS_CORRECTNESS_PATHFINDING_REPORT_HPP
#define RTS_CORRECTNESS_PATHFINDING_REPORT_HPP

namespace rts
{
    struct CorrectnessPathfindingReport
    {
        int static_probes_total;
        int static_probes_reachable;
        int static_probes_succeeded;
        int static_probes_failed_reachable;

        int live_paths_checked;
        int total_paths_evaluated;
        int unwalkable_segment_violations_count;
        int boundary_detour_waypoints_count;

        float suboptimality_ratio_mean;
        float suboptimality_ratio_p95;
        float suboptimality_ratio_max;
        int paths_over_5_percent_suboptimal;
        int paths_over_15_percent_suboptimal;

        float midpoint_bloat_ratio_mean;
        float midpoint_bloat_ratio_p95;
        float midpoint_bloat_ratio_max;

        CorrectnessPathfindingReport();
    };
}

#endif
