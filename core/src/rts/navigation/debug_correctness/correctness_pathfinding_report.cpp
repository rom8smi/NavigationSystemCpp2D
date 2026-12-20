#include "correctness_pathfinding_report.hpp"

namespace rts
{
    CorrectnessPathfindingReport::CorrectnessPathfindingReport()
    {
        static_probes_total = 0;
        static_probes_reachable = 0;
        static_probes_succeeded = 0;
        static_probes_failed_reachable = 0;
        live_paths_checked = 0;
        total_paths_evaluated = 0;
        unwalkable_segment_violations_count = 0;
        boundary_detour_waypoints_count = 0;
        suboptimality_ratio_mean = 1.0f;
        suboptimality_ratio_p95 = 1.0f;
        suboptimality_ratio_max = 1.0f;
        paths_over_5_percent_suboptimal = 0;
        paths_over_15_percent_suboptimal = 0;
        midpoint_bloat_ratio_mean = 1.0f;
        midpoint_bloat_ratio_p95 = 1.0f;
        midpoint_bloat_ratio_max = 1.0f;
    }
}
