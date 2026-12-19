#ifndef RTS_CROWD_SOLVER_MODE_HPP
#define RTS_CROWD_SOLVER_MODE_HPP

namespace rts
{
    struct CrowdSolverMode
    {
        static constexpr int LEGACY_FORCE = 0;
        static constexpr int DAMPED_FORCE = 1;
        static constexpr int PBD_CPA = 2;
        static constexpr int HIERARCHICAL_FLOW = 3;
        static constexpr int HIERARCHICAL_GROUPS = 4;
        static constexpr int COUNT = 5;
    };
}

#endif
