#ifndef RTS_CORRECTNESS_ANOMALY_HPP
#define RTS_CORRECTNESS_ANOMALY_HPP

#include <string>

using namespace std;

namespace rts
{
    struct CorrectnessAnomaly
    {
        string category;
        string scene_name;
        int step;
        float severity;
        string detail;

        CorrectnessAnomaly();
    };
}

#endif
