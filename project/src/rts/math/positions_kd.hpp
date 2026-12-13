#ifndef RTS_POSITIONS_KD_HPP
#define RTS_POSITIONS_KD_HPP

#include <vector>
#include "float2.hpp"
#include "float3.hpp"

using namespace std;

namespace rts
{
    struct PositionsKd
    {
        vector<float> coordinates;
        int dimensions;

        PositionsKd();
        PositionsKd(int point_dimensions);
        int count() const;
        void clear();
        void reserve(int points_count);
        void resize(int points_count);
        void add_float2(const Float2 &point);
        void add_float3(const Float3 &point);
        void set_float2(int index, const Float2 &point);
        void set_float3(int index, const Float3 &point);
        Float2 get_float2(int index) const;
        Float3 get_float3(int index) const;
        void copy_point(int destination_index, int source_index);
        void erase_from(int start_point_index);
    };
}

#endif
