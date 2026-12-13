#include "positions_kd.hpp"

namespace rts
{
    PositionsKd::PositionsKd()
    {
        dimensions = 0;
    }

    PositionsKd::PositionsKd(int point_dimensions)
    {
        dimensions = point_dimensions;
    }

    int PositionsKd::count() const
    {
        if (dimensions <= 0)
        {
            return 0;
        }
        return (int)coordinates.size() / dimensions;
    }

    void PositionsKd::clear()
    {
        coordinates.clear();
    }

    void PositionsKd::reserve(int points_count)
    {
        if (dimensions > 0)
        {
            coordinates.reserve(points_count * dimensions);
        }
    }

    void PositionsKd::resize(int points_count)
    {
        if (dimensions > 0)
        {
            coordinates.resize(points_count * dimensions);
        }
    }

    void PositionsKd::add_float2(const Float2 &point)
    {
        coordinates.push_back(point.x);
        coordinates.push_back(point.y);
    }

    void PositionsKd::add_float3(const Float3 &point)
    {
        coordinates.push_back(point.x);
        coordinates.push_back(point.y);
        coordinates.push_back(point.z);
    }

    void PositionsKd::set_float2(int index, const Float2 &point)
    {
        int offset = index * dimensions;
        coordinates[offset] = point.x;
        coordinates[offset + 1] = point.y;
    }

    void PositionsKd::set_float3(int index, const Float3 &point)
    {
        int offset = index * dimensions;
        coordinates[offset] = point.x;
        coordinates[offset + 1] = point.y;
        coordinates[offset + 2] = point.z;
    }

    Float2 PositionsKd::get_float2(int index) const
    {
        int offset = index * dimensions;
        return Float2(coordinates[offset], coordinates[offset + 1]);
    }

    Float3 PositionsKd::get_float3(int index) const
    {
        int offset = index * dimensions;
        return Float3(coordinates[offset], coordinates[offset + 1], coordinates[offset + 2]);
    }

    void PositionsKd::copy_point(int destination_index, int source_index)
    {
        int destination_offset = destination_index * dimensions;
        int source_offset = source_index * dimensions;
        for (int dimension_index = 0; dimension_index < dimensions; dimension_index++)
        {
            coordinates[destination_offset + dimension_index] = coordinates[source_offset + dimension_index];
        }
    }

    void PositionsKd::erase_from(int start_point_index)
    {
        if (dimensions <= 0 || start_point_index < 0)
        {
            return;
        }
        int offset = start_point_index * dimensions;
        if (offset < (int)coordinates.size())
        {
            coordinates.erase(coordinates.begin() + offset, coordinates.end());
        }
    }
}
