#ifndef RTS_JSON_VALUE_HPP
#define RTS_JSON_VALUE_HPP

#include <string>
#include <vector>
#include "json_value_types.hpp"

using namespace std;

namespace rts
{
    // Flat pool-based JSON value (no pointers, index-based children)
    struct JsonValue
    {
        int type;
        bool bool_value;
        double number_value;
        string string_value;
        vector<int> array_indices;
        vector<string> object_keys;
        vector<int> object_value_indices;
    };
}

#endif
