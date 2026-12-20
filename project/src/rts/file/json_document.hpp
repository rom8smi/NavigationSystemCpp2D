#ifndef RTS_JSON_DOCUMENT_HPP
#define RTS_JSON_DOCUMENT_HPP

#include <string>
#include <vector>
#include "json_value.hpp"

using namespace std;

namespace rts
{
    struct JsonDocument
    {
        vector<JsonValue> values;
        int root_index;

        bool try_get_field(int object_index, const string &key, int &out_value_index) const;
        bool try_get_string(int object_index, const string &key, string &out_value) const;
        bool try_get_int(int object_index, const string &key, int &out_value) const;
        bool try_get_float(int object_index, const string &key, float &out_value) const;
        bool try_get_bool(int object_index, const string &key, bool &out_value) const;
        bool try_get_array(int object_index, const string &key, int &out_array_index) const;
    };
}

#endif
