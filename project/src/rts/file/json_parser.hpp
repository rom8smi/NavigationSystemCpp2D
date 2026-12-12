#ifndef RTS_JSON_PARSER_HPP
#define RTS_JSON_PARSER_HPP

#include <cstddef>
#include <string>
#include "json_document.hpp"

using namespace std;

namespace rts
{
    struct JsonParser
    {
        static bool try_parse(const string &text, JsonDocument &out_doc, string &out_error);
        static void skip_whitespace(const string &text, size_t &pos);
        static bool parse_string_literal(const string &text, size_t &pos, string &out_str, string &out_error);
        static bool parse_value(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error);
        static bool parse_array(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error);
        static bool parse_object(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error);
        static bool parse_number(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error);
    };
}

#endif
