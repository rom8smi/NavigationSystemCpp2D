#include "json_parser.hpp"
#include <cctype>
#include <cstdlib>

namespace rts
{
    bool JsonDocument::try_get_field(int object_index, const string &key, int &out_value_index) const
    {
        if (object_index < 0 || object_index >= (int)values.size() ||
            values[object_index].type != JsonValueTypes::OBJECT_VALUE)
        {
            return false;
        }
        int object_keys_count = values[object_index].object_keys.size();
        for (int i = 0; i < object_keys_count; i++)
        {
            if (values[object_index].object_keys[i] == key)
            {
                out_value_index = values[object_index].object_value_indices[i];
                return true;
            }
        }
        return false;
    }

    bool JsonDocument::try_get_string(int object_index, const string &key, string &out_value) const
    {
        int value_index = -1;
        if (!try_get_field(object_index, key, value_index) ||
            values[value_index].type != JsonValueTypes::STRING_VALUE)
        {
            return false;
        }
        out_value = values[value_index].string_value;
        return true;
    }

    bool JsonDocument::try_get_int(int object_index, const string &key, int &out_value) const
    {
        int value_index = -1;
        if (!try_get_field(object_index, key, value_index) ||
            values[value_index].type != JsonValueTypes::NUMBER_VALUE)
        {
            return false;
        }
        out_value = (int)values[value_index].number_value;
        return true;
    }

    bool JsonDocument::try_get_float(int object_index, const string &key, float &out_value) const
    {
        int value_index = -1;
        if (!try_get_field(object_index, key, value_index) ||
            values[value_index].type != JsonValueTypes::NUMBER_VALUE)
        {
            return false;
        }
        out_value = (float)values[value_index].number_value;
        return true;
    }

    bool JsonDocument::try_get_bool(int object_index, const string &key, bool &out_value) const
    {
        int value_index = -1;
        if (!try_get_field(object_index, key, value_index) ||
            values[value_index].type != JsonValueTypes::BOOL_VALUE)
        {
            return false;
        }
        out_value = values[value_index].bool_value;
        return true;
    }

    bool JsonDocument::try_get_array(int object_index, const string &key, int &out_array_index) const
    {
        int value_index = -1;
        if (!try_get_field(object_index, key, value_index) ||
            values[value_index].type != JsonValueTypes::ARRAY_VALUE)
        {
            return false;
        }
        out_array_index = value_index;
        return true;
    }

    void JsonParser::skip_whitespace(const string &text, size_t &pos)
    {
        while (pos < text.size() && std::isspace(static_cast<unsigned char>(text[pos])))
        {
            pos++;
        }
    }

    bool JsonParser::parse_string_literal(const string &text, size_t &pos, string &out_str, string &out_error)
    {
        if (pos >= text.size() || text[pos] != '"')
        {
            out_error = "Expected '\"' at position " + to_string(pos);
            return false;
        }
        pos++;
        out_str.clear();

        while (pos < text.size())
        {
            char c = text[pos++];
            if (c == '"')
            {
                return true;
            }
            if (c == '\\')
            {
                if (pos >= text.size())
                {
                    out_error = "Unterminated escape sequence";
                    return false;
                }
                char esc = text[pos++];
                if (esc == '"' || esc == '\\' || esc == '/')
                {
                    out_str.push_back(esc);
                }
                else if (esc == 'n')
                {
                    out_str.push_back('\n');
                }
                else if (esc == 'r')
                {
                    out_str.push_back('\r');
                }
                else if (esc == 't')
                {
                    out_str.push_back('\t');
                }
                else if (esc == 'b')
                {
                    out_str.push_back('\b');
                }
                else if (esc == 'f')
                {
                    out_str.push_back('\f');
                }
                else
                {
                    out_str.push_back(esc);
                }
            }
            else
            {
                out_str.push_back(c);
            }
        }

        out_error = "Unterminated string literal";
        return false;
    }

    bool JsonParser::parse_array(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error)
    {
        pos++; // skip '['
        int array_index = doc.values.size();
        doc.values.push_back(JsonValue{
            .type = JsonValueTypes::ARRAY_VALUE,
            .bool_value = false,
            .number_value = 0.0,
            .string_value = "",
            .array_indices = vector<int>{},
            .object_keys = vector<string>{},
            .object_value_indices = vector<int>{}});

        skip_whitespace(text, pos);
        if (pos < text.size() && text[pos] == ']')
        {
            pos++;
            out_index = array_index;
            return true;
        }

        while (pos < text.size())
        {
            size_t previous_pos = pos;
            int elem_index = -1;
            if (!parse_value(text, pos, doc, elem_index, out_error))
            {
                return false;
            }
            doc.values[array_index].array_indices.push_back(elem_index);

            skip_whitespace(text, pos);
            if (pos < text.size() && text[pos] == ',')
            {
                pos++;
            }
            else if (pos < text.size() && text[pos] == ']')
            {
                pos++;
                out_index = array_index;
                return true;
            }
            else
            {
                out_error = "Expected ',' or ']' in array at position " + to_string(pos);
                return false;
            }

            if (pos <= previous_pos)
            {
                out_error = "JSON parser made no progress";
                return false;
            }
        }

        out_error = "Unterminated array";
        return false;
    }

    bool JsonParser::parse_object(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error)
    {
        pos++; // skip '{'
        int object_index = doc.values.size();
        doc.values.push_back(JsonValue{
            .type = JsonValueTypes::OBJECT_VALUE,
            .bool_value = false,
            .number_value = 0.0,
            .string_value = "",
            .array_indices = vector<int>{},
            .object_keys = vector<string>{},
            .object_value_indices = vector<int>{}});

        skip_whitespace(text, pos);
        if (pos < text.size() && text[pos] == '}')
        {
            pos++;
            out_index = object_index;
            return true;
        }

        while (pos < text.size())
        {
            size_t previous_pos = pos;
            skip_whitespace(text, pos);
            string key;
            if (!parse_string_literal(text, pos, key, out_error))
            {
                return false;
            }

            skip_whitespace(text, pos);
            if (pos >= text.size() || text[pos] != ':')
            {
                out_error = "Expected ':' after key '" + key + "' at position " + to_string(pos);
                return false;
            }
            pos++;

            int val_index = -1;
            if (!parse_value(text, pos, doc, val_index, out_error))
            {
                return false;
            }

            doc.values[object_index].object_keys.push_back(key);
            doc.values[object_index].object_value_indices.push_back(val_index);

            skip_whitespace(text, pos);
            if (pos < text.size() && text[pos] == ',')
            {
                pos++;
            }
            else if (pos < text.size() && text[pos] == '}')
            {
                pos++;
                out_index = object_index;
                return true;
            }
            else
            {
                out_error = "Expected ',' or '}' in object at position " + to_string(pos);
                return false;
            }

            if (pos <= previous_pos)
            {
                out_error = "JSON parser made no progress";
                return false;
            }
        }

        out_error = "Unterminated object";
        return false;
    }

    bool JsonParser::parse_number(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error)
    {
        const char *start = text.c_str() + pos;
        char *end_ptr = nullptr;
        double val = std::strtod(start, &end_ptr);
        if (end_ptr == start)
        {
            out_error = "Invalid number at position " + to_string(pos);
            return false;
        }
        pos += (size_t)(end_ptr - start);

        out_index = doc.values.size();
        doc.values.push_back(JsonValue{
            .type = JsonValueTypes::NUMBER_VALUE,
            .bool_value = false,
            .number_value = val,
            .string_value = "",
            .array_indices = vector<int>{},
            .object_keys = vector<string>{},
            .object_value_indices = vector<int>{}});
        return true;
    }

    bool JsonParser::parse_value(const string &text, size_t &pos, JsonDocument &doc, int &out_index, string &out_error)
    {
        skip_whitespace(text, pos);
        if (pos >= text.size())
        {
            out_error = "Unexpected end of JSON input";
            return false;
        }

        char c = text[pos];
        if (c == '{')
        {
            return parse_object(text, pos, doc, out_index, out_error);
        }
        if (c == '[')
        {
            return parse_array(text, pos, doc, out_index, out_error);
        }
        if (c == '"')
        {
            string s;
            if (!parse_string_literal(text, pos, s, out_error))
            {
                return false;
            }
            out_index = doc.values.size();
            doc.values.push_back(JsonValue{
                .type = JsonValueTypes::STRING_VALUE,
                .bool_value = false,
                .number_value = 0.0,
                .string_value = s,
                .array_indices = vector<int>{},
                .object_keys = vector<string>{},
                .object_value_indices = vector<int>{}});
            return true;
        }
        if (c == 't' && text.compare(pos, 4, "true") == 0)
        {
            pos += 4;
            out_index = doc.values.size();
            doc.values.push_back(JsonValue{
                .type = JsonValueTypes::BOOL_VALUE,
                .bool_value = true,
                .number_value = 0.0,
                .string_value = "",
                .array_indices = vector<int>{},
                .object_keys = vector<string>{},
                .object_value_indices = vector<int>{}});
            return true;
        }
        if (c == 'f' && text.compare(pos, 5, "false") == 0)
        {
            pos += 5;
            out_index = doc.values.size();
            doc.values.push_back(JsonValue{
                .type = JsonValueTypes::BOOL_VALUE,
                .bool_value = false,
                .number_value = 0.0,
                .string_value = "",
                .array_indices = vector<int>{},
                .object_keys = vector<string>{},
                .object_value_indices = vector<int>{}});
            return true;
        }
        if (c == 'n' && text.compare(pos, 4, "null") == 0)
        {
            pos += 4;
            out_index = doc.values.size();
            doc.values.push_back(JsonValue{
                .type = JsonValueTypes::NULL_VALUE,
                .bool_value = false,
                .number_value = 0.0,
                .string_value = "",
                .array_indices = vector<int>{},
                .object_keys = vector<string>{},
                .object_value_indices = vector<int>{}});
            return true;
        }
        if (c == '-' || std::isdigit(static_cast<unsigned char>(c)))
        {
            return parse_number(text, pos, doc, out_index, out_error);
        }

        out_error = "Unexpected character at position " + to_string(pos);
        return false;
    }

    bool JsonParser::try_parse(const string &text, JsonDocument &out_doc, string &out_error)
    {
        out_doc.values.clear();
        out_doc.root_index = -1;
        out_error.clear();

        size_t pos = 0;
        if (!parse_value(text, pos, out_doc, out_doc.root_index, out_error))
        {
            return false;
        }

        skip_whitespace(text, pos);
        if (pos != text.size())
        {
            out_error = "Trailing characters at position " + to_string(pos);
            return false;
        }

        return true;
    }
}
