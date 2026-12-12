#ifndef RTS_JSON_VALUE_TYPES_HPP
#define RTS_JSON_VALUE_TYPES_HPP

namespace rts
{
    struct JsonValueTypes
    {
        static const int NULL_VALUE = 0;
        static const int BOOL_VALUE = 1;
        static const int NUMBER_VALUE = 2;
        static const int STRING_VALUE = 3;
        static const int ARRAY_VALUE = 4;
        static const int OBJECT_VALUE = 5;
    };
}

#endif
