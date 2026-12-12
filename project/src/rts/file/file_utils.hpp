#ifndef RTS_FILE_UTILS_HPP
#define RTS_FILE_UTILS_HPP

#include <string>

using namespace std;

namespace rts
{
    struct FileUtils
    {
        static void write_ofstream(const string &file_name, const string &data);
        static void write_fprintf(const string &file_name, const string &data);
        static void write_fwrite(const string &file_name, const string &data);
    };
}

#endif
