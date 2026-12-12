#include <iostream>
#include <fstream>
#include <cstdio>
#include "file_utils.hpp"

namespace rts
{
    void FileUtils::write_ofstream(const string &file_name, const string &data)
    {
        ofstream file;
        file.open(file_name);
        file.write(data.c_str(), data.length());
        file.close();
    }

    void FileUtils::write_fprintf(const string &file_name, const string &data)
    {
        FILE *file = fopen(file_name.c_str(), "w");
        fprintf(file, "%s", data.c_str());
        fclose(file);
    }

    void FileUtils::write_fwrite(const string &file_name, const string &data)
    {
        FILE *file = fopen(file_name.c_str(), "w");
        fwrite(data.c_str(), sizeof(char), data.length(), file);
        fclose(file);
    }
}
