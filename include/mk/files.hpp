// File access with UTF-8 paths on every system.
#pragma once
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace mk {

std::filesystem::path toPath(const std::string& utf8);
std::string fromPath(const std::filesystem::path& p); // UTF-8, forward slashes
std::FILE* openFile(const std::string& utf8, const char* mode); // nullptr on failure
std::vector<unsigned char> readFile(const std::string& utf8);    // throws
// Creates the folder that will hold `file`. Throws when that is not possible.
void createParentFolder(const std::string& file);

} // namespace mk
