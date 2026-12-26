// File access with UTF-8 paths on every system.
#pragma once
#include <cstdio>
#include <filesystem>
#include <initializer_list>
#include <string>
#include <utility>
#include <vector>

namespace mk {

std::filesystem::path toPath(const std::string& utf8);
std::string fromPath(const std::filesystem::path& p); // UTF-8, forward slashes
std::FILE* openFile(const std::string& utf8, const char* mode); // nullptr on failure
std::vector<unsigned char> readFile(const std::string& utf8);    // throws
// Writes the blocks (address, bytes) as one file. They go to a temporary file next to it that takes the
// name at the end, so that a failure never damages an older file. Throws on failure.
void writeFile(const std::string& utf8, std::initializer_list<std::pair<const void*, size_t>> blocks);
bool isFile(const std::string& utf8);
bool sameFile(const std::string& a, const std::string& b); // two names of one existing file
// Creates the folder that will hold `file`. Throws when that is not possible.
void createParentFolder(const std::string& file);

} // namespace mk
