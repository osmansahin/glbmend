// Another program that reads bytes from this one.
#pragma once
#include <cstddef>
#include <string>
#include <vector>

namespace mk {

// The program is started directly, not through a shell: names with quotes, $ or % stay what they are.
class ChildPipe {
public:
    ChildPipe() = default;
    ChildPipe(const ChildPipe&) = delete;
    ChildPipe& operator=(const ChildPipe&) = delete;
    ~ChildPipe() { finish(); }
    // args[0] is the program, looked up in PATH; all UTF-8. False when it cannot be started.
    bool start(const std::vector<std::string>& args);
    explicit operator bool() const { return running_; }
    bool write(const void* data, size_t bytes); // false when the program stopped reading
    bool finish();                              // closes the pipe and waits; true for exit code 0

private:
    bool running_ = false;
#ifdef _WIN32
    void* process_ = nullptr;
    void* pipe_ = nullptr;
#else
    int process_ = 0;
    int pipe_ = -1;
#endif
};

} // namespace mk
