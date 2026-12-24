#include "pipe.hpp"
#include "mk/files.hpp"
#include <algorithm>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <cerrno>
#include <csignal>
#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace mk {

#ifdef _WIN32
// Quoting that CommandLineToArgvW and the C runtime undo.
static std::wstring quoted(const std::wstring& a) {
    std::wstring o = L"\"";
    size_t slashes = 0;
    for (wchar_t c : a) {
        if (c == L'"') o.append(slashes + 1, L'\\');
        slashes = c == L'\\' ? slashes + 1 : 0;
        o += c;
    }
    return o.append(slashes, L'\\') + L'"';
}

bool ChildPipe::start(const std::vector<std::string>& args) {
    finish();
    if (args.empty() || args[0].empty()) return false;
    std::string end = args[0].substr(args[0].size() - std::min<size_t>(4, args[0].size()));
    for (char& c : end) c = char(c >= 'A' && c <= 'Z' ? c + 32 : c);
    if (end == ".bat" || end == ".cmd") return false; // the system would hand these to its shell
    std::wstring line;
    for (auto& a : args) line += (line.empty() ? L"" : L" ") + quoted(toPath(a).native());
    SECURITY_ATTRIBUTES inherit{sizeof inherit, nullptr, TRUE};
    HANDLE in = nullptr, out = nullptr;
    if (!CreatePipe(&in, &out, &inherit, 1 << 20)) return false;
    SetHandleInformation(out, HANDLE_FLAG_INHERIT, 0);
    STARTUPINFOW s{};
    s.cb = sizeof s;
    s.dwFlags = STARTF_USESTDHANDLES;
    s.hStdInput = in;
    s.hStdOutput = GetStdHandle(STD_OUTPUT_HANDLE);
    s.hStdError = GetStdHandle(STD_ERROR_HANDLE);
    PROCESS_INFORMATION p{};
    running_ = CreateProcessW(nullptr, line.data(), nullptr, nullptr, TRUE, 0, nullptr, nullptr, &s, &p) != 0;
    CloseHandle(in);
    if (!running_) {
        CloseHandle(out);
        return false;
    }
    CloseHandle(p.hThread);
    process_ = p.hProcess;
    pipe_ = out;
    return true;
}
bool ChildPipe::write(const void* data, size_t bytes) {
    auto* p = static_cast<const char*>(data);
    while (running_ && bytes) {
        DWORD n = 0;
        if (!WriteFile(pipe_, p, DWORD(std::min<size_t>(bytes, 1 << 20)), &n, nullptr)) return false;
        p += n;
        bytes -= n;
    }
    return running_;
}
bool ChildPipe::finish() {
    if (!running_) return false;
    running_ = false;
    CloseHandle(pipe_);
    DWORD code = 1;
    WaitForSingleObject(process_, INFINITE);
    GetExitCodeProcess(process_, &code);
    CloseHandle(process_);
    return code == 0;
}
#else
bool ChildPipe::start(const std::vector<std::string>& args) {
    finish();
    if (args.empty() || args[0].empty()) return false;
    std::vector<char*> argv;
    for (auto& a : args) argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    int fd[2];
    if (pipe(fd)) return false;
    // The child must not hold the writing end, or it would never see the end of its input.
    fcntl(fd[0], F_SETFD, FD_CLOEXEC);
    fcntl(fd[1], F_SETFD, FD_CLOEXEC);
    posix_spawn_file_actions_t act;
    posix_spawn_file_actions_init(&act);
    posix_spawn_file_actions_adddup2(&act, fd[0], 0);
    pid_t pid = 0;
    running_ = posix_spawnp(&pid, argv[0], &act, nullptr, argv.data(), environ) == 0;
    posix_spawn_file_actions_destroy(&act);
    close(fd[0]);
    if (!running_) {
        close(fd[1]);
        return false;
    }
    process_ = int(pid);
    pipe_ = fd[1];
    return true;
}
bool ChildPipe::write(const void* data, size_t bytes) {
    // When the program is gone the write must fail instead of ending this one.
    struct sigaction ignore = {}, old = {};
    ignore.sa_handler = SIG_IGN;
    sigaction(SIGPIPE, &ignore, &old);
    auto* p = static_cast<const char*>(data);
    bool ok = running_;
    while (ok && bytes) {
        ssize_t n = ::write(pipe_, p, bytes);
        if (n < 0 && errno == EINTR) continue;
        ok = n > 0;
        if (ok) {
            p += n;
            bytes -= size_t(n);
        }
    }
    sigaction(SIGPIPE, &old, nullptr);
    return ok;
}
bool ChildPipe::finish() {
    if (!running_) return false;
    running_ = false;
    close(pipe_);
    int status = 0;
    pid_t got;
    do got = waitpid(pid_t(process_), &status, 0);
    while (got < 0 && errno == EINTR);
    return got == pid_t(process_) && WIFEXITED(status) && WEXITSTATUS(status) == 0;
}
#endif

} // namespace mk
