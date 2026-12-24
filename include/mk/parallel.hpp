// Minimal fork-join parallel loop with a global thread cap.
#pragma once
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <mutex>
#include <thread>
#include <vector>

namespace mk {

// The cap may change between two calls; never size an array with it for a loop that follows.
int threadCount();
void setThreadCount(int n);
// True while the calling thread is already a worker; nested loops then run serially.
bool& insideParallel();

// Calls f(begin, end, workerIndex) on chunks of at most `grain` items. The first exception
// stops the loop and is rethrown on the calling thread once every worker has finished.
template <class F> void parallelFor(size_t n, size_t grain, F&& f) {
    if (n == 0) return;
    if (grain == 0) grain = 1;
    size_t chunks = (n + grain - 1) / grain;
    int workers = int(std::min<size_t>(size_t(threadCount()), chunks));
    if (workers <= 1 || insideParallel()) {
        f(size_t(0), n, 0);
        return;
    }
    std::atomic<size_t> next{0};
    std::exception_ptr error;
    std::mutex errorLock;
    auto run = [&](int id) {
        insideParallel() = true;
        try {
            for (;;) {
                size_t c = next.fetch_add(1);
                if (c >= chunks) break;
                size_t b = c * grain, e = b + grain < n ? b + grain : n;
                f(b, e, id);
            }
        } catch (...) {
            next = chunks;
            std::lock_guard<std::mutex> g(errorLock);
            if (!error) error = std::current_exception();
        }
        insideParallel() = false;
    };
    std::vector<std::thread> pool;
    pool.reserve(size_t(workers - 1));
    try {
        for (int i = 1; i < workers; i++) pool.emplace_back(run, i);
    } catch (...) {
        // The system has no more threads: the ones that started share the work.
    }
    run(0);
    for (auto& t : pool) t.join();
    if (error) std::rethrow_exception(error);
}

} // namespace mk
