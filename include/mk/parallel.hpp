// Minimal fork-join parallel loop with a global thread cap.
#pragma once
#include <atomic>
#include <cstddef>
#include <thread>
#include <vector>

namespace mk {

int threadCount();
void setThreadCount(int n);
// True while the calling thread is already a worker; nested loops then run serially.
bool& insideParallel();

// Calls f(begin, end, workerIndex) on chunks of at most `grain` items.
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
    auto run = [&](int id) {
        insideParallel() = true;
        for (;;) {
            size_t c = next.fetch_add(1);
            if (c >= chunks) break;
            size_t b = c * grain, e = b + grain < n ? b + grain : n;
            f(b, e, id);
        }
        insideParallel() = false;
    };
    std::vector<std::thread> pool;
    pool.reserve(size_t(workers - 1));
    for (int i = 1; i < workers; i++) pool.emplace_back(run, i);
    run(0);
    for (auto& t : pool) t.join();
}

} // namespace mk
