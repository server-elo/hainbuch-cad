// Native C++17 AddressSanitizer + UndefinedBehaviorSanitizer harness for the
// owning TLS cancellation stack and cancellable `std::recursive_timed_mutex` lock queue.
// Built and run in CI with:
//   c++ -std=c++17 -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer -pthread \
//       crates/hainbuch-kernel/cpp/test_cancel_safety_asan.cpp -o /tmp/test_cancel_asan && /tmp/test_cancel_asan

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

struct OcctCancelFlag {
    std::shared_ptr<std::atomic<bool>> state = std::make_shared<std::atomic<bool>>(false);
};

struct CancelStackEntry {
    uint64_t token_id;
    std::shared_ptr<std::atomic<bool>> state;
};

thread_local std::vector<CancelStackEntry> g_tl_cancel_stack;
thread_local uint64_t g_tl_cancel_seq = 0;

uint64_t push_cancel(const OcctCancelFlag& flag) {
    const uint64_t tid = ++g_tl_cancel_seq;
    g_tl_cancel_stack.push_back(CancelStackEntry{tid, flag.state});
    return tid;
}

void pop_cancel(uint64_t token_id) {
    for (size_t i = g_tl_cancel_stack.size(); i > 0; --i) {
        if (g_tl_cancel_stack[i - 1].token_id == token_id) {
            g_tl_cancel_stack.erase(
                g_tl_cancel_stack.begin() + static_cast<std::ptrdiff_t>(i - 1));
            return;
        }
    }
}

bool is_cancelled() noexcept {
    for (size_t i = g_tl_cancel_stack.size(); i > 0; --i) {
        const auto& st = g_tl_cancel_stack[i - 1].state;
        if (st && st->load(std::memory_order_acquire)) {
            return true;
        }
    }
    return false;
}

struct CancelledErr : public std::runtime_error {
    explicit CancelledErr(const char* op) : std::runtime_error(op) {}
};

std::recursive_timed_mutex g_mutex;

struct CancellableScopedLock {
    std::recursive_timed_mutex& m;
    bool locked = false;
    explicit CancellableScopedLock(std::recursive_timed_mutex& mtx, const char* op) : m(mtx) {
        if (op != nullptr && is_cancelled()) {
            throw CancelledErr(op);
        }
        if (m.try_lock()) {
            locked = true;
            return;
        }
        while (!m.try_lock_for(std::chrono::milliseconds(1))) {
            if (op != nullptr && is_cancelled()) {
                throw CancelledErr(op);
            }
        }
        locked = true;
    }
    ~CancellableScopedLock() {
        if (locked) {
            m.unlock();
        }
    }
};

void test_out_of_order_drop_no_uaf() {
    auto a = std::make_unique<OcctCancelFlag>();
    auto b = std::make_unique<OcctCancelFlag>();
    auto c = std::make_unique<OcctCancelFlag>();

    const uint64_t ta = push_cancel(*a);
    const uint64_t tb = push_cancel(*b);
    const uint64_t tc = push_cancel(*c);
    assert(g_tl_cancel_stack.size() == 3);

    // Destroy original owner `a` BEFORE popping `ta` (previously a guaranteed UAF with raw ptrs!)
    a.reset();
    pop_cancel(tb); // out-of-order middle pop
    assert(g_tl_cancel_stack.size() == 2);
    assert(!is_cancelled());

    // Trip `c`, destroy `b`, pop `ta` out of order -> `c` still active and owned cleanly
    c->state->store(true, std::memory_order_release);
    b.reset();
    pop_cancel(ta);
    assert(g_tl_cancel_stack.size() == 1);
    assert(is_cancelled());

    // Destroy `c` before popping `tc` -> TLS still holds strong shared_ptr, zero UAF!
    c.reset();
    assert(is_cancelled());
    pop_cancel(tc);
    assert(g_tl_cancel_stack.empty());
    assert(!is_cancelled());
}

void test_concurrent_cancellable_lock_queue() {
    std::atomic<bool> holder_acquired{false};
    std::atomic<bool> release_holder{false};
    std::thread holder([&]() {
        CancellableScopedLock lk(g_mutex, nullptr);
        holder_acquired.store(true, std::memory_order_release);
        while (!release_holder.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    while (!holder_acquired.load(std::memory_order_acquire)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    constexpr int kWorkers = 8;
    std::vector<OcctCancelFlag> flags(kWorkers);
    std::atomic<int> cancelled_count{0};
    std::vector<std::thread> workers;
    workers.reserve(kWorkers);

    const auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < kWorkers; ++i) {
        workers.emplace_back([&, i]() {
            const uint64_t tid = push_cancel(flags[i]);
            try {
                CancellableScopedLock lk(g_mutex, "QueuedOp");
            } catch (const CancelledErr&) {
                cancelled_count.fetch_add(1, std::memory_order_acq_rel);
            }
            pop_cancel(tid);
            assert(g_tl_cancel_stack.empty());
        });
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(8));
    for (int i = 0; i < kWorkers; ++i) {
        flags[i].state->store(true, std::memory_order_release);
    }
    for (auto& w : workers) {
        w.join();
    }
    const auto elapsed_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - t0)
            .count();
    release_holder.store(true, std::memory_order_release);
    holder.join();

    assert(cancelled_count.load() == kWorkers);
    assert(elapsed_ms < 250);
    std::cout << "ASan+UBSan cancel safety passed (" << kWorkers
              << " queued workers cancelled in " << elapsed_ms << " ms)\n";
}

} // namespace

int main() {
    test_out_of_order_drop_no_uaf();
    test_concurrent_cancellable_lock_queue();
    return 0;
}
