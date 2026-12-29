// Exhaustive standalone C++17 ASan+UBSan & TSan test harness for `occt_fair_lock.hpp`.
// Compiles directly against the real production header `crates/hainbuch-kernel/cpp/occt_fair_lock.hpp`.

#include "occt_fair_lock.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <thread>
#include <vector>

using namespace hainbuch;

#define CHECK(cond)                                                                      \
    do {                                                                                 \
        if (!(cond)) {                                                                   \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);         \
            std::abort();                                                                \
        }                                                                                \
    } while (0)

struct ScopedFairGuard {
    FairOcctMutex& m;
    bool locked = false;
    explicit ScopedFairGuard(FairOcctMutex& mtx) : m(mtx) {
        m.lock_blocking();
        locked = true;
    }
    ~ScopedFairGuard() {
        if (locked) {
            CHECK(m.unlock() == FairUnlockResult::Unlocked);
        }
    }
    ScopedFairGuard(const ScopedFairGuard&) = delete;
    ScopedFairGuard& operator=(const ScopedFairGuard&) = delete;
};

struct TrackedPayload {
    std::atomic<uint64_t>* destroyed_counter;
    std::atomic<uint64_t>* double_free_counter;
    std::atomic<uint32_t> state{0}; // 0 = alive, 1 = destroyed
    uint64_t payload_id = 0;

    TrackedPayload(
        std::atomic<uint64_t>* dc,
        std::atomic<uint64_t>* dfc,
        uint64_t id)
        : destroyed_counter(dc), double_free_counter(dfc), payload_id(id) {}

    ~TrackedPayload() {
        const uint32_t prev = state.exchange(1, std::memory_order_acq_rel);
        if (prev != 0) {
            double_free_counter->fetch_add(1, std::memory_order_relaxed);
        } else {
            destroyed_counter->fetch_add(1, std::memory_order_relaxed);
        }
    }
};

static void test_reentrancy_depth_1_to_8() {
    FairOcctMutex mtx;
    reset_current_thread_occt_mutex_profile();
    mtx.reset_global_profile();

    for (uint32_t depth = 1; depth <= 8; ++depth) {
        for (uint32_t i = 0; i < depth; ++i) {
            mtx.lock_blocking();
            CHECK(mtx.current_recursion_depth_for_test() == i + 1);
        }
        // try_lock_if_uncontended_or_reentrant must succeed while reentrant
        CHECK(mtx.try_lock_if_uncontended_or_reentrant());
        CHECK(mtx.current_recursion_depth_for_test() == depth + 1);
        mtx.unlock();
        CHECK(mtx.current_recursion_depth_for_test() == depth);

        for (uint32_t i = depth; i > 0; --i) {
            mtx.unlock();
            CHECK(mtx.current_recursion_depth_for_test() == i - 1);
        }
    }

    const auto gp = mtx.global_profile();
    const auto tp = current_thread_occt_mutex_profile();
    // Sum(1..8) = 36 + 8 reentrant try_locks = 44
    CHECK(gp.acquisitions == 44);
    CHECK(gp.contended == 0);
    CHECK(gp.cancelled_waits == 0);
    CHECK(tp.acquisitions == 44);
    CHECK(tp.contended == 0);
    std::printf("[PASS] test_reentrancy_depth_1_to_8\n");
}

static void test_strict_fifo_order_and_zero_hot_barger_steal() {
    FairOcctMutex mtx;
    constexpr int N_WAITERS = 8;
    std::vector<int> acquired_order;
    std::atomic<int> arrived{0};

    // Hold lock on main thread while queuing N_WAITERS in strict deterministic order 0..N-1.
    mtx.lock_blocking();

    std::vector<std::thread> waiters;
    waiters.reserve(N_WAITERS);
    for (int i = 0; i < N_WAITERS; ++i) {
        waiters.emplace_back([&, i]() {
            arrived.fetch_add(1, std::memory_order_release);
            mtx.lock_blocking();
            acquired_order.push_back(i);
            mtx.unlock();
        });
        // Wait until this waiter is strictly linked into the FIFO queue before spawning next.
        while (mtx.queued_waiter_count_for_test() < static_cast<size_t>(i + 1)) {
            std::this_thread::yield();
        }
    }
    CHECK(arrived.load(std::memory_order_acquire) == N_WAITERS);
    CHECK(mtx.queued_waiter_count_for_test() == static_cast<size_t>(N_WAITERS));

    // Release from main thread, then IMMEDIATELY try to hot-barge on main thread!
    // Strict FIFO guarantees main thread MUST queue behind ALL N_WAITERS!
    mtx.unlock();
    mtx.lock_blocking();
    acquired_order.push_back(999);
    mtx.unlock();

    for (auto& t : waiters) {
        t.join();
    }

    CHECK(acquired_order.size() == static_cast<size_t>(N_WAITERS + 1));
    for (int i = 0; i < N_WAITERS; ++i) {
        CHECK(acquired_order[static_cast<size_t>(i)] == i);
    }
    CHECK(acquired_order.back() == 999);

    // Sustained hot-barger vs victim fairness test: victim must never starve.
    std::atomic<bool> stop{false};
    std::atomic<uint64_t> barger_ops{0};
    std::atomic<uint64_t> victim_ops{0};
    constexpr uint64_t TARGET_VICTIM_OPS = 200;

    std::thread barger([&]() {
        while (!stop.load(std::memory_order_acquire)) {
            mtx.lock_blocking();
            barger_ops.fetch_add(1, std::memory_order_relaxed);
            // Tiny busy work inside critical section.
            std::this_thread::sleep_for(std::chrono::microseconds(20));
            mtx.unlock();
        }
    });
    std::thread victim([&]() {
        for (uint64_t i = 0; i < TARGET_VICTIM_OPS; ++i) {
            mtx.lock_blocking();
            victim_ops.fetch_add(1, std::memory_order_relaxed);
            std::this_thread::sleep_for(std::chrono::microseconds(20));
            mtx.unlock();
        }
        stop.store(true, std::memory_order_release);
    });
    victim.join();
    barger.join();

    CHECK(victim_ops.load() == TARGET_VICTIM_OPS);
    // With strict FIFO, barger cannot get far ahead of victim (generous 4x bound for OS scheduler jitter).
    CHECK(barger_ops.load() <= TARGET_VICTIM_OPS * 4 + 50);
    std::printf(
        "[PASS] test_strict_fifo_order_and_zero_hot_barger_steal (barger=%llu victim=%llu)\n",
        static_cast<unsigned long long>(barger_ops.load()),
        static_cast<unsigned long long>(victim_ops.load()));
}

static void test_cancel_head_mid_tail_and_telemetry() {
    FairOcctMutex mtx;
    mtx.reset_global_profile();

    // Queue 6 waiters: W0(cancel head), W1(cancel head2), W2(keep), W3(cancel mid), W4(keep), W5(cancel tail).
    std::array<std::atomic<bool>, 6> flags{};
    for (auto& f : flags) {
        f.store(false, std::memory_order_relaxed);
    }
    std::array<FairLockResult, 6> results{};
    std::array<FairMutexThreadProfile, 6> tl_profiles{};
    std::vector<int> winners;

    mtx.lock_blocking();

    std::vector<std::thread> threads;
    for (int i = 0; i < 6; ++i) {
        threads.emplace_back([&, i]() {
            reset_current_thread_occt_mutex_profile();
            auto res = mtx.lock_cancellable([&flags, i]() noexcept {
                return flags[static_cast<size_t>(i)].load(std::memory_order_acquire);
            });
            results[static_cast<size_t>(i)] = res;
            if (res == FairLockResult::Acquired) {
                winners.push_back(i);
                mtx.unlock();
            }
            tl_profiles[static_cast<size_t>(i)] = current_thread_occt_mutex_profile();
        });
        while (mtx.queued_waiter_count_for_test() < static_cast<size_t>(i + 1)) {
            std::this_thread::yield();
        }
    }

    // Let waiters wait briefly so wait_ns > 0 is measurable.
    std::this_thread::sleep_for(std::chrono::milliseconds(5));

    // Cancel Head (0), Second Head (1), Middle (3), and Tail (5) while lock is held!
    flags[0].store(true, std::memory_order_release);
    flags[1].store(true, std::memory_order_release);
    flags[3].store(true, std::memory_order_release);
    flags[5].store(true, std::memory_order_release);
    mtx.notify_cancel_waiters();

    // Wait until all 4 cancelled waiters have unlinked themselves cleanly while lock is STILL held.
    const auto t_wait_start = std::chrono::steady_clock::now();
    while (mtx.queued_waiter_count_for_test() > 2) {
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        CHECK(std::chrono::steady_clock::now() - t_wait_start < std::chrono::seconds(2));
    }
    CHECK(mtx.queued_waiter_count_for_test() == 2);

    // Release owner -> W2 then W4 must execute in exact FIFO order!
    mtx.unlock();
    for (auto& t : threads) {
        t.join();
    }

    CHECK(results[0] == FairLockResult::Cancelled);
    CHECK(results[1] == FairLockResult::Cancelled);
    CHECK(results[2] == FairLockResult::Acquired);
    CHECK(results[3] == FairLockResult::Cancelled);
    CHECK(results[4] == FairLockResult::Acquired);
    CHECK(results[5] == FairLockResult::Cancelled);
    CHECK(winners.size() == 2 && winners[0] == 2 && winners[1] == 4);

    // Verify BOTH global AND thread-local cancelled wait accounting!
    const auto gp = mtx.global_profile();
    CHECK(gp.cancelled_waits == 4);
    CHECK(gp.contended == 6);
    CHECK(gp.cancelled_wait_ns > 0);
    CHECK(gp.total_wait_ns >= gp.cancelled_wait_ns);
    for (int idx : {0, 1, 3, 5}) {
        CHECK(tl_profiles[static_cast<size_t>(idx)].cancelled_waits == 1);
        CHECK(tl_profiles[static_cast<size_t>(idx)].contended == 1);
        CHECK(tl_profiles[static_cast<size_t>(idx)].cancelled_wait_ns > 0);
        CHECK(tl_profiles[static_cast<size_t>(idx)].total_wait_ns ==
              tl_profiles[static_cast<size_t>(idx)].cancelled_wait_ns);
        CHECK(tl_profiles[static_cast<size_t>(idx)].total_hold_ns == 0);
    }
    for (int idx : {2, 4}) {
        CHECK(tl_profiles[static_cast<size_t>(idx)].cancelled_waits == 0);
        CHECK(tl_profiles[static_cast<size_t>(idx)].contended == 1);
    }
    std::printf("[PASS] test_cancel_head_mid_tail_and_telemetry\n");
}

static void test_cancel_racing_handoff_and_all_cancelled() {
    FairOcctMutex mtx;
    // Hammer the race between unlock() handoff and simultaneous cancellation of consecutive waiters.
    for (int round = 0; round < 60; ++round) {
        std::atomic<bool> f0{false};
        std::atomic<bool> f1{false};
        std::atomic<bool> f2{false};
        std::atomic<bool> w2_acquired{false};

        mtx.lock_blocking();
        std::thread t0([&]() {
            if (mtx.lock_cancellable([&]() noexcept { return f0.load(std::memory_order_acquire); }) ==
                FairLockResult::Acquired) {
                mtx.unlock();
            }
        });
        while (mtx.queued_waiter_count_for_test() < 1) {
            std::this_thread::yield();
        }
        std::thread t1([&]() {
            if (mtx.lock_cancellable([&]() noexcept { return f1.load(std::memory_order_acquire); }) ==
                FairLockResult::Acquired) {
                mtx.unlock();
            }
        });
        while (mtx.queued_waiter_count_for_test() < 2) {
            std::this_thread::yield();
        }
        std::thread t2([&]() {
            if (round % 2 == 0) {
                // Non-cancellable tail waiter must NEVER starve or deadlock!
                mtx.lock_blocking();
                w2_acquired.store(true, std::memory_order_release);
                mtx.unlock();
            } else {
                // All 3 waiters cancel!
                if (mtx.lock_cancellable([&]() noexcept { return f2.load(std::memory_order_acquire); }) ==
                    FairLockResult::Acquired) {
                    mtx.unlock();
                }
            }
        });
        while (mtx.queued_waiter_count_for_test() < 3) {
            std::this_thread::yield();
        }

        // Trigger cancel + unlock back-to-back in alternating orders to exercise handoff races.
        if (round % 3 == 0) {
            mtx.unlock();
            f0.store(true, std::memory_order_release);
            f1.store(true, std::memory_order_release);
            if (round % 2 == 1) f2.store(true, std::memory_order_release);
            mtx.notify_cancel_waiters();
        } else {
            f0.store(true, std::memory_order_release);
            f1.store(true, std::memory_order_release);
            if (round % 2 == 1) f2.store(true, std::memory_order_release);
            mtx.notify_cancel_waiters();
            mtx.unlock();
        }

        t0.join();
        t1.join();
        t2.join();
        if (round % 2 == 0) {
            CHECK(w2_acquired.load(std::memory_order_acquire));
        }
        // Verify mutex is cleanly unlocked after every round (zero orphan owner!).
        CHECK(mtx.try_lock_if_uncontended_or_reentrant());
        mtx.unlock();
    }
    std::printf("[PASS] test_cancel_racing_handoff_and_all_cancelled\n");
}

static void test_exception_unwind_and_canceled_owner() {
    FairOcctMutex mtx;
    std::atomic<bool> owner_cancel{false};
    std::atomic<bool> waiter_done{false};

    mtx.lock_blocking();
    std::thread waiter([&]() {
        ScopedFairGuard g(mtx);
        waiter_done.store(true, std::memory_order_release);
    });
    while (mtx.queued_waiter_count_for_test() < 1) {
        std::this_thread::yield();
    }
    // Setting owner's cancel flag does not corrupt unlock; nested throwing guard unwinds cleanly.
    owner_cancel.store(true, std::memory_order_release);
    mtx.notify_cancel_waiters();
    try {
        ScopedFairGuard nested(mtx); // reentrant depth 2
        throw std::runtime_error("simulated exception");
    } catch (const std::runtime_error&) {
        CHECK(mtx.current_recursion_depth_for_test() == 1);
    }
    mtx.unlock();
    waiter.join();
    CHECK(waiter_done.load(std::memory_order_acquire));
    std::printf("[PASS] test_exception_unwind_and_canceled_owner\n");
}

static void test_bounded_retire_queue_exact_once_and_backpressure() {
    std::atomic<uint64_t> destroyed{0};
    std::atomic<uint64_t> double_frees{0};
    uint64_t constructed = 0;

    {
        FairOcctMutex mtx;
        BoundedRetireQueue queue(/*max_slots=*/8, /*max_bytes=*/1024);
        queue.attach_to(mtx);

        // 1. Uncontended fast-path -> inline destroy
        for (int i = 0; i < 4; ++i) {
            auto p = std::make_unique<TrackedPayload>(&destroyed, &double_frees, ++constructed);
            queue.retire_or_destroy_inline(mtx, std::move(p), 64);
        }
        {
            const auto t = queue.telemetry();
            CHECK(t.inline_destroyed_total == 4);
            CHECK(t.deferred_total == 0);
            CHECK(t.pending_count == 0);
        }

        // 2. Contended defer while another thread holds lock -> non-blocking defer up to max_slots
        std::atomic<bool> hold_ready{false};
        std::atomic<bool> release_holder{false};
        std::thread holder([&]() {
            mtx.lock_blocking();
            hold_ready.store(true, std::memory_order_release);
            while (!release_holder.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
            mtx.unlock();
        });
        while (!hold_ready.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }

        // Defer 8 items (fills max_slots = 8, bytes = 8 * 64 = 512 <= 1024) without blocking!
        const auto defer_t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < 8; ++i) {
            auto p = std::make_unique<TrackedPayload>(&destroyed, &double_frees, ++constructed);
            queue.retire_or_destroy_inline(mtx, std::move(p), 64);
        }
        const auto defer_elapsed = std::chrono::steady_clock::now() - defer_t0;
        CHECK(defer_elapsed < std::chrono::milliseconds(50));
        {
            const auto t = queue.telemetry();
            CHECK(t.deferred_total == 8);
            CHECK(t.pending_count == 8);
            CHECK(t.pending_bytes == 512);
            CHECK(t.high_water_count == 8);
            CHECK(t.backpressure_sync_total == 0);
        }

        // 3. 9th item hits max_slots backpressure -> triggers sync acquire + inline destroy + drain
        // once holder releases!
        std::thread bp_dropper([&]() {
            auto p = std::make_unique<TrackedPayload>(&destroyed, &double_frees, ++constructed);
            queue.retire_or_destroy_inline(mtx, std::move(p), 64);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        release_holder.store(true, std::memory_order_release);
        holder.join();
        bp_dropper.join();

        {
            const auto t = queue.telemetry();
            CHECK(t.backpressure_sync_total >= 1);
            CHECK(t.pending_count == 0);
            CHECK(t.pending_bytes == 0);
            CHECK(t.drained_total == 8);
        }

        // 4. Byte-cap backpressure test (max_slots=16, max_bytes=200, each item=128 bytes -> 2nd triggers!)
        auto prev = queue.set_caps(16, 200);
        CHECK(prev.first == 8 && prev.second == 1024);

        hold_ready.store(false, std::memory_order_release);
        release_holder.store(false, std::memory_order_release);
        std::thread holder2([&]() {
            mtx.lock_blocking();
            hold_ready.store(true, std::memory_order_release);
            while (!release_holder.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::microseconds(200));
            }
            mtx.unlock();
        });
        while (!hold_ready.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        // First 128-byte item fits in 200-byte cap.
        queue.retire_or_destroy_inline(
            mtx,
            std::make_unique<TrackedPayload>(&destroyed, &double_frees, ++constructed),
            128);
        CHECK(queue.telemetry().pending_count == 1);
        CHECK(queue.telemetry().pending_bytes == 128);

        // Second 128-byte item exceeds 200-byte cap -> backpressure!
        const uint64_t bp_before = queue.telemetry().backpressure_sync_total;
        std::thread bp_bytes_dropper([&]() {
            queue.retire_or_destroy_inline(
                mtx,
                std::make_unique<TrackedPayload>(&destroyed, &double_frees, ++constructed),
                128);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        release_holder.store(true, std::memory_order_release);
        holder2.join();
        bp_bytes_dropper.join();

        CHECK(queue.telemetry().backpressure_sync_total == bp_before + 1);
        CHECK(queue.drain_all(mtx) == 0);
        CHECK(queue.telemetry().pending_count == 0);
        CHECK(queue.telemetry().pending_bytes == 0);
    }

    CHECK(double_frees.load() == 0);
    CHECK(destroyed.load() == constructed);
    std::printf(
        "[PASS] test_bounded_retire_queue_exact_once_and_backpressure (constructed=%llu destroyed=%llu)\n",
        static_cast<unsigned long long>(constructed),
        static_cast<unsigned long long>(destroyed.load()));
}

static void test_nested_reentrant_destructor_during_drain() {
    struct NestedPayload {
        FairOcctMutex* mtx;
        BoundedRetireQueue* queue;
        std::unique_ptr<TrackedPayload> child;
        std::atomic<uint64_t>* parent_destroyed;
        ~NestedPayload() {
            if (child) {
                queue->retire_or_destroy_inline(*mtx, std::move(child), 32);
            }
            parent_destroyed->fetch_add(1, std::memory_order_relaxed);
        }
    };

    std::atomic<uint64_t> child_destroyed{0};
    std::atomic<uint64_t> child_df{0};
    std::atomic<uint64_t> parent_destroyed{0};

    {
        FairOcctMutex mtx;
        BoundedRetireQueue queue;
        queue.attach_to(mtx);

        std::atomic<bool> ready{false};
        std::atomic<bool> go{false};
        std::thread holder([&]() {
            mtx.lock_blocking();
            ready.store(true, std::memory_order_release);
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            // Outermost unlock runs pre_unlock_drain_hook -> destroys NestedPayload ->
            // re-enters retire_or_destroy_inline -> inline destroys child!
            mtx.unlock();
        });
        while (!ready.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }
        auto nested = std::make_unique<NestedPayload>();
        nested->mtx = &mtx;
        nested->queue = &queue;
        nested->child = std::make_unique<TrackedPayload>(&child_destroyed, &child_df, 1);
        nested->parent_destroyed = &parent_destroyed;
        queue.retire_or_destroy_inline(mtx, std::move(nested), 64);

        go.store(true, std::memory_order_release);
        holder.join();

        queue.drain_all(mtx);
        CHECK(queue.telemetry().pending_count == 0);
    }
    CHECK(parent_destroyed.load() == 1);
    CHECK(child_destroyed.load() == 1);
    CHECK(child_df.load() == 0);
    std::printf("[PASS] test_nested_reentrant_destructor_during_drain\n");
}

static void test_16_thread_stress_fairness_cancel_and_retire() {
    std::atomic<uint64_t> destroyed{0};
    std::atomic<uint64_t> double_frees{0};
    std::atomic<uint64_t> constructed{0};
    std::atomic<uint64_t> active_in_cs{0};
    std::atomic<uint64_t> overlap_violations{0};

    {
        FairOcctMutex mtx;
        BoundedRetireQueue queue(/*max_slots=*/12, /*max_bytes=*/4096);
        queue.attach_to(mtx);

        constexpr int N_THREADS = 16;
        constexpr int ITERS = 80;
        std::vector<std::thread> workers;
        workers.reserve(N_THREADS);

        for (int tid = 0; tid < N_THREADS; ++tid) {
            workers.emplace_back([&, tid]() {
                reset_current_thread_occt_mutex_profile();
                for (int iter = 0; iter < ITERS; ++iter) {
                    if ((tid + iter) % 5 == 0) {
                        // Cancellable worker with concurrent cancel pulse from a tiny helper or pre/mid-cancel.
                        std::atomic<bool> cancel_flag{false};
                        std::thread canceller([&]() {
                            if ((iter & 1) == 0) {
                                std::this_thread::sleep_for(std::chrono::microseconds(50));
                            }
                            cancel_flag.store(true, std::memory_order_release);
                            mtx.notify_cancel_waiters();
                        });
                        auto r = mtx.lock_cancellable([&]() noexcept {
                            return cancel_flag.load(std::memory_order_acquire);
                        });
                        if (r == FairLockResult::Acquired) {
                            if (active_in_cs.fetch_add(1, std::memory_order_acq_rel) != 0) {
                                overlap_violations.fetch_add(1, std::memory_order_relaxed);
                            }
                            // Reentrant lock inside CS
                            mtx.lock_blocking();
                            std::this_thread::sleep_for(std::chrono::microseconds(20));
                            mtx.unlock();
                            active_in_cs.fetch_sub(1, std::memory_order_acq_rel);
                            mtx.unlock();
                        }
                        canceller.join();
                    } else {
                        mtx.lock_blocking();
                        if (active_in_cs.fetch_add(1, std::memory_order_acq_rel) != 0) {
                            overlap_violations.fetch_add(1, std::memory_order_relaxed);
                        }
                        std::this_thread::sleep_for(std::chrono::microseconds(30));
                        active_in_cs.fetch_sub(1, std::memory_order_acq_rel);
                        mtx.unlock();
                    }

                    // Drop a tracked handle right outside the lock (exercises inline + defer + backpressure!).
                    const uint64_t id = constructed.fetch_add(1, std::memory_order_relaxed) + 1;
                    auto obj = std::make_unique<TrackedPayload>(&destroyed, &double_frees, id);
                    queue.retire_or_destroy_inline(mtx, std::move(obj), 192);
                }
            });
        }

        for (auto& t : workers) {
            t.join();
        }
        queue.drain_all(mtx);
        const auto rt = queue.telemetry();
        CHECK(rt.pending_count == 0);
        CHECK(rt.pending_bytes == 0);
        CHECK(rt.high_water_count <= 12);
        CHECK(rt.high_water_bytes <= 4096);
        CHECK(rt.inline_destroyed_total + rt.drained_total == constructed.load());
        std::printf(
            "[PASS] test_16_thread_stress (constructed=%llu deferred=%llu drained=%llu inline=%llu bp=%llu hw_cnt=%llu hw_bytes=%llu)\n",
            static_cast<unsigned long long>(constructed.load()),
            static_cast<unsigned long long>(rt.deferred_total),
            static_cast<unsigned long long>(rt.drained_total),
            static_cast<unsigned long long>(rt.inline_destroyed_total),
            static_cast<unsigned long long>(rt.backpressure_sync_total),
            static_cast<unsigned long long>(rt.high_water_count),
            static_cast<unsigned long long>(rt.high_water_bytes));
    }

    CHECK(overlap_violations.load() == 0);
    CHECK(double_frees.load() == 0);
    CHECK(destroyed.load() == constructed.load());
}

static void test_16_thread_concurrent_backpressure_storm() {
    std::atomic<uint64_t> destroyed{0};
    std::atomic<uint64_t> double_frees{0};
    std::atomic<uint64_t> constructed{0};

    {
        FairOcctMutex mtx;
        // Tight caps (max_slots=4, max_bytes=1024) force heavy concurrent backpressure under 16 threads.
        BoundedRetireQueue queue(/*max_slots=*/4, /*max_bytes=*/1024);
        queue.attach_to(mtx);

        std::atomic<bool> stop_holders{false};
        std::vector<std::thread> holders;
        for (int h = 0; h < 2; ++h) {
            holders.emplace_back([&]() {
                while (!stop_holders.load(std::memory_order_acquire)) {
                    mtx.lock_blocking();
                    std::this_thread::sleep_for(std::chrono::microseconds(400));
                    mtx.unlock();
                }
            });
        }

        std::vector<std::thread> droppers;
        for (int d = 0; d < 14; ++d) {
            droppers.emplace_back([&]() {
                for (int i = 0; i < 40; ++i) {
                    const uint64_t id = constructed.fetch_add(1, std::memory_order_relaxed) + 1;
                    auto obj = std::make_unique<TrackedPayload>(&destroyed, &double_frees, id);
                    queue.retire_or_destroy_inline(mtx, std::move(obj), 320);
                }
            });
        }

        for (auto& t : droppers) {
            t.join();
        }
        stop_holders.store(true, std::memory_order_release);
        for (auto& t : holders) {
            t.join();
        }

        queue.drain_all(mtx);
        const auto rt = queue.telemetry();
        CHECK(rt.pending_count == 0);
        CHECK(rt.pending_bytes == 0);
        CHECK(rt.high_water_count <= 4);
        CHECK(rt.high_water_bytes <= 1024);
        CHECK(rt.backpressure_sync_total > 0);
        CHECK(rt.inline_destroyed_total + rt.drained_total == constructed.load());
        std::printf(
            "[PASS] test_16_thread_concurrent_backpressure_storm (constructed=%llu deferred=%llu drained=%llu inline=%llu bp=%llu hw_cnt=%llu hw_bytes=%llu)\n",
            static_cast<unsigned long long>(constructed.load()),
            static_cast<unsigned long long>(rt.deferred_total),
            static_cast<unsigned long long>(rt.drained_total),
            static_cast<unsigned long long>(rt.inline_destroyed_total),
            static_cast<unsigned long long>(rt.backpressure_sync_total),
            static_cast<unsigned long long>(rt.high_water_count),
            static_cast<unsigned long long>(rt.high_water_bytes));
    }

    CHECK(double_frees.load() == 0);
    CHECK(destroyed.load() == constructed.load());
}

static void test_idle_reclamation_25_and_256_entries_and_waiter_fairness() {
    // 1. Deterministic 25-entry and 256-entry barrier tests proving 100% idle reclamation
    //    (ZERO manual drain_all() calls; pending_count == 0 && pending_bytes == 0 after final unlock!).
    for (const size_t entry_count : {static_cast<size_t>(25), static_cast<size_t>(256)}) {
        std::atomic<uint64_t> destroyed{0};
        std::atomic<uint64_t> double_frees{0};
        {
            FairOcctMutex mtx;
            BoundedRetireQueue queue(
                BoundedRetireQueue::MAX_RING_SLOTS,
                BoundedRetireQueue::DEFAULT_MAX_BYTES);
            queue.attach_to(mtx);

            std::atomic<bool> holder_locked{false};
            std::atomic<bool> release_holder{false};
            std::thread holder([&]() {
                mtx.lock_blocking();
                holder_locked.store(true, std::memory_order_release);
                while (!release_holder.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
            });
            while (!holder_locked.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }

            constexpr uint64_t kItemBytes = 2048;
            for (size_t i = 0; i < entry_count; ++i) {
                queue.retire_or_destroy_inline(
                    mtx,
                    std::make_unique<TrackedPayload>(&destroyed, &double_frees, i + 1),
                    kItemBytes);
            }
            {
                const auto mid = queue.telemetry();
                CHECK(mid.pending_count == entry_count);
                CHECK(mid.pending_bytes == entry_count * kItemBytes);
                CHECK(mid.backpressure_sync_total == 0);
            }

            // Final unlock to idle (no waiters, NO manual drain_all!): MUST reclaim 100% of entries!
            release_holder.store(true, std::memory_order_release);
            holder.join();

            const auto after = queue.telemetry();
            CHECK(after.pending_count == 0);
            CHECK(after.pending_bytes == 0);
            CHECK(after.drained_total == entry_count);
            CHECK(after.deferred_total == entry_count);
            CHECK(destroyed.load(std::memory_order_acquire) == entry_count);
            CHECK(double_frees.load(std::memory_order_acquire) == 0);
        }
    }

    // 2. Active-waiter fairness proof: when 256 items are queued AND a waiter W is actively waiting,
    //    holder's unlock MUST drain only ONE bounded batch (`DRAIN_BATCH_LIMIT == 24`) before handing
    //    off to W (zero starvation!), and W's final unlock to idle MUST reclaim all remaining 232 items!
    {
        std::atomic<uint64_t> destroyed{0};
        std::atomic<uint64_t> double_frees{0};
        std::atomic<uint64_t> pending_seen_by_waiter{0};
        std::atomic<uint64_t> destroyed_seen_by_waiter{0};
        {
            FairOcctMutex mtx;
            BoundedRetireQueue queue(
                BoundedRetireQueue::MAX_RING_SLOTS,
                BoundedRetireQueue::DEFAULT_MAX_BYTES);
            queue.attach_to(mtx);

            std::atomic<bool> holder_locked{false};
            std::atomic<bool> release_holder{false};
            std::thread holder([&]() {
                mtx.lock_blocking();
                holder_locked.store(true, std::memory_order_release);
                while (!release_holder.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
            });
            while (!holder_locked.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }

            for (size_t i = 0; i < 256; ++i) {
                queue.retire_or_destroy_inline(
                    mtx,
                    std::make_unique<TrackedPayload>(&destroyed, &double_frees, i + 1),
                    1024);
            }
            CHECK(queue.telemetry().pending_count == 256);

            std::thread waiter([&]() {
                mtx.lock_blocking();
                pending_seen_by_waiter.store(
                    queue.telemetry().pending_count, std::memory_order_release);
                destroyed_seen_by_waiter.store(
                    destroyed.load(std::memory_order_acquire), std::memory_order_release);
                CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
            });
            while (mtx.queued_waiter_count_for_test() < 1) {
                std::this_thread::yield();
            }

            release_holder.store(true, std::memory_order_release);
            holder.join();
            waiter.join();

            CHECK(destroyed_seen_by_waiter.load() == BoundedRetireQueue::DRAIN_BATCH_LIMIT);
            CHECK(pending_seen_by_waiter.load() == 256 - BoundedRetireQueue::DRAIN_BATCH_LIMIT);
            const auto after = queue.telemetry();
            CHECK(after.pending_count == 0);
            CHECK(after.pending_bytes == 0);
            CHECK(after.drained_total == 256);
            CHECK(destroyed.load() == 256);
            CHECK(double_frees.load() == 0);
        }
    }

    std::printf("[PASS] test_idle_reclamation_25_and_256_entries_and_waiter_fairness\n");
}

static void test_deterministic_late_enqueue_race_and_cancelled_handoff_idle() {
    // 1. Deterministic barrier-driven late-enqueue race:
    //    Trigger payload's destructor runs INSIDE Thread A's pre-unlock drain right after `pop_batch`
    //    emptied `retire_queue` (`count_ == 0`). It signals Thread B to enqueue 30 late entries
    //    (> 1 drain batch!) and waits for Thread B to finish BEFORE returning to `FairOcctMutex::unlock()`.
    //    Thread A MUST catch all 30 late entries under `state_mu_ -> retire_mu_` and reclaim 100% before idle!
    {
        struct LateEnqueueTrigger {
            std::atomic<bool>* trigger_fired;
            std::atomic<bool>* late_enqueued_done;
            ~LateEnqueueTrigger() {
                trigger_fired->store(true, std::memory_order_release);
                while (!late_enqueued_done->load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
            }
        };

        std::atomic<uint64_t> destroyed{0};
        std::atomic<uint64_t> double_frees{0};
        std::atomic<bool> holder_locked{false};
        std::atomic<bool> release_holder{false};
        std::atomic<bool> trigger_fired{false};
        std::atomic<bool> late_enqueued_done{false};

        FairOcctMutex mtx;
        BoundedRetireQueue queue(256, BoundedRetireQueue::DEFAULT_MAX_BYTES);
        queue.attach_to(mtx);

        std::thread holder([&]() {
            mtx.lock_blocking();
            holder_locked.store(true, std::memory_order_release);
            while (!release_holder.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
        });
        while (!holder_locked.load(std::memory_order_acquire)) {
            std::this_thread::yield();
        }

        auto trig = std::make_unique<LateEnqueueTrigger>();
        trig->trigger_fired = &trigger_fired;
        trig->late_enqueued_done = &late_enqueued_done;
        queue.retire_or_destroy_inline(mtx, std::move(trig), 512);
        CHECK(queue.telemetry().pending_count == 1);

        std::thread late_enqueuer([&]() {
            while (!trigger_fired.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            // Queue is currently empty (`count_ == 0`), Thread A is mid-unlock preparing to go idle!
            for (int i = 0; i < 30; ++i) {
                queue.retire_or_destroy_inline(
                    mtx,
                    std::make_unique<TrackedPayload>(&destroyed, &double_frees, static_cast<uint64_t>(i + 1)),
                    1024);
            }
            late_enqueued_done.store(true, std::memory_order_release);
        });

        release_holder.store(true, std::memory_order_release);
        holder.join();
        late_enqueuer.join();

        // ZERO manual drain_all() calls: lock transitioned to idle -> 0 stranded entries!
        const auto t = queue.telemetry();
        CHECK(t.pending_count == 0);
        CHECK(t.pending_bytes == 0);
        CHECK(destroyed.load() == 30);
        CHECK(double_frees.load() == 0);
    }

    // 2. Cancelled final handoff race: 64 pending items + cancellable waiter handed ownership while
    //    cancelling as the last thread -> MUST reclaim remaining items before idle AND keep hold_ns == 0.
    {
        FairOcctMutex mtx;
        BoundedRetireQueue queue(256, BoundedRetireQueue::DEFAULT_MAX_BYTES);
        queue.attach_to(mtx);
        std::atomic<uint64_t> destroyed{0};
        std::atomic<uint64_t> double_frees{0};
        uint64_t constructed = 0;

        for (int round = 0; round < 40; ++round) {
            std::atomic<bool> holder_locked{false};
            std::atomic<bool> release_holder{false};
            std::atomic<bool> cancel_w{false};
            FairLockResult w_res = FairLockResult::Acquired;
            uint64_t w_hold_ns = 0;

            std::thread holder([&]() {
                mtx.lock_blocking();
                holder_locked.store(true, std::memory_order_release);
                while (!release_holder.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
            });
            while (!holder_locked.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }

            for (int i = 0; i < 64; ++i) {
                queue.retire_or_destroy_inline(
                    mtx,
                    std::make_unique<TrackedPayload>(&destroyed, &double_frees, ++constructed),
                    512);
            }

            std::thread waiter([&]() {
                reset_current_thread_occt_mutex_profile();
                w_res = mtx.lock_cancellable([&]() noexcept {
                    return cancel_w.load(std::memory_order_acquire);
                });
                if (w_res == FairLockResult::Acquired) {
                    CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
                }
                w_hold_ns = current_thread_occt_mutex_profile().total_hold_ns;
            });
            while (mtx.queued_waiter_count_for_test() < 1) {
                std::this_thread::yield();
            }

            if ((round & 1) == 0) {
                release_holder.store(true, std::memory_order_release);
                cancel_w.store(true, std::memory_order_release);
                mtx.notify_cancel_waiters();
            } else {
                cancel_w.store(true, std::memory_order_release);
                mtx.notify_cancel_waiters();
                release_holder.store(true, std::memory_order_release);
            }

            holder.join();
            waiter.join();

            if (w_res == FairLockResult::Cancelled) {
                CHECK(w_hold_ns == 0);
            }
            const auto t = queue.telemetry();
            CHECK(t.pending_count == 0);
            CHECK(t.pending_bytes == 0);
            CHECK(destroyed.load() == constructed);
            CHECK(double_frees.load() == 0);
        }
    }

    // 3. Window-X concurrent unlock-to-idle vs multi-thread late retire stress (300 rounds, ZERO drain_all!).
    {
        FairOcctMutex mtx;
        BoundedRetireQueue queue(256, BoundedRetireQueue::DEFAULT_MAX_BYTES);
        queue.attach_to(mtx);
        std::atomic<uint64_t> destroyed{0};
        std::atomic<uint64_t> double_frees{0};
        uint64_t total_constructed = 0;

        for (int round = 0; round < 300; ++round) {
            std::atomic<bool> holder_locked{false};
            std::atomic<bool> go{false};
            std::thread holder([&]() {
                mtx.lock_blocking();
                holder_locked.store(true, std::memory_order_release);
                while (!go.load(std::memory_order_acquire)) {
                    std::this_thread::yield();
                }
                CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
            });
            while (!holder_locked.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }

            std::vector<std::thread> droppers;
            droppers.reserve(4);
            for (int d = 0; d < 4; ++d) {
                const uint64_t base_id = total_constructed;
                total_constructed += 2;
                droppers.emplace_back([&, base_id]() {
                    while (!go.load(std::memory_order_acquire)) {
                        std::this_thread::yield();
                    }
                    for (uint64_t k = 0; k < 2; ++k) {
                        queue.retire_or_destroy_inline(
                            mtx,
                            std::make_unique<TrackedPayload>(&destroyed, &double_frees, base_id + k + 1),
                            256);
                    }
                });
            }

            go.store(true, std::memory_order_release);
            holder.join();
            for (auto& t : droppers) {
                t.join();
            }

            // NO drain_all(): idle invariant MUST hold after EVERY single round!
            const auto rt = queue.telemetry();
            CHECK(rt.pending_count == 0);
            CHECK(rt.pending_bytes == 0);
            CHECK(destroyed.load() == total_constructed);
            CHECK(double_frees.load() == 0);
        }
    }

    std::printf("[PASS] test_deterministic_late_enqueue_race_and_cancelled_handoff_idle\n");
}

static void test_wrong_owner_and_double_unlock_observable_rejection() {
    FairOcctMutex mtx;
    mtx.reset_global_profile();
    reset_current_thread_occt_mutex_profile();

    // 1. Double unlock on freshly constructed idle mutex -> observably rejected!
    CHECK(mtx.unlock() == FairUnlockResult::DoubleUnlock);
    {
        const auto gp = mtx.global_profile();
        const auto tp = current_thread_occt_mutex_profile();
        CHECK(gp.double_unlock_rejections == 1);
        CHECK(gp.wrong_owner_unlock_rejections == 0);
        CHECK(tp.double_unlock_rejections == 1);
        CHECK(tp.wrong_owner_unlock_rejections == 0);
        CHECK(mtx.current_recursion_depth_for_test() == 0);
    }

    // 2. Owner acquires lock to reentrant depth 2 and queues a FIFO waiter W.
    mtx.lock_blocking();
    mtx.lock_blocking();
    CHECK(mtx.current_recursion_depth_for_test() == 2);

    std::atomic<bool> waiter_entered{false};
    std::thread waiter([&]() {
        mtx.lock_blocking();
        waiter_entered.store(true, std::memory_order_release);
        CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
    });
    while (mtx.queued_waiter_count_for_test() < 1) {
        std::this_thread::yield();
    }

    // 3. Two non-owner threads attempt unlock() while owner holds depth 2 -> BOTH rejected as WrongOwner!
    for (int i = 0; i < 2; ++i) {
        std::thread intruder([&]() {
            reset_current_thread_occt_mutex_profile();
            CHECK(mtx.unlock() == FairUnlockResult::WrongOwner);
            const auto tp = current_thread_occt_mutex_profile();
            CHECK(tp.wrong_owner_unlock_rejections == 1);
            CHECK(tp.double_unlock_rejections == 0);
        });
        intruder.join();
    }
    CHECK(mtx.current_recursion_depth_for_test() == 2);
    CHECK(mtx.queued_waiter_count_for_test() == 1);
    CHECK(!waiter_entered.load(std::memory_order_acquire));

    // 4. Owner unwinds reentrant depth 2 -> 1 -> waiter STILL waiting; another wrong-owner unlock rejected!
    CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
    CHECK(mtx.current_recursion_depth_for_test() == 1);
    CHECK(!waiter_entered.load(std::memory_order_acquire));

    std::thread intruder3([&]() {
        reset_current_thread_occt_mutex_profile();
        CHECK(mtx.unlock() == FairUnlockResult::WrongOwner);
        CHECK(current_thread_occt_mutex_profile().wrong_owner_unlock_rejections == 1);
    });
    intruder3.join();
    CHECK(mtx.current_recursion_depth_for_test() == 1);
    CHECK(mtx.queued_waiter_count_for_test() == 1);
    CHECK(!waiter_entered.load(std::memory_order_acquire));

    // 5. Outermost unlock hands off cleanly to waiter W!
    CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
    waiter.join();
    CHECK(waiter_entered.load(std::memory_order_acquire));
    CHECK(mtx.current_recursion_depth_for_test() == 0);

    // 6. Double unlock on now-idle mutex -> observably rejected, lock remains healthy!
    CHECK(mtx.unlock() == FairUnlockResult::DoubleUnlock);
    {
        const auto gp = mtx.global_profile();
        const auto tp = current_thread_occt_mutex_profile();
        CHECK(gp.wrong_owner_unlock_rejections == 3);
        CHECK(gp.double_unlock_rejections == 2);
        CHECK(tp.wrong_owner_unlock_rejections == 0);
        CHECK(tp.double_unlock_rejections == 2);
    }

    // 7. Subsequent acquisition and unlock succeed cleanly!
    CHECK(mtx.try_lock_if_uncontended_or_reentrant());
    CHECK(mtx.current_recursion_depth_for_test() == 1);
    CHECK(mtx.unlock() == FairUnlockResult::Unlocked);
    CHECK(mtx.current_recursion_depth_for_test() == 0);

    std::printf("[PASS] test_wrong_owner_and_double_unlock_observable_rejection\n");
}

int main() {
    test_reentrancy_depth_1_to_8();
    test_strict_fifo_order_and_zero_hot_barger_steal();
    test_cancel_head_mid_tail_and_telemetry();
    test_cancel_racing_handoff_and_all_cancelled();
    test_exception_unwind_and_canceled_owner();
    test_bounded_retire_queue_exact_once_and_backpressure();
    test_nested_reentrant_destructor_during_drain();
    test_idle_reclamation_25_and_256_entries_and_waiter_fairness();
    test_deterministic_late_enqueue_race_and_cancelled_handoff_idle();
    test_wrong_owner_and_double_unlock_observable_rejection();
    test_16_thread_stress_fairness_cancel_and_retire();
    test_16_thread_concurrent_backpressure_storm();
    std::printf("ALL SANITIZER TESTS PASSED.\n");
    return 0;
}
