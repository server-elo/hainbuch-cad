#pragma once

// Strict FIFO reentrant kernel lock (`FairOcctMutex`), bounded no-throw deferred retirement
// queue (`BoundedRetireQueue`), and global + thread-local contention telemetry.
//
// Header-only C++17 with zero OCCT or cxx dependencies so BOTH `occt_bridge.cpp` AND
// standalone ASan/UBSan/TSan verification harnesses compile and test the exact same code.
//
// Strict lock hierarchy:
//   1. `FairOcctMutex` (logical exclusive ownership of OCCT kernel)
//   2. `g_occt_exchange_mutex` (only ever acquired inside `FairOcctMutex`)
//   3. `FairOcctMutex::state_mu_` (leaf lock, except it may inspect `pre_unlock_has_pending_hook_`
//      to check `BoundedRetireQueue::retire_mu_` before transitioning to idle; NEVER invokes
//      destructors or OCCT while held)
//   4. `BoundedRetireQueue::retire_mu_` (pure leaf lock: NEVER acquires `state_mu_` or any other
//      lock, NEVER invokes destructors or OCCT while held)

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <utility>

namespace hainbuch {

struct FairMutexGlobalProfile {
    uint64_t acquisitions = 0;
    uint64_t contended = 0;
    uint64_t cancelled_waits = 0;
    uint64_t total_wait_ns = 0;
    uint64_t cancelled_wait_ns = 0;
    uint64_t max_wait_ns = 0;
    uint64_t total_hold_ns = 0;
    uint64_t wrong_owner_unlock_rejections = 0;
    uint64_t double_unlock_rejections = 0;
};

struct FairMutexThreadProfile {
    uint64_t acquisitions = 0;
    uint64_t contended = 0;
    uint64_t cancelled_waits = 0;
    uint64_t total_wait_ns = 0;
    uint64_t cancelled_wait_ns = 0;
    uint64_t max_wait_ns = 0;
    uint64_t total_hold_ns = 0;
    uint64_t wrong_owner_unlock_rejections = 0;
    uint64_t double_unlock_rejections = 0;
};

inline FairMutexThreadProfile& current_thread_occt_mutex_profile() noexcept {
    static thread_local FairMutexThreadProfile tl_profile{};
    return tl_profile;
}

inline void reset_current_thread_occt_mutex_profile() noexcept {
    current_thread_occt_mutex_profile() = FairMutexThreadProfile{};
}

enum class FairLockResult {
    Acquired,
    Cancelled,
};

enum class FairUnlockResult : uint8_t {
    Unlocked = 0,
    WrongOwner = 1,
    DoubleUnlock = 2,
};

class FairOcctMutex {
public:
    using PreUnlockHook = void (*)(void*) noexcept;
    using PreUnlockHasPendingHook = bool (*)(void*) noexcept;

    explicit FairOcctMutex(bool track_tls_profile = true) noexcept
        : track_tls_profile_(track_tls_profile) {}

    ~FairOcctMutex() noexcept = default;

    FairOcctMutex(const FairOcctMutex&) = delete;
    FairOcctMutex& operator=(const FairOcctMutex&) = delete;
    FairOcctMutex(FairOcctMutex&&) = delete;
    FairOcctMutex& operator=(FairOcctMutex&&) = delete;

    void set_pre_unlock_hook(
        PreUnlockHook hook,
        void* ctx,
        PreUnlockHasPendingHook has_pending_hook = nullptr) noexcept {
        std::lock_guard<std::mutex> lk(state_mu_);
        pre_unlock_hook_ = hook;
        pre_unlock_has_pending_hook_ = has_pending_hook;
        pre_unlock_hook_ctx_ = ctx;
    }

    // Attempts to acquire ownership immediately ONLY if this thread already owns the lock
    // (reentrant) OR the lock is completely unowned with zero queued waiters (never barges
    // ahead of a waiting thread). Used by noexcept handle destructors for inline fast-path.
    bool try_lock_if_uncontended_or_reentrant() noexcept {
        const std::thread::id self = std::this_thread::get_id();
        {
            std::lock_guard<std::mutex> lk(state_mu_);
            if (owner_ == self) {
                ++recursion_depth_;
            } else if (owner_ == std::thread::id{} && head_ == nullptr) {
                owner_ = self;
                recursion_depth_ = 1;
                owner_hold_start_ = std::chrono::steady_clock::now();
            } else {
                return false;
            }
        }
        acquisitions_.fetch_add(1, std::memory_order_relaxed);
        if (track_tls_profile_) {
            ++current_thread_occt_mutex_profile().acquisitions;
        }
        return true;
    }

    void lock_blocking() noexcept {
        (void)lock_impl(/*cancellable=*/false, []() noexcept { return false; });
    }

    template <typename CancelPred>
    FairLockResult lock_cancellable(CancelPred&& is_cancelled) noexcept {
        return lock_impl(/*cancellable=*/true, std::forward<CancelPred>(is_cancelled));
    }

    FairUnlockResult unlock() noexcept {
        const std::thread::id self = std::this_thread::get_id();
        PreUnlockHook hook = nullptr;
        PreUnlockHasPendingHook has_pending_hook = nullptr;
        void* hook_ctx = nullptr;
        {
            std::lock_guard<std::mutex> lk(state_mu_);
            if (recursion_depth_ == 0 || owner_ == std::thread::id{}) {
                double_unlock_rejections_.fetch_add(1, std::memory_order_relaxed);
                if (track_tls_profile_) {
                    ++current_thread_occt_mutex_profile().double_unlock_rejections;
                }
                return FairUnlockResult::DoubleUnlock;
            }
            if (owner_ != self) {
                wrong_owner_unlock_rejections_.fetch_add(1, std::memory_order_relaxed);
                if (track_tls_profile_) {
                    ++current_thread_occt_mutex_profile().wrong_owner_unlock_rejections;
                }
                return FairUnlockResult::WrongOwner;
            }
            if (recursion_depth_ > 1) {
                --recursion_depth_;
                return FairUnlockResult::Unlocked;
            }
            if (in_pre_unlock_hook_) {
                // Defensive fail-closed rejection: an unbalanced unlock inside a pre-unlock
                // destructor hook must never tear down the outer unlock's exclusive ownership.
                double_unlock_rejections_.fetch_add(1, std::memory_order_relaxed);
                if (track_tls_profile_) {
                    ++current_thread_occt_mutex_profile().double_unlock_rejections;
                }
                return FairUnlockResult::DoubleUnlock;
            }
            // Outermost unlock: keep exclusive logical ownership (`owner_ == self`,
            // `recursion_depth_ == 1`) while running the retirement drain hook outside
            // `state_mu_` to strictly preserve lock order (`kernel -> state_mu_ -> retire_mu_`).
            if (pre_unlock_hook_ != nullptr) {
                in_pre_unlock_hook_ = true;
                hook = pre_unlock_hook_;
                has_pending_hook = pre_unlock_has_pending_hook_;
                hook_ctx = pre_unlock_hook_ctx_;
            }
        }

        finish_outermost_unlock(hook, has_pending_hook, hook_ctx, /*record_hold=*/true);
        return FairUnlockResult::Unlocked;
    }

    // Event-driven wakeup for cancellable waiters. Called after setting a cancellation flag.
    // All notifications happen strictly while holding `state_mu_`, guaranteeing every queued
    // stack-allocated `WaiterNode` remains alive until `notify_one()` returns.
    void notify_cancel_waiters() noexcept {
        std::lock_guard<std::mutex> lk(state_mu_);
        for (WaiterNode* n = head_; n != nullptr; n = n->next) {
            if (n->cancellable) {
                n->cv.notify_one();
            }
        }
    }

    FairMutexGlobalProfile global_profile() const noexcept {
        FairMutexGlobalProfile out{};
        out.acquisitions = acquisitions_.load(std::memory_order_relaxed);
        out.contended = contended_.load(std::memory_order_relaxed);
        out.cancelled_waits = cancelled_waits_.load(std::memory_order_relaxed);
        out.total_wait_ns = total_wait_ns_.load(std::memory_order_relaxed);
        out.cancelled_wait_ns = cancelled_wait_ns_.load(std::memory_order_relaxed);
        out.max_wait_ns = max_wait_ns_.load(std::memory_order_relaxed);
        out.total_hold_ns = total_hold_ns_.load(std::memory_order_relaxed);
        out.wrong_owner_unlock_rejections =
            wrong_owner_unlock_rejections_.load(std::memory_order_relaxed);
        out.double_unlock_rejections =
            double_unlock_rejections_.load(std::memory_order_relaxed);
        return out;
    }

    void reset_global_profile() noexcept {
        acquisitions_.store(0, std::memory_order_relaxed);
        contended_.store(0, std::memory_order_relaxed);
        cancelled_waits_.store(0, std::memory_order_relaxed);
        total_wait_ns_.store(0, std::memory_order_relaxed);
        cancelled_wait_ns_.store(0, std::memory_order_relaxed);
        max_wait_ns_.store(0, std::memory_order_relaxed);
        total_hold_ns_.store(0, std::memory_order_relaxed);
        wrong_owner_unlock_rejections_.store(0, std::memory_order_relaxed);
        double_unlock_rejections_.store(0, std::memory_order_relaxed);
    }

    size_t queued_waiter_count_for_test() const noexcept {
        std::lock_guard<std::mutex> lk(state_mu_);
        size_t n = 0;
        for (WaiterNode* cur = head_; cur != nullptr; cur = cur->next) {
            ++n;
        }
        return n;
    }

    uint32_t current_recursion_depth_for_test() const noexcept {
        std::lock_guard<std::mutex> lk(state_mu_);
        return recursion_depth_;
    }

private:
    struct WaiterNode {
        WaiterNode* prev = nullptr;
        WaiterNode* next = nullptr;
        std::condition_variable cv;
        std::thread::id tid{};
        bool cancellable = false;
        bool granted = false;
        bool linked = false;
    };

    static inline uint64_t elapsed_ns(std::chrono::steady_clock::time_point start) noexcept {
        const auto now = std::chrono::steady_clock::now();
        if (now <= start) {
            return 0;
        }
        return static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(now - start).count());
    }

    void push_back_locked(WaiterNode* node) noexcept {
        node->prev = tail_;
        node->next = nullptr;
        node->linked = true;
        if (tail_ != nullptr) {
            tail_->next = node;
        } else {
            head_ = node;
        }
        tail_ = node;
    }

    void unlink_locked(WaiterNode* node) noexcept {
        if (!node->linked) {
            return;
        }
        if (node->prev != nullptr) {
            node->prev->next = node->next;
        } else {
            head_ = node->next;
        }
        if (node->next != nullptr) {
            node->next->prev = node->prev;
        } else {
            tail_ = node->prev;
        }
        node->prev = nullptr;
        node->next = nullptr;
        node->linked = false;
    }

    void handoff_head_locked() noexcept {
        WaiterNode* next_owner = head_;
        if (next_owner == nullptr) {
            owner_ = std::thread::id{};
            recursion_depth_ = 0;
            return;
        }
        unlink_locked(next_owner);
        owner_ = next_owner->tid;
        recursion_depth_ = 1;
        next_owner->granted = true;
        // Must notify while holding `state_mu_` so `next_owner` cannot wake, exit
        // `lock_impl`, and destroy its stack-allocated `WaiterNode` before notify completes.
        next_owner->cv.notify_one();
    }

    void record_contended_wait(uint64_t wait_ns, bool cancelled) noexcept {
        contended_.fetch_add(1, std::memory_order_relaxed);
        total_wait_ns_.fetch_add(wait_ns, std::memory_order_relaxed);
        uint64_t prev = max_wait_ns_.load(std::memory_order_relaxed);
        while (wait_ns > prev &&
               !max_wait_ns_.compare_exchange_weak(prev, wait_ns, std::memory_order_relaxed)) {
        }
        if (cancelled) {
            cancelled_waits_.fetch_add(1, std::memory_order_relaxed);
            cancelled_wait_ns_.fetch_add(wait_ns, std::memory_order_relaxed);
        }
        if (track_tls_profile_) {
            auto& tp = current_thread_occt_mutex_profile();
            ++tp.contended;
            tp.total_wait_ns += wait_ns;
            if (wait_ns > tp.max_wait_ns) {
                tp.max_wait_ns = wait_ns;
            }
            if (cancelled) {
                ++tp.cancelled_waits;
                tp.cancelled_wait_ns += wait_ns;
            }
        }
    }

    void finish_outermost_unlock(
        PreUnlockHook hook,
        PreUnlockHasPendingHook has_pending_hook,
        void* hook_ctx,
        bool record_hold) noexcept {
        // Bounded first batch outside `state_mu_` (drains at most `DRAIN_BATCH_LIMIT` items so
        // an actively queued waiter is NEVER starved behind 256 frees!).
        if (hook != nullptr) {
            try {
                hook(hook_ctx);
            } catch (...) {
            }
        }

        for (;;) {
            bool drain_another_batch = false;
            {
                std::lock_guard<std::mutex> lk(state_mu_);
                if (head_ != nullptr) {
                    // Active waiter waiting: hand off immediately after bounded batch!
                    if (record_hold) {
                        const uint64_t hold_ns = elapsed_ns(owner_hold_start_);
                        total_hold_ns_.fetch_add(hold_ns, std::memory_order_relaxed);
                        if (track_tls_profile_) {
                            current_thread_occt_mutex_profile().total_hold_ns += hold_ns;
                        }
                        record_hold = false;
                    }
                    if (hook != nullptr) {
                        in_pre_unlock_hook_ = false;
                    }
                    handoff_head_locked();
                    return;
                }

                // Transitioning to IDLE (`head_ == nullptr`): atomically verify the retirement
                // queue is empty under `state_mu_` (`state_mu_ -> retire_mu_`). If entries
                // remain (e.g., > 24 queued items or a late enqueue arrived during drain),
                // release `state_mu_` while retaining exclusive logical ownership and drain
                // another bounded batch (re-checking for newly arrived waiters each iteration!).
                if (hook != nullptr &&
                    has_pending_hook != nullptr &&
                    has_pending_hook(hook_ctx)) {
                    drain_another_batch = true;
                } else {
                    if (record_hold) {
                        const uint64_t hold_ns = elapsed_ns(owner_hold_start_);
                        total_hold_ns_.fetch_add(hold_ns, std::memory_order_relaxed);
                        if (track_tls_profile_) {
                            current_thread_occt_mutex_profile().total_hold_ns += hold_ns;
                        }
                        record_hold = false;
                    }
                    if (hook != nullptr) {
                        in_pre_unlock_hook_ = false;
                    }
                    owner_ = std::thread::id{};
                    recursion_depth_ = 0;
                    return;
                }
            }

            if (drain_another_batch) {
                try {
                    hook(hook_ctx);
                } catch (...) {
                }
            }
        }
    }

    template <typename CancelPred>
    FairLockResult lock_impl(bool cancellable, CancelPred&& is_cancelled) noexcept {
        if (cancellable && is_cancelled()) {
            return FairLockResult::Cancelled;
        }

        acquisitions_.fetch_add(1, std::memory_order_relaxed);
        if (track_tls_profile_) {
            ++current_thread_occt_mutex_profile().acquisitions;
        }

        const std::thread::id self = std::this_thread::get_id();
        std::unique_lock<std::mutex> lk(state_mu_);

        // Reentrant acquisition is always permitted immediately.
        if (owner_ == self) {
            ++recursion_depth_;
            return FairLockResult::Acquired;
        }

        // Strict FIFO fast path: ONLY when unowned AND queue is empty (0 barge-in!).
        if (owner_ == std::thread::id{} && head_ == nullptr) {
            owner_ = self;
            recursion_depth_ = 1;
            owner_hold_start_ = std::chrono::steady_clock::now();
            return FairLockResult::Acquired;
        }

        // Contended slow path: intrusive stack-allocated FIFO WaiterNode (0 heap allocations).
        const auto wait_start = std::chrono::steady_clock::now();
        WaiterNode node;
        node.tid = self;
        node.cancellable = cancellable;
        node.granted = false;
        node.linked = false;
        push_back_locked(&node);

        if (!cancellable) {
            node.cv.wait(lk, [&node]() noexcept { return node.granted; });
            owner_hold_start_ = std::chrono::steady_clock::now();
            lk.unlock();
            record_contended_wait(elapsed_ns(wait_start), /*cancelled=*/false);
            return FairLockResult::Acquired;
        }

        for (;;) {
            if (node.granted) {
                if (is_cancelled()) {
                    // Cancel raced with direct handoff: immediately pass ownership to the next
                    // FIFO waiter, or reclaim any pending retired entries before going idle!
                    if (head_ != nullptr) {
                        handoff_head_locked();
                        lk.unlock();
                        record_contended_wait(elapsed_ns(wait_start), /*cancelled=*/true);
                        return FairLockResult::Cancelled;
                    }
                    if (!in_pre_unlock_hook_ &&
                        pre_unlock_hook_ != nullptr &&
                        pre_unlock_has_pending_hook_ != nullptr &&
                        pre_unlock_has_pending_hook_(pre_unlock_hook_ctx_)) {
                        in_pre_unlock_hook_ = true;
                        const PreUnlockHook hook = pre_unlock_hook_;
                        const PreUnlockHasPendingHook has_pending_hook =
                            pre_unlock_has_pending_hook_;
                        void* const hook_ctx = pre_unlock_hook_ctx_;
                        lk.unlock();
                        finish_outermost_unlock(
                            hook, has_pending_hook, hook_ctx, /*record_hold=*/false);
                        record_contended_wait(elapsed_ns(wait_start), /*cancelled=*/true);
                        return FairLockResult::Cancelled;
                    }
                    owner_ = std::thread::id{};
                    recursion_depth_ = 0;
                    lk.unlock();
                    record_contended_wait(elapsed_ns(wait_start), /*cancelled=*/true);
                    return FairLockResult::Cancelled;
                }
                owner_hold_start_ = std::chrono::steady_clock::now();
                lk.unlock();
                record_contended_wait(elapsed_ns(wait_start), /*cancelled=*/false);
                return FairLockResult::Acquired;
            }

            if (is_cancelled()) {
                unlink_locked(&node);
                // Defensive invariant: if no owner exists and another waiter remains, wake head.
                if (owner_ == std::thread::id{} && head_ != nullptr) {
                    handoff_head_locked();
                }
                lk.unlock();
                record_contended_wait(elapsed_ns(wait_start), /*cancelled=*/true);
                return FairLockResult::Cancelled;
            }

            // Bounded 10 ms safety timeout; node remains linked at its exact FIFO position.
            (void)node.cv.wait_for(
                lk,
                std::chrono::milliseconds(10),
                [&node, &is_cancelled]() noexcept { return node.granted || is_cancelled(); });
        }
    }

    mutable std::mutex state_mu_;
    std::thread::id owner_{};
    uint32_t recursion_depth_ = 0;
    WaiterNode* head_ = nullptr;
    WaiterNode* tail_ = nullptr;
    PreUnlockHook pre_unlock_hook_ = nullptr;
    PreUnlockHasPendingHook pre_unlock_has_pending_hook_ = nullptr;
    void* pre_unlock_hook_ctx_ = nullptr;
    bool in_pre_unlock_hook_ = false;
    bool track_tls_profile_ = true;

    // Accessed only by the exclusive logical owner (strictly serialized by `state_mu_` handoff).
    std::chrono::steady_clock::time_point owner_hold_start_{};

    std::atomic<uint64_t> acquisitions_{0};
    std::atomic<uint64_t> contended_{0};
    std::atomic<uint64_t> cancelled_waits_{0};
    std::atomic<uint64_t> total_wait_ns_{0};
    std::atomic<uint64_t> cancelled_wait_ns_{0};
    std::atomic<uint64_t> max_wait_ns_{0};
    std::atomic<uint64_t> total_hold_ns_{0};
    std::atomic<uint64_t> wrong_owner_unlock_rejections_{0};
    std::atomic<uint64_t> double_unlock_rejections_{0};
};

struct RetirementTelemetrySnapshot {
    uint64_t deferred_total = 0;
    uint64_t drained_total = 0;
    uint64_t inline_destroyed_total = 0;
    uint64_t backpressure_sync_total = 0;
    uint64_t pending_count = 0;
    uint64_t high_water_count = 0;
    uint64_t pending_bytes = 0;
    uint64_t high_water_bytes = 0;
    uint64_t max_slots = 0;
    uint64_t max_bytes = 0;
};

class BoundedRetireQueue {
public:
    static constexpr size_t MAX_RING_SLOTS = 256;
    static constexpr uint64_t DEFAULT_MAX_BYTES = 128ULL * 1024ULL * 1024ULL;
    static constexpr size_t DRAIN_BATCH_LIMIT = 24;

    using DestroyFn = void (*)(void*) noexcept;

    explicit BoundedRetireQueue(
        size_t max_slots = MAX_RING_SLOTS,
        uint64_t max_bytes = DEFAULT_MAX_BYTES) noexcept
        : max_slots_(std::clamp<size_t>(max_slots, 1, MAX_RING_SLOTS)),
          max_bytes_(std::max<uint64_t>(max_bytes, 1)) {}

    // Safe leak-free destructor for finite unit/sanitizer test instances.
    ~BoundedRetireQueue() noexcept {
        drain_all_while_locked();
    }

    BoundedRetireQueue(const BoundedRetireQueue&) = delete;
    BoundedRetireQueue& operator=(const BoundedRetireQueue&) = delete;
    BoundedRetireQueue(BoundedRetireQueue&&) = delete;
    BoundedRetireQueue& operator=(BoundedRetireQueue&&) = delete;

    // Retires `box` without blocking when `mtx` is contended (0 OCCT calls, 0 heap allocations,
    // 100% noexcept). Destroys inline if `mtx` is uncontended/reentrant, or synchronously under
    // backpressure when count or byte cap is full (releasing `retire_mu_` BEFORE acquiring `mtx`).
    template <typename T>
    void retire_or_destroy_inline(
        FairOcctMutex& mtx,
        std::unique_ptr<T> box,
        uint64_t est_bytes) noexcept {
        if (!box) {
            return;
        }
        const uint64_t clamped_bytes = std::max<uint64_t>(est_bytes, 1);

        if (mtx.try_lock_if_uncontended_or_reentrant()) {
            try {
                box.reset();
            } catch (...) {
            }
            inline_destroyed_total_.fetch_add(1, std::memory_order_relaxed);
            (void)mtx.unlock();
            return;
        }

        void* raw = box.get();
        if (try_defer(raw, &destroy_typed<T>, clamped_bytes)) {
            (void)box.release();
            // Close the late-enqueue idle race window atomically:
            // If the previous lock owner observed `count_ == 0` under `state_mu_ -> retire_mu_`
            // and transitioned to idle BEFORE our `try_defer` acquired `retire_mu_`, then the
            // mutex is now unowned with our entry queued. Attempt a non-blocking uncontended
            // acquisition; if it succeeds, reclaim immediately and let `unlock()` finish full
            // idle reclamation (or hand off fairly if a waiter arrives in the meantime).
            if (mtx.try_lock_if_uncontended_or_reentrant()) {
                drain_batch_while_locked();
                (void)mtx.unlock();
            }
            return;
        }

        // Backpressure: `retire_mu_` is ALREADY released! Acquire `mtx` synchronously in strict
        // FIFO order, destroy inline, and drain queued items to relieve pressure.
        mtx.lock_blocking();
        try {
            box.reset();
        } catch (...) {
        }
        inline_destroyed_total_.fetch_add(1, std::memory_order_relaxed);
        drain_all_while_locked();
        (void)mtx.unlock();
    }

    // Called from `FairOcctMutex::unlock()` while holding exclusive logical ownership of `mtx`
    // (and NOT holding `state_mu_`). Pops at most `DRAIN_BATCH_LIMIT` items into a stack array
    // with 0 heap allocations, releases `retire_mu_`, and destroys each item exactly once.
    size_t drain_batch_while_locked() noexcept {
        if (pending_count_atomic_.load(std::memory_order_acquire) == 0) {
            return 0;
        }
        std::array<RetireEntry, DRAIN_BATCH_LIMIT> batch{};
        const size_t n = pop_batch(batch);
        destroy_batch(batch, n);
        return n;
    }

    // Drains the entire ring buffer while the caller ALREADY holds exclusive ownership of `mtx`
    // (or during shutdown destruction of a finite test instance).
    size_t drain_all_while_locked() noexcept {
        size_t total = 0;
        std::array<RetireEntry, DRAIN_BATCH_LIMIT> batch{};
        for (;;) {
            const size_t n = pop_batch(batch);
            if (n == 0) {
                break;
            }
            destroy_batch(batch, n);
            total += n;
        }
        return total;
    }

    // Public drain entry point: acquires `mtx` ONLY if pending items exist (checked under leaf
    // lock `retire_mu_`), then drains completely until `pending_count == 0`.
    uint64_t drain_all(FairOcctMutex& mtx) noexcept {
        {
            std::lock_guard<std::mutex> lk(retire_mu_);
            if (count_ == 0) {
                return 0;
            }
        }
        mtx.lock_blocking();
        const size_t drained = drain_all_while_locked();
        (void)mtx.unlock();
        return static_cast<uint64_t>(drained);
    }

    bool has_pending() const noexcept {
        std::lock_guard<std::mutex> lk(retire_mu_);
        return count_ > 0;
    }

    void attach_to(FairOcctMutex& mtx) noexcept {
        mtx.set_pre_unlock_hook(
            &BoundedRetireQueue::pre_unlock_drain_hook,
            this,
            &BoundedRetireQueue::pre_unlock_has_pending_hook);
    }

    static void pre_unlock_drain_hook(void* ctx) noexcept {
        if (ctx != nullptr) {
            static_cast<BoundedRetireQueue*>(ctx)->drain_batch_while_locked();
        }
    }

    static bool pre_unlock_has_pending_hook(void* ctx) noexcept {
        return ctx != nullptr && static_cast<const BoundedRetireQueue*>(ctx)->has_pending();
    }

    RetirementTelemetrySnapshot telemetry() const noexcept {
        RetirementTelemetrySnapshot out{};
        {
            std::lock_guard<std::mutex> lk(retire_mu_);
            out.deferred_total = deferred_total_;
            out.drained_total = drained_total_;
            out.backpressure_sync_total = backpressure_sync_total_;
            out.pending_count = static_cast<uint64_t>(count_);
            out.high_water_count = static_cast<uint64_t>(high_water_count_);
            out.pending_bytes = pending_bytes_;
            out.high_water_bytes = high_water_bytes_;
            out.max_slots = static_cast<uint64_t>(max_slots_);
            out.max_bytes = max_bytes_;
        }
        out.inline_destroyed_total = inline_destroyed_total_.load(std::memory_order_relaxed);
        return out;
    }

    void reset_telemetry() noexcept {
        {
            std::lock_guard<std::mutex> lk(retire_mu_);
            deferred_total_ = 0;
            drained_total_ = 0;
            backpressure_sync_total_ = 0;
            high_water_count_ = count_;
            high_water_bytes_ = pending_bytes_;
        }
        inline_destroyed_total_.store(0, std::memory_order_relaxed);
    }

    // Adjusts caps (clamped to `[1, MAX_RING_SLOTS]` and `>= 1` byte) and returns `{prev_slots, prev_bytes}`.
    std::pair<uint64_t, uint64_t> set_caps(uint64_t new_max_slots, uint64_t new_max_bytes) noexcept {
        std::lock_guard<std::mutex> lk(retire_mu_);
        const uint64_t prev_slots = static_cast<uint64_t>(max_slots_);
        const uint64_t prev_bytes = max_bytes_;
        max_slots_ = std::clamp<size_t>(static_cast<size_t>(new_max_slots), 1, MAX_RING_SLOTS);
        max_bytes_ = std::max<uint64_t>(new_max_bytes, 1);
        return {prev_slots, prev_bytes};
    }

private:
    struct RetireEntry {
        void* ptr = nullptr;
        DestroyFn destroy = nullptr;
        uint64_t estimated_bytes = 0;
    };

    template <typename T>
    static void destroy_typed(void* p) noexcept {
        try {
            delete static_cast<T*>(p);
        } catch (...) {
        }
    }

    bool try_defer(void* ptr, DestroyFn destroy, uint64_t est_bytes) noexcept {
        if (ptr == nullptr || destroy == nullptr) {
            return true;
        }
        std::lock_guard<std::mutex> lk(retire_mu_);
        const bool slots_ok = (count_ < max_slots_) && (count_ < MAX_RING_SLOTS);
        const bool bytes_ok = (est_bytes <= max_bytes_) && (pending_bytes_ <= max_bytes_ - est_bytes);
        if (!slots_ok || !bytes_ok) {
            ++backpressure_sync_total_;
            return false;
        }
        ring_[tail_] = RetireEntry{ptr, destroy, est_bytes};
        tail_ = (tail_ + 1) % MAX_RING_SLOTS;
        ++count_;
        pending_bytes_ += est_bytes;
        pending_count_atomic_.store(count_, std::memory_order_release);
        ++deferred_total_;
        if (count_ > high_water_count_) {
            high_water_count_ = count_;
        }
        if (pending_bytes_ > high_water_bytes_) {
            high_water_bytes_ = pending_bytes_;
        }
        return true;
    }

    size_t pop_batch(std::array<RetireEntry, DRAIN_BATCH_LIMIT>& batch) noexcept {
        std::lock_guard<std::mutex> lk(retire_mu_);
        const size_t n = std::min(count_, DRAIN_BATCH_LIMIT);
        for (size_t i = 0; i < n; ++i) {
            batch[i] = ring_[head_];
            ring_[head_] = RetireEntry{};
            head_ = (head_ + 1) % MAX_RING_SLOTS;
            --count_;
            if (batch[i].estimated_bytes <= pending_bytes_) {
                pending_bytes_ -= batch[i].estimated_bytes;
            } else {
                pending_bytes_ = 0;
            }
        }
        pending_count_atomic_.store(count_, std::memory_order_release);
        return n;
    }

    void destroy_batch(const std::array<RetireEntry, DRAIN_BATCH_LIMIT>& batch, size_t n) noexcept {
        if (n == 0) {
            return;
        }
        for (size_t i = 0; i < n; ++i) {
            if (batch[i].ptr != nullptr && batch[i].destroy != nullptr) {
                batch[i].destroy(batch[i].ptr);
            }
        }
        std::lock_guard<std::mutex> lk(retire_mu_);
        drained_total_ += static_cast<uint64_t>(n);
    }

    mutable std::mutex retire_mu_;
    std::array<RetireEntry, MAX_RING_SLOTS> ring_{};
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
    uint64_t pending_bytes_ = 0;
    size_t max_slots_ = MAX_RING_SLOTS;
    uint64_t max_bytes_ = DEFAULT_MAX_BYTES;

    uint64_t deferred_total_ = 0;
    uint64_t drained_total_ = 0;
    uint64_t backpressure_sync_total_ = 0;
    size_t high_water_count_ = 0;
    uint64_t high_water_bytes_ = 0;

    std::atomic<size_t> pending_count_atomic_{0};
    std::atomic<uint64_t> inline_destroyed_total_{0};
};

} // namespace hainbuch
