/**
 * @file thread_pool.h
 * @brief Simple persistent thread pool for parallel_for patterns.
 *
 * Workers are created once and reused across calls, eliminating the
 * overhead of OS thread creation/destruction per parallel_for invocation.
 */
#pragma once

#include <cstdint>
#include <functional>
#include <thread>
#include <vector>
#include <mutex>
#include <condition_variable>

namespace sloshing {

/**
 * @class ThreadPool
 * @brief Persistent thread pool for data-parallel workloads.
 *
 * Worker threads are created once at construction and sleep on a condition
 * variable between dispatches, eliminating OS thread creation/destruction
 * overhead. The primary interface is parallel_for(), which splits an index
 * range [0, count) evenly across workers.
 *
 * Not copyable or movable. Destruction joins all worker threads.
 */
class ThreadPool {
public:
    /**
     * @brief Create a thread pool with the given number of worker threads.
     *
     * If num_threads is 0, it is clamped to 1 (single-threaded fallback).
     * Workers begin immediately and block on the internal condition variable.
     *
     * @param num_threads Number of OS threads to create.
     */
    explicit ThreadPool(unsigned int num_threads)
        : num_threads_(num_threads > 0 ? num_threads : 1)
    {
        ranges_.resize(num_threads_);
        workers_.reserve(num_threads_);
        for (unsigned int t = 0; t < num_threads_; ++t) {
            workers_.emplace_back([this, t] { worker_loop(t); });
        }
    }

    ~ThreadPool() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stop_ = true;
        }
        cv_work_.notify_all();
        for (auto& w : workers_) w.join();
    }

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    /**
     * @brief Execute a function in parallel over the index range [0, count).
     *
     * Splits the range into approximately equal chunks (one per worker) and
     * dispatches them concurrently. Blocks until all workers finish.
     * If count <= 1 or only one worker exists, runs the body inline on the
     * calling thread (zero-overhead for small workloads).
     *
     * @param count Total number of indices to process.
     * @param body  Callable invoked as body(begin, end) where [begin, end) is the
     *              subrange assigned to a worker thread. Must be thread-safe.
     */
    void parallel_for(uint32_t count,
                      const std::function<void(uint32_t, uint32_t)>& body) {
        if (count == 0) return;

        unsigned int nt = std::min(static_cast<unsigned int>(count), num_threads_);
        if (nt <= 1) {
            body(0, count);
            return;
        }

        // Compute ranges
        uint32_t chunk = count / nt;
        uint32_t remainder = count % nt;
        uint32_t start = 0;
        for (unsigned int t = 0; t < nt; ++t) {
            uint32_t end = start + chunk + (t < remainder ? 1 : 0);
            ranges_[t] = {start, end};
            start = end;
        }

        // Dispatch
        {
            std::lock_guard<std::mutex> lock(mutex_);
            task_ = &body;
            dispatch_count_ = nt;
            remaining_ = nt;
            generation_++;
        }
        cv_work_.notify_all();

        // Wait for completion
        {
            std::unique_lock<std::mutex> lock(mutex_);
            cv_done_.wait(lock, [&] { return remaining_ == 0; });
        }
        task_ = nullptr;
    }

private:
    /**
     * @brief Main loop for each worker thread.
     *
     * Waits on cv_work_ until a new generation is dispatched or stop_ is set.
     * Executes the assigned subrange of the current task, then decrements
     * remaining_ and signals cv_done_.
     *
     * @param id Worker index [0, num_threads_). Used to look up the assigned range.
     */
    void worker_loop(unsigned int id) {
        uint64_t last_gen = 0;
        while (true) {
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_work_.wait(lock, [&] {
                    return stop_ || (generation_ > last_gen && id < dispatch_count_);
                });
                if (stop_) return;
                last_gen = generation_;
            }

            (*task_)(ranges_[id].first, ranges_[id].second);

            {
                std::lock_guard<std::mutex> lock(mutex_);
                --remaining_;
            }
            cv_done_.notify_one();
        }
    }

    unsigned int num_threads_;   ///< Number of worker threads (>= 1).
    std::vector<std::thread> workers_;  ///< OS thread handles for each worker.
    std::vector<std::pair<uint32_t, uint32_t>> ranges_; ///< Per-worker [begin, end) index range for the current dispatch.

    std::mutex mutex_;                   ///< Protects all shared dispatch state below.
    std::condition_variable cv_work_;    ///< Signalled when new work is available or stop_ is set.
    std::condition_variable cv_done_;    ///< Signalled when a worker finishes its chunk.
    const std::function<void(uint32_t, uint32_t)>* task_ = nullptr; ///< Current task body (valid only during dispatch).
    unsigned int dispatch_count_ = 0;   ///< How many workers should wake for this dispatch (stable during execution).
    unsigned int remaining_ = 0;        ///< How many workers have not yet finished their chunk.
    uint64_t generation_ = 0;           ///< Monotonically increasing dispatch counter; workers compare against their last-seen generation.
    bool stop_ = false;                 ///< Set to true in destructor to terminate all worker loops.
};

} // namespace sloshing
