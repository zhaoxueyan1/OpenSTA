// Original Author: Phillip Johnston
// Licensed under CC0 1.0 Universal
// Original source: https://github.com/embeddedartistry/embedded-resources/blob/master/examples/cpp/dispatch.cpp
// Original article: https://embeddedartistry.com/blog/2017/2/1/dispatch-queues?rq=dispatch
//
// Modified for OpenSTA to use C++20 non-spinning DynamicLatch for synchronization.

#include "DispatchQueue.hh"

#include <algorithm>

#if defined(__x86_64__) || defined(_M_X64)
#include <immintrin.h>
#endif

namespace sta {

namespace {

inline void
cpuPause()
{
#if defined(__x86_64__) || defined(_M_X64)
  _mm_pause();
#elif defined(__aarch64__)
  asm volatile("yield");
#else
  std::this_thread::yield();
#endif
}

}  // namespace

DispatchQueue::DispatchQueue(size_t thread_count)
{
  setThreadCount(thread_count);
}

DispatchQueue::~DispatchQueue()
{
  terminateThreads();
}

void
DispatchQueue::terminateThreads()
{
  if (threads_.empty()) {
    slots_.clear();
    quit_.store(false, std::memory_order_release);
    return;
  }
  quit_.store(true, std::memory_order_seq_cst);
  for (auto& slot_ptr : slots_) {
    std::lock_guard<std::mutex> lk(slot_ptr->mtx);
    slot_ptr->cv.notify_one();
  }
  for (auto& thread : threads_) {
    if (thread.joinable()) {
      thread.join();
    }
  }
  threads_.clear();
  slots_.clear();
  quit_.store(false, std::memory_order_release);
}

void
DispatchQueue::setThreadCount(size_t thread_count)
{
  terminateThreads();

  slots_.reserve(thread_count);
  for (size_t i = 0; i < thread_count; i++) {
    slots_.push_back(std::make_unique<WorkerSlot>());
  }
  threads_.resize(thread_count);
  for (size_t i = 0; i < thread_count; i++) {
    threads_[i] = std::thread(&DispatchQueue::dispatch_thread_handler, this, i);
  }
}

size_t
DispatchQueue::getThreadCount() const
{
  return threads_.size();
}

void
DispatchQueue::finishTasks()
{
  pending_task_count_latch_.wait();
}

void
DispatchQueue::wakeOneForQueue()
{
  const size_t n = slots_.size();
  if (n == 0) {
    return;
  }
  const size_t start = q_wake_rr_.fetch_add(1, std::memory_order_relaxed) % n;
  for (size_t k = 0; k < n; ++k) {
    WorkerSlot& slot = *slots_[(start + k) % n];
    if (slot.sleeping.load(std::memory_order_seq_cst) != 0) {
      std::lock_guard<std::mutex> lk(slot.mtx);
      slot.cv.notify_one();
      return;
    }
  }
}

void
DispatchQueue::dispatch(const fp_t& op)
{
  {
    std::lock_guard<std::mutex> lock(lock_);
    q_.push(op);
    q_pending_.fetch_add(1, std::memory_order_seq_cst);
    pending_task_count_latch_.countUp();
  }
  wakeOneForQueue();
}

void
DispatchQueue::dispatch(fp_t&& op)
{
  {
    std::lock_guard<std::mutex> lock(lock_);
    q_.push(std::move(op));
    q_pending_.fetch_add(1, std::memory_order_seq_cst);
    pending_task_count_latch_.countUp();
  }
  wakeOneForQueue();
}

void
DispatchQueue::runParallel(size_t num_threads, parallel_fn_t fn, void* ctx)
{
  const size_t max_threads = slots_.size();
  const size_t active = std::min(num_threads, max_threads);
  if (active <= 1) {
    fn(ctx, 0);
    return;
  }
  const size_t bg_workers = active - 1;
  parallel_fn_ = fn;
  parallel_ctx_ = ctx;
  parallel_remaining_.store(bg_workers, std::memory_order_release);

  for (size_t i = 0; i < bg_workers; ++i) {
    WorkerSlot& slot = *slots_[i];
    slot.epoch.fetch_add(1, std::memory_order_seq_cst);
    if (slot.sleeping.load(std::memory_order_seq_cst) != 0) {
      std::lock_guard<std::mutex> lk(slot.mtx);
      slot.cv.notify_one();
    }
  }

  // Calling thread executes worker 0 directly.
  fn(ctx, 0);

  size_t rem = parallel_remaining_.load(std::memory_order_acquire);
  if (rem != 0) {
    for (int s = 0; s < 128 && rem != 0; ++s) {
      cpuPause();
      rem = parallel_remaining_.load(std::memory_order_acquire);
    }
    while (rem != 0) {
      parallel_remaining_.wait(rem, std::memory_order_acquire);
      rem = parallel_remaining_.load(std::memory_order_acquire);
    }
  }
}

void
DispatchQueue::dispatch_thread_handler(size_t i)
{
  WorkerSlot& slot = *slots_[i];
  uint64_t my_epoch = 0;
  bool ran_parallel = false;

  for (;;) {
    const uint64_t cur_epoch = slot.epoch.load(std::memory_order_acquire);
    if (cur_epoch != my_epoch) {
      my_epoch = cur_epoch;
      parallel_fn_(parallel_ctx_, i + 1);
      if (parallel_remaining_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
        parallel_remaining_.notify_one();
      }
      ran_parallel = true;
      continue;
    }

    if (q_pending_.load(std::memory_order_acquire) > 0) {
      fp_t op;
      bool has_op = false;
      {
        std::lock_guard<std::mutex> lock(lock_);
        if (!q_.empty()) {
          op = std::move(q_.front());
          q_.pop();
          q_pending_.fetch_sub(1, std::memory_order_relaxed);
          has_op = true;
        }
      }
      if (has_op) {
        op(static_cast<int>(i));
        pending_task_count_latch_.countDown();
        ran_parallel = false;
        continue;
      }
    }

    if (quit_.load(std::memory_order_acquire)) {
      break;
    }

    if (ran_parallel) {
      constexpr int kSpinIters = 128;
      bool woke = false;
      for (int s = 0; s < kSpinIters; ++s) {
        if (slot.epoch.load(std::memory_order_acquire) != my_epoch ||
            q_pending_.load(std::memory_order_acquire) > 0 ||
            quit_.load(std::memory_order_acquire)) {
          woke = true;
          break;
        }
        cpuPause();
      }
      ran_parallel = false;
      if (woke) {
        continue;
      }
    }

    std::unique_lock<std::mutex> lk(slot.mtx);
    slot.sleeping.store(1, std::memory_order_seq_cst);
    slot.cv.wait(lk, [&]() {
      return quit_.load(std::memory_order_seq_cst) ||
             slot.epoch.load(std::memory_order_seq_cst) != my_epoch ||
             q_pending_.load(std::memory_order_seq_cst) > 0;
    });
    slot.sleeping.store(0, std::memory_order_relaxed);
  }
}

} // namespace sta
