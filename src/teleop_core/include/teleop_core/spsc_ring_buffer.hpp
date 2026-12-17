#pragma once

#include <array>
#include <atomic>
#include <cstddef>

namespace teleop_core
{

/// Wait-free, lock-free Single-Producer Single-Consumer (SPSC) ring buffer.
/// Cache-line padding prevents false sharing between the 1 kHz RT thread and ROS 2 thread.
template<typename T, std::size_t Capacity>
class SpscRingBuffer
{
  static_assert(Capacity >= 2 && (Capacity & (Capacity - 1)) == 0,
    "Capacity must be a power of 2 >= 2");

public:
  SpscRingBuffer() = default;
  SpscRingBuffer(const SpscRingBuffer &) = delete;
  SpscRingBuffer & operator=(const SpscRingBuffer &) = delete;

  /// Producer-only: push an item without blocking or allocating. Returns false if full.
  bool try_push(const T & item) noexcept
  {
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t next = (head + 1U) & kMask;
    if (next == tail_.load(std::memory_order_acquire)) {
      return false;
    }
    buffer_[head] = item;
    head_.store(next, std::memory_order_release);
    return true;
  }

  /// Consumer-only: pop an item without blocking or allocating. Returns false if empty.
  bool try_pop(T & item) noexcept
  {
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    if (tail == head_.load(std::memory_order_acquire)) {
      return false;
    }
    item = buffer_[tail];
    tail_.store((tail + 1U) & kMask, std::memory_order_release);
    return true;
  }

  [[nodiscard]] bool empty() const noexcept
  {
    return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
  }

  [[nodiscard]] std::size_t size_approx() const noexcept
  {
    const std::size_t h = head_.load(std::memory_order_acquire);
    const std::size_t t = tail_.load(std::memory_order_acquire);
    return (h - t) & kMask;
  }

private:
  static constexpr std::size_t kMask = Capacity - 1U;

  alignas(64) std::atomic<std::size_t> head_{0};
  alignas(64) std::atomic<std::size_t> tail_{0};
  std::array<T, Capacity> buffer_{};
};

}  // namespace teleop_core
