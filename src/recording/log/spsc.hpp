#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <new>
#include <type_traits>

namespace tase::log {

inline constexpr std::size_t kCacheLine = 64;

template <class T>
class Spsc {
  static_assert(std::is_trivially_copyable_v<T>, "Spsc carries trivially copyable values only");

 public:

  explicit Spsc(std::size_t capacity) {
    std::size_t c = 2;
    while (c < capacity) c <<= 1;
    mask_ = c - 1;
    buf_.reset(new T[c]);
  }
  Spsc(const Spsc&) = delete;
  Spsc& operator=(const Spsc&) = delete;

  std::size_t capacity() const noexcept { return mask_ + 1; }

  bool push(const T& v) noexcept {
    const std::uint64_t h = head_.load(std::memory_order_relaxed);
    if (h - tail_cache_ > mask_) {
      tail_cache_ = tail_.load(std::memory_order_acquire);
      if (h - tail_cache_ > mask_) {
        drops_.store(drops_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
        return false;
      }
    }
    buf_[h & mask_] = v;
    head_.store(h + 1, std::memory_order_release);
    return true;
  }

  T* reserve() noexcept {
    const std::uint64_t h = head_.load(std::memory_order_relaxed);
    if (h - tail_cache_ > mask_) {
      tail_cache_ = tail_.load(std::memory_order_acquire);
      if (h - tail_cache_ > mask_) {
        drops_.store(drops_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed);
        return nullptr;
      }
    }
    return &buf_[h & mask_];
  }
  void commit() noexcept { head_.store(head_.load(std::memory_order_relaxed) + 1, std::memory_order_release); }

  bool pop(T& out) noexcept {
    const std::uint64_t t = tail_.load(std::memory_order_relaxed);
    if (t == head_cache_) {
      head_cache_ = head_.load(std::memory_order_acquire);
      if (t == head_cache_) return false;
    }
    out = buf_[t & mask_];
    tail_.store(t + 1, std::memory_order_release);
    return true;
  }

  template <class Fn>
  std::size_t consume(std::size_t max, Fn&& fn) noexcept(noexcept(fn(std::declval<const T&>()))) {
    const std::uint64_t t = tail_.load(std::memory_order_relaxed);
    head_cache_ = head_.load(std::memory_order_acquire);
    std::uint64_t n = head_cache_ - t;
    if (n > max) n = max;
    for (std::uint64_t i = 0; i < n; ++i) fn(buf_[(t + i) & mask_]);
    tail_.store(t + n, std::memory_order_release);
    return std::size_t(n);
  }

  std::uint64_t drops() const noexcept { return drops_.load(std::memory_order_relaxed); }
  std::uint64_t pushed() const noexcept { return head_.load(std::memory_order_relaxed); }
  std::size_t size_approx() const noexcept {
    return std::size_t(head_.load(std::memory_order_acquire) - tail_.load(std::memory_order_acquire));
  }

 private:

  alignas(kCacheLine) std::atomic<std::uint64_t> head_{0};
  std::uint64_t tail_cache_ = 0;
  std::atomic<std::uint64_t> drops_{0};

  alignas(kCacheLine) std::atomic<std::uint64_t> tail_{0};
  std::uint64_t head_cache_ = 0;

  alignas(kCacheLine) std::uint64_t mask_ = 0;
  std::unique_ptr<T[]> buf_;
};

}
