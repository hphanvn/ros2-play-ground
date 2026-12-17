#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace teleop_core
{

/// Fixed-capacity ring-buffer statistics for loop-period or inter-arrival jitter.
/// Zero heap allocations on record() so it is safe inside a 1 kHz real-time thread.
template<std::size_t Capacity = 2048>
class JitterStats
{
public:
  struct Percentiles
  {
    double p50_us{0.0};
    double p95_us{0.0};
    double p99_us{0.0};
    uint32_t count{0};
  };

  void record(double abs_jitter_us) noexcept
  {
    samples_[write_idx_] = std::abs(abs_jitter_us);
    write_idx_ = (write_idx_ + 1) % Capacity;
    if (count_ < Capacity) {
      ++count_;
    }
  }

  void reset() noexcept
  {
    write_idx_ = 0;
    count_ = 0;
  }

  [[nodiscard]] std::size_t count() const noexcept { return count_; }

  [[nodiscard]] Percentiles compute() const
  {
    Percentiles out;
    if (count_ == 0) {
      return out;
    }

    std::array<double, Capacity> scratch{};
    for (std::size_t i = 0; i < count_; ++i) {
      scratch[i] = samples_[i];
    }
    std::sort(scratch.begin(), scratch.begin() + static_cast<std::ptrdiff_t>(count_));

    auto at_percentile = [&](double q) -> double {
      const double pos = q * static_cast<double>(count_ - 1);
      const auto idx = static_cast<std::size_t>(pos);
      return scratch[idx];
    };

    out.p50_us = at_percentile(0.50);
    out.p95_us = at_percentile(0.95);
    out.p99_us = at_percentile(0.99);
    out.count = static_cast<uint32_t>(count_);
    return out;
  }

private:
  std::array<double, Capacity> samples_{};
  std::size_t write_idx_{0};
  std::size_t count_{0};
};

}  // namespace teleop_core
