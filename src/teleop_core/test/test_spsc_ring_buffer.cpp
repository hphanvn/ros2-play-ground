#include <cstdint>
#include <thread>

#include <gtest/gtest.h>

#include "teleop_core/spsc_ring_buffer.hpp"

using teleop_core::SpscRingBuffer;

TEST(SpscRingBufferTest, FifoFullEmptyAndWrapAround)
{
  SpscRingBuffer<uint64_t, 4> ring;  // Capacity 4 holds 3 items (1 slot sentinel)
  EXPECT_TRUE(ring.empty());
  EXPECT_EQ(ring.size_approx(), 0U);

  EXPECT_TRUE(ring.try_push(10));
  EXPECT_TRUE(ring.try_push(20));
  EXPECT_TRUE(ring.try_push(30));
  EXPECT_FALSE(ring.try_push(40));  // Full

  uint64_t val = 0;
  EXPECT_TRUE(ring.try_pop(val));
  EXPECT_EQ(val, 10U);
  EXPECT_TRUE(ring.try_push(40));  // Wraps around cleanly

  EXPECT_TRUE(ring.try_pop(val));
  EXPECT_EQ(val, 20U);
  EXPECT_TRUE(ring.try_pop(val));
  EXPECT_EQ(val, 30U);
  EXPECT_TRUE(ring.try_pop(val));
  EXPECT_EQ(val, 40U);
  EXPECT_FALSE(ring.try_pop(val));
  EXPECT_TRUE(ring.empty());
}

TEST(SpscRingBufferTest, ConcurrentProducerConsumerIntegrity)
{
  constexpr uint64_t kTotalItems = 100'000;
  SpscRingBuffer<uint64_t, 1024> ring;

  std::thread producer([&]() {
    for (uint64_t i = 1; i <= kTotalItems; ++i) {
      while (!ring.try_push(i)) {
        std::this_thread::yield();
      }
    }
  });

  uint64_t expected = 1;
  while (expected <= kTotalItems) {
    uint64_t val = 0;
    if (ring.try_pop(val)) {
      ASSERT_EQ(val, expected);
      ++expected;
    } else {
      std::this_thread::yield();
    }
  }

  producer.join();
  EXPECT_TRUE(ring.empty());
}
