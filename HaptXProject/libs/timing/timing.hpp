#pragma once
#include <chrono>
#include <thread>

using Clock = std::chrono::steady_clock;

inline double secondsSince(Clock::time_point since, Clock::time_point now = Clock::now()) {
  return std::chrono::duration<double>(now - since).count();
}

inline long long millisecondsSince(Clock::time_point since, Clock::time_point now = Clock::now()) {
  return std::chrono::duration_cast<std::chrono::milliseconds>(now - since).count();
}

// Paces a loop at a fixed rate: call sleep() once at the end of every iteration.
// A late iteration does not make the next ones catch up in a burst.
class RateLimiter {
 public:
  explicit RateLimiter(double rate_hz)
      : period_(std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / rate_hz))),
        next_(Clock::now()) {}

  void sleep() {
    const Clock::time_point now = Clock::now();
    next_ += period_;
    if (next_ < now) {
      next_ = now;
    }
    std::this_thread::sleep_until(next_);
  }

 private:
  Clock::duration period_;
  Clock::time_point next_;
};

// True once every `seconds`, e.g. to redraw a table at 10 Hz from a 90 Hz loop.
class Every {
 public:
  explicit Every(double seconds) : seconds_(seconds), last_(Clock::now()) {}

  bool due(Clock::time_point now = Clock::now()) {
    if (secondsSince(last_, now) < seconds_) {
      return false;
    }
    last_ = now;
    return true;
  }

 private:
  double seconds_;
  Clock::time_point last_;
};
