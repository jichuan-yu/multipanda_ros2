#pragma once

namespace franka_example_controllers {
// Allocation-free RT latch. Receiving commands alone can NEVER clear a fault.
class CommandWatchdog {
 public:
  bool update(bool fresh, bool stationary_and_aligned, bool stop, bool rearm) {
    if (!fresh || stop) fault_ = true;
    if (rearm && fresh && stationary_and_aligned && !stop) fault_ = false;
    return fault_;
  }
  void reset() { fault_ = true; }
 private:
  bool fault_ = true;
};
}  // namespace franka_example_controllers