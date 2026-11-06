#include "franka_example_controllers/subscriber/command_watchdog.hpp"
#undef NDEBUG
#include <cassert>

int main() {
  franka_example_controllers::CommandWatchdog watchdog;
  assert(watchdog.update(true, true, false, false)); // activation is latched
  assert(!watchdog.update(true, true, false, true)); // explicit arm
  assert(!watchdog.update(true, true, false, false));
  assert(watchdog.update(false, true, false, false)); // either arm stale
  assert(watchdog.update(true, true, false, false)); // reconnect cannot resume
  assert(watchdog.update(true, false, false, true)); // moving/misaligned cannot rearm
  assert(watchdog.update(false, true, false, true)); // stale cannot rearm
  assert(!watchdog.update(true, true, false, true));
  assert(watchdog.update(true, true, true, true)); // stop wins over rearm
  watchdog.reset();
  assert(watchdog.update(true, true, false, false));
}