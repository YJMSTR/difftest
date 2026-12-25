#pragma once
#include <cstdint>

// A multi-retire packet carries exactly one complete architectural image.
// Crossed multiples share its end-state comparison. Carry excess, never
// round down the cumulative count or count a zero-retire tick.
struct InstructionWindow {
  uint64_t period = 1;
  uint64_t remainder = 0;

  bool add(uint64_t retired) {
    if (retired < period - remainder) {
      remainder += retired;
      return false;
    }
    remainder = (retired - (period - remainder)) % period;
    return true;
  }
};

// Cycle comparison interval over the free-running guest clock (includes empty
// cycles). `period == 0` disables cycle mode. `base` is the start of the current
// interval and only advances by exact multiples of `period`, so flush timing
// never shifts window phase. Callers pass monotone guest clocks (`now >= base`).
struct CycleWindow {
  uint64_t period = 0;
  uint64_t base = 0;

  bool advance_to(uint64_t now) {
    if (!period || now < base) return false;
    const uint64_t elapsed = now - base;
    if (elapsed < period) return false;
    base += (elapsed / period) * period;
    return true;
  }
};

int km_finish_checks(int status);
// Called after every post-reset single_cycle(), including empty guest clocks.
void km_window_guest_tick();
