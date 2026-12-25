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

int km_finish_checks(int status);
