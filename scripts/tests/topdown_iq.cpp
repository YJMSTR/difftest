#include "../../src/test/csrc/plugin/topdown/topdown_dpi.h"

#include <cstdio>
#include <cstdlib>
#include <random>
#include <thread>
#include <vector>

extern "C" void topdown_iq_info_dpic(unsigned, const svBitVecVal *, svBitVecVal *);

namespace {
struct __attribute__((packed)) Entry {
  uint8_t valid;
  uint16_t index;
  uint8_t flag, pipes, cancel, ready, type, issued;
};
static_assert(sizeof(Entry) == 9 && sizeof(svBitVecVal) == 4);

void check(const std::vector<Entry> &entries) {
  const auto n = entries.size();
  std::vector<svBitVecVal> input((n * sizeof(Entry) + 3) / 4 + 1, 0x55555555);
  if (n) std::memcpy(input.data(), entries.data(), n * sizeof(Entry));
  const auto before = input;
  std::vector<svBitVecVal> output((n + 3) / 4 + 2, 0xaaaaaaaa);
  auto expected = output;
  auto *bytes = reinterpret_cast<unsigned char *>(expected.data() + 1);
  std::memset(bytes, 0, (expected.size() - 2) * sizeof(svBitVecVal));
  // Independent pairwise definition, including zero-pipe competitors.
  for (size_t i = 0; i < n; ++i) {
    const auto &a = entries[i];
    unsigned older = 0;
    for (const auto &b : entries) {
      if (&b == &a || !b.valid || !b.ready || b.issued || b.type != a.type) continue;
      // The wire is one bit even though the packed ABI allocates a byte.
      older += ((b.flag & 1) != (a.flag & 1)) ^ (b.index < a.index);
    }
    bytes[i] = a.valid && (a.issued || (a.ready && older < a.pipes));
  }
  topdown_iq_info_dpic(n, input.data(), output.data() + 1);
  if (output != expected || input != before) {
    std::fprintf(stderr, "IQ result, input or word padding mismatch for %zu entries\n", n);
    std::abort();
  }
}

void exercise(unsigned seed) {
  std::mt19937 gen(seed);
  for (unsigned n : {0, 1, 3, 4, 5, 127, 512, 2, 257, 31, 0}) {
    std::vector<Entry> entries(n);
    for (unsigned mode = 0; mode < 12; ++mode) {
      for (auto &e : entries) {
        e.valid = mode < 4 || gen() % 5 == 0;
        e.index = mode % 2 ? gen() % 11 : gen();
        e.flag = mode % 3 ? gen() % 2 : gen();
        e.pipes = gen() % 17;
        e.cancel = gen() % 8;
        e.ready = mode < 4 || gen() % 2;
        e.type = mode < 2 ? 255 : gen() % 5;
        e.issued = mode >= 4 && gen() % 2;
      }
      check(entries);
    }
  }
}
} // namespace

int main() {
  for (uint8_t flag : {0, 1, 2, 3, 255}) {
    check({{1, 65535, 0, 1, 0, 1, 255, 0}, {1, 65535, flag, 0, 0, 1, 255, 0},
           {1, 0, 1, 1, 0, 1, 1, 0}, {1, 0, flag, 0, 0, 1, 1, 0},
           {1, 0, 1, 0, 0, 0, 255, 1}, {0, 0, 0, 2, 0, 1, 1, 1}});
  }
  std::thread other(exercise, 27);
  exercise(42);
  other.join();
}
