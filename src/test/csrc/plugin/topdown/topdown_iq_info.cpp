/***************************************************************************************
 * Copyright (c) 2020-2026 Institute of Computing Technology, Chinese Academy of Sciences
 * Copyright (c) 2026 Beijing Institute of Open Source Chip
 *
 * DiffTest is licensed under Mulan PSL v2.
 * You can use this software according to the terms and conditions of the Mulan PSL v2.
 * You may obtain a copy of Mulan PSL v2 at:          http://license.coscl.org.cn/MULANPSL2
 *
 * THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
 * EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
 * MERCHANTABILITY OR FITNESS FOR A PARTICULAR PURPOSE. See the Mulan PSL v2
 * for more details.
 ***************************************************************************************/

#include "topdown_dpi.h"

#include <algorithm>
#include <vector>

namespace {

struct __attribute__((packed)) TopdownIQInfoFrame {
  uint8_t valid;
  uint16_t robIdx;
  uint8_t robFlag;
  uint8_t pipeNum;
  uint8_t cancelSource;
  uint8_t srcReady;
  uint8_t futype;
  uint8_t issued;
};

struct __attribute__((packed)) TopdownExtendedIQInfoFrame {
  uint8_t idealIssueTime;
};

struct Candidate {
  unsigned entry;
  uint16_t index;
  uint8_t type;
  uint8_t flag;
};

// Exactly the entries which need a rank can contribute to someone else's.
// An entry with no pipes still contributes. The original RTL flag is one bit.
static thread_local std::vector<Candidate> ready;

static void rank_candidates(const TopdownIQInfoFrame *in, TopdownExtendedIQInfoFrame *out) {
  std::sort(ready.begin(), ready.end(), [](const Candidate &a, const Candidate &b) {
    return a.type != b.type ? a.type < b.type : a.index < b.index;
  });
  for (size_t begin = 0; begin < ready.size();) {
    unsigned total[2] = {};
    size_t end = begin;
    do {
      ++total[ready[end++].flag];
    } while (end < ready.size() && ready[end].type == ready[begin].type);

    unsigned lower[2] = {};
    while (begin < end) {
      // Same-flag older entries have a strictly lower index. Opposite-flag
      // older entries have an equal or higher index, including all ties.
      unsigned equal[2] = {};
      const auto index = ready[begin].index;
      do {
        const auto &c = ready[begin++];
        const unsigned opposite = c.flag ^ 1;
        const unsigned older = lower[c.flag] + (total[opposite] - lower[opposite]);
        out[c.entry].idealIssueTime = older < in[c.entry].pipeNum;
        ++equal[c.flag];
      } while (begin < end && ready[begin].index == index);
      lower[0] += equal[0];
      lower[1] += equal[1];
    }
  }
}
} // namespace

extern "C" void topdown_iq_info_dpic(unsigned int entries_num, const svBitVecVal *in_bits, svBitVecVal *out_bits) {
  const auto *in = reinterpret_cast<const TopdownIQInfoFrame *>(in_bits);
  auto *out = reinterpret_cast<TopdownExtendedIQInfoFrame *>(out_bits);

  ready.clear();
  topdown_zero_bytes(out_bits, entries_num * sizeof(TopdownExtendedIQInfoFrame));
  for (unsigned i = 0; i < entries_num; ++i) {
    const auto &e = in[i];
    if (!e.valid) continue;
    if (e.issued) {
      out[i].idealIssueTime = 1;
    } else if (e.srcReady) {
      ready.push_back({i, e.robIdx, e.futype, static_cast<uint8_t>(e.robFlag & 1)});
    }
  }
  if (!ready.empty()) rank_candidates(in, out);
}
