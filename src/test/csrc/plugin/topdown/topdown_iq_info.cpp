/***************************************************************************************
* Copyright (c) 2020-2026 Institute of Computing Technology, Chinese Academy of Sciences
* Copyright (c) 2026 Beijing Institute of Open Source Chip
*
* DiffTest is licensed under Mulan PSL v2.
* You can use this software according to the terms and conditions of the Mulan PSL v2.
* You may obtain a copy of Mulan PSL v2 at:
*          http://license.coscl.org.cn/MulanPSL2
*
* THIS SOFTWARE IS PROVIDED ON AN "AS IS" BASIS, WITHOUT WARRANTIES OF ANY KIND,
* EITHER EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO NON-INFRINGEMENT,
* MERCHANTABILITY OR FIT FOR A PARTICULAR PURPOSE.
*
* See the Mulan PSL v2 for more details.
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

// The same set of entries needs a rank and contributes to other ranks.
// Keep the scratch space private to each simulation thread.
thread_local std::vector<Candidate> ready;

void rank_candidates(const TopdownIQInfoFrame *in, TopdownExtendedIQInfoFrame *out) {
  std::sort(ready.begin(), ready.end(), [](const Candidate &a, const Candidate &b) {
    return a.type != b.type ? a.type < b.type : a.index < b.index;
  });

  // Compare the complete flag field, even if a caller supplies non-Boolean bytes.
  // Initialize only the buckets used by this functional unit.
  unsigned total[256], lower[256];
  for (size_t begin = 0; begin < ready.size();) {
    size_t end = begin;
    do {
      const auto flag = ready[end++].flag;
      total[flag] = lower[flag] = 0;
    } while (end < ready.size() && ready[end].type == ready[begin].type);
    for (size_t i = begin; i < end; ++i) ++total[ready[i].flag];

    while (begin < end) {
      const size_t first = begin;
      const unsigned at_or_above = end - first;
      do {
        const auto &c = ready[begin++];
        // Same flag: strictly lower index. Different flag: equal or higher.
        // The latter set excludes the entry itself, without a special case.
        const unsigned same_at_or_above = total[c.flag] - lower[c.flag];
        const unsigned older = lower[c.flag] + (at_or_above - same_at_or_above);
        out[c.entry].idealIssueTime = older < in[c.entry].pipeNum;
      } while (begin < end && ready[begin].index == ready[first].index);
      // Tied indices must all see the same strict prefix.
      for (size_t i = first; i < begin; ++i) ++lower[ready[i].flag];
    }
  }
}

} // namespace

extern "C" void topdown_iq_info_dpic(unsigned int entries_num, const svBitVecVal *in_bits, svBitVecVal *out_bits) {
  const auto *in = reinterpret_cast<const TopdownIQInfoFrame *>(in_bits);
  auto *out = reinterpret_cast<TopdownExtendedIQInfoFrame *>(out_bits);

  topdown_zero_bytes(out_bits, entries_num * sizeof(TopdownExtendedIQInfoFrame));
  ready.clear();
  for (unsigned i = 0; i < entries_num; ++i) {
    const auto &e = in[i];
    if (!e.valid) continue;
    if (e.issued) {
      out[i].idealIssueTime = 1;
    } else if (e.srcReady) {
      // A zero-capacity entry still competes with its peers.
      ready.push_back({i, e.robIdx, e.futype, e.robFlag});
    }
  }
  if (!ready.empty()) rank_candidates(in, out);
}
