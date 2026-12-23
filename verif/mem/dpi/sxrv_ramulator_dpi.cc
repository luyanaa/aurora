// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// DPI-C wrapper around Ramulator 2.0: the L2 timing oracle of the layered memory platform
// (verif/mem/DESIGN.md). One instance per simulation; Verilator is single-threaded here,
// so plain function-scope state is fine.
//
// Model of time
// -------------
// The oracle runs in "oracle cycles" (one tick of the DRAM system). The SV side runs in
// core cycles. The wrapper owns the rate conversion: it carries a rational ratio
// num/den oracle-cycles per core-cycle (plusarg-driven), accumulates the fractional part,
// and ticks the memory system exactly floor-carried times per core cycle. Completion
// events are stamped in core cycles as they become observable: an event produced during
// the ticks of core cycle N is visible to SV at the end of that same edge's evaluation,
// i.e. it is reported when SV polls in cycle N. SV treats polled events as next-cycle
// state, which preserves the write-before-read invariant of the platform exactly the way
// the L1 commit drain does.
//
// Transactions
// ------------
// SV decomposes bursts into TXN-byte windows (64 B in practice, one DRAM burst). Each
// window is one Ramulator request tagged with a 32-bit opaque handle (the SV side encodes
// port/slot/window-index in it). Reads and writes both complete through the patched
// pending-queue callback (verif/mem/patches/0001-write-completion.patch).
//
// Backpressure: sxrv_ramu_send returns 0 when the channel buffers are full; the SV side
// must hold the transaction and retry. Events are polled one per call; the wrapper queues
// them internally in a small FIFO.

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>

#include "base/base.h"
#include "base/request.h"
#include "base/config.h"
#include "frontend/frontend.h"
#include "memory_system/memory_system.h"

#include "svdpi.h"

namespace {

struct Event {
  uint32_t tag;
  uint32_t is_write;
  uint64_t oracle_cycle;
};

struct Oracle {
  Ramulator::IFrontEnd*    fe = nullptr;
  Ramulator::IMemorySystem* ms = nullptr;
  std::deque<Event> events;
  uint64_t core_cycle = 0;
  uint64_t oracle_cycle = 0;
  uint64_t num = 1, den = 1;    // oracle cycles per core cycle, rational
  uint64_t frac = 0;            // fractional tick accumulator (units of den)
  // statistics
  uint64_t n_rd = 0, n_wr = 0, n_ev = 0, n_rd_lat = 0;
  bool     lat_valid = false;
} G;

// The callback fires inside ms->tick(), synchronously. Tag comes back through
// scratchpad[0], which the wrapper sets at send time.
void completion_cb(Ramulator::Request& req) {
  Event ev;
  ev.tag          = static_cast<uint32_t>(req.scratchpad[0]);
  ev.is_write     = (req.type_id == Ramulator::Request::Type::Write) ? 1u : 0u;
  ev.oracle_cycle = G.oracle_cycle;
  G.events.push_back(ev);
  G.n_ev++;
  if (!ev.is_write) {
    G.n_rd_lat += static_cast<uint64_t>(req.depart - req.arrive);
    G.lat_valid = true;
  }
}

}  // namespace

extern "C" {

// Returns 0 on success. `ratio_num`/`ratio_den` is oracle cycles per core cycle.
int sxrv_ramu_init(const char* config_path, unsigned long long ratio_num,
                   unsigned long long ratio_den) {
  if (G.ms != nullptr) {
    fprintf(stderr, "sxrv_ramu_init: already initialised\n");
    return 1;
  }
  if (ratio_den == 0) ratio_den = 1;
  try {
    YAML::Node config = Ramulator::Config::parse_config_file(config_path, {});
    G.fe = Ramulator::Factory::create_frontend(config);
    G.ms = Ramulator::Factory::create_memory_system(config);
    G.fe->connect_memory_system(G.ms);
    G.ms->connect_frontend(G.fe);
  } catch (const std::exception& e) {
    fprintf(stderr, "sxrv_ramu_init: %s\n", e.what());
    return 2;
  }
  G.num = ratio_num ? ratio_num : 1;
  G.den = ratio_den;
  G.frac = 0;
  G.core_cycle = 0;
  G.oracle_cycle = 0;
  fprintf(stderr, "sxrv_ramu: oracle up, ratio %llu/%llu oracle-cycles per core cycle\n",
          (unsigned long long)G.num, (unsigned long long)G.den);
  return 0;
}

// Advance the oracle by the share of one core cycle. Called once per core clock edge.
void sxrv_ramu_tick() {
  if (!G.ms) return;
  G.core_cycle++;
  // rational accumulator: ticks this cycle = floor((num + frac) / den)
  uint64_t acc = G.num + G.frac;
  uint64_t ticks = acc / G.den;
  G.frac = acc % G.den;
  for (uint64_t i = 0; i < ticks; i++) {
    G.oracle_cycle++;
    G.ms->tick();
  }
  // progress heartbeat for deadlock forensics, opt-in through the environment. Prints
  // sent/observed/queued so a hang can be classified in one look: events still flowing
  // (SV-side stall) or oracle silent (backpressure or a lost completion).
  static int hb = -1;
  if (hb < 0) hb = getenv("SRAMU_HEARTBEAT") ? 1 : 0;
  if (hb && (G.core_cycle % 50000 == 0)) {
    fprintf(stderr, "sxrv_ramu hb: core=%llu oracle=%llu sent=%llu/%llu ev=%llu queued=%zu\n",
            (unsigned long long)G.core_cycle, (unsigned long long)G.oracle_cycle,
            (unsigned long long)G.n_rd, (unsigned long long)G.n_wr,
            (unsigned long long)G.n_ev, G.events.size());
  }
}

// Try to send one transaction. type: 0 = read, 1 = write. Returns 1 if accepted,
// 0 if the channel buffers are full (the caller must retry).
int sxrv_ramu_send(unsigned long long addr, int type, unsigned int tag) {
  if (!G.ms) return 0;
  int ramu_type = (type == 0) ? Ramulator::Request::Type::Read : Ramulator::Request::Type::Write;
  Ramulator::Request req(static_cast<Ramulator::Addr_t>(addr), ramu_type, 0, completion_cb);
  req.scratchpad[0] = static_cast<int>(tag);
  bool ok = G.ms->send(req);
  if (ok) {
    if (type == 0) G.n_rd++; else G.n_wr++;
  }
  return ok ? 1 : 0;
}

// Poll one completion event. Returns 1 and fills the outputs when an event is pending,
// 0 when the queue is empty.
int sxrv_ramu_poll(unsigned int* tag, unsigned int* is_write) {
  if (G.events.empty()) return 0;
  Event ev = G.events.front();
  G.events.pop_front();
  *tag = ev.tag;
  *is_write = ev.is_write;
  return 1;
}

// Statistics snapshot for +mem_report.
void sxrv_ramu_stats(unsigned long long* n_rd, unsigned long long* n_wr,
                     unsigned long long* n_ev, unsigned long long* avg_rd_lat_x100) {
  *n_rd = G.n_rd;
  *n_wr = G.n_wr;
  *n_ev = G.n_ev;
  *avg_rd_lat_x100 = (G.lat_valid && G.n_rd) ? (G.n_rd_lat * 100) / G.n_rd : 0;
}

void sxrv_ramu_finish() {
  if (!G.ms) return;
  // drain: tick until every sent transaction has completed (bounded). Ramulator's own
  // finalize() is deliberately not called: it prints a verbose stats tree into the bench
  // output, and the SV side collects the statistics it cares about itself. The process is
  // about to exit anyway.
  uint64_t guard = 0;
  while ((!G.events.empty() || (G.n_ev < G.n_rd + G.n_wr)) && guard < 2000000) {
    sxrv_ramu_tick();
    guard++;
  }
  if (guard >= 2000000)
    fprintf(stderr, "sxrv_ramu_finish: drain guard hit, %llu/%llu transactions completed\n",
            (unsigned long long)G.n_ev, (unsigned long long)(G.n_rd + G.n_wr));
  G.ms = nullptr;
  G.fe = nullptr;
}

}  // extern "C"
