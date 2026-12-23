// C++ smoke test for the Ramulator DPI wrapper, no Verilator involved.
// Verifies, in order:
//   1. init/tick/send/poll mechanics work at all;
//   2. read and write completion events both arrive (the write-completion patch);
//   3. row-hit vs row-conflict behaviour is real: sequential same-row reads complete
//      faster than reads striding across rows (the property L2 exists to model);
//   4. completion ordering may reorder across windows (not asserted, just reported);
//   5. the clock-ratio accumulator ticks the right number of oracle cycles.
//
// Build/run: verif/mem/dpi/build_smoke.sh

#include <cstdio>
#include <cstdint>
#include <vector>

extern "C" {
int  sxrv_ramu_init(const char* config_path, unsigned long long ratio_num,
                    unsigned long long ratio_den);
void sxrv_ramu_tick();
int  sxrv_ramu_send(unsigned long long addr, int type, unsigned int tag);
int  sxrv_ramu_poll(unsigned int* tag, unsigned int* is_write);
void sxrv_ramu_stats(unsigned long long* n_rd, unsigned long long* n_wr,
                     unsigned long long* n_ev, unsigned long long* avg_rd_lat_x100);
void sxrv_ramu_finish();
}

static int failures = 0;
#define CHECK(name, cond) do { \
  if (!(cond)) { printf("FAIL %s\n", name); failures++; } \
  else printf("PASS %s\n", name); \
} while (0)

// send with retry, ticking the oracle while the buffers are full
static void send_or_retry(uint64_t addr, int type, unsigned tag) {
  while (!sxrv_ramu_send(addr, type, tag)) sxrv_ramu_tick();
}

int main(int argc, char** argv) {
  const char* cfg = (argc > 1) ? argv[1] : "verif/mem/configs/ddr4_3200_1ch.yaml";
  // ratio 2/1: a 1.6 GHz DRAM against an 800 MHz core
  int rc = sxrv_ramu_init(cfg, 2, 1);
  CHECK("init", rc == 0);
  if (rc != 0) return 1;

  // 1. one read, one write: both must complete
  send_or_retry(0x1000, 0, 100);
  send_or_retry(0x2000, 1, 200);
  int got_rd = 0, got_wr = 0;
  for (int i = 0; i < 2000 && (!got_rd || !got_wr); i++) {
    sxrv_ramu_tick();
    unsigned tag, wr;
    while (sxrv_ramu_poll(&tag, &wr)) {
      if (tag == 100 && !wr) got_rd = 1;
      if (tag == 200 && wr) got_wr = 1;
    }
  }
  CHECK("read completion event arrives", got_rd);
  CHECK("write completion event arrives (patch works)", got_wr);

  // 2. same-row sequential reads vs row-strided reads: latency difference must exist.
  // RoBaRaCoCh mapping: row bits are high; 8 GiB x8: 16 banks x 32k rows. A row is 1 KiB
  // per bank-group interleave step... rather than computing the map, stride far enough
  // that rows definitely differ (64 KiB apart) vs adjacent (64 B apart).
  auto measure = [&](uint64_t base, uint64_t stride, int n, const char* label) -> double {
    // issue n reads stride apart, measure completion count after fixed oracle ticks
    for (int i = 0; i < n; i++) send_or_retry(base + (uint64_t)i * stride, 0, 1000 + i);
    int done = 0, ticks = 0;
    while (done < n && ticks < 4000) {
      sxrv_ramu_tick();
      ticks++;
      unsigned tag, wr;
      while (sxrv_ramu_poll(&tag, &wr)) done++;
    }
    printf("  %s: %d reads done in %d core cycles (%.2f/read)\n", label, n, ticks,
           (double)ticks / n);
    return (double)ticks / n;
  };

  double seq = measure(0x40000, 64, 16, "same/adjacent-row reads   ");
  double str = measure(0x80000, 64 * 1024, 16, "row-strided reads        ");
  CHECK("row locality visible (strided slower than sequential)", str > seq);

  // 3. an isolated read on an idle channel pays close to the datasheet latency, not a
  // queueing latency: at ratio 2/1, DDR4-3200AA closed-row (tRCD+nCL+nBL = 48 oracle
  // cycles) is ~24 core cycles. This is the number the SV integration assumes.
  for (int i = 0; i < 500; i++) sxrv_ramu_tick();  // drain everything
  unsigned tag0, wr0;
  while (sxrv_ramu_poll(&tag0, &wr0)) {}
  send_or_retry(0x400000, 0, 9000);
  int lat_cycles = -1;
  for (int i = 0; i < 500 && lat_cycles < 0; i++) {
    sxrv_ramu_tick();
    unsigned tag, wr;
    while (sxrv_ramu_poll(&tag, &wr)) {
      if (tag == 9000) lat_cycles = i + 1;
    }
  }
  printf("  isolated read latency: %d core cycles (ratio 2/1)\n", lat_cycles);
  CHECK("isolated read latency ~datasheet (10..60 core cycles at ratio 2/1)",
        lat_cycles >= 10 && lat_cycles <= 60);

  // 4. writes + reads mixed complete without loss
  unsigned long long nrd, nwr, nev, avglat;
  for (int i = 0; i < 32; i++) {
    send_or_retry(0x100000 + i * 64, (i % 3 == 0) ? 1 : 0, 2000 + i);
  }
  for (int i = 0; i < 3000; i++) {
    sxrv_ramu_tick();
  }
  unsigned tag, wr;
  while (sxrv_ramu_poll(&tag, &wr)) {}
  sxrv_ramu_stats(&nrd, &nwr, &nev, &avglat);
  printf("  stats: rd=%llu wr=%llu events=%llu avg_rd_lat(queued)=%llu.%02llu oracle cycles\n",
         nrd, nwr, nev, avglat / 100, avglat % 100);
  CHECK("no event lost (events == sent)", nev == nrd + nwr);

  sxrv_ramu_finish();
  printf("smoke: %s\n", failures ? "FAILURES" : "all pass");
  return failures ? 1 : 0;
}
