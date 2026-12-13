# 08 — Roadmap, verification, risks and open items (Chapters 16–17)

*Part V closes the argument: what the target machine looks like against SX-2, what each phase
must produce, how it is verified, and what remains genuinely undecided.*

## Chapter 16 — Target configuration, staged plan, verification

| Item | SX-2 (1985) | SX-RV/P prototype | SX-RV/C target |
| --- | --- | --- | --- |
| Process / clock | bipolar, 6 ns / 167 MHz | FPGA, 250 MHz | 16 nm, 1.6 GHz |
| Vector registers | 40 × 256 × 64 b = 80 KB | 32 × 1 024 b = 4 KB | 32 × 16 384 b = 64 KB |
| Vector length | 256 | 16 (VLEN = 1024) | 256 (VLEN = 16384) |
| Parallel organisation | 4 groups × 4 pipes | 4 lanes × 4 pipes | 32 lanes × 4 pipes |
| Depth per instruction | 64 cycles per group | 4 cycles per lane | 8 cycles per lane |
| Scalar side | 128 × 64 b, 64 KB cache | RV64GC, 32 KB L1 | RV64GC in-order + 2 vector issue ports, 64 KB L1 |
| Memory | 512-way interleaved, 11 GB/s | 512 KB SPM plus DDR | 4 MB SPM, 512 GB/s |
| Double-precision peak | 0.285 / 1.3 GF | 2 GF | 102.4 GF |
| Bytes per FLOP | 8.2 | ~4 | ~5 |

Two notes on the table. The original revision listed an out-of-order scalar side for the C
configuration; Chapter 7 replaced that with an in-order core plus two vector issue ports, and
the row above carries the corrected value — the 64 KB L1 and the rest of the row are unchanged.
And "32 lanes × 4 pipes" is the widest P3 build: the shipping default tile stays 8 lane × 4
cores, with 32 lanes the long-vector option.

Peak assumes one 64-bit FMA per lane per cycle:

```
P = 2 · L · f
```

At 32 lanes and 1.6 GHz that is 102.4 GFLOPS — exactly one SX-9 CPU. Sixteen lanes gives 51.2
GFLOPS, and with 512 GB/s that is 10 B/FLOP, back at the SX-5/6 balance point.

Start-up must be counted separately: a `vsetvli`, dispatch and pipeline fill is about 12–20
cycles, so 32 lanes only pays beyond roughly 20 elements and 4 lanes beyond about 27. SX's
compiler switched to scalar below five iterations because its start-up was under one cycle; an
RVV implementation cannot do that, so the compiler threshold must scale with lane count and loop
fusion must join short loops.

| Phase | Duration | Content | Exit criterion |
| --- | --- | --- | --- |
| P0 | 0–3 months | Spike functional model plus a custom-instruction plugin; RVV compliance suite and ten hand-written kernels | instruction semantics frozen, regression green |
| P1 | 3–9 months | CVA6 plus a 4-lane VLEN=1024 vector unit; Verilator, then FPGA | 250 MHz; STREAM, DAXPY and FFT correct; peak ≥ 1.5 GF |
| P2 | 9–15 months | masks, compress/expand, gather/scatter, recurrence, bit reversal; SPM and DDR; LLVM intrinsics | all 14 Livermore kernels run |
| P3 | 15–24 months | 16–32 lanes at 16 nm; HBM model; CP/AP two-domain SoC | PPA report; scalar time share ≤ 3% (vector operation ratio ≥ 97% — the old "≥ 90%" gate was too loose, see Chapter 7) |
| P4 | 24 months onward | 4-core cluster and CXL card; multi-card benchmarks | HPL and HPCG performance per watt against reference systems |

Verification has three layers: Spike for instruction-level functional comparison, Verilator for
cycle-level regression, FPGA for real workloads. Random testing uses RISCV-DV's vector mode,
weighted toward `vstart` restart, masked tail elements, gather across page boundaries and precise
exceptions on recurrence. Performance verification uses the 14 Livermore kernels from the SX paper
plus STREAM Triad — comparable and public.

## Chapter 17 — Risks and undecided engineering

- **Vector register bandwidth.** Up to three reads and one write per lane per cycle; bank
  conflicts cost up to 30% of peak. Needs operand collectors plus compiler scheduling — start with
  `llvm-mca` early.
- **Cross-lane exchange network.** Area grows with the square of lane count. Above 16 lanes,
  build two stages of 4×4 rather than one 32×32 crossbar.
- **Chaining verification complexity.** The element-group scoreboard state space is large; start
  at whole-instruction granularity and refine, rather than building fine-grained chaining first.
- **Custom-instruction ecosystem.** All four classes need software fallbacks. If upstream LLVM
  refuses, ship a downstream patch with intrinsics and never change the encoding.
- **Register count gap.** RVV's 32 registers against SX-9's 72 means spilling at modest blocking
  sizes. The fallback is a software-managed background register region, paid for with slower
  context switches.
- **Product form.** Single-chip SoC for the prototype, CXL card for volume — the two differ in
  shared-memory semantics, debug and driver model.

### Undecided

| # | Question | What decides it |
| --- | --- | --- |
| 1 | First silicon: 16 or 32 lanes | measured VL distribution; 8 cores × 32 lanes (179 mm², 66.5 W) and 16 cores × 16 lanes (170 mm², 67.5 W) are otherwise indistinguishable |
| 2 | Ratio of vector L2 to SPM | working-set measurements on the target kernels |
| 3 | Whether the AP needs its own MMU | whether the segment/large-page scheme holds under real multi-process workloads |
| 4 | How fine-grained the CXL coherence domain should be | prototype measurement of fence frequency and cost |

### The next three things to do

1. **Freeze the semantics of the four custom instructions in Spike**, including their exception
   behaviour. Nothing downstream can be validated before this exists.
2. **Build a 4-lane toy model on CVA6** and run one 16-element instruction through its four
   cycles. Only then is a 32-lane decision worth taking.
3. **Measure, then decide.** The three quantities that move the model most are the VL
   distribution (performance), DRAM energy per bit at full bandwidth (power) and the non-core area
   share of a same-generation product (area). All three are measurable before tape-out; none is
   guessed correctly twice.

### Three gaps this revision leaves open

1. **PCIe PHY / controller modelling.** Out of scope here. `NoCConfig`'s structure transfers
   directly — PHY area from pad pitch, link energy per bit per mm — but the x8/x16 lane count and
   SerDes generation table do not exist yet.
2. **The VE10 per-core vector area gap.** The model gives 10.1 mm² per core against ~37 mm²
   inferred from the die photograph. The likely source is multi-port VRF partitioning and
   eight-read register files, which needs a measured split-VRF area to close. Until then, vector
   area predictions above 16 lanes should carry a 2–3× confidence interval.
3. **A second measured anchor for DRAM energy per bit.** The whole model has one full-channel
   anchor — DDR3's 70 pJ/bit — and everything else is extrapolated by process ratio. One
   measurement of DDR5 or GDDR7 at full bandwidth would halve the power uncertainty immediately.
