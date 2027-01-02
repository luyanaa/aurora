# 16 — Non-linear primitives and the matrix extension: what to fuse, what to borrow

**Status.** Implemented in RTL and recorded here: §16.6 lists the matrix unit that landed, and
§16.23 records the SFU subsystem, its two implementation options, reduction and the verification
evidence. Sections 16.2–16.5 remain as the original design argument and rationale, with the
proposal-to-RTL changes called out where they landed. Everything quoted from a dependency is at
the pinned commit in `deps/README.md`; everything quantified for Aurora is labelled with one of
the five confidence labels of [`00-baseline.md`](00-baseline.md).

**Question.** Two non-linear artefacts arrived with the pinned dependencies and one with the
literature: `deps/flex-sfu` (a non-uniform piecewise-linear LUT engine), and the DATE 2027 RVV
extension of *Quantization-Aware Non-Linear Primitives* (arXiv:2612.21969v1, 14 Dec 2026, Cammarata
et al., ETH Zurich / Bologna), which encodes seven primitives as self-contained `OP-V` instructions
with no CSR and no coefficient memory. The chapter asks what of each survives contact with Aurora's
lane, and then asks the same question of the two matrix extensions in `deps/`: coralnpu's **Zvt** and
vortex's **TCU**.

**Answers, in one line each.** For the SFU: keep the paper's *interface* and flex-sfu's *device*,
join them by specifying an **error budget instead of an algorithm**, and build the paper's method
first — not because it is faster (it is not much faster: §16.2.6 predicts 1.0–1.3× on `exp` against
well-scheduled software) but because it is three times cheaper than the LUT and needs no
per-function state. For the matrix unit: **vortex's TCU is the better datapath reference, coralnpu's
Zvt is the better architecture reference**, and neither one's accumulator is usable, because both
derive the tile shape from something Aurora does not have — Zvt from `VLEN`, the TCU from
`NUM_THREADS` (§16.3).

---

## 16.1 The two non-linear artefacts, as they actually are

### 16.1.1 The DATE 2027 extension

Seven primitives, one instruction each, encoded in the **standard** `OP-V` space rather than in a
custom major opcode (arXiv:2612.21969v1 §III-A, Table II): `funct6 = 010011` (`VFUNARY1`),
`funct3 = 001`, `vm` per element, `vs2` the source, `vd` the destination, and **`vs1` as the function
selector**:

| instruction | `vs1` | algorithm (paper Table I) | micro-ops |
| --- | --- | --- | --- |
| `vfexp.v` | `01001` | Schraudolph: `float(⌊B + A·x⌋)` | mul, f→i, i-add, reinterpret |
| `vfcosh.v` | `11000` | two Schraudolph exps summed, `B` biased by −2^m | ≈ 2× exp |
| `vfrsqrt.v` | `10101` | Quake III seed + 2 Newton–Raphson | shift, i-sub, 3–4 FMA |
| `vfrec.v` | `11100` | modified Quake III + 1–2 Newton–Raphson | i-sub, reinterpret, 2–3 FMA |
| `vfsin.v` | `01101` | range reduction + Chebyshev on `[−π/4, π/4]`, quadrant from `k & 3` | mul, round, FNMA, 2–3 FMA |
| `vfcos.v` | `01100` | same FSM, `k` offset by one | as above |
| `vftanh.v` | `11101` | degree-2 Chebyshev on `[−2, 2]`, clamp to ±1 outside | 2–3 FMA, compare, select |

The load-bearing part is not the instruction list; it is the **precision criterion** (§II-A):

```
ε_total ≈ ε_P + ε_Q,   ε_P = 2^−P,   ε_Q = 2^−Q
a primitive meets the target when P > Q,  Q = bits of the *storage* format
```

`Q` is 3 for INT4, 7 for INT8, 4 for FP8 E4M3, 3 for FP8 E5M2. So the required accuracy of the
*compute* format is set by the format the result is stored in, and at INT4 that is **three bits**.
This is why the algorithms are as cheap as they are: Schraudolph's exp is a multiply, a float→int
conversion and an integer add, and it is *sufficient* at 3–4 bits and insufficient at 24. The paper
then measures where each algorithm misses the target (Table III): `exp`/`cosh` never reach the 7 bits
INT8 asks for, at any input; `sin`/`cos` hold on `[−π, π]` for FP8 and INT4 and not for INT8;
`rec`/`rsqrt` hold over their whole valid domain for every format; `tanh` holds everywhere for FP8 and
INT4 and misses at INT8 over part of the domain — the fetched copy of Table III is garbled at exactly
that row, so the threshold is not quoted here.

Integration (§III-B/§III-C) is into Spatz: the VAU carries one small FSM per instruction (`sin` and
`cos` share one), the FSMs drive operand-select and operation-select muxes into the **existing**
FPnew opgroups (FMA, COMP, CONV, integer), a per-lane register holds the Horner accumulator, the
reduced argument, the Newton iterate or the quadrant index, and 11 constants per format are hardwired
(704 bits total). Bottoms-up that is **25 kGE per FPU**, 2.4 pJ/Op at 12 nm, and 1.05–3.45× over a
hand-tuned RVV software baseline (largest for `sin`/`cos`, whose software form is range reduction +
two polynomials + quadrant select + sign fix).

Two things the paper does not have. It assumes the FPU already carries CONV, COMP and integer ops —
its 25 kGE is *control* only. And it fixes the function set: there is no table, so a new activation
is a new encoding, and `SiLU`, `GELU`, `sigmoid`, `softmax`'s exponential and RMSNorm's rsqrt are
either compositions of the seven or absent.

### 16.1.2 flex-sfu

A composite-LUT device (`deps/flex-sfu`, `hw/src/rtl/sfu_top.sv`): an **address-decoding unit** is a
binary tree of comparators, `log2(CLUT_DEPTH)` levels deep, each level reading a breakpoint out of a
ranges memory (`adu_node.sv`, `mem_bank`); its output is an index into a bank of **CLUTs**, each
holding `N_COEFF = 2` coefficients per interval, and the result is `y = a·x + b` — one multiply-add.
The defaults are `N_CLUT = 32`, `CLUT_DEPTH = 4`, `N_COEFF = 2`, which partitions the domain into
**128 pieces in two non-uniform levels** (32 sub-ranges chosen by the tree, 4 uniform intervals inside
each), and `N_CLUSTERS = N_CLUT/SFU_SIMD_RATIO = 8` 32-bit clusters, i.e. a 256-bit vector-unit port
carrying 8 FP32, 16 FP16 or 32 INT8 elements per cycle (`sfu_top.sv` parameters; `sfu_pkg.sv`).

Three properties matter for the fusion:

* **It is fully pipelined at one element per cluster per cycle**, with a fixed 4–5-cycle latency, and
  it is *function-agnostic*: the function is data, not control. `SiLU`, `GELU`, `Mish`, `hardswish`
  and the derivatives of all of them are in `algo_eval/configs/`.
* **The function is loaded through the same port as the data.** `instr_type_t.op_type` is
  `STORE_CLUT_COEFF` / `STORE_ADU_RANGES` / `COMPUTE` (`sfu_pkg.sv`), and the coefficients and
  breakpoints arrive on `data_i` a cycle at a time while `busy_o` blocks
  (`control_unit.sv`). That is the interface the paper objects to — *"memory instructions to load
  pre-computed breakpoints and CSR-based instructions to trigger the desired operation, requiring
  instruction setup and overhead proportional to the number of supported partitions"* — and the
  objection is correct about the interface and wrong about the cost, if the table is loaded once per
  model rather than once per call.
* **The breakpoints are 8-bit keys.** `MIN_DATAWIDTH = 8` is the ranges-memory width and for FP32 the
  comparator uses the high byte (`comparator.sv`, `data_int = {sign, data_i[30:24], …}`). The
  partition is therefore quantised to 256 classes per level. Fine against a 3–4-bit target, marginal
  at INT8, and not a path to FP32 accuracy — which is the same statement the paper's own criterion
  makes from the other side.

Of cost, the repository states nothing: `hw/src` has no synthesis flow and no area, power, latency or
throughput table. The numbers this project uses for it (`sfu_kge_per_lane = 35`,
`generator/engine/blocks.py`) are **assumed**, ours, and unmeasured.

### 16.1.3 Why they are not competitors

The paper contributes an **interface plus an error criterion**; flex-sfu contributes an
**approximation device plus a table format**. Every property the paper claims — self-contained,
CSR-free, mask-respecting, typed by `vtype`, transferable across functions — is an interface
property that a LUT device can satisfy if it is told to. Every property flex-sfu has — one
multiply-add per element regardless of function, arbitrary user-trained functions, 3–4 bits of
accuracy — is a device property that the paper's microcode does not have. Fusing them means keeping
flex-sfu's device and replacing its interface, and the mechanism that makes that possible is §16.2.1.

---

## 16.2 The fusion

### 16.2.1 Specify the error budget, not the algorithm

`README.md` says every custom opcode is CSR-gated with a software fallback. For `vsfu` the better rule
is a **bound**, because that is what lets a chip ship either implementation and a compiler target
both:

> For `vsfu.<f>` at element format `F`, over the documented domain `D(f, F)`:
> `|f̃(x) − f(x)| ≤ 2^−P · |f(x)| + 2^−A` for every `x ∈ D`, with `P` and `A` published per
> `(f, F)` and `P` chosen from the storage format the caller names.

Three consequences follow, and they are the whole design:

1. **Two implementations are conformant.** The microcode sequence (§16.2.3, path A) and the LUT
   engine (path B) both meet a 3–4-bit bound; neither is "the" implementation, so a small die can
   carry A and a Prefill die can carry both.
2. **The differential test checks a bound, not a bit pattern.** Bit-exactness is unavailable anyway:
   mpmath is the reference, and two conformant implementations disagree in the last bits by
   construction.
3. **The software fallback is the third implementation**, and it is the one that exists on day one.

This is also the answer to "what should the compiler emit": not a specific algorithm, but the
instruction plus the format, with the domain the model guarantees.

### 16.2.2 The instruction

`vsfu` already exists in the map and nowhere else: `C0_VSFU = 3'd4`, custom-0 (`0x0B`), `funct3 = 100`
(`rtl/sxrv/sxrv_pkg.sv:420`, decoded at `:813`), dispatched to `FU_SFU = 3'd2` (`:313`), and behind
that port sits `sxrv_fu_null`, which accepts the operation and completes it with `done.fault = 1`
(`rtl/sxrv/sxrv_fu_null.sv`). No document defines its sub-opcodes. This section does.

**Encoding.** `0x0B`, `funct3 = 100`, `funct6` = sub-operation (64 slots, all unused today because the
custom-0 decode cases on `funct3` alone and never reads `funct6`), `vm` as in RVV, `vs2` = source,
`vd` = destination, `rs1` = scalar operand for the ops that need one.

| `funct6` | mnemonic | note |
| --- | --- | --- |
| `000000` | `vsfu.exp` | paper's `vfexp` |
| `000001` | `vsfu.exp2` | the `exp2` the MXU epilogue actually wants |
| `000010` | `vsfu.log2` | ditto, for softmax's denominator |
| `000011` | `vsfu.rcp` | **not** `vrec` — `vrec` is Aurora's recurrence (`OP_VREC`) |
| `000100` | `vsfu.rsqrt` | RMSNorm |
| `000101` | `vsfu.sin` | paper's `vfsin` |
| `000110` | `vsfu.cos` | paper's `vfcos` |
| `000111` | `vsfu.tanh` | paper's `vftanh` |
| `001000` | `vsfu.cosh` | paper's `vfcosh` |
| `001001` | `vsfu.sigmoid` | composition, one FSM, kept for the table path's benefit |
| `001010` | `vsfu.silu` | `x·sigmoid(x)` |
| `001011` | `vsfu.gelu` | tanh approximation, or the erf form if `erf` lands |
| `001100` | `vsfu.tbl.sel` | `rs1[3:0]` selects the resident table; LUT path only |
| `001101` | `vsfu.tbl.load` | starts a table transfer from a descriptor; see below |
| `001110`–`111111` | — | illegal encoding, `tval = instr` |

**Two front doors, optionally.** The paper's seven sit in the standard `VFUNARY1` space with `vs1`
as the selector. Accepting those rows as decode aliases costs seven rows in `sxrv_pkg`'s decode and
buys binaries built for Spatz, plus a Spike-side check for the alias (Spike cannot see a custom
major opcode at all). Recommendation: **one home — custom-0** — and the alias only when a compiler
backend that emits the paper's encoding actually lands. Two encodings for one operation is a cost
paid by every future reader of the map, and the project has no toolchain that needs it yet.

**Masking is a prerequisite, not a detail.** `sxrv_lane_decode` rejects `vm = 0`; the comment at
`rtl/sxrv/sxrv_pkg.sv:967` says so explicitly (*"no masked form is implemented"*). The paper's
instructions are per-element maskable, and so must `vsfu` be, or the bound holds only for whole
vectors and the compiler has to materialise a select around the tail. The mask unit already produces
a per-granule predicate for memory operations; extending it to the arithmetic path is the first task
in §16.4, ahead of any SFU datapath.

**Formats.** The paper needs FP32, BF16 and FP16. Aurora's lane takes `fmt = 0` (binary64) and
`fmt = 2` (two packed binary32) and nothing else (`rtl/sxrv/sxrv_lane.sv:573`), and `vtype` with
SEW 8 or 16 sets `vill` (`sxrv_pkg.sv:976`–`984`). So SEW 32 is the first target — two elements per
granule through the batch-32 path, where the bit-level algorithms need an integer add (present:
`LOP_ADD`) and a shift (absent). SEW 16 is a later step and §16.2.5 argues it is the most valuable
one.

**Illegal-encoding rules.** `funct6` outside the table: illegal at decode, not a unit fault.
`vtype` with SEW 64: legal, one element per granule, but only for the ops whose bound is published at
binary64 — today none, so `vsfu` at SEW 64 is illegal with `tval`. This keeps the "fault with a
`tval`" habit `sxrv_fu_null` established and makes the map self-describing.

### 16.2.3 Two implementations behind the instruction

**Path A — a sequenced VFU.** The paper's method, restructured for a *lane array* instead of one
FPU: a single micro-sequencer in `sxrv_vfu` drives **all eight lanes** in lockstep with the same
micro-op, because the lanes are already SIMD and block-interleaved (`sxrv_vfu.sv`: *"lane L owns
elements `[L·ELEMS, (L+1)·ELEMS)`"*). Each micro-op is an ordinary lane operation —
`LOP_FFMA`, `LOP_FADD`, `LOP_FMUL`, `LOP_ADD`, `LOP_AND/OR/XOR` today, plus four the lane lacks:
float→int with round/trunc, int→float, integer shift, and FP compare/select. Intermediates live in a
four-register per-lane file (Horner accumulator, reduced argument, Newton iterate, quadrant index)
and never touch the VRF. This is strictly better than eight copies of the paper's per-lane FSM: one
FSM, one constant ROM, eight datapaths.

**Path B — the LUT engine.** flex-sfu's device behind the same instruction: per-lane ADU tree + CLUT
+ multiply-add, `N_CLUT = 32` → eight FP32 clusters (32 INT8/FP8), one element per cluster per
cycle, function selected by the resident table and switched by `vsfu.tbl.sel`. State per resident
function: `32 × 8 × 2 × 4 B = 2 KiB` of coefficients plus `32 × 7 × 4 B ≈ 0.9 KiB` of breakpoints
(**derived** from the flex-sfu parameters, not quoted from it). Loaded per model, not per call —
`vsfu.tbl.load` takes a descriptor and lets the 2D tile DMA do the transfer, which is the one place
the fusion genuinely improves on both parents: neither the paper's CSR-free form nor flex-sfu's
memory-instruction form has to be the load path when the instruction map already defines a 2D DMA with
8 completion tags (`OP_DMA2D`, `OP_DMA_WAIT`, `sxrv_pkg.sv`) — and when that DMA itself lands, the
table transfer is the same descriptor mechanism as a weight tile.

### 16.2.4 What Aurora pays, against the paper's 25 kGE

The paper's 25 kGE per FPU is control **because Spatz's FPnew already has CONV, COMP and integer
opgroups**. Aurora's wrapper does not: `sxrv_fp_fma.sv` states it is *"restricted to scalar FP64 +
FP32 fused multiply-add (add / sub / mul / fma). Division, square root, non-compute and conversion"*
are excluded (`:5`–`6`), and `op_i` is two bits (`:71`). The honest port is therefore:

| item | path A (sequenced VFU) | path B (LUT engine) | label |
| --- | --- | --- | --- |
| micro-sequencer + decode (shared by 8 lanes) | 25 | — | published (paper) |
| constant ROM, 11 × 3 formats | ~0.3 | — | derived (704 bits × 6 GE/bit) |
| per-lane intermediate file, 4 × 64 b | 8 × 1.2 = 9.2 | — | derived |
| new lane ops: f↔i, shift, compare/select, batch-32 | 8 × 5–8 = 40–64 | — | **assumed** |
| ADU + CLUT + FMA, 8 clusters | — | 8 × 35 = 280 | assumed (report 04's per-lane figure) |
| tree reduction / online softmax | — | 40 | assumed (report 04) |
| coefficient + breakpoint store, 4 functions | — | ~12 KiB SRAM | derived |
| **total per core** | **75–100 kGE** | **320 kGE** | |

So: a literal port of the paper to eight lanes costs **200 kGE** (8 × 25), the restructured one costs
**75–100**, report 04's four-lane LUT SFU costs **180**, and a full eight-lane LUT SFU costs **320**.
The paper's headline number is not the number Aurora pays, in either direction, and the reason is that
the port is not a copy: it moves the control from per-lane to per-VFU and it has to add the
conversion datapath that Spatz already had.

**Throughput.** Path A yields `8/k` elements per cycle per core for a `k`-micro-op primitive (1.3 at
`k = 6`); path B yields `8` (32 packed at INT8). Path B is `k×` faster for `k×` the area. That is the
entire trade, and it is a factor of three to six.

### 16.2.5 The format gap is the biggest single lever

Four BF16 elements fit a 64-bit granule, so a `4 × bf16` format would quadruple per-lane throughput
relative to binary64 and double it relative to `2 × binary32` — for the SFU *and* for every ordinary
arithmetic operation — and it is exactly the format the paper's criterion is written for. It is also
already in the dependency: `cvfpu`'s FPnew carries `FP16`, `FP8` (E5M2) and `FP16ALT` = bfloat16
(`deps/cva6/core/cvfpu/src/fpnew_pkg.sv:25`–`27`, `:43`–`45`). What is missing is (a) the wrapper's
feature configuration and format mux, and (b) an element walk that carries four elements per granule
— the lane has `epg2` (two elements at SEW 32) and no `epg4`. Cost of (a) is **assumed** at 10–20% of
the FMA, and it must be measured with `make ppa-cores` before it enters the generator.

Ordering recommendation: `vsfu` at SEW 32 on `binary32` first; `epg4` + bf16 second; FP8 storage
formats only when the MXU's FP8 rail lands.

### 16.2.6 What the op-serial lane does to the speedup

§15.96 measured a strip as `T = 97 + 72K`: a 64-granule floor plus **8 cycles of fill/drain per
operation**, with no overlap between consecutive operations (that run had four lanes, VL = 256, and
therefore 64 elements — 64 granules at SEW 64 — per lane per operation). At eight lanes and VL = 256,
one SEW-32 operation is 16 granules per lane, so it costs `16 + 8 = 24` cycles instead of 16 — a
**50%** fixed cost.

That number is the whole story, and it cuts against the paper's headline. Path A runs `k` passes over
the vector, so at VL 256/SEW 32 it costs `k × 24` cycles — **exactly what `k` well-scheduled software
instructions cost**, because the lane's fill/drain is per pass either way. What the sequenced unit
saves is not cycles but: four `VIQ` entries per primitive, the rename/scoreboard traffic and the
completion slots, the VRF allocation for intermediates, and the spills that a chain with more than
about four live values would force. At VL 256 with 32 architectural registers those spills mostly do
not happen; on Spatz, where the paper measures, LMUL = 4 caps the software form and they do. The
honest expectation for Aurora is therefore **1.0–1.3× for `exp`/`rsqrt`/`rcp`**, and up to about 2×
for `sin`/`cos`, whose software form needs range reduction, two polynomials, a quadrant select and a
sign fix, and does exhaust registers. Path A's case is **area and ISA**, not throughput.

Two consequences worth recording:

* **The mechanism that would deliver the paper's speedup is pipelining, not the instruction.** If the
  lane started micro-op `k+1` on granule `i` while micro-op `k` is still in its pipe — §15.96's
  op-level pipelining lever, applied *inside* a unit — then `k` would cost one fill, not `k`, and the
  sequenced SFU would approach 8 elements per cycle per core for any primitive. The SFU is the
  longest dependent chain the machine has, so it is where that lever is worth most: 10.5% on
  independent adds, up to `k×` here.
* **Path B does not need it.** Its `k` is one by construction, so 320 kGE buys the throughput that
  path A would need a pipeline change to reach — and buys it for functions path A cannot express at
  all, since the table is trained, not encoded.

### 16.2.7 Verification contract

* **Golden vectors** from `mpmath` (or Python's `decimal` at high precision) per `(function, format,
  domain endpoint, domain interior)`, compared against the published bound, not against bits.
* **Path B against its own trainer**: `deps/flex-sfu/algo_eval/pwl.py` already fits non-uniform PWL
  and reports MSE/MAE per breakpoint count; a quantised-key model of its ADU (8-bit boundaries) can
  be evaluated *offline, with no RTL*, to answer open question 4 below.
* **Spike cannot help** with a custom major opcode. It can with the `VFUNARY1` alias, which is the
  second argument for the alias and the only argument that survives the cost.
* **Count the checks, in the style of every other bench here** — twelve primitives × the supported
  formats × domain endpoints, plus the illegal-encoding rows, and a `make sim-...` target that runs it.
* **Do not claim task-level accuracy.** The paper earns its <1% on RoBERTa/DeiT-Tiny/Qwen2-0.5B by
  patching models; this repository has no model harness and should state the primitive-level bound
  only.

---

## 16.3 The matrix extension: coralnpu's Zvt or vortex's TCU

### 16.3.1 The two designs side by side

| | **Zvt** (`deps/coralnpu`, `hdl/verilog/rvv/design/Zvt/`, 5 312 lines) | **TCU** (`deps/vortex`, `hw/rtl/tcu/`, 5 568 lines) |
| --- | --- | --- |
| shape | `TE × TE × KMAX`, `TE = VLEN/8` (= 16; only `VLEN_128` is built) | derived at compile time from `NUM_THREADS`: `TC_M×TC_N×TC_K`; WMMA tile = `NT × 8` |
| `K` | `32/SEW`, i.e. 4 (INT8), 2 (INT16/BF16), 1 (FP32) | `TC_K` words, `2·TC_K` under `FEDP2K`; elements = `32/bits` per word |
| formats | INT8, INT16, BF16, FP32 | 14: fp32/tf32/fp16/bf16/fp8/bf8, MXFP8/MXBF8/MXFP4/**NVFP4**/**LNSF4**, i32/i8/u8/i4/u4 |
| accumulator | 4 KB of per-byte `edff`, 16 tiles × 256 B, 4 usable | **the FP register file**: `NRC` = 8/16/32 `f` registers per warp |
| operand source | VRF, read by the RVV dispatcher, 4 uops per instruction | A from registers or an A buffer, B from registers or the shared B buffer |
| accumulator ports | 256 B/cycle read **and** write, flat mux | register-file read/writeback |
| ISA | 19 instructions; `OP-VE 0x77` for matmul; **tile descriptor (TSS) in `rs1`**; `mtype` CSR 0xc23 | 3 instructions, `custom-0` `funct7 = 2`; **`f0..f31` fixed fragment map**; tile geometry is a build constant |
| control | `mstatus.MS` WARL gate, per-block retire FIFO, tile-write sets dirty | synchronous macro-op, `fu_lock` over a warpgroup, micro-op expansion, no fence |
| MAC/cycle | 256 INT8 / 128 INT16-BF16 / 64 FP32 per unit | 128 fp16 / 256 fp8 / 512 fp4 per block (gated config), up to 4 096 fp4 (NT=64) |
| stated cost | **none** (no area, power, fmax or utilisation; the benchmark asserts cycles > 0) | 75 147 µm², 730 k cells, 384 mW, fmax 1 122 MHz at ASAP7/1 GHz; 768 DSP, 0 BRAM on Xilinx |
| weaknesses | dead `zvt_acc.sv` that cannot elaborate; no auto area flow includes ZVT at all; docs contradict the decoder on tile count | no swizzle, no double buffering, no fp32 *input*, no fp64, one shared LMEM port for `Q+1` masters |

### 16.3.2 The two structural facts that decide it

**Fact 1 — Zvt's shape is a function of `VLEN`.** `TE = VLEN/8` (`hdl/verilog/rvv/inc/rvv_backend_define.svh:208`),
`NUM_PE = TE²·COMPRATIO`, `NUM_SUBTILE = TE²/16`, `ZVT_LMUL = 32·TE/VLEN` — and only `VLEN_128` is ever
defined (`flags.bzl:46`). At Aurora's `VLEN = 16384` that same expression gives a **2048-element tile
edge**. Zvt is an extension for machines whose whole matrix row fits in a register; the RVV 1.0
constraint this project took on in Chapter 1 is that *nothing* may be a function of `VLEN`
(`README.md`: "VLEN-agnostic"). The TCU's shape is equally non-transferable in the other direction:
it is a compile-time constant derived from `NUM_THREADS`, so a kernel must be rebuilt for a machine
whose tile size changes. Aurora's `OP_VMMACC` already carries `k` **in the encoding**
(`inst[19:15]`, per the field-level map in [`15`](15-correctness-audit-and-m0.md) §"Field-level map,
as built") — that is the only one of the three answers that is both VLEN-agnostic and needs no
recompilation.

**Fact 2 — neither accumulator is 04's accumulator.** Zvt is 32 768 enable-flops with a flat
combinational read mux (`zvt_mt_reg.sv`), 256 B/cycle each way, no banking, no swizzle: at eight
32×32 tiles that would be 16 KB and 131 072 flops. The TCU's accumulator *is* the register file, and
`NRC = 32` means 32 f-registers — the entire scalar FP file — live across the K loop. Aurora's
decision in [§9 of report 04](04-memory-matrix-and-prefill.md) (eight 4 KB tiles, 32 banks of 1 KB
1R1W SRAM XOR-interleaved by `bank_id(r,c) = (r ⊕ c) mod 32`, plus a 4 KB DFF shadow, `.h` and `.v`
both single-cycle) is not negotiable, and the arithmetic that makes it necessary is worth restating at
`VLEN = 16384`: one 32×32 FP32 tile is 4 KB = **exactly two architectural vector registers**, so
eight of them are 16 of 32 registers — *half the VRF*, even in the configuration where a tile is
cheapest. The TCU's model is worse than that: 100% of the scalar FP file.

### 16.3.3 What to take, file by file

**Take — vortex.**
1. `hw/rtl/tcu/tfr/` (16 files, 3 790 lines). A precision-sliced fused fixed-point dot product:
   products exact, every term truncated into a window of 2 integer + `ALIGN_BITS` fraction bits below
   the largest exponent, summed exactly in `ACC_SIG_W = ALIGN_BITS + 2 + ⌈log2(2N+1)⌉ + 1` bits, one
   rounding per dot product, **4–6 cycles** where an IEEE tree costs 16/35/53. This is 04's "absorb
   the element doubling into the MAC reduction tree's inner depth" with the numerics already solved,
   and it has no SIMT dependency beyond a `vld_mask` port.
2. `VX_tcu_pkg.sv:242`–`350`. The 5-bit format id with width/exponent/significand *derived*, and the
   MX block-size/stride helpers — more formats than 04 lists, including UE4M3 at 16 elements and an
   LNS8 log-domain scale.
3. `VX_tcu_meta.sv` + `VX_tcu_mx_scale.sv`. Metadata in one warp-indexed SRAM read combinationally in
   the issue cycle, tracked by two scoreboard bits instead of a fence. This is the physical form of
   04's "128-byte E8M0 scale register file beside the MXU".
4. The **landing-queue pattern** (`VX_tcu_core.sv:222`–`300`, `:748`–`800`): a credit counter reserves
   a landing slot at admission, a header FIFO rides beside the array, completions park or bypass. It
   exists because a stall reaching every pipeline register would not close timing, and its critical
   path is a multiplier rather than a control net. A 32×32 array has exactly that problem.
5. `sw/common/fedp.h` + `hw/unittest/tcu_fedp/` — a bit-exact software model and a stage-tracing
   differential bench. As *verification*, not RTL.

**Take — coralnpu.**
1. **The tile descriptor and the retire contract** (`zvt_ctrl.sv`, `rvv_backend.svh:637`–`808`,
   `zvt.sv:268`–`300`): one row or one column per instruction, tile + pattern + index packed into a
   scalar word in `rs1`. That is the worked precedent for `vld.acc.h/.v`, `vst.acc` and
   `vrgather.acc`, and the per-block retire FIFO is the worked precedent for "a tile write is a
   retirement-visible event" (`mstatus.MS` going dirty). Aurora has no equivalent anywhere.
2. `zvt_pe_mulbulk_int_lane.sv` (243 lines): an int8 dot-4 / int16 dot-2 with explicit compressor
   trees, as the integer-only PE slice when TFR is too much for a small die.
3. `tests/isg/gen/zvt_constraints.py` (1 328 lines): a complete instruction-level *state model* —
   epoch legality, tile punning offsets, definedness shadow. The pattern transfers to any shape and is
   the most reusable artifact in the dependency.
4. Its honest negative result: the repository documents, with a dedicated test
   (`vme_scalar_tile_stall_test.S`), that packing a tile index into `rd` makes the scalar scoreboard
   stall on a register that is not a register. Aurora's `vmmacc` carries `k` in a field
   (`inst[19:15]`) rather than in `rd`, and the same rule must hold when a tile operand is defined:
   a tile index is not a GPR number.

**Take — neither.** The operand feed (Zvt reads four VRF groups through the dispatcher; the TCU
arbitrates `Q+1` masters onto one bank-parallel LMEM port, A-first), the accumulator, the
`f0..f31` fragment map, the warpgroup lockstep, the 256 KB shared-memory descriptor, and Zvt's
single-slot LSU tile path at ~11.6 B/cycle. 04's answer to each of these is a *different* design —
2×2 macroblock broadcast latch, SPM→MXU B-port bypass, 8 tags of 2D DMA — and none of it can be
copied from either.

### 16.3.4 Recommendation

Keep [04 §9](04-memory-matrix-and-prefill.md)'s `vmmacc.k32` + eight swizzled tiles + `k` in the
encoding, and populate it as follows:

* **array numerics**: TFR's fixed-point slice with one rounding per dot, `ALIGN_BITS` per format,
  MX/NVFP4/LNSF4 scale injection — the k-ladder 1 → 2 → 4 → 8 that 04 already specifies is TFR's own
  ladder, so the fit is exact rather than approximate;
* **integer-only variant** (if a small die needs one): the Zvt int8 dot-4 PE slice;
* **control and architectural visibility**: Zvt's TSS descriptor + per-block retire, adapted from a
  16×16/`VLEN`-derived shape to `vmmacc`'s encoded one;
* **timing discipline**: the TCU's landing queue.

That is a defensible answer to "which is better": **the TCU is better where arithmetic is hard
(numerics, format breadth, the reduction tree, the landing queue), Zvt is better where an RVV machine
is hard (a tile descriptor an RVV decoder can carry, retirement, an epoch).** Neither is an MXU;
both are a PE plus a control shell, and the shell of each is shaped by a machine Aurora is not.

### 16.3.5 The part neither design has

The hard part of 04's MXU is not the multiply. It is (a) single-cycle `.h` **and** `.v` access to
eight tiles at 32 banks — the XOR swizzle, which the TCU explicitly does not do ("no bank-conflict
swizzling of shared memory") and Zvt does not do (no banks at all); (b) the arbitration between the
B-port bypass, the 2×2 macroblock latch and the VFU's concurrent reads against the same 256 B/cycle
VRF budget; and (c) the epilogue overlap — 32-element-window dynamic quantisation inside `vst.acc`,
which is precisely the "non-GEMM operator" the SFU chapter is about. Both dependencies avoid all
three by being small. Whichever way §16.3.4 is read, **the design work is still ours**, and the two
dependencies shorten it by a PE and a numerics library, not by an MXU.

---

## 16.4 What changes in this repository, when it changes

Nothing above is implemented. The list is what a Phase-2 change would touch, in the order the
dependency graph forces:

1. **`vm = 0` for arithmetic** (`rtl/sxrv/sxrv_lane.sv`, `sxrv_pkg.sv:967`). Prerequisite for any
   claim about `vsfu` semantics. The mask unit already computes the per-granule predicate.
2. **`vsfu` sub-decode** (`sxrv_pkg.sv`: `C0_VSFU` gains a `funct6` case; the illegal rows above),
   and `sxrv_fu_null` stays behind `FU_SFU` unchanged until a datapath exists — the fault-with-`tval`
   contract is already right.
3. **The four lane ops** (float↔int, shift, compare/select) through `lane_op_e` and
   `sxrv_fp_fma.sv`'s format mux, with `fpnew`'s CONV feature enabled. Measure before believing:
   `make ppa-cores` for the area, `make sim-fpu` for the semantics.
4. **The micro-sequencer in `sxrv_vfu`** (path A), with the per-lane intermediate file and one shared
   constant ROM.
5. **`epg4` + `FP16ALT`** (path A's format step, §16.2.5) — the single largest throughput item on the
   list, and it is not SFU-specific.
6. **Path B** only if a measured kernel is SFU-bound: ADU + CLUT per lane, table load through
   `OP_DMA2D`, `vsfu.tbl.sel`.
7. **Generator** (`generator/engine/blocks.py`, `PrefillAccelConfig`): split `sfu_kge_per_lane = 35`
   into `sfu_seq_kge = 25` (per core), `sfu_lane_ops_kge = 5–8` (per lane), `sfu_lut_kge_per_lane =
   35`, `sfu_coeff_kbit = 25`, and add the mode switch, so that reports 04's 0.48 mm² SFU line can be
   regenerated for whichever mode is chosen. `mxu_*` is unchanged.
8. **`reports/15`'s instruction map** gains the `vsfu` sub-op table (this chapter is its source).
9. **`deps/README.md`** gains two named verification references: `hw/unittest/tcu_fedp` (the
   bit-exact differential pattern) and `tests/isg/gen/zvt_constraints.py` (the instruction-level state
   model pattern). Both are read-only and neither enters a build.

## 16.5 Open questions, and what would falsify this

1. **Is anything SFU-bound today?** No. All three of `FU_SFU`, `FU_MXU`, `FU_DMA` are null units that
   fault. The cheapest decisive experiment is *not* RTL: write `exp` and `silu` in RVV against the
   existing SoC path, measure them with the §15.96 method, and compare against §16.2.6's prediction of
   1.0–1.3× — which is to say, test whether a *sequenced unit* would buy anything at all. If the
   software form needs no spills and no more than four live values, path A's case reduces to area and
   instruction count, and the 75 kGE should be spent only after the epilogue's real mix is known.
2. **Does `FP16ALT` close timing in the lane at 1.41 GHz?** Unmeasured; `make ppa-cores` answers it,
   and until it does, §16.2.5's 10–20% is an assumption.
3. **Are 8-bit ADU keys enough at FP8/INT4?** Answerable offline by quantising flex-sfu's own
   `algo_eval` fit to 256 boundary classes per level. If yes, path B is viable for exactly the storage
   formats Aurora targets; if no, path B is viable only for FP16/BF16 and loses its reason.
4. **Should the first `vsfu` target be FP32 at all?** The paper's own criterion says MXFP4 (2–3 bits)
   and FP8 E4M3 (4 bits) are where approximations are free and where the epilogue actually runs.
   Chapter 04's Prefill increment is an FP8/MXFP4 MXU whose epilogue is softmax, RMSNorm and
   quantisation. That argues for `vsfu` at SEW 16 **before** SEW 32 — which inverts §16.2.5's order
   and is a better plan if the MXU lands before the format work does.
5. **Alias or not** (§16.2.2): decide when a compiler backend that emits the paper's `VFUNARY1` rows
   exists. The cost of being wrong is seven decode rows.

## 16.6 What landed, and what it does not claim

The matrix side of §16.3.3 and §16.3.4 is implemented as seven RTL files and six benches, and
`vmmacc.k32` now reaches arithmetic instead of a fault. The SFU side of §16.2 landed after the
matrix work; §16.23 records its RTL, the path A/path B options, the reduction helper and the
remaining scope (illegal forms, table operations, reduction VRF/decode wiring).

| file | lines | what it is |
| --- | --- | --- |
| `rtl/sxrv/sxrv_mx_pkg.sv` | 265 | the five input formats, the alignment window's arithmetic, and the result encoder |
| `rtl/sxrv/sxrv_mx_pe.sv` | 209 | one FEDP: `C + Σ a·b` over a word, `KW` words deep, **one rounding** |
| `rtl/sxrv/sxrv_mx_acc.sv` | 115 | one accumulator tile: `bank = r ^ c`, `index = r`, any row or column in one cycle |
| `rtl/sxrv/sxrv_mx_acc_pool.sv` | 79 | the eight-tile accumulator pool behind one coordinate port |
| `rtl/sxrv/sxrv_mx_operand.sv` | 272 | the ping-pong operand panel store: epoch, commit, release and kill |
| `rtl/sxrv/sxrv_mx_tilemap.sv` | 547 | eight accumulators, two slots, one pending version: allocation, publication, rollback, eviction, bridge pin/flush |
| `rtl/sxrv/sxrv_mx_block.sv` | 752 | the block: PE array, active shadow, load / k-step / gate / store / copy sequencer, tails, counters, bridge row write |
| `rtl/sxrv/sxrv_mx_bridge.sv` | 588 | VMRB half-tile gearbox: fill/drain windows, accepted-mask backpressure, COW row updates, zero, flush, kill, performance counters |
| `rtl/sxrv/sxrv_mx_feed.sv` | 733 | DMA destination adapter and panel-state frontend: row assembly, packed-INT8 expansion, FREE/FILLING/READY/ACTIVE/RELEASE, per-buffer identity metadata, cancel, abort and ping-pong |
| `rtl/sxrv/sxrv_mx_group.sv` | 305 | matrix-stream group table: 3-bit group tags, generations, producer/consumer sequence, identity/K/READY pair checks, precise consumer faults, wait completion and cleanup level (§16.21.4) |
| `rtl/sxrv/sxrv_mx_stream.sv` | 414 | matrix-stream producer: 32-byte stream descriptor parse/validate, auxiliary DMA descriptor fetch/execute, alternating A/B packed panel fills, provenance metadata and producer fault record (§16.21.4) |
| `rtl/sxrv/sxrv_mxu.sv` | 1306 | the function unit: `vmmacc.k32` and VMRB operations, the block behind it, residency, eviction, separate A/B panel stores, strict panel semantics, explicit panel select, claim/release/cancel, bridge observation |
| `verif/tb_sxrv_mx_pe.sv` | 480 | exact integer reference, 161 checks |
| `verif/tb_sxrv_mx_acc.sv` | 187 | row and column mapping, bank distinctness, 50 checks |
| `verif/tb_sxrv_mx_block.sv` | 964 | the pass, the accumulation, the tails, backpressure, residency, preserve copy, counters, 699 checks |
| `verif/tb_sxrv_mx_operand.sv` | 602 | panel visibility, epochs, ping-pong, paired adjacent-step writes, release and kill, 39+ checks |
| `verif/tb_sxrv_mx_tilemap.sv` | 987 | shadow lifetime, cold-store preservation, protocol precedence, 1024-operation stress, bridge pin/flush, 10 757 checks |
| `verif/tb_sxrv_mxu.sv` | the FU contract, decode faults, kill, residency, eviction, store-retire windows, random differential, throughput, VMRB control and counters, fixed layout legality, 7 988 checks |
| `verif/tb_sxrv_vmrb.sv` | decode and the 32 x 32 bridge gearbox, native and 8 x 8 transpose layouts, COW half preservation, zero, flush, per-lane backpressure, kill, performance counters, 142 checks |
| `verif/tb_sxrv_mx_feed.sv` | 693 | the streaming frontend: row assembly, strict panel states, claim/active refusal, cancel, error abort, ping-pong, packed expansion, paired-step emission, 43 checks |

`make sim-mx` runs all eight: **19 821 checks, 0 errors**. `make lint` adds the modules and a
4 × 4 elaboration of the block and of the unit; `make mx-elab` elaborates the 32 × 32 tile that
§16.3.4 sizes, block and unit both — 1 024 FEDPs, 493 MB of generated C++, 70 s — plus the
streaming frontend at N = 32 / 64-byte beats — and is deliberately **outside** `make check` for the
same reason `sim-fpu` is. The separate `verif/tb_sxrv_core32.sv` closes the full 32 × 32
core-level T28–T46 runs under `make sim-core32` — **152 checks, 0 errors**: eight lanes, ELEMS = 32,
VLEN = 16 384, `MX_N = 32`, the real 1 024-FEDP block, and the complete programs for expanded
DMA → GEMM → epilogue (T28), packed INT8 differential (T29), sixteen-block A/B double-buffer
ping-pong clean and under random AXI backpressure (T30), packed double-buffer ping-pong (T31),
the packed K = 8 comparison (T32), and the matrix-stream acceptance and error/replay suite
(T33–T46, §16.21.4–§16.21.8). It stays outside `make check` for the same compile-size
reason: its Verilator build is ~394 MB of generated C++ and about 3.3 minutes (~50 s simulation).
`make drivers` sees 47 modules, one driver per signal.

What the benches actually establish, in the terms §16.2.7 asked for:

* the dot product equals a **single rounding of the exact sum** in all four floating-point
  formats, on inputs whose exponent span is provably lossless against the 27-bit window — and
  differs from it by exactly the documented amount when it is not, which is checked by
  cancelling the leading term against `C` and watching the small term lose its second bit at the
  window's floor and vanish below it. Both are bit-exact comparisons, not tolerance checks;
* the tile's **full row and full column are one cycle each and touch N distinct banks**, checked
  through a bank readout port rather than inferred from the data;
* a one-shot pass is **`RM + k + RM` cycles** and accumulates in place, a resident one is `k`,
  and a tail leaves the elements past it exactly as the load found them;
* the **function unit** answers a `disp_req_t` with exactly one completion, echoing `idx` and
  `xid`, raising `cause = 2` with the instruction word in `tval` for the six encodings that are
  not operations (`k = 0`, `k > 8`, `vm = 0`, a reserved `fmt`, a `tile` field past 3, and a
  `reside` pass with no resident tile), treating `vl = 0` as a legal no-op that touches nothing,
  and abandoning a killed pass whole — the tile keeps its value because the block discards its
  shadow instead of storing it, and a kill that lands *during* the store lets the store finish so
  the tile moves old → new atomically rather than half way;
* the **operand handshake** stalls instead of dropping a beat: A and B are separate valid/ready
  pairs with a step tag each, a beat that arrives alone is parked, the k cursor does not move
  until both are present, and a tag that is not the current step is never consumed;
* the **resident accumulator** is measured, not assumed: `N + k` busy cycles for an acquire, `k`
  for a K-block that neither loads nor stores, and the banked tile provably untouched across
  three resident passes until the drain writes it (§16.8.1).

What used to be the headline limitation — a `vmmacc` that had to load and store its own tile, 72
cycles for 8 cycles of arithmetic — is now a schedule choice: `tile` selects load/store, so a GEMM
pays the two tile halves once and runs every K-block in `k` cycles (§16.7.5, §16.8.1). What is
left, stated where it matters rather than discovered later: one pass in flight (no second shadow,
no cross-instruction overlap), one operand word per element per cycle (so the FEDP's `KW` deep
configuration is not used by the block), a tail that is *not computed* rather than
computed-and-masked, no quadrant gating (an M = 1 pass still switches all 1 024 PEs), and the
scale/FP4 gaps §16.8.5 lists. The next increment is the feed (§16.8.8), because the array is now
fed by a placeholder store and the handshake that replaced it is already the one the feed drives.

What is *not* wired, and why it is the next change rather than an omission. `sxrv_backend`
instantiates the unit on the `FU_MXU` port, so the port, the router and the completion channel are
exercised by a unit that computes — but its operand feed is tied to zero, because no owner of the
operands exists in this build. A legal `vmmacc` therefore runs a real pass over an all-zero A and
B, which computes `C += 0` and leaves the tile as it found it; the tile is in turn unreachable,
because `vld.acc`/`vst.acc` decode to `FU_HBLSU` and fault there. The tie-off is four `assign`s
with a comment where the streaming module will be, and §16.7 is the arithmetic for what that
module has to sustain. The other untouched surface is the generator's `mxu_*` knobs, and the first
synthesis run is still the change that turns the array's area from an estimate into a number.

## 16.7 Streaming: what feeds the array, and why it is not the register file

§16.6 ends with a number that decides this section: a `k = 8` FP8 pass at 32 × 32 is 72 cycles
for 32 768 products, 455 products per cycle against a peak of 4 096. The array is idle for 64 of
those 72 cycles. Before asking where 256 B/cycle of operands could come from, it is worth asking
*when* they are needed, because the two answers are very different problems.

### 16.7.1 The duty cycle, and the traffic it implies

One `vmmacc` as specified is three phases, and only the middle one is arithmetic:

| phase | cycles (N = 32) | traffic | width |
| --- | --- | --- | --- |
| load the accumulator tile | `RM` = 32 | 4 KiB in | 128 B/cycle |
| k steps | `k` = 8 | 2 × 8 × 128 B = 2 KiB in | **256 B/cycle** |
| store the accumulator tile | `RM` = 32 | 4 KiB out | 128 B/cycle |

So the tile moves **8 KiB per pass and the operands 2 KiB** — the accumulator traffic is four
times the operand traffic, and 64 of the 72 cycles are tile movement. The streaming problem for
`vmmacc` as it stands is therefore *not* feeding the array: it is that the array's operands and
its result are both being re-fetched on every instruction. The operand port is the smaller half
of the problem and the one with a clean answer (§16.7.4); the tile port is the one that decides
whether the unit is worth its area (§16.7.2).

That asymmetry also says what to build next, and it is not a wider array. Removing the two tile
phases — keeping the accumulator resident in the shadow across a GEMM's k loop — turns 72 cycles
into 8 and 455 products/cycle into **4 096, which is peak**, without touching the datapath: the
change is a dirty bit in the block and two bits in the instruction that say "do not load" and "do
not store" (§16.7.5). The array's shape is not the constraint; its schedule is.

### 16.7.2 The tile cannot live in the register file

The natural place for an accumulator in a vector machine is a vector register, and one of the two
designs §16.3 examined does exactly that: the TCU's accumulator *is* the register file, with `NRC`
= 32 f-registers held across the K loop. Zvt's is the other answer — a dedicated array of 32 768
enable-flops with a flat combinational 256 B/cycle read mux (§16.3.2) — and it is the rate, not the
storage style, that matters here. Aurora's numbers say the register file cannot be either design's
accumulator, and the reason is a port width rather than a register count.

A 32 × 32 FP32 tile is 4 KiB. One architectural vector register here is `VLEN` = 16 384 bits =
**2 KiB**, so the tile is exactly *two* architectural registers' worth of state — the capacity is
there, and `ARCH_VREGS` = 32 registers would hold sixteen of these tiles. What is not there is the
bandwidth: `sxrv_vrf` has `VRF_RD_PORTS` = 4 read ports, each returning **one 128-bit word** per
cycle, so the whole file delivers 512 bits = 64 B/cycle, and all four ports are already spoken
for (`vs1`, `vs2`, the accumulator read of a read-modify-write, and the store drain, which must
never be refused). A tile load of 4 KiB at 64 B/cycle would take 64 cycles, twice the 32 the
block's own row port needs for the same tile. The operand side is worse. One panel beat is
2 048 bits — **four times the entire file's read bandwidth, in one cycle**. The layout helps less
than it looks: in K-major order a panel is contiguous, but it is 1 024 bits, 1/16 of one register
(an entire eight-step panel set is half a register), and a 128-bit port still needs eight cycles to
read it. In the layout RVV naturally produces — elements contiguous along a row — the same panel is
one element from each of 32 rows at stride `K`, which this file's word-granular port can only
gather in sixteen reads, because it addresses 128-bit words and returns one per cycle.

That is not an argument against the VRF; it is the same argument that makes `sxrv_mx_acc` a
banked tile rather than a shadow of a vector register. The numbers, side by side:

| consumer | wants | the VRF provides |
| --- | --- | --- |
| one operand panel beat | 2 048 bits/cycle | 512 bits/cycle (4 ports × 128) |
| one tile row either way | 1 024 bits/cycle | 512 bits/cycle |
| a full register read | 16 384 bits | 128 bits/cycle/port → 16 cycles |

So the matrix unit is **memory-side**, not register-side: its operand port belongs on a
scratchpad bank array and its tile port on a wide DMA, and its client should reach it by
`vld.acc`-style tile moves rather than by pretending the array is a wide ALU. This is the
conclusion §16.3.2 reached from the two designs' structure, now with the local port widths to
back it up.

### 16.7.3 The operand rate is real but small, and it is bursty

During the k steps the array wants A's column for step *s* and B's row for step *s* in the same
cycle: 32 × 32 bits each, 256 B together, every cycle, with no gap and no handshake (the block
cannot stall mid-pass without holding the shadow across it). Three facts make that affordable:

* **it lasts k cycles out of 72 today.** The average over a pass is 28 B/cycle. The panel store
  in `sxrv_mxu` exists precisely to decouple the burst from the supply, and it is 2 KiB — eight
  beats — which is small enough that a deeper one costs nothing but flops.
* **32 banks of 64 bits at the derated 1 408 MHz is 360 GB/s.** 256 B/cycle is one row of
  32 × 64 bits per operand, two rows per cycle, one for A and one for B — the operand scratchpad,
  which is a different memory from the accumulator's 32 × 32-bit bank array (§16.3.2) and the one
  a prefill pipeline of [`04`](04-memory-matrix-and-prefill.md) has to build anyway.
* **the arithmetic intensity is enormous.** 4 096 products per 256 B beat is 16 products per byte,
  32 FLOP/byte; even at a fraction of that this path never goes near DRAM. What it constrains is
  the on-chip network, not memory.

### 16.7.4 The three supply paths, priced

| path | what it costs | verdict |
| --- | --- | --- |
| VRF → array, direct | 2 048 bits/cycle of *new* read port on a file whose four ports are taken; 16 registers addressed per cycle; the layout is a stride-32 gather, not a register read | rejected: 4× the whole file's bandwidth, and it would starve the VFU |
| 2 × 2 micro-tile broadcast from the VFU's operand slot | halves the rate to one 128-bit word per cycle by re-using each fetched word over a 2 × 2 block of accumulators; needs the block's PE array to accept a broadcast operand | rejected for now: it fixes the rate by giving up the shape, and the rate is not the binding constraint (§16.7.1) |
| SPM bank row → array (bypassing the VRF) | one 32 × 64-bit row per operand per cycle; a second client of the scratchpad's read port, arbitrated against the DMA and the prefill engine | **the one to build**: it is the only path whose width matches the array's, and it keeps the VRF for the vector datapath |

The bypass has one consequence that has to be designed in rather than discovered: **the layout of
the operands in memory**. A's panel for step *s* is `A[0..31][s]`, a column of a row-major matrix
— a stride-`K` gather if it is read from row-major storage, and one SPM row if it is read from a
**K-major** copy (`Aᵀ`, i.e. `A` stored as `K × M`). B's panel is `B[s][0..31]`, which *is* a
contiguous row of a row-major `K × N` matrix. So the panel feed wants the classic TN layout: A
transposed once per GEMM by the 2D DMA the instruction map already has (`dma.2d` decodes with
strides), B as it lies. That is the same trade every tensor core makes — `ldmatrix.trans` exists
for exactly this reason — and here it costs one transposing DMA pass per GEMM rather than a
per-panel shuffle.

The tile side needs no swizzle at all, which is worth saying because it is usually where these
designs get complicated. `sxrv_mx_acc` places element `(r, c)` in bank `r ^ c`, index `r`, so a
**row** of the tile touches all 32 banks once, and a **column** does too. A DMA that writes a
whole row per beat — 32 consecutive 32-bit elements, 128 B aligned — hits every bank exactly once
in plain row-major order; the XOR is invisible to it. The XOR only starts to matter if two rows
move in one cycle (bank `r ^ c` and `r' ^ c` alias when `r ^ r'` is even), so the constraint on
the DMA is "one tile row per beat", not "apply this permutation".

### 16.7.5 The two increments, and what they became

Both of the increments this section originally proposed are now in the RTL, and one of them is
worth recording exactly as built rather than as sketched, because the encoding changed:

| `inst[11:7]` | mode | what it does | cost at N = 32, k = 8 |
| --- | --- | --- | --- |
| bit 0 = 1 | **load** | the shadow is loaded from the banked tile first | +RM |
| bit 1 = 1 | **store** | the shadow is written back afterwards | +RM |
| bits 4:2 | **`acc_id`** | which of the eight accumulator tiles (§16.17) | - |
| 3 | one-shot | both: what a lone `vmmacc` has to do | 72 cycles |
| 1 | acquire | load, compute, keep — the first K-block of a GEMM | 40 cycles |
| 0 | reside | compute only — a middle K-block | **8 cycles** |
| 2 | drain | compute, then store — the last K-block | 40 cycles |
| `inst[12] = 1` | **zero** | with bit 0 set: acquire a cleared tile, no read | **8 cycles** instead of 40 |

A GEMM of N K-blocks costs `RM + N*k + RM` instead of `N*(RM + k + RM)`; at k = 8 the array is
~90% busy instead of 11%, and the products per cycle go from 455 to the 4 096 the array can
already do. Two bits of an existing immediate, one `valid` bit on the shadow, one `dirty` bit for
the write-back obligation — and the schedule's arithmetic is §16.8.1, measured.

The operand port became a handshake rather than a beat, which is the other half of what this
section asked for: `sxrv_mx_block` now takes A and B as two independent `valid`/`ready` pairs with
a step tag each, so a source may be late, early, or hold a beat for many cycles, and the array
stalls (k cursor frozen, tile held) instead of dropping it. The panel store inside `sxrv_mxu`
answers that handshake with always-valid beats, which is what keeps an unconnected feed from
turning a legal `vmmacc` into a hang; the module that replaces it — `sxrv_mx_feed`, §16.8.4 — drives
the same interface from an operand SRAM.


## 16.8 The streaming memory architecture

Section 16.7 priced the array's operands and concluded that its binding constraint is its own tile
traffic. This section is the other half of that answer — where the operands and the results come
from — and it is also where the review's numbers are recorded, because they are bigger than one
module and they decide several things that are not RTL yet.

### 16.8.1 What residency is worth, measured

`vmmacc`'s `tile` field is now a residency mode, and the two matrix benches measure it rather than
argue about it. At the bench shape (N = 4, k = 3) the pass counter reports exactly `N + k` for an
acquire and `k` for a resident K-block; projected at the die's 32 × 32 with k = 8:

| schedule | cycles per K-block | tile traffic | products/cycle (FP8) |
| --- | --- | --- | --- |
| one-shot (`tile = 3`), k = 8 | 72 | 8 KiB per instruction | 455 |
| acquire + 6 × reside + drain, k = 8 | (40 + 6×8 + 40)/8 = **16** | 8 KiB per GEMM | 2 048 |
| the same over 64 K-blocks (K = 512) | (40 + 62×8 + 40)/64 = 9.0 | 8 KiB per GEMM | 3 641 |
| the asymptote | k = 8 | 8 KiB per GEMM | 4 096 |

The 9× is the asymptote, not the first GEMM: the two tile halves are a fixed `2 × RM` cost, so a
GEMM of N K-blocks lands at `N·k / (2·RM + N·k)` of the peak — 50% at N = 8, 80% at N = 32, 89%
at N = 64. That is the honest statement of the review's 9×, and it also says where the next
multiplier is: not more K-blocks, but the 4 KiB C block living in the shadow across *outer*
product iterations, which is what the 64 × 64 macroblock (§16.8.8) buys. And it cost two bits of
an immediate, one `valid` bit on the shadow and one `dirty` bit. It also makes the array's feed duty cycle 100% instead of 11%, which
is what turns the operand port from a burst into a sustained 256 B/cycle — the number the rest of
this section has to serve.

### 16.8.2 Three bandwidth domains, not one

The review's §4 distinction is the design rule, and it is worth stating as a rule because the
alternative — one number for "memory bandwidth" — is how tensor units end up with a 2 048-bit
global NoC:

| domain | target per tile | access model | who owns it |
| --- | --- | --- | --- |
| DRAM / NoC | 64–128 GB/s | burst DMA, long AXI4 bursts | the 2D DMA |
| SPM / operand SRAM | 200–410 GB/s | banked streaming, one row per cycle | the feed |
| PE operand edge | 409.6 GB/s (2 048 bit/cycle at 1.6 GHz) | A/B broadcast every cycle of the k loop | the array |
| accumulator feedback | PE-local | register feedback, no fabric at all | the shadow |

The middle two rows are the ones this project can get wrong. 2 048 bit/cycle at the *derated*
1 408 MHz of `sxrv_config.svh` is 360 GB/s, not 409.6 — the review's figure is at its 1.6 GHz
target, and the difference is exactly the 12% the clock derating takes. Both numbers are right;
the RTL's budget is the smaller one. And the accumulator row is why §16.7.2's argument matters:
C never crosses the PE edge.

### 16.8.3 Operand buffers, and why the SPM is not one

The review proposes a 2 × (2 × 16) KiB ping-pong pair of operand buffers, 8 banks of 128 bits,
1 024-bit read, 128 B/cycle each, filled by the DMA and read by the array. Two of those are
256 B/cycle, which is exactly the array's demand — and that is the point of them being separate
from the 1 MiB per-tile SPM (§7.1/§7.2 of the review): capacity and port rate are different
resources, and one SRAM asked for both gets neither.

The earlier 16-bank × 256-bit × 800 MHz SPM figure is worth correcting here, because it is
seductive: 16 × 32 B × 800 MHz = 409.6 GB/s, *exactly* the array's operand feed. A SPM built to
that spec and wired straight to the array has nothing left for the DMA's refill, the RVV's loads
or a bank conflict, and the first two are not optional. The review's profile table is the answer:

| profile | SPM | operand buffers |
| --- | --- | --- |
| minimal | 256 KiB, 8–16 banks | 2 × 16 KiB |
| balanced | 1 MiB, 16–32 banks | 2 × 32 KiB |
| tensor-heavy | 1–2 MiB, 32 banks | 2 × 64 KiB |

Capacity buys macro-tile reuse; the buffers buy a deterministic 256 B/cycle. Blocking at FP8 with
a K-panel of 256 words, from the review's table: 32 × 32 needs 20 KiB (8 A + 8 B + 4 C), 64 × 64
48 KiB, 128 × 128 128 KiB, 256 × 256 384 KiB — doubling A and B for double buffering takes the
last one to ~512 KiB, which is why 1 MiB per tile is the interesting size and 256 KiB is the floor.

### 16.8.4 Panel packing, the DMA, and the feed's port

The access model is the review's §8 and it is the one decision in this section that changes an ISA
contract rather than a buffer: **A must be K-major**. `A[:, k]` is a stride-`K` gather in
row-major storage, and this project has measured what that costs (report 15's gather experiment:
narrow transactions, over-fetch, outstanding-credit exhaustion). The 2D DMA already in the
instruction map (`dma.2d`, `OP_DMA2D`) can transpose while it packs, so the operands arrive as

```
A_panel[k_word][m]   32 × 4 B = 128 B   contiguous
B_panel[k_word][n]   32 × 4 B = 128 B   contiguous
```

and each is a naturally aligned 128 B burst — one operand-SRAM row, one AXI beat window. The MXU
then understands no stride, no page boundary and no cache line: it consumes tagged beats. This is
the same trade every tensor core makes (`ldmatrix.trans` exists for it), paid once per GEMM rather
than per panel.

The descriptor the DMA needs is the review's, and it is deliberately small enough to fit the
existing `dma.2d` decode:

```c
struct mx_dma_desc {
    uint64_t src, dst;
    uint32_t rows, cols;
    int32_t  src_stride, dst_stride;
    uint16_t element_format, flags;
    uint32_t completion_tag;
};
```

with transpose, pack, zero_pad, scale_copy and multicast added as `flags` bits later. Address
translation, 4 KiB splitting, PMP/PMA and fault handling are the HBLSU/HOLSU infrastructure, but
the *execution* state machine is not: a DMA needs its own operation context and outstanding
credits, and report 15's `dma.2d` section says the same thing from the other end.

The module that will drive the array's handshake is `sxrv_mx_feed`, and because the block's port
changed this turn (§16.7.5) its shape did too:

```systemverilog
module sxrv_mx_feed #(N = 32, KMAX = 8) (
    // the array's side: one beat per operand per k-step, tagged, independently stalled
    output logic                a_valid_o;
    input  logic                a_ready_i;
    output logic [N-1:0][31:0]  a_data_o;
    output logic [3:0]          a_tag_o;
    output logic                b_valid_o;
    input  logic                b_ready_i;
    output logic [N-1:0][31:0]  b_data_o;
    output logic [3:0]          b_tag_o;
    // the operand SRAM's side: one row per cycle, one operand at a time
    output logic                spm_req_o;
    input  logic                spm_gnt_i;
    output logic                spm_sel_o;      // 0 = A's panel, 1 = B's
    output logic [2:0]          spm_row_o;      // which K-word
    input  logic                spm_valid_i;
    input  logic [N-1:0][31:0]  spm_data_i;
    // the schedule's side
    input  logic                pass_start_i;
    input  logic [3:0]          k_i;
    output logic                pass_ready_o
);
```

Two details are decisions rather than shapes. **A and B have independent FIFOs** (the review's
§2.2, and the reason the block's handshake is two pairs): two memory responses must never be
required to arrive in the same cycle, and the tag is what lets a beat for step *s* wait while the
other operand catches up. **The feed owns the step tag**, because the array's `step_o` is a
request and the tag is the answer.

### 16.8.5 Scale streaming, and what the numerics are not

Real MX splits a block into payload and a shared 8-bit exponent: 32 B of payload plus 1 B of
scale for MXFP8, 16 + 1 for MXFP4 — 3.1% and 6.3% overhead, and neither 33 B nor 17 B is a
sensible physical read granule. The review's answer is a sidecar scale SRAM: one scale covers
eight k-word cycles at FP8 (four at FP4), so it is fetched once and latched per block, and the
extra average bandwidth is 12.8 GB/s (MXFP8) or 25.6 GB/s (MXFP4) per MXU at full rate.

None of that exists yet, and §16.6's format list does not pretend otherwise: the RTL implements
**unscaled element encodings** — 1 × tf32, 2 × bf16, 2 × fp16, 4 × E4M3, 4 × int8 per word — with
no scale port, no E8M0, no FP4 rung (E2M1 needs eight elements per word and a different unpack).
Three numerical statements are now written down in `sxrv_mx_pkg.sv` where a kernel author will
find them, because the previous comments claimed more than the hardware does:

* **subnormals are flushed** on input and output. OCP MX encodes them in both E4M3 (2⁻⁶ · m/8) and
  E2M1 (2⁻¹ · m/2) and relies on them at the bottom of its grid, so this is a visible cliff, not a
  corner case;
* **NaN is not detected**. OCP's E4M3 reserves S.1111.111 for it, and here that pattern decodes as
  a normal number with the maximum exponent — a NaN poisons the accumulator with a finite wrong
  value. Closing it is a `nan` bit in `mx_elem_t`, an OR across the array's terms and a sticky NV
  through `done_t.flags`: a real change to the flag path, listed as open rather than claimed;
* therefore the vocabulary is "E4M3 element, unscaled, FTZ", not "MXFP8-compliant". FTZ and
  saturating output are legitimate microarchitecture choices; calling them OCP MX is not.

### 16.8.6 Prefill and decode are different machines

The review's §10 numbers are the argument: with M = 1 a 32 × 32 array has one productive row,
3.125% utilization, and FP8 GEMV at batch 1 is ~2 FLOP/B, so 96 GB/s of DRAM buys ~192 GFLOPS.
Decode therefore must not be the reason the array grows, and it is not: prefill and GEMM are the
32 × 32 array's workload, batch-1 decode stays on the RVV datapath (or a packed dot-product
mode), and the crossover is arithmetic intensity rather than marketing. The one hardware change
this implies is **quadrant gating** — 8 × 8 or 16 × 16 physical quadrants with independent clock
enable — because the current tail suppresses writes and nothing else, so the unused PEs still
switch. That is a small, local change to `sxrv_mx_block`'s PE generate loop and a real one for
energy on decode-shaped traffic.

Workload → dataflow, from the review: GEMM output-stationary, prefill via macro-tile blocking,
decode weight-streaming, GEMV partitioned/vector, attention QK Q-stationary and PV fused tiled,
MoE descriptor DMA with prefetch.

### 16.8.7 AXI clients, and one thing the array is not

| master | interface | targets |
| --- | --- | --- |
| CVA6 | 64-bit AXI4 | LLC / DRAM |
| HBLSU | 512-bit AXI4 | SPM / DRAM |
| HOLSU | 128/256-bit AXI4 | SPM / DRAM |
| tensor DMA | 512/1024-bit AXI4 | SPM / DRAM / remote |
| MXU A stream | 1 024-bit native | A operand SRAM |
| MXU B stream | 1 024-bit native | B operand SRAM |
| MXU C drain | 1 024-bit native | accumulator / epilogue |

**The MXU is not an AXI master.** Only its DMA is, and that is what keeps the AXI4 crossbar and
FlooNoC of the memory work unchanged: the operand traffic never reaches the global fabric, so the
NoC does not grow to 2 048 bits to serve it. The array's three native ports terminate on SRAM.

### 16.8.8 The order of work this implies

1. **`sxrv_mx_feed`** — the handshake exists and is checked, and so is the engine that fills it
   (§16.9): the feed is one buffer, two FIFOs and a row request per operand, and it is what turns
   the panel store's placeholder into streaming.
2. **Quadrant gating** — small, local, and the only energy answer for decode-shaped traffic.
3. **Scale sidecar** — the format work's precondition: no MX rung means anything without it.
4. **The 64 × 64 macroblock** — four tiles reusing the same A/B panels *sequentially*, with
   residency per C tile; the review's warning is the design rule here, that A/B reuse must never
   be paid for by swapping C between four 4 KiB contexts every k-step.
5. **The FP4 rung** — an 8-element word, a 4-bit unpack with its own subnormals, and the doubled
   product rate; last, because it changes the array's element width rather than its schedule.

## 16.9 The DMA, first cut

§16.8.4 said the operands want a descriptor-driven engine rather than a gather, and this section is
that engine as built: `rtl/sxrv/sxrv_dma.sv`, 788 lines, and `verif/tb_sxrv_dma.sv`, 598 lines and 240
checks. It is not behind `FU_DMA` yet - that wiring is the last subsection - but the address
generator, the two channels, the transpose mode and the completion protocol are real and tested.

### 16.9.1 The descriptor

32 bytes in memory, fetched by the unit itself through its own read channel, little-endian:

| byte | field | note |
| --- | --- | --- |
| 0..7 | `src` | the first row's start |
| 8..15 | `dst` | |
| 16..19 | `src_stride` | bytes added per row |
| 20..23 | `dst_stride` | independent of the source pitch, which is the whole point |
| 24..25 | `rows` | 0 is a fault |
| 26..27 | `cols` | in *elements*, 0 is a fault |
| 28 | `elem_fmt` | 0 = 1 B … 5 = 32 B, so a row is `cols << elem_fmt` bytes |
| 29 | `flags` | bit 0 = transpose (§16.13), other bits must be zero |
| 30 | `tag` | the `dma.wait` tag this transfer completes |
| 31 | reserved | must be zero |

A transfer copies `rows` rows of `cols` elements, from `src + r·src_stride` to `dst + r·dst_stride`,
in `BYTES`-byte beats with byte strobes on the last partial beat. That is the entire address model,
and it covers the three cases this project needs: panel packing (contiguous destination, strided
source), a tile load (the reverse), and `memcpy` (both strides equal to the row length).

The descriptor layout is §16.8.4's, which is the review's, and the split between "descriptor" and
"instruction" is `deps/iDMA`'s: that unit carries `{src, dst, length, options}` in a 64-byte request
and layers an n-dimensional extension of `{reps, src_strides, dst_strides, scale_strides}` on top
for 2D and 3D work. Ours is the 2D case with two strides and no options word, because `reps` beyond
two dimensions and the cache/prot/QoS attributes belong to a bus this unit does not own yet.

### 16.9.2 What the channels are, and why they are asymmetric

The read side is an address handshake plus a **separate data return** (`rd_data_valid_i`), because
every memory this unit will talk to has read latency; the write side is a single
valid/ready-with-strobes, because a write is done when it is accepted. That asymmetry is what an
AXI4 read and write channel reduce to once bursts are someone else's problem, and it is also what
makes the elastic buffer meaningful: the read side may run `FIFO` beats ahead, and the buffer's
occupancy counts **beats still in flight** as well as beats held, or a burst of accepts would
overrun it by exactly the memory's latency.

Two bugs the bench found in that accounting, both of which are the kind that only show up under
overlap and are worth writing down because the code now carries a comment each:

* an accepted read and a returned read in the same cycle must leave the in-flight tally unchanged,
  not decrement it (two assignments in one `always_ff`, the later wins, and the tally drifts up by
  the number of overlapping cycles until the read side believes the buffer is full and the write
  side has nothing left to drain - a deadlock, not a corruption);
* a fault raised in the cycle the last descriptor beat returns must use the tag **from the
  descriptor being assembled**, not the latched one, because the latch is written at the same edge.
  The first version charged the *previous* transfer's tag with the fault, which is a program
  waiting on the wrong bit.

### 16.9.3 The bench, and what it establishes

`make sim-dma` - **240 checks, 0 errors**. What each group is for:

* the descriptor fetch: 32 bytes in `BYTES`-wide beats, assembled low beat first, from an address
  that need not be beat-aligned (a unit that assembled them high-first, or demanded alignment,
  would still copy *a* descriptor);
* three rows with a source pitch of 32 and a destination pitch of 16 - one pitch for both passes a
  `memcpy` and fails this;
* a five-byte row in an eight-byte beat, with the destination pre-filled: the strobes are the only
  thing keeping byte 5 from being overwritten by whatever the source lane held;
* the panel case: four 32-byte source rows gathered into a contiguous 32-byte destination;
* `elem_fmt = 2` (four-byte elements), so `cols` is elements and not bytes;
* two tags live at once, and an acknowledge that clears its own bit and no other;
* six descriptors that are not operations (no rows, no columns, a 64-byte element, a reserved flag,
  an element-misaligned address, a reserved byte) - each sets its fault bit, not its done bit, and
  writes nothing, because a fault that looked like a completion would let a `dma.wait` pass and the
  consumer read a panel that was never written;
* both channels gated by an LFSR for a whole transfer, which is what exercises the occupancy
  arithmetic and the strobe pipe;
* the kill rule: a kill during the descriptor fetch abandons (nothing written, nothing completed),
  a kill during the body does not (a presented write cannot be recalled, so the copy finishes and
  sets its tag - the same argument `sxrv_mx_block` makes for its store). The *first* half of that
  rule did not survive a memory with latency; §16.10.3 has the correction and the reason.

### 16.9.4 What is still missing, and the cost of each

* **No transpose.** `deps/iDMA` is the reference for a reason: `idma_otf_transpose` needs a tile
  buffer with two banks so a fill and a drain overlap, one beat per cycle with both banks and half
  that with one. A transposing copy is therefore a buffer-sized addition, not a mux, and doing it
  before the operand SRAM exists would be guessing at the tile size.
* **No burst packing, no 4 KiB page splitting, no PMP/PMA.** Those are iDMA's *legalizer*
  (`idma_legalizer_page_splitter`), and they belong to whichever bus master this unit ends up
  behind. The channel ports are deliberately the pre-legalizer form. (Bursts and page splitting
  have since landed as a port around this engine - §16.10; PMP/PMA has not.)
* **No scale plane.** iDMA's `idma_otf_mxdequant`/`mxquant` are the reference, and one detail there
  is independent confirmation of §16.8.5: its MX support is **E5M2 and E4M3 with E2M1 reserved**,
  i.e. the same conclusion this report reached from the format side - FP4 is a separate rung, not a
  flag. The scale plane is a second address generator with one beat per 32 elements.
* **Not wired to an instruction.** `FU_DMA` is still answered by `sxrv_fu_null`, and three things
  have to meet before it is not: the unit's `dma_done_o`/`dma_fault_o`/`dma_ack_i` must reach the
  sequencer's `dma_done_i` (which `sxrv_core` ties to zero today, so a `dma.wait` never passes),
  the wait must be able to *trap* on `dma_fault_o[tag]` with the cause the bus gave, and the
  backend's single AXI4 master has to grow a third user or the DMA has to get its own port
  (§16.8.7 argues for its own, which is why the engine stops at a beat channel).

## 16.10 The port: the burst, the page, and the drain

The engine of §16.9 stopped at a beat channel on purpose, and one bench of it said so. A beat
channel is the right contract for a hidden memory and the wrong one for a bus: on AXI4 it costs one
address handshake per 32 bytes, an `araddr` that changes under a stalled `arvalid` is illegal, a
burst may not cross a 4 KiB page, and - the one that changes the *design* and not just the port -
`bvalid` arrives after the write it answers and may say the write failed. So the unit is now two
modules with iDMA's own split: `sxrv_dma` is the descriptor frontend and the two-stride midend,
`sxrv_dma_axi` is the legalizer and the master, and it instantiates the engine so the two cannot
disagree about anything.

### 16.10.1 What the port is

A queue of read *addresses* (not data: a beat the engine asked for is a beat the caller's buffer has
already made room for), a buffer of write beats (they have to be held, because `awlen` is part of the
address channel and a burst's length cannot be corrected once its first data beat is out), and two
handshake registers. A run is a maximal prefix of a queue that is consecutive beats inside one page;
it is issued as one INCR burst when its length is known.

The length is known when the queue is full or when the source has stopped asking. The second test
costs one cycle at the end of every run and is not avoidable: an AXI burst names its own length up
front, so a master that issues as it goes has to guess, and guessing wrong is a protocol violation
in one direction and a stall in the other.

### 16.10.2 The three rules, and where each is decided

| rule | where | why not elsewhere |
| --- | --- | --- |
| a burst does not cross a 4 KiB page | when the run is formed, by comparing each queued address's page with the first's | iDMA splits a crossing request in two; ours never forms one, so the splitter has nothing to split |
| a burst's length is known before `arvalid` | the run is closed by *absence* of a new request | the only other option is `awlen` that understates the data, which the slave will flag |
| the first beat is aligned to the beat size | the **descriptor** check, via `ALIGNW = BYTES` in the engine | a copy that starts inside a beat must be realigned in a buffer, and a buffer is the next module, not a flag |

That third row is the interesting one, because it moves a rule from the port to the frontend. An
address 0xA04 is a legal 4-byte element address and an illegal 32-byte beat address; the engine now
rejects it while that is still free - before a single byte is written - rather than the port
discovering it in the middle of a stream. `deps/iDMA` pays the other price: `idma_otf_transpose`
holds the tile in two banks so a fill and a drain overlap, and its cost is the buffer (one beat per
cycle with both banks, half that with one). Both are correct; ours is cheaper and refuses work its
successor will accept.

### 16.10.3 Completion is acknowledgement

The engine's first cut ended a transfer on the cycle the last write was *accepted*, which is true of
a beat channel and false of a bus: the response is later, and it can be an error. So the descriptor
now ends in a drain state that waits for `mem_idle_i` - "every beat I gave you is acknowledged" -
and `mem_err_i` turns that end into a fault instead of a `done`. The trap point does not move: a
program that waits on `dma.wait(tag)` is told, and a program that does not is not waiting.

Three consequences, each of which the bench forced rather than predicted:

* **A kill during the fetch no longer abandons it.** The beats are already on the channel; a fetch
  dropped mid-flight leaves a return that the *next* descriptor would have swallowed as its first
  beat, and the unit had no way to tell them apart. The fetch now completes into the descriptor
  register and the transfer is dropped there, which is the last cycle in which dropping is free:
  nothing written, no tag set. Against a combinational memory the two rules are indistinguishable,
  which is exactly why the first cut's version passed its own bench.
* **A tag is a level, so software must retire it.** `done`/`fault` are per-tag bits cleared by the
  acknowledge, which is what lets `dma.wait` come long after the copy - and means a tag reused
  before its completion is acknowledged is indistinguishable from a new one. Documented in the
  header, not enforced in RTL, because the check would be a comparison against a tag that is only
  known after the descriptor has been fetched. The T27/T30/T31/T32 double-buffer programs now use
  the independent-per-descriptor semantics: A is tag 0, B is tag 1, and every block waits on and
  acknowledges **both** tags before the fence and before either tag is reused. Group completion
  remains a proposal for the matrix stream descriptor rather than an implicit rule of `dma.2d`.
* **The drain costs one cycle per descriptor.** Paid without argument.

### 16.10.4 What it measures, and the four defects it found

`make sim-dma-axi` - **77 checks, 0 errors, 784 cycles** for the copy, error and panel-boundary
transfers including a 2 KiB four-row panel pack: **49 read and 36 write address handshakes for 185
and 162 data beats**. The larger transfer groups still pack four to five beats per transaction; the
aggregate ledger is three beats per transaction because it now also includes one-beat descriptor
fetches, one-beat panel rows and the deliberately rejected destination-domain descriptors below.
A 4 x 256 B panel with a 512-byte source pitch is **4 AR + 4 AW for 64 beats**; the same panel with a
strided destination is also 4 + 4, because the rows no longer touch and each row is its own burst; a
row that starts 32 bytes before a page boundary is 1 + 7 beats in **two** bursts, which is the only
legal way to do it.

The slave checks the rules rather than trusting them - `arsize`, `arburst`, alignment, the page, and
`rlast`/`wlast` against the beat count - and `make sim-dma-axi`'s ledger is `no AXI4 protocol
violations`. Four defects came out of writing this, three in the port and one in the slave, and they
are all the same defect wearing different clothes:

* a write beat accepted on the cycle another was sent was **shifted away** and the queue's count was
  written twice, so the later statement won and the beat vanished;
* a held `arvalid` accepted on a cycle that also accepted a request fell through a `case`'s
  `default`, so the count stopped matching the queue - a defect that only appears when the bus is
  slow enough to hold an address, which is why the backpressure group found it and the plain ones
  did not;
* `wb_cnt_q` was incremented and decremented in one cycle for a burst that was both starting and
  being answered; the decrement won, an acknowledgement stayed owed forever, `mem_idle` never rose
  and the unit sat in its drain - a hang with every other counter idle, which is how the state dump
  identified it;
* the slave's own response queue had the same shape and lost a response.

The name of the family is already in `reports/15` twice: two assignments to one signal in one
`always_ff`, and the second silently wins. Every counter and every queue in these two modules is now
written as a **net** - one statement whose value is the sum of this cycle's deltas, or a shift with
the newly accepted entry stored *after* it at the index the shift leaves behind - and the two places
where that is not obvious carry a comment saying so.

The bench also had two wrong expectations worth recording, because both are the kind a bench can
hold for a long time: a panel pack is a **de-interleave**, not a `memcpy`, so a flat comparison over
the whole destination fails on every row but the first; and a 16 KiB memory model wraps addresses, so
a destination at 0x9000 was aliasing the source at 0x1000 and a copy that clobbered its own input
still looked like a copy. Both are now checked row by row against a 64 KiB model.

### 16.10.5 Destination-domain lock, ordinary-error isolation, and tag waits

The static review found three gaps in the first panel tap, and all three now have real bench
coverage in `tb_sxrv_dma_axi` (77 checks, 0 errors, 784 cycles, `beat/tx = 3` over the mixed
workload; RLAT = 110 point also passes all 77 checks in 5 672 cycles):

1. **Error and idle sideband are destination-scoped.** The first tap broadcast `d_mem_err` to
   the feed and made `d_mem_idle` wait for `dst_panel_idle_i` on every transfer. An ordinary
   memory copy that met an AXI RRESP/BRESP error therefore set the feed's `err_q`, kept its
   `dst_idle_o` low, and then waited for the DMA's `mem_idle_i` before the fault pulse could clear
   it - a deadlock cycle. `sxrv_dma` now latches `dst_panel_o` from the descriptor at admission;
   `sxrv_dma_axi` qualifies `dst_panel_err_o`, `dst_panel_fault_o` and the feed-idle term in
   `d_mem_idle` with `PANEL_DST && d_panel_dst`. An ordinary read or write error leaves the feed
   idle with zero aborts; a panel source read error aborts the fill, publishes no panel, returns
   the feed idle, and raises the tag fault with `kind = 1` (memory error). The existing F error
   cases now assert the feed stayed untouched; F3 injects an error on the first body read (after
   the descriptor fetch) of a panel copy; F4 runs an ordinary copy after that panel error; F5
   fills a clean panel after both error cases. This runs against the real `sxrv_mx_feed`, so the
   previously potential deadlock would trip the bench's wait timeout rather than pass silently.

2. **Destination domain is locked before any beat.** The old `panel_ok_f` only inspected a
   descriptor whose initial destination was already inside `PANEL_BASE..PANEL_BASE+SPAN`. A
   contiguous or strided ordinary descriptor could start below the window and have a later row or
   beat land inside it, then be routed to the panel tap per write beat. `sxrv_dma` now computes
   the full destination footprint in `ADDR_W`-wide space (`panel_dst_ok_f`): for expanded and
   ordinary copies `dst + (rows-1)*dst_stride + row_bytes`, for transpose the contiguous
   `rows*row_bytes`; it rejects address-width wrap, rejects a start outside the window whose
   footprint reaches into it, and requires a start inside the window to satisfy the tightened
   panel geometry and stay within the window. A destination exactly at the end of the window
   (`0x4000_2000`) remains an ordinary AXI copy. `sxrv_dma_axi` also asserts that every write
   beat's `wr_panel_sel` agrees with the latched descriptor domain. H1 (contiguous 96 B crossing
   from `0x3FFF_FFC0`), H2 (strided rows from `0x3FFF_FF80` crossing at row 2), and H3 (destination
   at the window end completing an ordinary burst) cover the three sides of the boundary.

3. **Tags are independent per descriptor, and the double-buffer tests retire both.** A is tag 0
   and B is tag 1, and the ping-pong programs now issue two `dma.wait`s per block (or two waits on
   the initial pair) before the fence and before either tag can be reused. The completion/fault
   bit is cleared at the acknowledging wait, so no stale A completion or fault survives the B
   wait. Group completion for an A/B pair is intentionally not an implicit `dma.2d` rule; it
   belongs with the proposed matrix-stream descriptor, where one launch owns both operands and a
   single completion tag.

### 16.10.6 What is still missing

* **Realignment.** Unaligned streams are refused, not rotated (§16.10.2). The next module if a
  producer needs one is iDMA's otf transpose shape: two banks and a barrel shift.
* **More than one burst in flight per direction.** The read side issues its next AR the cycle after
  `rlast`, so its latency hides behind the write side's work; the write side counts unacknowledged
  bursts but buffers one. A second bank and a second queue buy nothing until the engine's elastic
  buffer is deeper than `MAXB`, and the two are meant to be set to the same number.
* **The transpose itself.** Unchanged from §16.9.4, and still buffer-sized.
* **The scale plane.** Unchanged: a second address generator, one beat per 32 elements.
* **PMP/PMA and cache attributes.** Belongs to the fabric; the port presents the same signal set as
  the project's existing AXI master, which has never driven one.
* **Wiring.** Still the first item of §16.8.8. The port is what the third AXI client needed, so what
  is left is the sequencer side: `dma_done_i`/`dma_fault_i` into `sxrv_viq`/`sxrv_sequencer`, a
  `dma.wait` that can trap, and `FU_DMA` answered by `sxrv_dma_axi` instead of a null.

## 16.11 The wait: `dma.2d`, `dma.wait` and the bitmap between them

§16.10.6 ended with the one item that was not a module: nothing was wired to an instruction, so a
copy engine that had been measured from a bench could not be reached from a program. This is that
wiring, and it turned out to be mostly a design statement rather than plumbing.

### 16.11.1 Two instructions, and why the split is the whole idea

`dma.2d rs1` takes a descriptor address as an *operand* - it is not a field of the instruction - and
then it is over: the instruction completes the cycle the engine accepts the descriptor. The copy
runs for however long it runs, on a bus of its own, while the core keeps issuing. `dma.wait tag`
is what orders anything: it enters the queue like any other instruction and does not retire until
the completion bitmap has the bit.

That is a launch/complete split, and its cost is exactly the tag namespace the ISA already had:
three bits in the `rs1` field, eight levels, cleared by the wait that consumes them. The
alternative - a blocking copy instruction - would hold a dispatch slot for the whole transfer and
make the engine's own concurrency pointless.

### 16.11.2 The wait does not dispatch, and the old gate was wrong

The VIQ already had the bit test, as a *candidate* filter: an entry stayed ineligible until
`dma_done_i[tag]` was set and then dispatched to a unit. There is no unit. `OP_DMA_WAIT` decodes
with `fu = FU_NONE`, so the only reason the defect was invisible is that `sxrv_core` tied
`dma_done_i` to zero and the instruction could never get that far. A `dma.wait` is now the third
instruction the queue completes at its own head, next to `fence.v` and `vsetvl`, for the same
reason: it has nothing to dispatch to.

The trap point had to move with it. A faulted transfer reports at the wait, so the *wait* is where
the fault is latched - into the entry, on the cycle it completes, because by retirement the bitmap
may already have moved to a different transfer. Two causes, because they are not the same bug in
software:

| what failed | cause | what software should do |
| --- | --- | --- |
| the descriptor could not be honoured (no rows, no columns, an element past 32 B, a reserved field, an address inside a beat) | 2, illegal instruction | fix the descriptor; **nothing was read and nothing was written** |
| a beat of a started transfer was refused by the bus | 7, store/AMO access fault | the destination may hold a partial copy |

`tval` carries the **tag**, which is the only identifying information a wait holds - it has no
address of its own, and the alternative is to invent one. The fault's *kind* is a per-tag bit the
engine already knows: it raises a fault from two places, and only the drain is a bus error.

### 16.11.3 A second AXI master, not a third user of the first

The backend's single master is a mux whose owner is "whichever unit is busy", and that is sound
because every other unit is dispatched and answers within its own operation. A copy is not
dispatched for its beats and outlives its instruction, so a mux that switched owner mid-burst would
corrupt both streams - and holding dispatch while a copy is in flight would deadlock the very wait
that ends it. So `sxrv_dma_axi` gets its own port, `sxrv_backend` and `sxrv_core` export it, and the
width is the core's `AXI_DATA_W` rather than the 512-bit operand feed (§16.8.7): the fabric sees two
masters of the same width, and the operand path's 2048 bits never enter the SoC.

The completion bitmap crosses the same boundary in the other direction: the unit sets a bit, the
queue's wait consumes it, and the acknowledge returns to the unit. The core exports `dma_done_o`
and `dma_fault_o` for observation; `dma_kind` and the acknowledge stay inside, because the only
consumer of either is the queue.

### 16.11.4 What it establishes

`tb_sxrv_core` T11, with the engine's own memory next to the vector unit's:

* a four-row 128-byte panel pack launched by `dma.2d` and ordered by `dma.wait` - the destination
  compared row by row against the strided source, so a row at the wrong offset fails;
* the wait really waited: every cycle the completion bit was clear while the queue was non-empty is
  counted, and the count is required to be non-zero;
* the wait consumed the bit, so a tag can be reused - checked by reusing tag 2 for the fault case;
* a refused descriptor traps at the wait with cause 2 and `tval` = the tag, and the wait still
  consumes the fault bit.

What this does not yet claim, and the order the review puts it in: the wait is the only ordering
primitive, so software that issues two copies and waits for the second has no way to say so; the
tag namespace is the bitmap rather than a context, so eight tags are eight completions and one
descriptor at a time; and the panel store behind the matrix unit is still written by
`op_wr_en_i` rather than by a DMA with ownership, which is the next piece and the one that makes
the copy engine feed something.

### 16.11.5 The launch takes the pre-retire permission

The launch/complete split has one consequence that the first wiring did not close: `dma.2d`
retires when the descriptor is accepted, but the copy then keeps writing memory on its own bus
after the instruction is gone. That side effect is as irreversible as a store, and the store rule
from §16.18.1 applies unchanged:

* `sxrv_pkg::sxrv_launches_dma(op)` (`op == OP_DMA2D`) joins `sxrv_needs_commit`, so the queue's
  commit grant is high only while a head `dma.2d` has not completed;
* `sxrv_viq` dispatches a DMA only at the head (`age == 0`), the same rule as a store, and asserts
  that no store or DMA is ever dispatched at another age;
* `sxrv_backend` gates the engine's `start_valid_i` and the queue-facing `unit_ready` with the same
  condition - `st_commit_valid_i` naming the held entry's `(idx, xid)` and `!kill` - and records the
  completion and `dma_done` record only on the actual launch (`dma_start`); the assertion that the
  engine's accept equals the queue's dispatch makes the two sides one event;
* the backend ties the engine's `flush_i` to zero. Every launch behind the backend has already been
  granted, so a later kill belongs to a younger redirect and must not cancel a copy whose writes are
  committed; the standalone `sxrv_dma` keeps its descriptor-fetch abort rule for ungranted callers.

`tb_sxrv_core` T11b/T11c/T11d make the three cases explicit: a redirect while a younger DMA sits
behind three vector adds finds the destination untouched and no completion bit; a younger DMA
behind an older faulting `vmmacc` writes nothing and sets no bit when the fault flushes the tail;
and a copy committed by a retired `dma.2d` finishes after a younger redirect lands while it is
busy. `tb_sxrv_sequencer` T21 checks the grant and head-only dispatch directly: a head DMA is
granted with the head idx, the grant is withdrawn after retirement, and a DMA behind a held older
entry neither dispatches nor receives the grant until that entry retires.

## 16.12 The pack engine: the transpose a descriptor cannot express

§16.10.6 ended with two modules that were not there and one that was not wired. The first of them is
the one without which the rest of the operand path cannot start, and it is a direct consequence of
§16.10.2's alignment rule rather than of the copy engine being short of a feature.

### 16.12.1 Why two strides are not a transpose

`src(r, c) = src0 + r*S_s + c*E` says the *row* is contiguous and only the pitch between rows
varies. That describes a strided copy, a submatrix extraction and packing contiguous rows into a
panel - and it cannot describe a transpose, because a transpose is a statement about which direction
is contiguous. The operand the matrix unit wants is the case in point: for FP8 with K = 1024, one
operand beat is **32 rows each contributing four consecutive bytes**, so the source row is a
four-byte fragment and the destination row is 128 bytes assembled from 32 different fragments. A
descriptor with two strides can name the fragments or the panel, never both - and forcing it through
the copy engine also breaks its alignment rule, because a four-byte fragment is not a beat and
`ALIGNW = BYTES` refuses it *by design* (§16.10.2: a copy that starts inside a beat must be
realigned in a buffer, not on a wire).

So the answer is the buffer, which is the conclusion `deps/iDMA` reaches too: its
`idma_otf_transpose` is a tile buffer with two banks so that a fill and a drain overlap - one beat
per cycle with both, half that with one. `sxrv_dma_pack` is that shape at one geometry:

| | shape | bytes |
| --- | --- | --- |
| in | `ROWS` rows of `WORDS*4` bytes, `S_s` apart | 32 x 32 B = 1 KiB |
| out | `WORDS` rows of `ROWS*4` bytes, contiguous | 8 x 128 B = 1 KiB |

so `in[r][4w .. 4w+3]` becomes `out[w][4r .. 4r+3]`. The staging is 2 KiB rather than 1 KiB because
the second bank is what makes the fill of the next tile free, and that is a measured claim rather
than a hope: §16.12.2's group C counts the input beats accepted *while the drain was presenting a
beat*, which is only possible with two banks.

Three consequences worth stating, because two of them are not features but constraints:

* **The pack can recall.** A tile is not visible to anyone until it is drained, so a kill drops it -
  nothing has been presented to a memory. That makes the pack the one place in the copy path where a
  half-done operation really is undone instead of finished (contrast §16.9's kill rule, which has to
  finish).
* **The geometry is exact.** `row_bytes` must equal `WORDS*4` and `ROWS*4` must be a whole number of
  beats. Padding a short row with zeros is `zero_pad` in the descriptor's flag list (§16.8.4), and
  inferring it here would be inventing data.
* **Its destination rows are adjacent.** A panel's rows are, by construction. A destination that is
  interleaved needs a second stride, which is the next descriptor field and not a parameter.

### 16.12.2 What the bench establishes

`make sim-dma-pack` - **16 checks, 0 errors, 266 beats for 8 tiles**. Every tile is compared byte
for byte against the transpose the *bench* computes from the source pattern, never against a second
copy of the same arithmetic, and the source pitch is 48 bytes against a 32-byte row so the rows are
not adjacent and a stride bug cannot cancel itself out:

* one tile, the transpose exact over 1 KiB, and the bytes *between* the source rows never reaching
  the destination - which is what says the fill used the pitch;
* three tiles back to back: both bases advance, so tile 1 and tile 2 land on their own tiles;
* the second bank, counted as above;
* 100 cycles of a drain that takes nothing, after which the fill has stalled rather than overwritten
  a bank and the data is still exact;
* a kill mid-fill: nothing emitted at either end of the destination, and the module idle.

The bench also caught two defects in itself, which is worth recording because both are the kind a
bench can carry for a long time: its five groups shared 16 KiB, so group B's *source* ran into its
own destination (three tiles at a 48-byte pitch is 4608 bytes) and group E's destination aliased
group A's. Both presented as wrong bytes, and the first thing to look at was the RTL.

### 16.12.3 The mode, and the promise it makes

Making `flags[0]` mean "transpose" is a promise and not a switch, for the reason §16.9.1 gives for
the field being zero in the first place: *an old unit must not silently ignore a field it does not
implement*. The bit is therefore refused by any unit without a transposer (`PACK = 0`), and it is
refused by this one unless the geometry is a tile it can actually transpose. The three conditions
are the same statement - the transposer's destination is a tile, so the transfer must be tiles:

* the row is exactly one tile row, `PK_WORDS * 4` bytes;
* the row count is a whole number of tiles, so `rows % PK_ROWS == 0`;
* the destination stride is zero, because the transposer advances its own destination by one tile
  and the engine has no wire to honour a stride in that mode - and a field that cannot be honoured
  is refused, not dropped.

All three are decided at the descriptor, *before the first beat*, exactly like the alignment rule:
a fault at that point has written nothing, so the `dma.wait` that reports it is a trap and not a
half-finished copy. This is also why the mode is a descriptor field and not a second instruction:
the refusal has to be able to happen before the first beat, and only the descriptor fetch is that
early.

## 16.13 Three defects the enlargement found

Wiring the transposer into the descriptor path took the DMA bench from 217 to 240 checks, and the
new group is the one that failed. All three failures were worth more than the feature.

### 16.13.1 `done` that did not wait for the drain

The engine reports completion in `S_DRAIN`, and the state machine's exit condition there is
`mem_idle_i && pk_idle` - the port has taken every beat *and* the transposer holds nothing. The
`done_pulse` next to it read `mem_idle_i` and forgot `pk_idle`. Nothing else changed, so with the
transposer in the path the engine announced a completed copy the cycle the drain *began*, up to a
whole 1 KiB tile before the last beat was written.

This is a specific and recurring shape of bug: a report path that restates a condition the state
machine already knows, instead of being derived from it. The state machine was right, the counter
was right, the memory was right, and the module still retired a copy whose destination was 1019
bytes short. The fix is one term, but the *class* is what to look for elsewhere: every "done" in
this project should be a read of the same expression the state machine leaves on, not a paraphrase
of it.

It also produced the second lesson, about the bench. Because `done` fired early, the bench's
comparison ran before the bytes arrived - and the bench reported wrong bytes in the destination.
The natural reading of that output is "the transposer writes the wrong data", and the first two
hours of this debug went into the transposer's index arithmetic, which was correct.

### 16.13.2 The bench aliased its own buffers

The comparison was in fact reading the *source*. The DMA bench's memory is `MEM = 4096` bytes
addressed modulo its size, and group K puts its source at `0x1000` and its destination at `0x2000`:
both are `0` mod 4096, so the two buffers were the same 1 KiB of cells and "the destination is all
`AA`" was a statement about a region the source pattern had already been written over. The bench
now holds 16 KiB, and the comment at the declaration says why.

A bench that models a memory smaller than the addresses it uses is not a small mistake: it makes
every aliasing bug in the *design* invisible and manufactures ones that do not exist. The pack
bench had already found two of these in itself (§16.12.2); this is the third and fourth, and the
pattern in all four is the same - the SUT was suspected first because the bench's numbers were
plausible.

### 16.13.3 The counters had no reader, so they had no check

Driving the transposer's `perf_tiles_o`/`perf_beats_o` with `()` is what `make lint` refuses
(`PINCONNECTEMPTY`), and the refusal was right for a better reason than tidiness. A transposer can
fail in a way no engine counter sees: it drops a tile, the engine's beats were all accepted, the
destination is silently short one tile, and the copy reports success. So the two counters are now
read by a sim-only check at `done`: the tiles drained must equal `rows / PK_ROWS` and the beats
taken in must equal `rows * (PK_WORDS * 4 / BYTES)`. The block is inside `synopsys translate_off`,
so synthesis drops it, and the wires are read rather than left dangling in every configuration -
which is also what makes the lint rule satisfiable without a waiver.

`make sim-dma` is now **240 checks, 0 errors**; `make sim-dma-axi` (43) and `make sim-dma-pack`
(16) are unchanged, `make drivers` still reports 33 modules with one driver per signal, and
`make lint` is clean.

## 16.15 The operand store: a panel with an owner

The matrix unit's operand feed was, until this section, a register array with a comment. `a_panel_q`
and `b_panel_q` held eight steps each, written whenever `op_wr_en_i` was high, read combinationally
at whatever step the array was on, and never reset. The comment said an unwritten panel "is zero".

That sentence was the defect. The array is not reset - deliberately, the comment says, because 2 KiB
of flops with a reset is fan-out the PE array can do without - so on silicon an unwritten panel is
whatever the flops powered up to, and the zero the comment promises comes from the *simulator*
initialising its memory. Two things follow, and both survive a whole test suite:

* a `vmmacc` that runs before its operands were ever written computes with that garbage and
  completes with `fault = 0`, so the only witness is a wrong number in the tile;
* the buffer has no notion of *whose* panel it holds. A producer that fills panel 0 while a pass is
  reading panel 0, a kill that lands between a fill and its use, a panel belonging to the previous
  instruction - none of these had anywhere to be wrong. The data was simply there.

### 16.15.1 The state is the design

`rtl/sxrv/sxrv_mx_operand.sv` is a panel store with three states per panel and one contract:
**a panel is invisible until its producer commits it**. The commit is the producer's statement that
the whole panel is there, not that the last beat landed - the same rule as the transposer's
(§16.12) and the DMA's `done` (§16.13.1), and for the same reason: a beat accepted is not a beat
delivered.

| state | meaning | who may touch it |
| --- | --- | --- |
| `IDLE` | nothing to present | the producer, with `wr_start_i` |
| `FILL` | beats arriving | the producer only |
| `READY` | committed at an epoch, with a length | a claimant whose epoch matches |

`rd_valid_o` is the conjunction of four separate conditions, and each is a failure a bench can
stage: the panel is `READY`; the epoch matches the claim; the step is inside what was written
(`len_o`, taken from the commit's own step); and the step exists at all. `rd_data_o` is **zero** when
any of them fails - zero as a *presentation*, not as the array's contents, which is why the two wires
are separate. The array itself still has no reset and needs none: nothing can read a cell under a
panel that is not `READY`, and `READY` is reset.

The epoch is what makes a ping-pong safe. `epoch_q[p]` increments at every commit, so a claimant that
latched `{panel, epoch}` when it began cannot read the *next* contents of the same panel address by
accident - the mistake a two-bank buffer without an epoch makes silently, because the panel id, the
step and the array all look right. `EPW = 4` wraps after sixteen fills, which is four times the
distance between a claim and its release; the wrap is silent, so it is the first parameter to look at
when a panel appears empty. The release is epoch-checked too, and that one is not pedantry: a stale
claimant that released would free a panel it never held, and the producer would then fill a panel a
live pass is still reading.

A kill drops the panel being *filled* and keeps the committed ones. A committed panel is data that
was delivered, so a kill of the consumer's pass is not a reason to re-fetch it - the asymmetry is the
same one the transposer makes, and group G of the bench is the check.

### 16.15.2 Cost, and the shape the design actually wants

Storage is flops here, and the ports are the design rather than the cell: one write port, one
combinational read port, addressed by `{panel, step}` - one beat of one 32-bit word per element,
128 B at N = 32. A real SRAM macro would make the read registered and move the prefetch into the
feed, which is a change of *feed* and not of this interface.

| shape | `PW` | `KM` | per operand | both |
| --- | --- | --- | --- | --- |
| the unit today | 2 | 8 | 2 KiB | 4 KiB |
| the streaming target (§7.2) | 2 | 512 | 32 KiB | 64 KiB |

`KM = 512` is a parameter and not a redesign - but a parameter that must not be set before there is
an SRAM macro to set it with, since 64 KiB of flops is four times the accumulator tile and the
argument for it is bandwidth, not area.

### 16.15.3 What the unit does with it

`sxrv_mxu` instantiates two of them, one per operand (two SRAMs in the design, §7.2), and:

* **the claim is taken once, at dispatch** - which panel, which epoch, and whether the panel is there
  at all (`pass_ok_q`). A refill or a kill in the middle of a pass cannot change what that pass is
  reading underneath it;
* **which panel** is the last one the producer committed. That is the single-producer case, which is
  what this unit is until `sxrv_mx_feed` exists; the feed will name the panel per K-block, and that
  is a decoded field and a port rather than a change to the store;
* **no committed panel presents zeros**, for every step of the pass, and `pass_ok_q` is low. That is
  the same `C += 0` `sxrv_backend`'s tie-off produced before, but now it is a decision rather than a
  power-up state - and the operand store's `rd_valid_o` is the wire a scoreboard will use to *stall*
  instead of pretending;
* **the unit never releases a panel.** A panel is reusable: the 2 x 2 macroblock of §5.1 feeds four C
  tiles from one A panel and one B panel, so "the pass that read it last" is not something the array
  can know. The release belongs to whoever filled the panel - the feed - and until it exists a panel
  stays committed, which makes the port usable but only two panels deep.

`sim-only`: the unit asserts at every running step that a claimed panel is still *presenting*. The
data is zero-masked, so a store that stopped presenting halfway would leave a pass computing with
zeros and nothing else would say so.

### 16.15.4 What the benches establish

`make sim-mx` now builds a fourth bench, `verif/tb_sxrv_mx_operand.sv`: **39 checks, 0 errors** over
eight groups, all staged from the consumer's side where possible:

* a fresh store presents nothing at every panel and every step - the reset defect, and a check that
  could not have been written against the store it replaces;
* a fill in progress is invisible, then exact over the whole panel after its commit, with `len_o` at
  the commit's step, so a three-step panel presents three steps and not eight;
* a stale claim reads nothing after the panel is refilled, and the current claim reads the new
  contents - the epoch, which is the only thing that distinguishes them;
* ping-pong: filling one panel leaves the other's contents identical, over a full panel;
* a release returns the panel, a second release is a no-op, and a one-beat panel commits at the next
  epoch;
* a kill drops the fill and keeps the committed panel, after which the panel opens again from step 0;
* `ready_o`/`len_o`/`epoch_o` agree with `rd_valid_o` at every step and panel - the scoreboard's
  view is the contract, and it is checked as one.

`verif/tb_sxrv_mxu.sv` grew by one group (D1a) and is **368 checks, 0 errors**: a pass with no
committed panel completes without fault and leaves the tile exactly as it found it, which is the
tie-off path the CPU actually runs today.

Two of the three defects the enlargement found were in the bench, and both are worth keeping because
they are the same mistake in different clothes:

* the beat task read `wr_ready_o` in the same time step it drove the request. The value is
  combinational in the DUT's state, so it was still the value from *before* the drive - a stale zero -
  and the task then waited for a beat that had already landed. The fix is a delta settle before every
  look at a combinational output, and the fact that a whole group passed before the hang is the
  warning;
* the read counter was checked against the bench's own count of reads while the bench read eight
  steps inside one cycle. The module counts *cycles on which a beat was presented*, because that is
  what it drives; a bench that reads in zero time is not modelling the port. The counter is now
  checked as an increment over a stretch the bench controls, and the read itself takes a cycle - which
  is what the array does.

## 16.16 The read pipeline is a parameter: outstanding bursts, burst length, and what the sweep says

§4.3 of the review computed what one outstanding read burst costs: at 110 cycles of latency and an
8-beat burst, one AR in flight leaves the bus at `8/(110+8)` = **6.8%** of its bandwidth, regardless
of how wide it is. The port had exactly one, because `ar_busy_q` tracked "a burst is outstanding" and
`ar_go` was gated on it. This section makes the depth a number.

### 16.16.1 What changed in the port

`OUTST` (default 1) is the number of read bursts the bus may hold at once. One ID and one order means
the bus must answer in issue order, so the only state a deeper pipeline needs is **a ring of the
outstanding bursts' lengths** plus the head's remaining count - the data path is untouched:

```
ar_fire  -> olen[tail] = arlen+1        (tail = head + outstanding, masked)
r_got    -> r_left--                    (the head's remaining count)
r_pop    -> head = next, r_left = the next burst's length (or 0 when the ring empties)
```

Three details are where the bugs were, and all three are the same class - a value that must cross a
cycle boundary and cannot be read out of a register in the cycle it is written:

* a push and a pop in the same cycle must load `r_left` from `ar_take`, not from the ring: a register
  read cannot see the write, so the ring advances to a length of zero and the copy hangs;
* a pop that empties the ring must load zero, not the stale slot the head just left;
* the ring's index must **wrap by mask**, not by truncation: at `OUTST = 1` every index is 0, and
  `head + 1` truncated to one bit is 1, which is outside the array.

The first two produced a hang at `OUTST = 2` that the functional bench caught immediately, and the
third produced one at `OUTST = 1` - which is the case worth noting, because a parameter's *default*
elaboration is the one that has to keep working and the one that gets tested last.

`d_mem_idle` gained the honest term: nothing outstanding, not just nothing queued. Without it a copy
could report `done` while an issued burst was still in the bus - the same defect as §16.13.1's
`done_pulse`, in a different unit.

### 16.16.2 The bench cannot yet see the difference, and that is a finding

The AXI bench's bus model accepts an AR only after the previous burst's last beat (`arready =
!ar_busy`). This was tried: the model was rewritten as a depth-4 queue of outstanding reads with
per-entry latency, served in order. It worked at `RLAT = 3` and **made no measurable difference**,
because at every depth the design issues one burst, waits for the generator to refill the request
queue, and issues the next - the *supply* is the limit, not the pipeline. At `RLAT = 110` the deeper
points then did not complete inside the bench's wait budgets at all, for the reason in the next
subsection. The rewrite was reverted rather than kept as an unexercised second model: a model that
does not change any number is a liability with a comment on it.

So the honest statement is the weaker one, and it is worth more: **the depth is implemented, verified
at 1/2/4/8 against the same 77 checks, and this bench cannot measure its benefit yet.** The next
change is not a deeper model; it is the run-formation rule.

### 16.16.3 The sweep

`make dma-sweep` elaborates one point per run - the bench's three numbers are `parameter`s, so
`verilator -GP_...` picks the point without a second bench:

```
$ make dma-sweep
outst  maxb   rlat   cycles   rbeats   beats/tx
1      8      3      784      185      3
1      16     3      810      185      4
2      8      3      777      185      3
2      16     3      799      185      4
4      8      3      777      185      3
4      16     3      799      185      4
```

Every point passes the same 77 checks, which is the first thing the target establishes: the depth is
a performance knob, not a correctness one, and the grid proves it six times. `OUTST = 1` to `2` is
worth 7 cycles and nothing after that, and `MAXB = 16` is *slower* at depth 1 (810 vs 784) because the
port waits for the queue to fill before it names a burst - a longer burst to wait for.

What the table does **not** show, and why, is the part worth recording:

* **at `RLAT = 3` there is nothing to cover.** The latency axis is the one that matters, and this
  bench's default is 3 cycles because the functional suite is run constantly and 110 would multiply
  every group's runtime. The sweep therefore varies the axis it cannot see.
* **at `RLAT = 110` the design is not limited by `OUTST` at all.** One point of that grid does run
  (`OUTST = 1` with `RLAT = 110`: 5 672 cycles, all 77 checks),
  and deeper points do not complete inside the bench's wait budgets. The reason is `ar_settled`: a
  burst is only named once the request queue is **full** or the generator stops asking, so at every
  depth the read side issues one burst, waits for the generator to refill eight requests, and issues
  the next. The pipeline depth is real and correct; the *supply* is the limit. That is the next
  change, and it is not a bigger `OUTST`: it is `ar_settled` forming a burst on a partial queue with
  an explicit "no more coming" from the generator, or a deeper request supply in `sxrv_dma`.

So the honest summary of the three-dimensional design space at this point: **burst length is bounded
by the inner buffer (`MAXB = FIFO`), outstanding depth is implemented and verified, and neither is
measurable in this bench until the run-formation rule stops requiring a full queue.** The review's
6.8% is therefore still the design's ceiling at `OUTST = 1` - not because the port cannot go deeper,
but because the queue in front of it cannot fill faster than a burst drains.

## 16.17 The accumulator gets a name, and an acquire that does not read

§5.2 of the review made two requests of the ISA, and this section is both of them: stop treating the
five-bit `tile` field as a four-value mode and give it an accumulator id, and stop paying an SRAM
read to acquire a tile that is known to be zero.

### 16.17.1 The encoding, and why it did not cost a single test vector

`inst[11:7]` was `tile`: bit 0 = load, bit 1 = store, values 0..3. It is now:

| bits | field | meaning |
| --- | --- | --- |
| `tile[4:2]` | `acc_id` | which of eight accumulator tiles the load and the store move |
| `tile[1]` | store | write the shadow back afterwards |
| `tile[0]` | load | load the shadow from the tile first |
| `inst[12]` | zero | *with `load`*: acquire a cleared tile instead of reading one |
| `inst[14:13]` | reserved | must be 0 |

The two low bits kept their positions, so `acc_id = 0, zero = 0` is bit-identical to the old
encoding and every existing vector - including `tb_sxrv_core`'s T5, which encodes `k = 32` and has
to stay an illegal instruction - kept its meaning. That is the whole reason the id went *above* the
mode bits rather than being packed with them: a reorganisation that moves an existing field is an
ISA break, and this change did not have to be one.

What is refused, and it is more than before:

* `zero` with no `load`: there is no base to replace, and "clear without computing" is a fifth mode
  nothing has asked for. Illegal, cause 2, the word in `tval`, exactly like a bad `k`;
* a **`reside` pass whose `acc_id` is not the shadow's owner**. A valid shadow belonging to another
  tile is partial sums the program still owns, so continuing into it would silently add one tile's
  products to another's. The shadow therefore carries `shadow_owner_o` beside `shadow_valid_o`, and
  the decoder compares the two. (Superseded by §16.19.4: residency is no longer a legality
  property, and the tile map handles the base location.)

### 16.17.2 The zeroed acquire is a *cost* change, not a data-path one

The block's load stage exists to fetch a base. A base that is known to be zero should not cost a
fetch, so `load && zero` clears the shadow in the start cycle and goes straight to arithmetic:

| mode | N = 32, k = 8 | what it is |
| --- | --- | --- |
| load + store | 72 cycles | C = tile + A·B, one-shot |
| **zero + store** | **40 cycles** | **C = A·B**, one shot, no tile read |
| load only | 40 cycles | acquire |
| reside | 8 cycles | a middle K-block |

The saving is exactly `RM` - the load stage - and it is the check the bench makes, because on a tile
that happens to be zero the arithmetic alone would pass either way. `tb_sxrv_mx_block` asserts the
cycle count (`(ld && !zero) ? RM : 0) + k + (st ? RM : 0)`) and then checks the numbers, and
`tb_sxrv_mxu` does the same through the instruction: group E4 runs a zeroed acquire over a tile that
holds a previous result and checks both that the result is `A·B` (not `tile + A·B`) and that the pass
took `k + RN` rather than `RM + k + RN`.

### 16.17.3 The pool: `sxrv_mx_acc_pool`

Eight tiles behind one coordinate port, `acc_id` selecting on both the write and the read. 32 KiB at
N = 32, which is the accumulator pool of §16.8 rather than a new structure: `sxrv_mx_acc` is
unchanged, and the pool is eight of them and two muxes.

What is deliberately *not* here is renaming. A pool of tiles is storage; a rename map is timing - a
committed mapping beside a speculative one, switched at retire and unwound on a squash - and the
review's §5.1 is right that tile-level renaming is the eventual answer for the kill problem. Keeping
the two apart is what makes the pool checkable now: every tile is a tile, and the only thing that
names one is the instruction.

### 16.17.4 What the benches establish

`tb_sxrv_mx_block` is **178 checks** (was 140): the zeroed acquire costs `k + RM`, its arithmetic is
`C = A·B`, it leaves the shadow valid and the tile not dirty, and a second zeroed acquire into a
different `acc_id` overwrites rather than accumulates. `tb_sxrv_mxu` is **481 checks** (was 368):

* **E3, two accumulators.** A one-shot pass into `acc_id = 0` leaves `acc_id = 1` reading all zeros,
  and the pass into `acc_id = 1` leaves `acc_id = 0`'s numbers intact. A pool that ignored the id
  would pass every single-tile test in that file and fail exactly this one.
* **E4, the zeroed acquire through the instruction.** `C = A.B`, at `k + RN` cycles.
* **E5, what is not a mode.** `zero` without `load` is an illegal instruction, and so is a `reside`
  pass aimed at a tile the shadow does not hold.

`make mx-elab` still lints the 32-wide shape (8 x 32 x 32 FP32 = 32 KiB of pool), `make lint` is
clean and `make drivers` reports 35 modules with one driver per signal.

## 16.18 The tile write is a commit, not a side effect

§16.13.1 fixed one half of atomicity in the block: a store that has started cannot be stopped, so a
kill during the drain lets the drain finish and suppresses the completion. That fix is correct and
it is not enough, because it answers the wrong question for the case that matters.

    I0   older load                      -> faults
    I1   vmmacc, drain                   -> store begins at the end of its k loop

Before this section, I1's store began as soon as I1's arithmetic finished. If I1 was the only thing
in the queue, that was fine. If I0 could still fault, the drain wrote the whole new tile and then
the trap rewound to a state in which I1 never happened - and rows already written cannot be
recalled. The uninterruptible-store rule does not prevent that; it *causes* it, by turning "I1 was
squashed half way through" into "I1's tile write is now permanent". Atomicity needs both halves:

* a store that has started may not be stopped (§16.13.1), and
* **a store may not start until nothing older can still squash it** - this section.

### 16.18.1 Where the permission comes from

The sequencer already had one, for memory: `st_commit_valid_o`, a level that says "the head of the
queue is an instruction whose side effect is irreversible and it has not completed". It is exactly
the right statement - if the entry is the head and has not completed, nothing older is still in
flight - and the HBLSU and HOLSU have latched it against `(idx, xid)` since the store path was
built. What it did not cover was `vmmacc`, because the eligibility test was `sxrv_is_store`, and the
accumulator tile is not memory.

The predicate is therefore one function, in the package, named for the question rather than for the
memory system:

```systemverilog
function automatic logic sxrv_commits_tile(input op_e op);   // op == OP_VMMACC
function automatic logic sxrv_launches_dma(input op_e op);   // op == OP_DMA2D
function automatic logic sxrv_needs_commit(input op_e op);
  return sxrv_is_store(op) || sxrv_commits_tile(op) || sxrv_launches_dma(op);
endfunction
```

`commit_valid_o` in `sxrv_viq` uses it, so "irreversible" is defined once and the units cannot
disagree about it. Widening the level costs the memory units nothing: each latches it only when it
names the operation that unit holds, and only one unit can hold the head.

One honesty note about scope. A `vmmacc` with `store = 0` gets the grant and does not use it. That is
deliberate rather than sloppy - the queue cannot see the `store` bit without decoding the
instruction, and the grant is harmless to a pass that has no tile write - but it means residency is
still speculative: a resident pass burns its partial sums into the shadow with no permission at all,
and a kill during the *next* pass drops that shadow, taking the earlier pass's committed sums with
it. That is the remaining defect, it is the one tile-level renaming fixes (§16.17.3), and it is not
fixed here. What is fixed here is every path that reaches the pool.

### 16.18.2 A fifth state, and why not a wait inside the store

`sxrv_mx_block` gained `S_GATE`. A pass that is going to store computes to its last k-step and then
parks: the finished tile sits in the shadow, the tile port is not touched, and the pass is still
fully abandonable, so `flush_i` drops it whole - no row, no completion, no dirty shadow. Two exits,
`commit_i` to `S_STORE` or `flush_i` to `S_IDLE`.

The alternative - wait for the grant inside `S_STORE`, before the first write - is what the state
exists to avoid. `S_STORE` is the state in which `flush_i` is deliberately ignored, so a pass parked
there would be un-killable *and* unwritten: a `vmmacc` behind a trapping instruction would hold the
matrix unit against a kill that has already happened. The two states differ in exactly the property
that matters, which is why they are two states.

### 16.18.3 Latch and level, both

`sxrv_mxu` drives `commit_i` from two terms:

```systemverilog
assign mx_commit = committed_q ||
                   (commit_valid_i && (state_q != S_IDLE) &&
                    (commit_idx_i == idx_q) && (commit_xid_i == xid_q));
```

* The **latch** is what survives a grant that drops: the sequencer gates the level with the kill and
  the fault recovery, and a store that has begun must finish even if the permission disappears
  underneath it. It is cleared by an accept (a pass must earn its own grant, not inherit a slot's)
  and by the kill (a permission that outlived its instruction would let the next pass write without
  one, which is the same defect one instruction later).
* The **live term** is what keeps the common case free. A lone `vmmacc` is the head of the queue the
  cycle it is accepted, so the grant is already high when the last k-step fires and the pass goes
  straight to `S_STORE`. Measured, not assumed: "an early grant costs no parked cycle" checks the
  total pass length is still `RM + k + RM`. A pass that genuinely waited pays `1 + parked` cycles,
  and the `1` is the edge the permission is sampled on.

`(idx, xid)` and not `idx`: the same index is reused by the next instruction, and a grant matched on
the slot alone would release a pass it was never given to. `F2` in the unit bench drives the correct
slot with the wrong transaction id and requires the pass to stay parked.

### 16.18.4 The guard, and the failure mode every gate has

A park that never ends is a machine that has stopped without saying so, and it looks exactly like a
very slow one. `sxrv_mx_block` therefore counts the park in its simulation build and `$fatal`s past
4096 cycles, naming the cause. That is not a timeout for slow hardware; it is the check that a
missing grant wire is a bug rather than a hang - which is precisely how this integration would have
failed if the `st_commit_*` connection in `sxrv_backend` had been left out, and precisely what the
core-level test below exists to catch.

### 16.18.5 What the benches establish

* **`tb_sxrv_mx_block`, 699 checks** (was 247 in this section, 178 earlier). Parked: no row written
  for six checked cycles, still busy, no completion, refused dispatch. Granted late: `RM + 1` and the
  tile holds the products the wait was protecting. Granted early: `RM + k + RM`, no parked cycle.
  Killed while parked: shadow dropped, no write, no completion, and a *late* grant afterwards does
  not resurrect the pass. The same bench also covers the §16.19.5 P0/P1 additions: the partial-tail
  full-tile store, the cold preserve copy with `base_saved_o` and first-step forwarding, flush
  during `S_COPY` and `S_STORE`, and exact FEDP-active, operand-stall and retire-wait counters.
* **`tb_sxrv_mxu`, 7940 checks** (was 544 in this section, 959 in §16.19.5, 1185 before the P1
  additions). `F1` withholds the grant and checks the pool's write strobe never asserts while
  parked, then grants and checks the tile and the `perf_retire_wait_o` count; `F2` names the wrong
  transaction and the wrong slot before the right one; `F3` kills a parked pass and confirms a grant
  that arrives afterwards writes nothing and completes nothing, and that the *next* pass parks
  again. `D1b` checks `perf_reload_o` counts the auto-reload; `G` checks all four store-retire windows
  cold and resident; `H` runs 1024 interleaved random operations over all eight accumulators against
  a reference model; `H2` measures resident-pass throughput (details in §16.19.5).
* **`tb_sxrv_sequencer`, 177 checks, 0 errors** (T19, +4 checks from the grant test). A `vmmacc` at
  the head is granted, the grant names the head, and it is withdrawn once the entry is gone; a
  `vadd` at the head is granted nothing. The second half matters because a grant that fired for
  everything would satisfy the first. The earlier T8 `dma.wait` failure is fixed: `sxrv_viq` now
  clears `result_data[head]` on `dma.wait` completion, so a successful wait that reuses a queue slot
  returns zero instead of stale data. The pre-existing-failure note is obsolete and the bench's T8
  now passes.
* **`scripts/run_sim.sh` and `make check` failure propagation.** Every direct simulation invocation
  in the Makefile is wrapped by `scripts/run_sim.sh`, which streams the bench output and exits
  non-zero on a non-zero binary status, a standalone `FAIL` line, or a positive `errors=` count
  (`errors=0` does not fail). The clean, positive-`errors=`, standalone-`FAIL`, and non-zero-exit
  paths were exercised directly; `make check` now fails when a bench reports a failure instead of
  hiding it behind a `$finish` exit status.
* **`tb_sxrv_core`, T5d.** Every earlier matrix test in that bench asks the unit to *fault*. T5d
  issues a well-formed `vmmacc` (`vm = 1`, `fmt = MXF_INT8`, `tile = 5'd3`, `k = 8`) and requires the
  queue to empty and the unit's `perf_done` to move. Without the grant reaching the unit, the pass
  parks forever: no fault, correct arithmetic, and a wedged queue - a failure that no fault-based
  check in the file can see.

`make mx-elab` still lints the 32 x 32 shape, `make lint` is clean, and `make check` exits 0 with
every bench reporting `errors=0`.

## 16.19 The invariant: a committed version always exists

The last section gave the accumulator tile write a commit grant, and that closes the path where a
*store* was made permanent before it was safe. It does not close the one that matters more, and this
section is about the difference:

    I0  vmmacc acc0, load = 1, store = 0    acquire, keep it resident
    I1  vmmacc acc0, load = 0, store = 0    continue it in the shadow
    I2  vmmacc acc0, load = 0, store = 1    drain it

I0 retires. I1 runs and is squashed. Nothing in that sequence stores, so no gate on a store is
consulted - and yet I0's result, which the machine had already made architectural, is gone: I1
overwrote the shadow on its first k-step, and the kill then dropped the shadow it had overwritten. The
sentence to keep is not "a younger instruction must not commit early" but **an older retired
instruction's state must not be destroyed by a younger one**, and the rule that follows is an
invariant rather than a gate:

> For every architectural accumulator, at every instant, a complete and recoverable committed
> version exists somewhere.

A squash may therefore lose arithmetic. It may never lose state.

### 16.19.1 Three roles, one storage, and why that is the bug

The single `shadow_q` was doing three jobs with three lifetimes, and one destructively updated
register bank cannot serve all of them:

| role | lifetime | what may destroy it |
| --- | --- | --- |
| the pass's intermediate sums | one k-step | the next k-step |
| a retired resident pass's result | across instructions | **nothing** - it is architectural |
| the next pass's source operand | read at dispatch | the pass that reads it |

The middle row is the one that was missing. Every design that keeps the third and the first in one
place is forced to choose, per cycle, between "the recurrence's feedback" and "a value a trap may have
to restore", and there is no cycle where both are the same register.

`load = 0` is not "do not store"; it is "do not *materialize* now", and it commits exactly like a store
does. A retired accumulator may live only in a PE-local shadow, as a dirty line may live only in a
write-back cache, provided two things hold: a squash will not overwrite it, and the hardware can write
it back when something else needs the room.

### 16.19.2 Two slots, and where the second copy is not paid

Two PE-local slots are enough for one pass in flight: the committed version is in one, the working
version is in the other, and a commit is a pointer update rather than a 4 KiB copy.

The copy does not appear anywhere else either, and that is the part worth stating carefully: a pass
that continues a resident accumulator does **not** first copy the committed tile into the working
one. The FEDP already reads an accumulator operand (`c_i`) and produces `pe_d`; the first k-step reads
it from the committed slot and writes the working slot, and every later step feeds back from the
working slot. The first-step write also has to copy the element when it is outside the M/N tail
(`active_element` false), or the tail elements of the destination would keep whatever that slot held
before - which is exactly the way tail-undisturbed turns into tail-rotten.

With that, a resident pass costs its k steps and nothing else:

| schedule | cycles per resident pass, FP8, k = 8 |
| --- | --- |
| one shadow, write-back and reload around it | 72 |
| two shadows, separate copy stage | 9 |
| two shadows, first-step source select | **8** |

The cost is storage: one more 32 x 32 x 32-bit tile. At the Sky130 DFF calibration this repository
already uses (5.33 GE/bit) that is 32 768 bits, about 175 kGE; eight slots would be 229 376 bits and
1.2 MGE, which is why the count is a decision and not a knob. It is also why the number of shadow slots
and the number of *interleaved contexts* for hiding FEDP latency must not be confused: four contexts,
each able to hold an unpublished version, is four committed plus four speculative slots, not four.

### 16.19.3 `sxrv_mx_tilemap`: eight accumulators, two slots, one pending version

The bookkeeping is its own module, because allocation, publication, rollback and eviction are a state
machine with a small interface and no arithmetic, and a shadow bug that hides behind a correct dot
product takes a kernel and a debugger to find. `verif/tb_sxrv_mx_tilemap.sv` proves it without a
single FEDP.

The state is the location table of the review's §7, cut down to what one pass in flight needs:

```systemverilog
mx_tile_map_t map_q [8];   // {valid, dirty, loc}  loc in {SRAM, SHADOW0, SHADOW1}
logic         slot_hold_q [2];   // a slot is held by a committed version or by the pass in flight
tile_pend_t   pend_q;            // one pass: {acc_id, dst_slot, has_old, old_slot,
                                 //            old_promoted, preserve, store, idx, xid, ready}
```

and the protocol is four events with one handshake that can stall:

* **start** - `valid`/`ready`. The module answers where the base is (`base_shadow_o`/`base_slot_o`, or
  SRAM), allocates `dst_slot_o` (never a slot holding a committed version), and claims it immediately,
  because the block writes into it from the first k-step. A cold store (`store = 1`, base in SRAM)
  also claims a second `preserve` slot, because it is about to overwrite the only committed copy; no
  start is accepted in a kill cycle.
* **base_saved** - the block finished copying a cold store's old SRAM base into the preserve slot;
  the map promotes that slot to the committed old version before any store can begin.
* **done** - the working version is complete. It is *not* architectural.
* **commit** - `(idx, xid)` name the instruction and the pending version must be ready
  (`pending.ready || same-cycle done`); the mapping changes, and the working slot and the
  accumulator's previous committed slot (resident base or promoted preserve copy) are released in
  the same cycle. A commit names only a complete version: commit before done and a cold-store commit
  before promotion are simulation `$fatal`s.
* **kill** - the pending version and its destination slot are dropped. The mapping does not move: a
  resident accumulator keeps its old committed slot, a cold store before promotion keeps SRAM, and
  after promotion keeps the preserved old copy. A kill drops an unpromoted preserve slot but never
  the promoted copy.
* **evict** - `evict_valid_o` names a *committed* version that must go home before a start can be
  allocated; the caller drains it and pulses `evict_ack_i`. A kill does not cancel it, because a
  committed version going home is not speculative state.

Those rules are backed by RTL rather than prose. Commit wins over a same-cycle kill and over a
same-cycle done; the commit-ready requirement, cold-store promotion, and an unallocatable start
with no victim each have a `$fatal` assertion, and elaboration rejects `NTILES != 8` or `NSLOT != 2`.
The held-slot invariant names the mapping, the pending destination, and the pending preserve slot,
so a slot held by nobody - or held for an accumulator the mapping does not place there - is caught
rather than becoming a leak. Reset maps every accumulator as valid in SRAM; readback of a pending
version resolves to the committed mapping (old SRAM before promotion, preserved copy after), never
the partial destination. Finally, a partial M/N tail limits arithmetic only: `store = 1`
materializes every accumulator row before the map moves to SRAM and frees the slots, so a stale
home cannot survive behind a tail.

### 16.19.4 Residency stops being a legality property

The old decoder refused `load = 0` unless the shadow held that accumulator. It is a defensible rule
and it is the wrong freeze: it makes a program's legality depend on which shadow the microarchitecture
happened to keep, and it becomes untenable the moment there is an eviction, an OS context switch or a
second execution context.

The tile map can say the useful thing instead. A pass that did not ask to acquire and finds its
accumulator in SRAM is a **reload** (`auto_reload_o`), not an illegal instruction: the base is the
banked tile and the caller reads it. `load` keeps its meaning as "this pass re-acquires the
accumulator", and `store` keeps its meaning as "materialize it", and neither is a commit.

Wiring that through changes `sxrv_mxu`'s illegal-instruction rule and therefore three existing test
vectors (`D1b`, `E5`, and `D7`'s `tile = 4`), which is why it lands with the integration rather than
here: a test vector is an ISA statement, and an ISA statement should change in the commit that
changes the ISA.

### 16.19.5 What the bench establishes

**`tb_sxrv_mx_tilemap`, 10731 checks.** T3–T6 are the four scenarios the review names, each as a
sequence; T7/T8/T10 and T9 round out the protocol and counters; T11–T14 add the audit P0/P1 cases:

* **T3 (§2.1)** - I0 commits into slot 0; I1 reads slot 0 and accumulates in slot 1; the squash drops
  I1 and the mapping still says slot 0. The evidence that the committed version survived is not the
  mapping but the *next* pass: it still reads slot 0, which a mapping that survived onto a recycled
  slot could not answer.
* **T4** - the same with the squash after `done`: a complete-but-unpublished version is still not
  architectural, and a commit arriving afterwards for that `(idx, xid)` publishes nothing.
* **T5 (§2.2, §7.2)** - two accumulators resident, then a third pass that needs the second one's slot:
  the start is refused, `evict_valid_o` names acc1, a kill does not cancel it, the ack sends acc1 home,
  and the waiting start is accepted with the base it always had and the slot the write-back freed.
  acc0's mapping never moved, which is the check that one accumulator's eviction is not another's.
* **T6** - a store pass publishes SRAM and releases *both* slots; two cold acquires follow with no
  write-back, one into each slot.
* **T7/T8/T10** - the zeroed acquire reads no base; a `done` or a `commit` naming another instruction
  changes nothing; a `load = 0` pass on a cold accumulator reports a reload instead of faulting.
* **T9** - 7 publications, 5 rollbacks, 3 write-backs, each counted.
* **T11 (zero over resident)** - a zeroed acquire over a resident accumulator keeps the old version
  mapped while it runs, survives a squash, releases the old slot only on commit (a following cold
  acquire fits without eviction), and a zero-store over resident publishes SRAM and frees both slots;
  a cold zero-store still allocates a preserve slot and promotes its old base.
* **T12 (cold-store preservation)** - a cold store claims a preserve slot and destination, readback
  is SRAM before `base_saved` and the preserved old copy during pending, a resident store needs no
  copy, a kill after promotion keeps the preserved version, and a kill before promotion releases both
  slots and leaves the SRAM mapping.
* **T13 (protocol precedence)** - a same-cycle commit and kill publishes the committed version with no
  rollback; a same-cycle done and commit publishes directly; reloads are counted only for a cold
  `load = 0` pass; an idle kill counts no rollback.
* **T14 (repeated-eviction stress)** - 1024 pseudo-random operations over all eight accumulators
  against a reference model of the mapping, victim policy and all four counters. All eight
  accumulators are touched, eviction (≥32), reload and rollback paths are exercised, and mapping and
  counters agree with the model throughout and at the end.

`make drivers` reports 38 modules with one driver per signal, `make lint` is clean including the new
top, and `make sim-mx` runs the new bench in sequence with the rest of the matrix unit's.

**`tb_sxrv_mx_block`, 699 checks.** The block's bench carries the storage evidence the tile map
cannot: that a resident pass reads the committed slot on its first k-step and writes the other,
that `tile_o` and `perf_cycles_o` show the k-cycle cost rather than a hidden copy, that tail elements
are copied from the base on the first write, that a resident pass never reads the stale banked
tile, that a spill writes a committed slot home with no arithmetic and no completion, that a zeroed
acquire clears the destination and skips the load, that shadow row and column readback have the
same one-cycle registered latency as the SRAM path, and that a kill outside the store, or in the
gate, writes nothing and reports nothing. Added for the audit: a resident partial-tail store writes
every row of the tile (not just rows inside the M tail), a spill ignores the tail and writes the whole
tile, a cold preserve copy computes from the copied base with first-step forwarding and carries its
tail, zeroed cold preserve still saves the old base, `base_saved_o` pulses exactly once and is not a
level, a flush during `S_COPY` abandons the copy with no pulse/done and leaves SRAM untouched, and a
flush during `S_STORE` writes every row while suppressing completion. The observation counters are
checked exactly: FEDP-active cycles equal the fired k steps, operand stalls count the three withheld
beats and zero when unblocked, and retire-wait equals the measured gate park (zero on an early
grant). `tb_sxrv_mx_block` is the bench that makes the k-cycle resident-pass claim of §16.19.2 a
measurement rather than an assertion.

**`tb_sxrv_mxu`, 7952 checks.** The instruction-level bench now drives the retire publication
separately from the pre-retire store grant. `D1b`, `E5`, and `D7`'s `tile = 4` state the relaxed
residency rule; `E1`/`E2` expect shadow readback and the tile map's rollback of a killed drain;
`E6` withholds retirement and observes a pending version: the unit reports done without waiting for
retirement, refuses the next dispatch, ignores commits naming another `(idx, xid)`, publishes on
the matching retire commit, and drops a completed-but-unpublished version on a kill while the
committed slot survives. `E7` fills both slots and forces an eviction: the victim spills home,
the waiting pass is retried into the freed slot, and a kill during the spill lets the write-back
finish and acknowledge while aborting the waiting pass. `E2`/`E3`/`E4` were reconciled with cold-store
preservation: a killed cold drain leaves the old committed version visible in the promoted preserve
slot, so the following `load = 0` pass is a resident pass rather than an auto-reload, and cold
zeroed stores pay the preserve copy and expect `OP_CYCLES`. `F1`/`F2`/`F3` cover the commit gate and
`F1` checks that the park is counted by `perf_retire_wait_o`; `D1b` checks `perf_reload_o` counts the
auto-reload. `G` exercises all four store-retire windows (in `S_GATE`, after the first `S_STORE` row,
after the last row before done, after done before retirement) for a cold accumulator and a resident
one, requiring the old committed version to survive each. `H` runs 1024 interleaved random operations
over all eight accumulators against a reference model: fedp=3072 (exact 1024 × k), stall=0,
retire_wait=0, reload=462, evict=420, with every accumulator's final tile matching. `H2` measures 64
resident K-blocks on one accumulator: 192 block cycles (3 per pass vs 11 one-shot; 6 per op including
handshake), exact FEDP-active count, and zero reload/stall/retire-wait. `make sim-mx` ran six
benches at that point - 161 + 50 + 699 + 39 + 10731 + 7940 = **19 620 checks, 0 errors**; with
§16.20's bridge bench, §16.21's frontend bench and their additions the total is **19 821 checks, 0 errors**.

### 16.19.6 What landed, and what remains

All three implementation steps from the plan have landed:

1. **`sxrv_mx_block`: two slots, first-step forwarding.** `slot_q[NSLOT]` is two PE-local
   accumulator slots. A pass whose base is in a shadow (`base_shadow_i`) skips the load stage: the
   PE's `c_i` reads `slot_q[src_slot_i]` on the first k-step while the write goes to
   `slot_q[dst_slot_i]`, later steps feed back from `dst_slot_i`, and non-participating tail
   elements are copied from the base on that first write. `zero_i` clears `dst_slot_i` in the start
   cycle, and `spill_i` drains `src_slot_i` to the banked tile with no arithmetic and no done
   pulse. Shadow row/column readback is registered with the same latency as the banked tile, and a
   kill during `S_STORE` still finishes the drain without reporting completion.
2. **`sxrv_mxu`: pending version, retire commit, and eviction.** The unit instantiates
   `sxrv_mx_tilemap` with the eight-accumulator map and two slots. Its FSM adds `S_EVICT` between
   `S_START` and `S_RUN`: a start that cannot allocate raises the victim, launches a spill, waits
   for the block to go idle and `evict_ack` to clear the request, then retries the waiting pass;
   a kill during that drain lets the spill finish and aborts the waiting pass. A normal pass
   routes `auto_reload_o` into the block's load and gives the block the map's source and
   destination slots, acc id, base-shadow flag, and zero/spill controls. `disp_ready_o` and
   `busy_o` include the tile map's pending version and eviction request, so a second pass cannot
   overwrite a pending slot. Readback selects the shadow slot named by the committed mapping
   before the data arrives. The pre-retire grant remains the store release; the sequencer's new
   `ret_commit_valid_o`/`idx_o`/`xid_o` (`retire_fire && !retire_fault &&
   sxrv_commits_tile(retire_entry.op)`) is routed through `sxrv_core` and `sxrv_backend` and
   exported by `overlay/sxrv_cvxif_shim.sv` and patch `0004` for the SoC, where
   `verif/tb_sxrv_soc.sv` observes the publication. It is not gated by `flush_all`: a younger kill
   cannot cancel a retiring instruction's publication.
3. **The decoder's residency rule.** The old condition requiring `shadow_valid` and a matching
   owner for `load = 0` is gone. `zero` without `load` remains illegal, while a `load = 0` pass on
   an accumulator in SRAM is now a legal `auto_reload`, matching §16.19.4.
4. **Audit closure (P0/P1).** Slot ownership is split from `base_shadow_o`: a zeroed acquire over a
   resident accumulator keeps the old committed slot (`has_old`/`old_slot`), preserves it across a
   squash, and releases it only when the new version retires. A `store = 1` pass materializes every
   accumulator row regardless of M/N tails; a cold store first copies the old SRAM base into a
   preserve slot (`S_COPY`/`base_saved_o`), so pending readback and a kill in any store-retire window
   still see the old committed version. The tile map enforces commit-over-kill and commit-over-done
   precedence, an explicit commit-ready requirement, cold-store promotion, no start on a kill edge,
   eviction survival across a kill, and geometry/held-slot assertions. `sxrv_viq` clears
   `result_data[head]` on `dma.wait` completion, fixing the stale-slot T8 failure; `tb_sxrv_shim`
   T6, which had been passing on the same stale result slot by expecting a VFU constant for a wait,
   now checks the zero status and that the wait dispatches no unit. The Makefile's direct simulation
   invocations now go through `scripts/run_sim.sh` so bench failures fail `make check`. The DMA
   launch's pre-retire permission (§11.2 of the review) is closed by adding `OP_DMA2D` to
   `sxrv_needs_commit`, extending the head-only dispatch rule to a DMA launch, gating the
   `sxrv_backend` DMA start handshake on the `(idx, xid)` commit match and `!kill`, and tying the
   backend engine's `flush_i` off so a committed copy survives a younger redirect (§16.11.5);
   `tb_sxrv_sequencer` T21 and `tb_sxrv_core` T11b–T11d exercise the grant, wrong-path redirect,
   older-fault flush and committed-copy cases.

`make lint`, `make drivers` (47 modules, one driver per signal), `make mx-elab` (both 4 x 4 and
the 32 x 32 shapes, now including `sxrv_mx_feed` at N = 32), `make sim-core32` (the full 32 x 32
core acceptance run, 152 checks, 0 errors), `make overlay` (all five patches apply),
`make sim-shim` (64 checks, 0 errors), and `make soc-elab` (the patched CVA6 core, shim, backend
and `tb_sxrv_soc`) pass; `make sim-fpu` also passes with the shared memory linked into its core
build (42, 55 and 169 checks, 0 errors). `make sim-mx` runs the matrix benches with **19 821 checks, 0 errors**
(`tb_sxrv_mx_pe` 161, `tb_sxrv_mx_acc` 50, `tb_sxrv_mx_block` 699, `tb_sxrv_mx_operand` 39,
`tb_sxrv_mx_tilemap` 10 757, `tb_sxrv_mxu` 7 952, `tb_sxrv_vmrb` 132, `tb_sxrv_mx_feed` 31;
the last three and the tile-map addition are described in §16.20.2–§16.21.1). `make check` exits 0
with every bench reporting `errors=0`; `tb_sxrv_sequencer` is 200 checks, 0 errors after the
T8/T21 fixes and the T22–T25 DMA/VIQ/kill-priority tests, `tb_sxrv_core` is **171** checks, 0
errors after T11–T27, `tb_sxrv_core32` is 152 checks, 0 errors over T28–T46; `tb_sxrv_groupscore` is 56 checks,
0 errors, and the wrapper now propagates any bench failure into the make exit status.

## 16.20 The Vector–Matrix Register Bridge (VMRB)

The matrix accumulators are architectural state in their own pool (eight 32 x 32 FP32 tiles,
4 KiB each), separate from the vector register file. Moving a tile through memory to use it as
vector operands or to seed it from a vector result is an unnecessary round trip, and on the
wide vector register file it is also a bandwidth bottleneck. The Vector–Matrix Register Bridge
adds four explicit instructions that exchange a half-tile between the accumulator pool and the
VRF:

| encoding (custom-1, funct6 = 000000, reserved bits zero) | funct3 | fields | instruction | operation |
| --- | --- | --- | --- | --- |
| 0x2B | 100 | vreg = [11:7], acc_id = [17:15], half = [20], layout = [22:21] | `vmread.v` | committed accumulator half-tile or full 8 x 8 tile → VRF, optional fixed layout (0 native, 1 8 x 8 transpose, 2 query-major pack) |
| 0x2B | 101 | vreg = [11:7], acc_id = [17:15], half = [20] | `vmwrite.v` | VRF source → COW working accumulator half |
| 0x2B | 110 | acc_id = [17:15] | `vmzero.m` | allocate a zeroed accumulator working version |
| 0x2B | 111 | acc_id = [17:15] | `vmflush.m` | materialize the committed accumulator into its SRAM home |

The VRF field sits in the architectural `vd` position for all forms. `vmread.v` allocates a
fresh destination physical register and writes the whole half-tile; `vmwrite.v` names its VRF
source in the same field, which the decoder marks `reads_vd` and the renamer resolves to the old
physical mapping (the same convention as a store's `vs3`). `vmzero.m` and `vmflush.m` have no VRF
operand. The accumulator selector is read from the instruction word by `sxrv_mxu`, like
`vmmacc`'s `k`, `fmt` and `tile` fields, and the decoder zeroes `decoded_t.vs1`/`vs2`/`vd` for
matrix encodings so an immediate shape never becomes a bogus vector RAW dependency. The half
selector is bit 20, outside the funct3 field: bit 12 belongs to funct3 (100..111) and cannot
serve as an independent selector.

A 32 x 32 accumulator is 4 KiB; rows 0..15 and rows 16..31 are two 16 x 32 FP32 half-tiles of
2 KiB each, matching one SEW-32 LMUL=1 register at VLEN = 16384 and the 1024-bit matrix row port.
The bridge maps the row-major half-tile word index onto the block-interleaved VRF lane layout:
lane L owns `2*ELEMS` 32-bit words and each fill/drain window carries 16 FP32 words (8 granules at
ELEN = 64). At 32 x 32 and eight lanes this is two rows per lane and four fill/drain beats per
half-tile; at the four-lane simulation shape it is four rows per lane and eight beats. On the
reduced simulation tile the remaining destination words are zero-filled so the whole destination
register's readiness frontier is complete; at the die geometry no padding exists.

The optional fixed layout field is described and measured in report 21 §21.70.  Its zero
value is the original native mapping, so ordinary matrix operations keep the same encoding
and gearbox; mode 1 transposes every 8 x 8 block inside the selected half-tile; mode 2 reads
the full 8 x 8 tile (both halves, `half = 0`) and packs query-major element `8q+k = C[k][q]`.
The permutation is static fill-stage wiring over the existing staging buffer, not a generic
gather/slide, and it is legal only where the tile geometry admits it.

### 16.20.1 Lifetime, COW and the accumulator invariant

The bridge does not add a fourth kind of accumulator storage. `vmread.v` reads only the committed
mapping from `sxrv_mx_tilemap` — the shadow slot when resident, the SRAM tile otherwise — and
issues no AXI traffic and requires no `store = 1`. Its source is pinned for the duration: the tile
map's `pin_valid_i`/`pin_id_i` excludes both shadow slots and the SRAM home of the pinned
accumulator from eviction victim selection and reallocation, and the MXU does not accept another
matrix operation while the bridge owns the unit.

`vmwrite.v` and `vmzero.m` reuse the tile map's COW allocation protocol: a start with `store = 0`
claims a free destination slot (evicting or spilling an unpinned victim through the same block
spill path if necessary) while the committed version stays mapped in its old location. The bridge
writes the selected half-tile rows from its staging buffer into the work slot for `vmwrite.v` and
copies the *other* half from the committed source into the same work slot, so the unmodified half
is preserved without touching the committed version. `vmzero.m` writes zero rows to all `RM` rows
of the work slot. Neither writes SRAM. The tile map receives a matching done pulse when the working
version is complete and publishes it only on the sequencer's post-retire `ret_commit_valid_o`
publication: `sxrv_commits_tile` includes `vmmacc`/`vmwrite`/`vmzero`/`vmflush`, while
`sxrv_needs_commit` keeps the pre-retire grant strictly for stores, `vmmacc` drains and DMA
launches. A squash before retirement drops the pending work slot and leaves the committed mapping
untouched — the invariant of §16.19 holds through the bridge.

`vmflush.m` copies every row of the committed version from its shadow slot back to the banked SRAM
home through `sxrv_mx_block`'s idle bridge write port and then pulses the tile map's
`flush_done_i`, which atomically rewrites the map to clean `MXLOC_SRAM` and releases the shadow
slot. If the committed version is already in SRAM the operation is a no-op. A kill during the row
copy stops further writes and leaves the map pointing at the shadow version; a partially written
SRAM copy is not architectural because the mapping did not move.

The bridge shares the existing VRF fill/drain ports with HBLSU and HOLSU and the existing MXU
context/tile map with `vmmacc`. The backend serialises bridge operations against both memory units
at dispatch (`unit_gate`, and `disp_ready_o` carries the same gate so the queue never records a
dispatch the unit did not accept) so one owner exists on the fill/drain muxes at a time, and
`sxrv_viq` places bridge operations in the memory ordering class, serializes all matrix accumulator
operations (`sxrv_is_acc`) behind older matrix operations, and exempts matrix opcodes from R-type
vs1/vs2 RAW dependencies while keeping `vmwrite`'s `reads_vd` dependency on its source register.

### 16.20.2 Verification

* `verif/tb_sxrv_vmrb.sv` (142 checks) checks the decode map and predicates, then drives
  `sxrv_mx_bridge` at the exact 32 x 32 geometry: half-0/half-1 `vmread` gearbox ordering, the
  8-window full-register fill, `vmwrite` partial-half COW preservation of the other half, full
  `vmzero`, `vmflush` SRAM materialization and SRAM no-op notification, fill/drain backpressure,
  and kill abort with no completion or flush notification. B8b drives independent random per-lane
  fill readiness and requires every lane/window to be accepted exactly once with no duplicate and
  an exact destination; B8c holds one lane blocked for twenty cycles while the others accept once;
  B8d kills after partial acceptance and proves no further fills, no duplicate and a clean retry;
  B10 exercises all five bridge performance counters (clean transfer, fill stall, drain stall,
  preserve copy, flush copy, zero bytes).
* `tb_sxrv_mx_tilemap` adds T15 (pinned source is excluded from eviction victim selection) and T16
  (flush completion switches the map to clean SRAM and releases the shadow slot), for 10 757 checks.
* `tb_sxrv_mxu` adds Z (vmzero allocation, pending kill rollback, retire publication, and the
  bridge busy/byte/stall counters visible at the MXU) for 7 988 checks.
* `tb_sxrv_core` T12 exercises the full instruction path at the reduced 8 x 8 simulation geometry:
  `vmwrite` half-0 and half-1 with COW preservation, `vmread` with no AXI traffic, `vmzero` clearing
  both halves, `vmflush` moving the committed shadow to SRAM, retirement publication and the tile
  map state. T13 runs a partial-`vl`, tail-agnostic `vadd` producer into `vmwrite`, T14 runs a
  concurrent `vmread`/`vadd` writeback collision and a matrix -> RVV -> matrix round trip, and T15
  measures the fused DMA -> GEMM-shaped pass -> RVV epilogue -> store path described below.
* `tb_sxrv_sequencer` T22–T24 pin the DMA/VIQ closure: a completed `dma.wait` keeps its completion
  bit across a kill until retirement, a re-issued wait consumes it, a faulting `dma.wait` with a
  nonzero destination traps with cause/tval and acknowledges a non-writing result, and slot reuse
  clears stale flags/vstart. With the T8/T21 fixes the bench is 195 checks, 0 errors.
* `tb_sxrv_groupscore` adds checks for a memory producer whose frontier reaches the top of the
  register without a lane `done_o` pulse, and for the explicit `fill_finish` completion of a
  producer that never reaches full; the bench is 56 checks, 0 errors.

### 16.20.3 Backpressure, fixed-register semantics, DMA/VIQ closeout and measurement

**Fill acceptance mask.** `sxrv_mx_bridge` used to assert `fill_en_o` to all lanes for the current
window and advance only when every lane was ready. With per-lane readiness that is not idempotent:
a lane whose ready arrives early remains enabled while another lane stalls, and could accept the
same window more than once. The bridge now keeps `fill_pending_q`, initialised to all lanes on
entry to `ST_FILL` and to each new window. `fill_en_o` is exactly that pending mask, and a lane is
removed on the cycle it accepts. `ST_FILL` advances only when every pending lane has accepted, so
the VRF write count and readiness frontier are exact under independent or stalled lane readiness.
The destination register is not written again for an accepted window, and a kill clears the pending
mask with the rest of the transfer.

**Fixed whole-register transfer and partial-`vl` readiness.** `vmwrite.v` is a fixed half-tile
transfer whose geometry is independent of `vl` and the tail policy: the source must be readable for
the selected half-tile across the lanes/windows the transfer reads, not merely for the handled
value(s) of a partial-`vl` producer. The original VFU started only lanes with a non-empty walk
(`walk[l] != 0`). Under `vta = 1` and `vl` below the lane count those lanes never started, so their
readiness entries never cleared/finished; a later full half-tile drain could wait forever on a
slice whose producer had never started. `sxrv_vfu` now starts all lanes on every supported operation
and marks every lane active; a lane with zero walk completes in one cycle without touching the VRF.
T13 verifies the all-lane start vector and the partial-`vl` `vadd -> vmwrite -> vmread` result. The
transfer remains fixed-geometry at the die shape (a half-tile is the complete SEW-32 register); on
the reduced simulation tile `vmread` zero-pads to the full register and `vmwrite` drains only the
windows holding the half-tile words, which is why T15's byte counter differs from a die run.

**DMA/VIQ closure.** Three issues found in review are fixed. (1) `sxrv_sequencer` now drives
`fault_valid_o` from `retire_fire && retire_fault`, including operations with `wb = 1`, so a
faulting `dma.wait` with `rd != x0` delivers its precise fault; `result_we_o` is
`wb && !retire_fault`, so the same wait still returns a result transaction for the scoreboard but
cannot write a scalar register. (2) `sxrv_viq` no longer pulses `dma_ack_o` when a wait merely
completes at the head. The acknowledge is combinational on `retire_valid_o && retire_ack_i` for a
dmawait entry, so a squash before retirement leaves the completion/fault bit set for a re-issued
wait, and the tag is consumed only when the wait retires. (3) Push clears every per-slot result
field (`data`, `flags`, `fault`, `tval`, `cause`, `vstart`); wait completion sets `cause` to zero on
success and explicitly clears flags/vstart, so a reused slot (fence, vsetvl, wait) cannot inherit a
previous tenant's status. The seed/pipeline data-side DMA fixes remain as recorded in §16.11.

**Memory-producer readiness entry.** T15 exposed a readiness-live-set leak that the earlier core
tests stopped just short of exhausting: a memory producer (load, gather or bridge fill) had a
`fill_start_i` allocation but no lane `done_o` finish, so its slot stayed occupied after its
physical destination was renamed away. `sxrv_groupscore` now frees an entry when an in-order write
reaches `CW_FULL` as well as on `finish_i`. Queries see a whole register with no entry through
`started_q`, and a per-lane fill or bridge transfer no longer consumes a live-set slot forever;
`tb_sxrv_groupscore` pins the new rule at 56 checks.

### 16.20.4 Kill priority and long-running partial readiness

**Kill wins over retirement.** The review's same-cycle `flush_all`/`retire_valid`/`result_ready`
race is closed by one rule: `retire_ack` includes `!flush_all`, and `result_valid_o` is gated by
`!flush_all` while `fault_valid_o`, `ret_commit_valid_o`, the RAT/VCSR commits, `fflags` and the
DMA acknowledge all derive from `retire_fire`. A flush on the cycle a scalar result would handshake
therefore suppresses the result transaction, the DMA ACK and tile publication together, empties the
VIQ and preserves the DMA completion bit for a later wait. `tb_sxrv_sequencer` T25 stages exactly
that race (completed `dma.wait` with `rd != x0`, `result_ready = 1`, `flush = 1`), observes
`result_valid` deassert, no result event, no DMA ACK and no fault, then re-issues the wait and sees
it retire and consume the tag; the sequencer bench is 200 checks.

**Every memory completion releases its readiness entry.** The earlier free-on-full rule cannot
release a memory producer whose frontier never reaches `CW_FULL` - a partial gather, a masked load
with few selected elements, or any shape whose completion is handled by the memory unit rather than
a lane. `sxrv_backend` now remembers the `(fu, pr_dst)` of every dispatched HBLSU/HOLSU/vmread
operation and sends `fill_finish_i`/`fill_finish_pr_i` to the VFU/lane/groupscore on the cycle that
unit completes. `sxrv_groupscore` frees the entry and marks the register whole on that pulse as
well as on a lane `finish_i` or `CW_FULL`. T18 at the core level exercises four consecutive
tail-undisturbed loads (`vl = 1`, `vta = 0`), a masked load selecting only elements 0..3 of an
8-element vector through v0, a partial gather of four selected elements, and a 48-deep sequence of
partial loads all renaming the same destination (2.4x the 20-slot live set). Each shape returns
the lane live-set occupancy to zero, the 48-deep run restores the free list, and the selected data
is checked; `tb_sxrv_groupscore` adds the explicit partial `fill_finish` case for 56 checks.

**Bridge observation counters.** `sxrv_mx_bridge` exports cumulative counters through `sxrv_mxu`,
`sxrv_backend` and `sxrv_core`:

| counter | meaning |
| --- | --- |
| `perf_bridge_busy_o` | cycles `busy_o` is high (active transfer plus completion pulse) |
| `perf_bridge_fill_stall_o` | cycles in `ST_FILL` with at least one pending lane not ready |
| `perf_bridge_drain_stall_o` | cycles in `ST_DRAIN` waiting on a window request/response |
| `perf_bridge_copy_cycles_o` | cycles in the preserve-copy (`ST_CP_ROWS`) and flush (`ST_FL_ROWS`) row phases |
| `perf_bridge_lsu_conflict_o` | cycles at the backend dispatch gate where a valid LSU or bridge offer is blocked by the other owner |
| `perf_bridge_bytes_o` | bytes accepted over the VRF fill/drain ports (`FILL_BYTES` per accepted lane/window) |

They are reset only by `rst_ni`; a kill does not erase what already happened. At the die shape one
half-tile is 2 048 bytes, so a `vmread` or `vmwrite` moves 2 048 bytes. At the 8 x 8 core geometry
the architectural register is 1 024 bytes, so `vmread` fills that whole destination while `vmwrite`
drains only the 128-byte half-tile windows; T15's 2 176-byte measurement is two `vmread` fills
(2 048) plus one `vmwrite` drain (128).

**Fused-path benchmark skeleton (T15).** T15 measures a DMA copy and wait (tag 6), the RVV
epilogue `vmread -> vadd -> vmwrite`, and a final `vmread -> vst32` store, all back-to-back with the
issue queue kept full. The accumulator was seeded by `vmwrite` and the epilogue result is checked
element for element through the round trip. Measured at the reduced geometry: **122 cycles total,
bridge busy 43 cycles, 2 176 bytes, 5 copy cycles, 0 fill stalls, 4 drain stalls, 0 LSU conflicts**.
The matrix pass is no longer part of T15 because strict production mode refuses a `vmmacc` with no
READY panel pair; §16.21 lands the shared DMA/vector backing memory, the operand frontend and the
real `DMA -> A/B panel -> GEMM -> epilogue -> store` acceptance test (T17), so T15 remains only the
fused epilogue/control-path baseline.

## 16.21 Matrix operand streaming frontend

### 16.21.1 Shared DMA/vector backing memory (stage 1)

The small core testbench used two separate `sxrv_axi_ram` instances for the vector LSU and the
DMA, which made a cross-master copy impossible to test. It now instantiates one two-port
`sxrv_soc_mem` (both ports 512 bits, 64-bit back-door preload/peek) at base zero; `poke64` and
`poke64dma` address the same bytes. T16 verifies a DMA write read by a vector load, a vector store
read by a DMA copy, a `dma.wait`-ordered transfer, and concurrent DMA and vector accesses on the
two AXI ports (4 checks). No cache-coherence layer is introduced; the testbench-level shared RAM is
explicitly the stage-1 model the review asked for.

### 16.21.2 The operand frontend and its DMA destination adapter (stage 2)

`rtl/sxrv/sxrv_mx_feed.sv` is the adapter between `sxrv_dma`'s byte-strobed write beats and the
MXU's two operand panel stores. A DMA descriptor aimed at the expanded panel window
(`0x4000_0000 .. 0x4000_0FFF`) or the packed window (`0x4000_1000 .. 0x4000_1FFF`) is routed away
from the AXI write queue by `sxrv_dma_axi`'s `PANEL_DST` tap; the offset decodes four 1 KiB buffers
by `{operand, panel}` in bits [11:10]. Expanded rows select the K-step by row offset and assemble
complete N-word rows from one or more byte-strobed beats (wide beats zero-pad; narrow beats
accumulate through a row buffer). Packed INT8 rows accumulate one contiguous byte stream and the
feed expands each byte into a separate N-word panel step (one live byte in the low byte of each
32-bit word) during the commit cadence, reducing external operand traffic 4x while keeping the
internal 32-bit operand-store interface unchanged. `start` opens a panel, `commit` publishes it on
the DMA's final write beat (or the last expanded step), and an error or fault pulse aborts the fill:
the store's FILL state is dropped and no incomplete panel is ever published. The DMA's `mem_idle`
waits for the adapter's commit/expansion, so `dma.wait` sees the panel only after it is READY.

The state table is explicit per operand/panel buffer: **FREE** (producer may open), **FILLING**
(producer only), **READY** (MXU claimant may claim), **ACTIVE** (MXU pass owns it), **RELEASE**
(one cycle after the unit releases, then FREE). The MXU exposes separate A and B write ports,
separate epochs, `op_abort_i`, strict-panel mode, explicit panel selection in instruction bit 20,
and claim/release/cancel sideband. `last_panel` moves only once both operands of a panel are READY;
production strict mode instead selects the explicitly encoded panel. In the backend the release is
automatic at the matching post-retire publication (`ret_commit_valid_i`), while a killed
speculative consumer emits a cancel that returns ACTIVE to READY without releasing the producer's
panel; the standalone MXU bench leaves strict mode and auto-release off so its existing tests keep
their legacy contract. Critically, a pipeline flush no longer feeds the operand store's fill-kill
input (`op_store_flush = op_abort_i` only): DMA producer lifetime is independent of speculative
Matrix consumer kill, and global reset clears all state. `sxrv_dma` validates panel descriptors at
decode (`panel_ok_f`): expanded panels require whole rows of `4*PANEL_WORDS` bytes, matching
destination stride, 1..8 rows at a 1 KiB buffer base; packed panels require one contiguous transfer
of a multiple of `PANEL_WORDS` bytes (1..`MAX_STEPS*N`) at a buffer base; illegal descriptors fault
before any beat. The DMA also exports `wr_last_o` and `fault_pulse_o`; `sxrv_dma_axi` exports the
tap and `sxrv_backend` wires it to the feed and the MXU.

`verif/tb_sxrv_mx_feed.sv` (**31 checks**) drives N = 8, KM = 8, 8-byte beats with two real
operand stores attached and proves: a four-step A panel assembled from 16 partial beats commits at
epoch 1, length 4 with exact data; the same for B; claim moves both operands READY -> ACTIVE, an
active panel refuses DMA beats until release, cancel returns ACTIVE to READY with the committed
panel intact and a replay claim succeeds, and release passes through RELEASE to FREE; an error
mid-fill aborts without commit and a clean refill succeeds; panel 1 can be ACTIVE while panel 0 is
refilled and committed; and a four-beat packed stream in the +0x1000 window expands into four
steps of eight live low bytes with exact data. The feed is also elaborated at N = 32, BYTES = 64 in
`make mx-elab`.

### 16.21.3 Real GEMM acceptance and double-buffer overlap (stage 3)

**T17, real path.** Two DMA descriptors pack a 4-step INT8 A panel (K-major, one live byte per
32-bit word) into the A panel window and a B panel into the B window. The feed commits both panels
(sub-check via its panel-state outputs and commit count), `vmmacc` with `k = 4`, `acc_id = 3`,
`load = store = 1` computes the real 8 x 8 product, `vmread` reads both halves into RVV, an RVV
SEW-32 `vadd` adds 5 to every result word, and `vst32` stores both halves into the shared memory.
All 64 result words match an independent integer matmul: this is a real
`DMA -> A/B panel -> GEMM -> RVV epilogue -> Store` path, not the T15 placeholder.

**T19, overlap.** Panel 0 is READY while the DMA starts an A-panel-1 copy without waiting and a
`vmmacc` on panel 0 is issued behind it. The DMA and MXU are observed busy simultaneously for
**19 cycles**, after which A panel 1 is READY and B panel 1 is still untouched (then B panel 1 is
filled and the pair consumed to leave the bench clean). This is the double-buffer ownership rule
working in the real core.

**T20-T24, producer/consumer lifetime closeout.** T20 injects a one-cycle pipeline redirect while a
committed DMA panel fill is on the first, middle and last row; the fill survives, commits READY and
the following `vmmacc` consumes it, with no producer abort. T21 drives four illegal panel
descriptors (short row, rows > 8, misaligned/non-buffer base, packed length not a multiple of N):
each faults at `dma.wait` with cause 2 and the tag as tval, publishes no panel, and never hangs.
T22 proves strict mode: a missing B panel faults precisely (leaving A READY and unreleased), k
above a panel's valid length (`len = 2`, k = 4) faults without disturbing the panels, and the same
pair at k = 2 executes and releases. T23 loads both panel pairs READY and consumes explicit panel 0
first, observing panel 1 remain READY until its own explicit vmmacc. T24 kills a speculative
consumer as soon as it claims panel 0; the feed returns the pair to READY, the replay claims and
consumes the original panel with no new DMA, and commits stay unchanged.

**T25, sixteen resident store=0 K-blocks.** Sixteen blocks ping-pong panel 0/1, each pair refilled
by DMA and consumed with `load = 1` only on the first acquire and `store = 0` on all sixteen,
followed by `vmread -> vadd -> vst32`. All 64 result words match `sum_{i=0..15} A_i B_i`. Measured:
**1 406 total cycles, 72 MXU block cycles, 64 FEDP-active cycles (16 x k=4), 0 auto-reloads, 0
DMA/MXU overlap cycles, 0 feed stalls, 4 096 useful DMA write bytes, 2.91 effective MAC/cycle**;
the expanded row format moves 50% useful bytes on the DMA bus (4 096 useful of 8 192 beat bytes).
The 0 overlap is because this correctness test waits for each panel pair before issuing its
`vmmacc`; T19 owns the overlap measurement.

**T26, packed INT8 vs expanded differential.** The same matrices are delivered in the expanded
window and as a packed byte stream in the +0x1000 window; the feed expands each packed byte into
the internal 32-bit word representation. Both GEMM results equal the independent matmul and each
other, while operand DMA write bytes fall from **256 to 64 (4x)**. `tb_sxrv_mx_feed` group F also
checks multi-beat packed expansion at N = 8 / 8-byte beats.

**T27, steady A/B ping-pong and random AXI backpressure.** Sixteen resident `store = 0` K-blocks
ping-pong explicit panel 0/1; the program issues the next pair's DMA A and B descriptors before the
current `vmmacc`, then waits for and acknowledges both next tags (A tag 0 and B tag 1) and fences
before the next pass. All 64
result words match `sum_{i=0..15} A_i B_i`. Measured: **815 wall cycles, 49 steady done-to-done
cycles/block, 64 block-active cycles (4 per resident block), 704 DMA-busy cycles, 384 MXU-busy
cycles, 360 overlap cycles (93% of MXU-busy time), 0 feed stalls, 4 096 useful DMA bytes, 64
FEDP-active cycles**. A second phase drives an 8-block ping-pong through a pseudo-random channel
enable wrapper that stalls both AXI ports on AR/R/AW/W/B; it records **49 stall cycles, 845 wall
cycles, 191 overlap cycles across 400 DMA-busy and 233 MXU-busy cycles**, raises no fault and
preserves all 64 result words. In both runs the 4 cycles/block of resident arithmetic are hidden
under the next panel-pair DMA: the interval is DMA/control limited (~49 cycles/block vs ~44
DMA-busy cycles/block), not the sum of DMA and MXU time.

**T28, full 32 x 32 core-level end-to-end.** `verif/tb_sxrv_core32.sv` instantiates
`sxrv_core #(.N_LANES(8), .ELEMS(32), .MX_N(32))` — VLEN = 16 384 bits and the real 1 024-FEDP
block — with the shared vector/DMA memory. Its program runs a zeroed accumulator acquire, two
expanded A/B panel fills (four K-steps of 32 words = 128 B rows, two 64 B beats per row through
the feed's row assembler), a `vmmacc.k32` INT8 pass with `k = 4`, two full-register 2 KiB
`vmread` half-tiles, SEW-32 `vadd` +5 epilogues and two `vst32` stores. All **1 024 result words**
match an independent integer matmul; panels commit READY and release at retirement; FEDP-active
= 4; bridge fill bytes = 4 096 (two full registers), bridge busy = 80 cycles, 11 dispatches and
`perf_elem = 512` for the full half-tile vector operations. The T28 segment reports **11 checks,
0 errors** (4 306 simulated cycles including the back-door preload); the same `make sim-core32`
binary now also runs T29–T32 below (152 checks after T33–T46) and reports 0 errors, outside
`make check` because the 32 x 32 build is ~394 MB of generated C++ and minutes of compile time.

**T29, 32 x 32 packed INT8 differential.** The same A/B matrices are delivered in the expanded
window as 4 rows × 128 B = 512 B per operand and in the packed +0x1000 window as a contiguous
4 K-step × 32 byte = 128 B byte stream per operand; the feed expands each byte into one 32-bit
word. Two k = 4 GEMMs (accumulators 1 and 2) with full 2 KiB half-tile `vmread` / SEW-32 `vadd` +5
/ `vst32` epilogues both match the independent 1 024-word reference; panels commit READY and
release at retirement, the two bridge fills move 4 096 bytes each, and DMA useful bytes fall from
**1 024 to 256 (4x)** with no abort or fault. **12 checks, 0 errors.**

**T30, 32 x 32 A/B double-buffer steady ping-pong.** Sixteen resident `store = 0` K-blocks
accumulate 16 independent A_i (32 × 4) and B_i (4 × 32) pairs over explicit panel 0/1, with the
next pair's 64 B-aligned descriptor pair issued before the current `vmmacc`, waits on both next
tags (A tag 0 and B tag 1, each acknowledged) and a fence before the next pass; all 1 024 result
words match `sum_{i=0..15} A_i B_i`.
Measured clean after the shared read-port/burst, bypass and fast MXU improvements of
§16.21.5–§16.21.7: **844 wall cycles, 51 steady done-to-done cycles/block, 64 block-active
cycles (4 per K-block), 736 DMA-busy cycles, 396 MXU-busy cycles, 375 overlap cycles (94% of
MXU-busy time), 0 feed stalls, 16 384 useful DMA bytes (16 × 1 024), 64 FEDP-active cycles,
0 reloads**;
all four panel buffers are FREE afterwards. A random-backpressure phase gates all five channels of
both AXI ports pseudo-randomly over the same 16 blocks: **178 stall cycles, 982 wall cycles, 60
steady cycles/block, 64 block-active cycles, 874 DMA-busy cycles, 463 MXU-busy cycles, 442
overlap cycles, 0 feed stalls, 16 384 DMA bytes, 64 FEDP-active cycles**, all 1 024 result words
exact, no fault and no reload. The arithmetic (4 cycles/block) is hidden under the next panel-pair
DMA; the ~71-cycle clean interval sits just above the ~66-cycle average DMA busy time, so the loop
is DMA/control limited rather than the sum of DMA and compute. **22 checks, 0 errors.**

**T31, 32 x 32 packed A/B double-buffer.** The same sixteen-block double-buffer loop is repeated
with every A_i and B_i delivered from the +0x1000 packed window as a 128 B stream and expanded
into the idle panel while the other panel computes, again waiting and acknowledging both tags per
block. All 1 024 result words still match the same `sum_{i=0..15} A_i B_i` reference; panels are
freed, no auto-reload or fault occurs, and the DMA useful bytes are **4 096 (16 × 256)** against
16 384 for the expanded T30 loop. Measured after §16.21.8: **652 wall cycles, 39 steady
cycles/block, 64 block-active cycles, 544 DMA-busy cycles, 306 MXU-busy cycles, 285 overlap
cycles (93%), 0 feed stalls, 64 FEDP-active cycles**. **11 checks, 0 errors.** This closes the two features together,
not only in isolation: packed refill of one panel overlaps consumption of the other at the full
32 × 32 die geometry.

**T32, K = 8 packed comparison and fixed-overhead fit.** The same sixteen-block packed double-buffer
loop is repeated with k = 8 words: 256 B per operand, 512 B per pair, eight feed-expansion steps
(maximum `KM = 8`) and 128 FEDP-active cycles. All 1 024 result words match the independent
`sum_{i=0..15} sum_{s=0..7} A_i[m,s] B_i[s,c]` reference. Measured after §16.21.8: **752 wall cycles, 45 steady
cycles/block, 128 block-active cycles (8 per K-block), 640 DMA-busy cycles, 355 MXU-busy cycles,
330 overlap cycles (92%), 0 feed stalls, 8 192 useful DMA bytes (16 × 512), 128 FEDP-active
cycles**, 0 reloads and all four buffers free. The two packed points give a controlled fit
`T_block(K) ≈ T_fixed + K·T_step`: `49 = T_fixed + 4·T_step` and `65 = T_fixed + 8·T_step` yield
**`T_fixed ≈ 33 cycles/block` and `T_step ≈ 4 cycles`**. Since each K-step adds 64 B of packed
pair payload, the marginal delivery rate is **64 B / 4 cycles = 16 B/cycle**, against the
64 B/cycle ideal of a full 512-bit single channel. The fixed term dominates at both K = 4 and K = 8
(33 vs 4/8 ideal compute and load cycles per block): the two descriptor launches/fetches, two
waits, fence and VIQ/DMA scheduling are now the measured target of the DMA-frontend refactor.
**11 checks, 0 errors** (67 checks at that stage; 152 after T33–T46).

The review's T27/T28 validation items, the 32 × 32 packed INT8 and A/B double-buffer validation, and
the first K = 4 vs K = 8 performance comparison are therefore closed: T29/T31/T32 exercise packed
delivery at 32 × 32, T30/T31/T32 exercise A/B double buffering clean, under random AXI backpressure
and combined with packed refill, and every result word is checked. No open validation item remains
for these paths. The measured K = 4/K = 8 fixed cost of ~33 cycles per block, and the ~16 B/cycle
marginal packed rate, are the evidence for the next DMA-frontend step (descriptor prefetch/command
queue or a matrix-stream descriptor with group completion). The reduced 8 × 8 byte figures (128 B
half-tile, 1 024 B register; 2 176 B for T15's two fills and one drain) must not be scaled linearly
to the 32 × 32 target; T28–T32 now measure the 32 × 32 geometry directly (2 048 B half-tile, two
2 KiB `vmread` fills = 4 096 B, 16 × 1 024 B expanded vs 16 × 256 B packed panel traffic, bridge
busy 80 cycles for the T28 two-half epilogue).

### 16.21.4 Matrix stream: one descriptor, hardware A/B production, and a group wait

**What it is.** The first matrix-stream architecture lets software describe a complete
stream of A/B panel blocks once and consume it with `vmmacc.s` instructions that name a
3-bit group tag. The producer hardware, not the program, walks the blocks and alternates
the two physical panel pairs; software issues one `vmmacc.s` per logical block and a single
`mxstream.wait` at the end, with no per-block `dma.2d`, `dma.wait` or `fence`.

The instruction encodings reuse the existing custom-1 space with bit 31 set:

* `mxstream.start` is custom-1 `dma.2d` with bit 31 = 1, group tag in bits `[30:28]` and
  the descriptor pointer in `rs1`. Its 32-byte memory descriptor reinterprets the DMA
  layout: `a_base[63:0]`, `b_base[127:64]`, `a_stride[159:128]`, `b_stride[191:160]`,
  `blocks[207:192]`, `k_steps[26]`, `k_last[27]`, `format[226:224]`, `flags[29]`,
  matching tag `[30]` and `first_panel[31] bit 0`. The validator accepts packed INT8 (4)
  or packed FP8 E4M3 (3), requires 64-byte-aligned bases/strides, `flags = 0`,
  `k_steps/k_last` in 1..8, matching descriptor/start tags, non-overflowing addresses and
  one active stream. The feed expands one packed byte into the low byte of each 32-bit
  operand word, which feeds both the exact INT8 path and the FP8 FEDP path (upper bytes
  decode as FP8 zero); `verif/tb_sxrv_diff.sv` exercises the FP8 stream through the full
  online-Softmax integration (reports/21 section 21.42).
* `mxstream.wait` is custom-1 `dma.wait` with bit 31 = 1 and the group tag in bits
  `[30:28]`. It is completed at the VIQ head without dispatch, and its group slot is
  acknowledged only on retirement, through a separate `mxwait_ack` signal rather than the
  ordinary DMA completion bitmap.
* `vmmacc.s` is custom-1 `vmmacc` with bit 31 = 1 and the group tag in bits `[30:28]`. The
  VIQ holds the candidate, never the MXU, until the group's expected logical block pair is
  READY; on dispatch it overwrites instruction bit 20 with the panel id selected for that
  consume sequence, so the MXU's existing explicit-panel path is unchanged.

**Producer and group manager.** `sxrv_mx_stream` fetches the descriptor through a new
auxiliary port on `sxrv_dma`/`sxrv_dma_axi` (descriptor-only fetch and synthetic-descriptor
execute, neither touching the software DMA tag bitmap), validates it, and generates one
packed A descriptor followed by one packed B descriptor for each block. It waits until the
target physical panel pair is FREE before starting a block, so the producer paces itself
against consumer retirement without software waits. Each fill's tag, generation,
block sequence and K travel through `sxrv_mx_feed` metadata latched per physical buffer.
`first_panel ^ block_seq[0]` picks the physical pair.

`sxrv_mx_group` owns the 8-entry group table. Allocation increments a per-tag 8-bit
generation, blocking ABA after a 3-bit tag is recycled. Pair readiness compares both A and
B panel READY states and their metadata tag/generation/block sequence/K against the
descriptor's expected block and K (`k_steps`, or `k_last` on the final block). A READY
buffer whose identity or K does not match is a precise consumer fault (cause 2), not an
indefinite hold; an exhausted sequence (`consume_seq >= blocks`) faults precisely too.
Producer A/B bus errors record `fault_seq`, `fault_operand`, `fault_cause = 7` and the
source address, and fault the consumer or wait at the exact failing block. `consume_seq`
advances only on a successful stream-consumer **retirement** — not dispatch, MXU done or
kill — so `store = 0` still consumes and releases, a killed speculative consumer returns
the panel pair to READY for replay, and panel ownership survives until retirement. A wait
with `consume_seq < blocks` faults immediately (INCOMPLETE_GROUP, cause 2) instead of
deadlocking; a wait on a failed group reports the producer's cause; a wait that completes
at the head but is killed before retirement does not clear the group. An occupied-tag or
active-stream start faults immediately rather than waiting.

Abort/wait cleanup is a level (`cleanup_q`) that stays asserted until the producer has no
fill in flight and all four panels are FREE; it clears READY state and metadata in both the
feed and `sxrv_mx_operand` (a new `clear_ready_i` path) so an in-flight fill cannot publish a
stale READY panel after its group slot has gone. The group's active view masks the slot
being cleared on the retirement edge, letting the producer return to IDLE in time for a
back-to-back start on the next cycle. The CVA6 overlay shim ties the group status zero until
the SoC has a path to the backend group manager; the standalone core exercises the full
feature.

**T33–T46 acceptance (`verif/tb_sxrv_core32.sv`, 85 checks; 152 total).**

* **T33 basic stream (16 blocks, K = 4).** One packed descriptor, one `mxstream.start`, 16
  `vmmacc.s` store=0 resident passes with no per-block waits/fences, one `mxstream.wait`.
  All 1 024 result words match `Σ_{i=0..15} A_i B_i` plus the RVV +5 epilogue; FEDP = 64,
  DMA bytes = 4 096, reloads = 0, feed stalls = 0, panels free and generation advanced.
  Measured after the stream optimisations (§16.21.5–§16.21.8): **171 wall cycles, 9 steady
  cycles/block** (T31 explicit double-buffer is 652/39), 64 block-active cycles, DMA busy
  135, MXU busy 96, overlap 90 cycles (93%), **383.0 MAC/cycle** and 44.4% steady FEDP
  utilisation (37.4% over total wall).
* **T34 first_panel/k_last.** `first_panel = 1` and a final block with `k_last = 2` (three
  K = 4 blocks plus one K = 2 block): 14 FEDP cycles, 896 DMA bytes, parsed fields and all
  1 024 result words checked; 59 wall cycles after paired-step unpacking.
* **T35 K = 8 stream and fixed-overhead fit.** The same 16-block loop at K = 8 after the
  stream optimisations: **255 wall cycles, 14 steady cycles/block, fixed estimate 4
  cycles/block** versus 33 in T31/T32, 128 FEDP, 8 192 packed bytes, 150 overlap cycles,
  all 1 024 words exact; 513.7 MAC/cycle, 57.1% steady FEDP utilisation (50.2% over total
  wall) and the 4-K-step difference from K4 is 5 cycles = **51.2 B/cycle** marginal packed
  delivery.
* **T36 random AXI backpressure.** Eight blocks under pseudo-random backpressure on all
  five AXI channels of both ports: 17 stalled channel cycles, 2 437 wall cycles, all result
  words exact, no fault or deadlock.
* **T37 early/incomplete wait.** A wait issued before any consumer reaches the head and
  faults INCOMPLETE_GROUP (cause 2, group tag in `tval`); cleanup frees the group and any
  in-flight fill without deadlock.
* **T38 consumer kill and replay.** A `vmmacc.s` killed after claiming panel 0 returns the
  pair to READY, leaves `consume_seq` unchanged and the group allocated; replay plus the
  remaining block completes with the preserved data.
* **T39 K/format mismatch.** A consumer with the wrong k, and one with the wrong format,
  each fault precisely with cause 2 and the instruction word in `tval` before dispatch, with
  no consume and full cleanup.
* **T40 overconsume.** A third `vmmacc.s` on a two-block stream faults precisely (cause 2)
  after exactly two consumes; the group and panels are cleaned.
* **T41 start conflicts and descriptor validation.** Unaligned descriptor pointer,
  occupied-tag start (faults without waiting and leaves the active stream intact and able
  to finish), descriptor tag mismatch and nonzero flags all fault precisely and leave no
  stale group or panels.
* **T42 tag reuse and back-to-back start.** Two streams reuse one 3-bit tag with the second
  start queued directly behind the first wait: generation advances twice, no spurious busy
  fault, and the second stream's distinct data — not stale panels — matches the reference.
* **T43/T44 A/B producer bus faults.** Out-of-memory source reads fault at cause 7 with the
  precise `fault_seq`/`fault_operand`/address (A at seq 0; B at seq 1 after seq 0 retired),
  trap the expected consumer, and clean up.
* **T45 wait ACK/kill and failed-wait cause.** A completed wait held before retirement is
  killed without clearing the group; a reissued wait succeeds. A wait on a failed group
  reports the producer's cause 7 with the tag in `tval`.
* **T46 RVV concurrency.** Interleaved RVV load/add/store operations and the stream run
  together without fault (2 048 vector elements moved); the 512-word RVV result and all
  1 024 stream result words match. (Dual-dispatch count is reported but not required; the
  scheduling can dispatch the vector chain while the stream candidate is held.)

The first stream cut lowered the fixed per-block control cost from ~33 to ~19 cycles/block
while keeping the 4-cycle K-step and 16 B/cycle marginal rate; §16.21.5 paired the A/B rows
and overlapped unpack to bring the fixed term to 7 cycles/block and the marginal rate to
32 B/cycle; §16.21.6 parallelised A/B unpack and request issue; §16.21.7 removed the remaining
producer and consumer pipeline bubbles; §16.21.8 paired adjacent-step unpacking, reaching
9/14 steady cycles/block at K4/K8.

### 16.21.5 Stream performance: paired A/B rows, per-panel unpack and outstanding bursts

The first stream (previous subsection) left a fixed 19 cycles/block and a 4-cycle/K marginal
step, dominated by serialised A-then-B DMA transfers, blocking completion on feed unpack, and
single-outstanding read bursts. The next stage targeted the metrics below and closes all of
them at the 32 × 32 geometry:

| metric | before | after | target |
| --- | ---: | ---: | ---: |
| K4 steady (cycles/block) | 35 | **15** | ≤ 20 |
| K8 steady (cycles/block) | 51 | **23** | ≤ 28 |
| fixed overhead (cycles/block) | 19 | **7** | ≤ 8 |
| marginal packed delivery | 16 B/cycle | **32 B/cycle** | ≥ 32 |
| K8 FEDP utilisation (steady) | 15.7% | **34.8%** | ≥ 28% |
| T33 total MAC/cycle / FEDP util | 111.8 / 10.9% | **234.9 / 22.9%** | — |
| T35 total MAC/cycle / FEDP util | 154.9 / 15.1% | **317.4 / 31.0%** | — |

What produced the gain, in the order the bottleneck moved:

1. **One paired A/B DMA row descriptor.** `sxrv_mx_stream` synthesises a two-row packed
   descriptor per block: row 0 reads A and writes the panel's packed A buffer, row 1 reads B
   (source stride = `b_src - a_src` modulo 32 bits) and writes the packed B buffer (fixed
   +0x800 destination stride). The DMA panel validator accepts this packed pair shape, and
   `sxrv_dma` exports a row-end sideband so the feed commits each row to its own buffer.
   This removes the A/B transfer serialisation and one aux launch per block; the stream also
   presents the next block's descriptor in the same cycle the previous transfer completes
   when its panel pair is already FREE (back-to-back handoff).
2. **Earlier AR issuance and in-flight row bursts.** `sxrv_dma_axi` now recognises a closed
   run when a queued non-contiguous next-row address follows it, so row A's AR is issued
   without waiting for the generator to stop/MAXB; the backend DMA port uses
   `FIFO = MAXB = 8, OUTST = 2` so row A and row B bursts queue together and row B's AR can
   be in flight while row A returns. The shared verification memory model
   (`verif/sxrv_soc_mem.sv`) returns same-ID bursts oldest-first instead of round-robin
   interleaving their beats, matching the single-ID ordered read path the port relies on;
   this also improves the expanded explicit T30 loop to 65 steady cycles/block. The DMA
   address generator also now applies full 32-bit strides for both row addresses rather than
   truncating them to 17 bits.
3. **Per-panel packed buffers and an independent unpack queue.** `sxrv_mx_feed` no longer
   waits for global unpack completion before accepting another packed beat: each physical
   buffer owns its byte store, completed rows queue in a small pending FIFO, and a
   combinational emitter starts the next row's first step in the cycle after its row end.
   The feed's new write-side idle (`dst_wr_idle_o`) lets the auxiliary DMA path finish on the
   last write beat (no S_DRAIN wait for unpack), and the stream can refill from the DMA while
   the previous pair is still unpacking. Single-emitter throughput is one A/B step per cycle,
   i.e. 2 cycles per K-step pair = 64 B / 2 = 32 B/cycle, which is the new marginal rate;
   fixed control is down to 7 cycles/block. Abort cleanup is coordinated with the producer's
   in-flight transfer, clears READY/FILL in both the feed and operand stores, and preserves
   already-completed earlier rows on a later-row read error so precise fault/replay semantics
   in T37–T44 remain intact.

The explicit T30/T31/T32 loop remains at 64 block-active cycles; after §16.21.8 they are
844/51, 652/39 and 752/45, while the stream points are 171/9 (K4) and 255/14 (K8).

### 16.21.6 Second pass: parallel A/B unpack and dual read-request issue

The paired-row/early-completion stage left the single unpack emitter at one step per cycle
across A and B (2 cycles per K-step pair = 32 B/cycle) and the read request port at one beat
per cycle. A second pass closes both:

1. **Independent A and B unpack emitters.** `sxrv_mx_feed` now keeps separate two-deep pending
   queues for the A and B physical panels and two emitters that drive the separate
   `a_wr_*`/`b_wr_*` operand-store ports concurrently, one step per cycle each. A/B rows that
   finish within the same block unpack in parallel, and the commit counter sums simultaneous A/B
   commits. This raises the unpack ceiling to one K-step pair per cycle and hides part of the
   row-B arrival behind row-A emission.
2. **Dual read-request issue and row-end burst closure.** The DMA generator presents two
   consecutive body-read requests per cycle when the next beat fits (another beat in the row or
   the first beat of the next row) and the elastic buffer has room (`sxrv_dma` `rd_valid2_o` /
   `dma_axi` queue accepts two addresses per cycle). The generator also passes an end-of-row
   hint with each request; `sxrv_dma_axi` records it per queued address and closes the AR run at
   that beat without waiting for the next row's first address or for `MAXB`. The port still
   returns one 64 B beat per cycle on R, so this purely removes request-issue and AR-decision
   latency from the paired A/B block transfer.

The measured effect at 32 × 32 (T33/T35, 16 blocks) is:

| metric | first stream | paired-row pass (§16.21.5) | second pass | target |
| --- | ---: | ---: | ---: | ---: |
| K4 steady (cycles/block) | 35 | 15 | **13** | ≤ 20 |
| K8 steady (cycles/block) | 51 | 23 | **19** | ≤ 28 |
| fixed overhead (cycles/block) | 19 | 7 | **7** | ≤ 8 |
| marginal packed delivery | 16 B/cycle | 32 B/cycle | **42.7 B/cycle** | ≥ 32 |
| K8 FEDP utilisation (steady) | 15.7% | 34.8% | **42.1%** | ≥ 28% |
| T33 wall / MAC/cycle / total FEDP util | 586 / 111.8 / 10.9% | 279 / 234.9 / 22.9% | **245 / 267.5 / 26.1%** | — |
| T35 wall / MAC/cycle / total FEDP util | 846 / 154.9 / 15.1% | 413 / 317.4 / 31.0% | **354 / 370.3 / 36.2%** | — |

The T35 gain at this point was dominated by the remaining ~7-cycle fixed control and the
consumer/MXU floor (~9 cycles for K4, ~13 for K8 in `mxu_busy`): steady is 13/19 cycles/block,
with T33 DMA busy 183 and MXU busy 144 over 16 blocks and T35 DMA busy 263 and MXU busy 208.
The shared DMA improvements also shorten the explicit loops: T30 clean is now 911 wall / 55
steady cycles per block (random-BP 1 047 / 64), T31 783 / 47, T32 1 011 / 61. The next pass
(§16.21.7) shortens both the producer and consumer control paths.

### 16.21.7 Third pass: streaming unpack, DMA bypass and same-cycle unit launch/completion

The second pass met its targets but left measurable pipeline bubbles. The next bottleneck
experiments, one at a time:

1. **Auxiliary descriptor prefetch alone (rejected).** A one-entry pending slot in the DMA plus
   stream-side prefetch was tried first and changed no steady measurement: the next block's
   launch is gated by the panel pair becoming FREE, not by descriptor availability, and the
   existing back-to-back descriptor handoff already covered the completion edge. The change
   was reverted to keep the front end simple.
2. **Direct panel release and early packed unpack (kept).** Feed release now lands directly in
   FREE (removing the extra RELEASE cycle after the retirement edge). Packed rows are enqueued
   for unpack on their first beat: an emitter starts writing complete steps before EOL, keeps
   the newest complete step in reserve until EOL proves it is not final, and commits only when
   the EOL-known final step is written. A/B emitters stay independent. This hides one cycle of
   K4 unpack and three cycles of K8 unpack behind the DMA row beats and cuts the explicit
   T31/T32 loops by 32/96 wall cycles.
3. **DMA read-path latencies (kept).** `sxrv_dma_axi` now builds the effective request queue
   with this cycle's accepted requests and can launch an AR run in the same cycle its closing
   EOL arrives (K4 on the first request pair, K8 on the second); `sxrv_dma` bypasses the
   elastic FIFO when it is empty and the returned beat can go straight to the destination
   port with its issued strobe (falling back to the FIFO on any stall); the descriptor body
   can issue its first read requests in the same cycle an auxiliary panel descriptor is
   accepted; and the DMA's `mem_idle` uses a drain-now view so the final panel beat completes
   its transfer on the same edge. The transaction counter also now adds simultaneous AR and
   AW fires in one update (the old two-assignment form could lose one).
4. **MXU same-cycle launch and completion (kept).** Normal arithmetic passes attempt tile-map
   allocation and start their block in the dispatch cycle (using dispatch-decoded candidate
   fields in the tile-map start mux), entering `S_RUN`/`S_STEP` directly or launching a spill
   on the same edge if an eviction is needed. Completion is presented combinationally in the
   block's done cycle from stable registered fields, so the VIQ samples it on the edge the
   unit returns to IDLE; bridge and immediate-fault completions keep the registered `S_REPORT`
   pulse. The tile map also exposes registered `evict_busy_o`, which keeps dispatch-ready
   free of the combinational `want_evict` term used by the fast start attempt. The MXU bench
   timing constants shift by four total cycles across these kept passes, and the cycle length
   matches exactly.

Measured at 32 × 32 (T33/T35, 16 blocks; final state):

| metric | first stream | paired-row (§16.21.5) | second pass (§16.21.6) | third pass | target |
| --- | ---: | ---: | ---: | ---: | ---: |
| K4 steady (cycles/block) | 35 | 15 | 13 | **9** | ≤ 20 |
| K8 steady (cycles/block) | 51 | 23 | 19 | **14** | ≤ 28 |
| fixed overhead (cycles/block) | 19 | 7 | 7 | **4** | ≤ 8 |
| marginal packed delivery | 16 B/cycle | 32 B/cycle | 42.7 B/cycle | **51.2 B/cycle** | ≥ 32 |
| K8 FEDP utilisation (steady) | 15.7% | 34.8% | 42.1% | **57.1%** | ≥ 28% |
| T33 wall / MAC/cycle / total FEDP util | 586 / 111.8 / 10.9% | 279 / 234.9 / 22.9% | 245 / 267.5 / 26.1% | **179 / 366.1 / 35.8%** | — |
| T35 wall / MAC/cycle / total FEDP util | 846 / 154.9 / 15.1% | 413 / 317.4 / 31.0% | 354 / 370.3 / 36.2% | **272 / 481.9 / 47.1%** | — |

The remaining steady pair cycle is 19 cycles at K4 and 28 at K8: 7/11 consumer cycles
plus 12/17 producer fill cycles (including the fixed 4-cycle memory latency and 4/8 read
beats). Both explicit double-buffer loops benefit too: T30 clean is 844 wall / 51 steady
(random-BP 982 / 60), T31 652 / 39, T32 752 / 45. §16.21.8 evaluates the two named
follow-ons.

### 16.21.8 Fourth pass: paired adjacent-step unpack; third panel pair rejected

Two follow-on experiments were tried one at a time against the 171/255 stream baseline:

1. **Paired adjacent-step operand writes (kept).** `sxrv_mx_operand` now exposes a strict
   subordinate second write lane: lane 1 requires lane 0, the same panel and the adjacent
   step (`step+1`); both rows write atomically on one edge, `len` and commit refer to the
   highest valid lane, and `perf_fill` still counts one committed panel. The packed A/B
   emitters issue either one step or a safe adjacent pair: with EOL unknown the newest
   complete step remains in reserve, so a pair requires at least one further complete step;
   with EOL known a pair may terminate the row. Odd K values end with a single-step commit,
   and error/clear cancellation gates both lanes together. This halves much of the unpack
   tail without changing commit visibility.
2. **Third packed-only panel pair (rejected).** A full implementation widened the stream to
   six buffers and modulo-3 rotation, kept the single aux transfer/FREE-pair invariant, and
   passed 159 core32 checks including rotation/replay/illegal-panel probes. It changed every
   performance metric by exactly zero: T33 remained 171/9 and T35 255/14, because the single
   serialized auxiliary DMA already occupies almost the whole steady window. The added panel
   storage, wider control and cleanup complexity were therefore reverted. A descriptor-only
   command queue was not tried further because prior prefetch showed zero gain; a speculative
   multi-transfer DMA queue would violate the current cleanup/precise-fault model and is a
   larger architectural change, not a small optimization.

Measured final state at 32 × 32 (T33/T35, 16 blocks):

| metric | first stream | paired-row (§16.21.5) | second pass (§16.21.6) | third pass (§16.21.7) | paired writes (§16.21.8) | target |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| K4 steady (cycles/block) | 35 | 15 | 13 | 9 | **9** | ≤ 20 |
| K8 steady (cycles/block) | 51 | 23 | 19 | 14 | **14** | ≤ 28 |
| fixed overhead (cycles/block) | 19 | 7 | 7 | 4 | **4** | ≤ 8 |
| marginal packed delivery | 16 B/cycle | 32 B/cycle | 42.7 B/cycle | 51.2 B/cycle | **51.2 B/cycle** | ≥ 32 |
| K8 FEDP utilisation (steady) | 15.7% | 34.8% | 42.1% | 57.1% | **57.1%** | ≥ 28% |
| T33 wall / MAC/cycle / total FEDP util | 586 / 111.8 / 10.9% | 279 / 234.9 / 22.9% | 245 / 267.5 / 26.1% | 179 / 366.1 / 35.8% | **171 / 383.0 / 37.4%** | — |
| T35 wall / MAC/cycle / total FEDP util | 846 / 154.9 / 15.1% | 413 / 317.4 / 31.0% | 354 / 370.3 / 36.2% | 272 / 481.9 / 47.1% | **255 / 513.7 / 50.2%** | — |

The paired write path improves the explicit packed loops most strongly (T31 684/41 → 652/39;
T32 848/51 → 752/45) and shortens stream wall time, but it does not reduce the stream steady
interval further: the remaining bottleneck is the serialized DMA fill plus consumer pipeline,
not the operand write port. Further significant gains would need a carefully redesigned
multi-transfer producer pipeline with cancellation and fault attribution, rather than another
small latency removal.

## 16.22 Sources

| what | where | how read |
| --- | --- | --- |
| the seven primitives, the `P > Q` criterion, the encodings, 25 kGE, 2.4 pJ/Op, 1.05–3.45× | arXiv:2612.21969v1 (14 Dec 2026), §I–§IV, Tables I–IV | full text via arXiv HTML; §IV-D and §V were truncated in the fetched copy, so Fig. 2's per-primitive numbers are **not** quoted here |
| the LUT engine, its ports, its table protocol, its 8-bit comparator keys | `deps/flex-sfu/hw/src/rtl/{sfu_top,control_unit,adu_top,adu_node,comparator,ltc_top}.sv`, `hw/src/pkg/sfu_pkg.sv` | source |
| the PWL trainer and the configs | `deps/flex-sfu/algo_eval/` | source |
| Zvt: shape, ISA, accumulator, retire | `deps/coralnpu/hdl/verilog/rvv/{design/Zvt/*,inc/rvv_backend_define.svh}`, `hdl/chisel/src/coralnpu/rvv/{VmeInstruction,RvvDecode}.scala`, `tests/isg/gen/zvt_constraints.py` | source |
| TCU: shape, formats, FEDP, area | `deps/vortex/hw/rtl/tcu/*`, `ci/baselines/synthesis/*/tensor.json`, `docs/designs/tensor_core_*.md` | source |
| descriptor/inst split, the n-D midend, the page splitter, the otf transpose buffers, MX quant/dequant | `deps/iDMA` v0.7.4: `src/frontend/{desc64,inst64,reg}`, `src/midend/idma_nd_midend.sv`, `src/backend/idma_legalizer_page_splitter.sv`, `src/backend/idma_otf_{transpose,mxquant,mxdequant}.sv` | source |
| the AXI4 burst rules the port is held to (alignment, `arlen`, INCR, the 4 KiB boundary) | ARM IHI 0022 (AMBA AXI) §A3.4, §A4.1 | specification |
| Aurora's own decisions being revised or upheld | [`04`](04-memory-matrix-and-prefill.md) §9, [`13`](13-phase1-rtl.md), [`15`](15-correctness-audit-and-m0.md) §15.96 | this repository |
| the 8-cycle per-operation cost | `reports/15` §15.96, two-point fit `T = 97 + 72K` | measured |

## 16.23 SFU subsystem, two implementation options, and reduction

**Status.** The first SFU implementation is now RTL, integrated and verified; this
section records what landed and keeps the remaining scope explicit. The independent
`FU_SFU` dispatch slot, `C0_VSFU` custom-0 encoding (`funct3 = 100`, `funct6` sub-op),
SEW-32/LMUL-1/unmasked-only restriction and `vmread`/`vst32` composition are real.
`C0_VEXPAND` was moved out of `FU_SFU` to `FU_PERM` (the reserved null faults until
the permutation unit exists), so SFU is not a catch-all slot.  The P2 FP audit
item is also closed in this pass: the lane FP macro now implements packed
**4×FP16 (`fmt=3`) and 4×BF16 (`fmt=4`, fpnew `FP16ALT`)** alongside FP64/FP32,
with the cvfpu configuration `FpFmtMask=5'b11101` plus per-format lane masking
(FP64 lane 0, FP32 lanes 0-1, FP16/BF16 all four lanes) so inactive upper lanes
no longer leak status flags.  The resolver implements SEW=16 and follows the
Zvfbfa alternate-format contract: `vtype[8]` (altfmt) selects BF16 at SEW=16
and is reserved (`vill`) only at SEW=64 — see the FP8 note below.  Element
looping, operand staging and tail merge treat a granule as four 16-bit slots.
The memory path is native end to end: the HBLSU and the mask unit are
generalized to one/two/four/eight slots per granule, so `vle16`/`vse16` and
`vle8`/`vse8` decode and execute with exact width agreement (the funct3 width
must match the vtype SEW, mismatching pairs fault precisely at accept), and
`tb_sxrv_core` T41 moves FP16/BF16 operands with `vle16`/`vse16` under the
same SEW-16 vtype the arithmetic runs at.  T45 covers the memory path itself:
cross-lane roundtrips, odd-vl partial final granules byte-exact at both narrow
widths, full-capacity 1024-element SEW8 vectors, masked `vma = 0/1` behaviour
per slot, and the strict width-mismatch fault matrix including `vle64` under
SEW 8.

> **Correction (report 21, §21.50).** The OP-V/OPFVV placement described in this
> paragraph was later found to collide with standard RVV OPFVV instructions (`0x30` is
> `vfwadd.vv`, `0x32` is `vfwsub.vv`, and `0x33/0x34/0x36/0x3E` are standard widening
> FP instructions). The conversion group now lives in custom-2 (`0x5B`), funct3
> `001`, sub-op `[31:26]` = `0x00..0x05`; the old `6'h30/31/32` and `6'h34/35/36`
> sub-op numbers no longer name conversions. The arithmetic and scaling description
> below is unchanged.

**FP8 conversion group (`vf8cvtw`/`vf8cvtn`, SX-RV extension).** FP8 vectors
live in SEW-8 containers — there is no new data type, only a conversion
instruction group on the OP-V/OPFVV free funct6 slots that makes SEW-8 data
"look like INT8 while doing FP8 scaling/quantization/unpacking".  Six
encodings: `vf8cvtw.f16/bf16/f32` (funct6 `6'h30/31/32`) widen FP8 exactly into
the target format, and `vf8cvtn.f32/f16/bf16` (`6'h34/35/36`) quantize down
with the PTX `cvt.rn.satfinite` contract fused with scaling: each element is
expanded exactly to binary32, multiplied by `inv_scale` (binary32 bit pattern
carried in the scalar register `rs1`, the same delivery `tbl_load` uses) in
round-to-nearest-even binary32, then rounded RNE to FP8 with saturation —
out-of-range magnitudes and ±Inf become ±max-finite, NaN becomes the canonical
FP8 NaN (NV), inexactness raises NX, and FP8 subnormals are produced with
gradual underflow.  `vtype[8]` (altfmt) selects the FP8 variant (0 = E4M3,
1 = E5M2); because the wide side of a conversion sits at SEW 16/32, the
resolver now accepts altfmt at SEW 8/16/32 and reserves it only at SEW 64.
For conversion instructions the vtype SEW always describes the *wide* side
(output for widening, input for narrowing), `vl` counts output elements, and
`vm = 0` / nonzero `vs1` / wrong SEW pairing fault precisely at accept; a
widening `vl` beyond the destination capacity at the output width faults the
same way.  The bit-level conversion helpers in `sxrv_pkg` were validated
against an exact rational reference model before integration: widening
exhaustively over all 256 FP8 patterns × 2 variants × 3 target widths, and
narrowing over 10^6 random binary32 inputs plus subnormal-boundary sweeps,
zero mismatches in both directions.

**Layout and engine.** The conversion is a flat byte-stream transformation of
the vector register: output element `i` occupies flat byte position
`i × W_out`, which is exactly what a memory round-trip at the two widths would
produce, and it is granule-position-preserving at byte granularity.  Because
granule `g` of the VRF lives in lane `g/ELEMS`, a width-changing conversion
inherently crosses lanes, so the engine (`sxrv_cvt`) is a VFU-level unit — a
byte-stream width converter with a 64-byte input ring FIFO that reads source
granules in flat order through the per-lane dedicated SFU read ports and
writes output granules through the per-lane SFU write ports, muxed onto the
same port wires the lane SFU engines use (which stay idle for conversions).
Dispatch, legality, `vl`/altfmt/scalar capture, completion and flag folding
reuse the SFU controller's infrastructure (`OP_VSFU` decode, FU_SFU routing),
so cross-instruction dependencies are tracked by the existing per-lane
groupscore frontier with no new hazard machinery.  The narrowing multiply runs
on one packed 2×FP32 `sxrv_fp_macro` instance inside the VFU, validated in
both the behavioural and the cvfpu configurations.  Tail policy mirrors the
SFU lane engines at granule granularity: `vta = 1` zero-fills inactive slots
of the final active granule, `vta = 0` merges inactive slots from the old
mapping (`pr_acc`) and copies the remaining tail granules.  End-to-end
coverage is `verif/tb_sxrv_fp8cvt.sv` (103 checks): exhaustive widening over
all 256 byte patterns for every target format and both variants, narrowing
across inv_scale 1.0/0.5 with RNE ties, saturation, Inf/NaN, subnormals and
flags, cap/SEW/vm/vs1 faults, narrow↔widen dependency chains (no fences —
groupscore tracking is exercised), and flat byte-layout verification.

**Instruction subset and precise faults.** The supported sub-operations are
`exp=0`, `exp2=1`, `log2=2`, `rcp=3`, `rsqrt=4`, `sin=5`, `cos=6`, `tanh=7`,
`cosh=8`, `sigmoid=9`, `silu=10`, `gelu=11`, and the two table-directory
operations `tbl_sel=12`, `tbl_load=13`. Masked (`vm=0`), SEW!=32, LMUL!=1 and
vill configurations complete with `done.fault = 1`, `done.cause = 2`,
`done.tval = {32'h0, instr}`, without starting the lanes or touching the VRF; a
legal `vl = 0` operation completes without fault and without writes. `C0_VSFU`
aliases `vs1` to `vs2` in decode so the VIQ source RAW dependency and
tail-undisturbed `reads_vd` dependency remain correct without inventing a
dependency on `v0`.  The unified zero-length policy is
`sxrv_pkg::sxrv_vl0_is_noop(op)` (loads, gather, VALU, VREC, VSCAN, VEXPAND,
VBREV, VSFU); the sequencer suppresses `writes_vreg` only for those operations,
so the destination mapping and free list are untouched and an immediately
following consumer still reads the old physical register.  `OP_VMREAD` is
deliberately excluded because its half-tile length is independent of `vl`.

**New non-linear operations and error contract.** `sin`, `cos` and `cosh` use
the same per-element `sxrv_sfu_range` reduction and the same LUT/FMA engines.
`sin`/`cos` convert `|x|` to fixed Q8.23 (`sfu_f32_to_q(...,23)`) and multiply by
`round(2/pi * 2^30)` to obtain quadrant `n = floor((2/pi)|x|)` and reduced
`u = frac((2/pi)|x|) in [0,1)`.  Quadrant bits select the generated `SIN` or
`COS` table and the output sign; the table stores Q23 `sin(pi/2*u)` and
`cos(pi/2*u)` over 128 segments.  The documented `sin`/`cos` domain is
`|x| < 256` with the published core bound **P=12, A=15**; outside that domain,
or on `±Inf`, the result is canonical qNaN with NV, NaN propagates as qNaN, and
`sin(±0)=±0`, `cos(±0)=+1` (subnormal input flushes to signed zero with NX).
`cosh` is even: for `|x| < 8` it uses a 512-segment Q20 table over
`u = |x|/8`; for `8 <= |x|` it evaluates `0.5*2^(|x|*log2(e))` through the
existing EXP2 table with the exponent biased by `-1`, whose relative error to
`cosh` is below `2^-23` at `|x|=8` and falls as `e^{-2|x|}`.  `cosh(±0)=1`,
`cosh(±Inf)=+Inf`, NaN propagates as qNaN, and overflow (exponent past the FP32
range) returns `+Inf(OF|NX)`; over `|x|<128` it meets **P=12, A=15**.  Flags
accumulate across elements and lanes as `{NV,DZ,OF,UF,NX}`; the special-value
and FTZ rules for the older operations are unchanged from the header of
`sxrv_sfu_range.sv`.

**External-descriptor table directory (`tbl_sel`, `tbl_load`).** These are
Path-B-only configuration operations and write no VRF destination
(`writes_vreg = 0` in decode, so they never allocate a renamed register).
`tbl_load` uses the scalar operand `rs1` as the **64-byte-aligned memory
address of an external descriptor word**; the SFU controller fetches one
single-beat AXI read over the backend's shared read master (the same master
HBLSU/HOLSU use), parses the low 64 bits of the beat and binds a resident
slot.  The descriptor word layout is `[63:32]` magic `32'h5354_3031` ("ST01"),
`[31:24]` version `8'h01`, `[23:20]` resident slot (0..15), `[19:16]` built-in
table id (0..11 in this pass), `[15:0]` reserved zero.  A wrong magic, version,
nonzero reserved field or out-of-range table id completes with the precise
illegal-instruction fault (`cause=2`, `tval=instr`) and leaves the slot
unloaded; an AXI read error completes with `cause=5`; a misaligned `rs1` faults
immediately without starting the fetch.  `tbl_sel` uses `rs1[3:0]` as the slot
to activate and completes only if that slot is loaded; in Path-A mode both
operations are rejected as LUT-path-only.  The no-write decode means table
operations allocate no VRF register.  The fetch owns the shared AXI read master
for its duration: the backend blocks HBLSU/HOLSU dispatch while a fetch is in
flight or offered, and blocks `tbl_load` dispatch while either memory unit or
a bridge operation is busy, so the fetch never overlaps a lane-memory transfer.
The descriptor address is retained per slot (`tbl_desc_addr_q`) as metadata
for the future coefficient-data transfer; arithmetic operations still use their
own built-in tables in this pass, and lookup dispatch that consumes the
selected slot remains follow-on integration.  The state (`tbl_slot_q`,
`tbl_loaded_q`, `tbl_sel_q`, `tbl_desc_addr_q`) lives in the SFU controller,
is reset to empty/zero, survives non-kill execution, and is verified by
`tb_sxrv_core` T40 (in-memory descriptors at `0x2E000+`, malformed/misaligned
faults, slots 3 and 15 end-to-end).

**Path B (PWL/LUT), selected by `SFU_MODE = SFU_IMPL_PWL` (generator
`sfu_mode = "pwl"`).** The generated coefficient ROM
`rtl/sxrv/sxrv_sfu_coeff.sv` now has 3 456 entries (seven 128-segment tables:
EXP2/LOG2/RCP/RSQRT_E/RSQRT_O/SIN/COS, plus five 512-segment tables:
TANH/SIGMOID/SILU/GELU/COSH; 27 KiB nominal; originally 2 688 entries = 21 KiB;
produced reproducibly by `scripts/gen_sfu_tables.py`) storing fixed-point endpoint
pairs. `sxrv_sfu_range` does classification, range reduction, table/segment/
residual selection and special values; `sxrv_sfu_pwl` performs interpolation and
FP32 reconstruction for the new functions as well. Each SFU lane engine
(`sxrv_sfu_lane.sv`) handles one 64-bit granule (two SEW-32 FP32 elements) per
cycle with a one-granule read look-ahead, so a full vector can reach **16 FP32
elements/cycle across eight lanes** in steady state. Tail policy supports `vta=0`
old-vd copy and `vta=1` zero/untouched tail; directed tests cover a full
64-element/lane RCP vector in **34 cycles**.

**Shared SFU/cross-lane port arbitration (Path B).** The in-lane PWL arithmetic
SFU and the VFU cross-lane engines (narrowing, widening, permutation and FP8
conversion) share each lane's dedicated SFU read port and `wr2` write port.
`verif/tb_sxrv_core.sv` T58 measured the old whole-operation serialisation as
3844 contention cycles for narrow/SFU (and identically for all-engine/SFU).
In Path B, the backend now allows a PWL arithmetic SFU dispatch to overlap a
narrow/widen/permutation engine; `sxrv_lane` presents each requester only when
its own source frontier is ready (separate groupscore readiness queries q5 for
the engine channel and q6 for the SFU engine), round-robins both the read port
and the `wr2` write port per cycle (`rd_turn_q`, `wr_turn_q`), and remembers
the one-cycle read-return owner (`rd_owner_q`) so the two engines see only
their own valid/data.  The VFU cross-lane engine keeps its destination
lifetime on groupscore producer port B and the in-lane SFU arithmetic engine
uses a dedicated one-entry slot (`start_c`/`wr_c`/`finish_c`): one fixed
`{valid, tag, count}` slot suffices because at most one SFU arithmetic
operation is in flight per lane, so the generic third producer column and its
extra allocator are avoided.  At sky130 host mapping (`sxrv_groupscore`,
200 MHz, 5 000 ps ABC target) the dedicated slot costs **34.1 kGE/lane, 20 221
cells and 414 FF**, against the 26.8 kGE/lane, 15 583 cells and 400 FF before
the shared-port work (+7.3 kGE, +27.2%, 14 FF); a first generic third-port
implementation cost 37.1 kGE/lane (22 146 cells), so the one-entry slot saves
3.0 kGE/lane.  The extra cost is the added readiness query port plus slot
comparators and is the measured PPA price of concurrent PWL SFU + VFU
cross-lane execution.

Conversions still occupy the VFU engine channel (and the SFU controller), so
the backend keeps whole-operation ordering between a conversion and
narrow/widen/permutation in both directions, with port-0 priority for a
same-cycle pair; `sxrv_sfu.busy_cvt_o` is a registered classification of the
in-flight operation to avoid a combinational loop through the request decode.
Path A (micro) also keeps its serialised VFU/SFU gates because both use the
shared lane FP macro.  In the T58 mixed narrow/SFU kernel the contention
counters fall to **382 cycles** for both narrow/SFU and all-engine/SFU
(−90.1%), while the mixed kernel runs 3605 cycles with concurrent results
checked (narrow row all zero, SFU `exp` within the P=12/A=15 bound) and a
second widen/SFU kernel confirms the three-producer frontier and balanced
free list.

**Path A (micro-sequenced), selected by `SFU_MODE = SFU_IMPL_MICRO`
(`sfu_mode = "micro"`).** The same range/classification data drives a per-lane
micro-FSM that runs packed FP32 FMA (`y = a*t + b`) and, for `log2`, one extra
packed ADD through the lane's shared `sxrv_fp_macro`; the new trig/cosh paths use
the same FMA and reconstruction hooks (`sin/cos` sign flip, `cosh` exponent scale
for the large range). The FP32 coefficient pairs come from the same generated ROM
in `MICRO_MODE=1`. Because the lane FP macro is shared, the backend serialises
VFU and SFU in this option: a VFU offer waits while SFU is busy, an SFU offer waits
while VFU is busy, and a same-cycle two-port contention resolves in port-0 (older)
order. The full 64-element RCP vector takes **257 cycles** in the Path A lane
bench with the behavioural macro (193 cycles against real cvfpu; it was 417
cycles before the packed pair path below); the real cvfpu variant runs the same
vector suite through `fpnew_top` and the T38 VFU→SFU→VFU handoff / fflags /
non-default `frm` test.  Path A now packs **both SEW-32 elements of a granule in
one FP32 FMA**: two `sxrv_sfu_range` instances feed the two coefficient ports and
the packed macro, with each half carrying its own sign, exponent adjustment and
special/inactive mask; inactive or special halves feed zero operands so a
discarded element cannot leak flags. `log2` uses one packed ADD for both integer
exponents, `sin/cos` apply per-half sign flips and `cosh` applies per-half
exponent scaling during reconstruction.  Directed packed-pair tests cover
different exponents, opposite RCP signs, mixed zero/nonzero sin, mixed
small/large cosh, special+normal halves, and an inactive hostile high half.
`tb_sxrv_sfu_fpu` separately covers the macro's multi-cycle output stages,
credit/backpressure, flush with an outstanding FMA, packed FP32 true-FMA, FP64
`OF|NX`, and RUP rounding.

**P0/P1 FP audit fixes landed with the SFU work.** The VFU now masks inactive
FP32 sub-elements before the packed macro: at SEW 32 an odd `vl` leaves the
renamed destination's high half as the old `vd`, so the packed operands are
zeroed for the inactive half and the writeback merges the old high half while
still writing the full granule (the previous low-only strobe could leave a fresh
destination's high half stale).  The `tb_sxrv_lane` L23 check runs with real
cvfpu and confirms the inactive max-finite operands no longer leak `OF|NX` into
the active element's flags.  `tb_sxrv_sequencer` T26 and `tb_sxrv_core` T37 cover
the unified `vl=0` policy for SFU/`OP_VALU` (both `vta`, `vd==vs2`, immediate
consumer and full-register data preservation) and retain `OP_VMREAD` allocation.

**PPA comparison: VRF port configurations (V0–V4) and SRAM banking.**
`make ppa-sfu` (`ppa/flows/sfu_options.py`) reads measured sky130 small-geometry
slices (`ppa/results/sfu_vrf_small_sky130.csv`, 4 regs x 8 elems x 64 bits = 2 kbit,
4 banks, 128-bit words; host Yosys 0.70+slang, 5 000 ps ABC target):

| config | ports | small-point kGE | delta vs V0 | result at baseline scope |
| --- | --- | --- | --- | --- |
| V0 original floppy VRF | 4R/2W | 43.7 | – | ~2 598 kGE/lane flop extrapolation (existing fit, lower bound) |
| V1 SFU read port | 5R/2W | 48.9 | +5.2 kGE (+11.9%) | 5R fit extrapolation 2 603 kGE/lane (lower bound); depth 4→128 words/bank makes real word mux much larger |
| V2 SFU read+write (shipped) | 5R/3W | 53.7 | +4.7 kGE vs V1 (+10.8% of V0) | extra wr2 mux; write priority fill > SFU(wr2) > VFU(wr0) |
| V3 port/arbitration reuse | 4R/2W | 43.2 | −0.5 kGE (mapping noise) | shares read0/wr0 through ~84-bit 2:1 muxes; saves ~10.4 kGE vs V2 at small point but serialises SFU/VFU and forgoes dual-producer concurrency |
| V4 SRAM banking + operand FIFO | 8×2 KiB 1R1W macros/lane | not flop-synthesised | huge storage win | 16 KiB/lane (64 KiB/4 lanes), 128 words x 128 bits/bank; mappable to 8 standard 1R1W macros; ledger macro row 196 kGE/lane + 1R SFU decoder ~26 kGE + 4×64-bit FIFO ~1.4 kGE + measured SFU write-mux lower bound ~4.7 kGE ≈ 228 kGE/lane |

The conflict model (exact bank hash and fixed-priority rule, 1 000 random
register triples x 32 elements) reports: VFU-only (V0) **66.4%** cycles grant all
three reads; V2 with the SFU read port **39.1%** grant all four (any denied
**60.9%**, SFU denied **0.0%** with drain idle because drain > SFU > VFU priority);
writes with the fill window active have wr2 ready **50.0%**, wr0 ready **43.8%**,
and both accepted **18.8%** of cycles; with fill idle both are accepted **87.5%**
(same-bank VFU write stalls behind wr2, different banks both proceed in the same
cycle).  V4 keeps the same arbitration contract per bank but moves the
storage/word mux into 1R1W SRAM macros and adds a per-lane operand FIFO to hide
SFU read stalls; it does not remove bank conflicts (they still need arbitration/
retry), and same-cycle dual-producer writes still need `fill > SFU > VFU` bank
ownership.  The full baseline-sized VRF was not synthesized in flops; the
existing §15.81 fit and the ledger macro row are used as labelled lower-bound/
assumption comparisons.  The V4 FIFO is an architectural estimate
(4×64-bit granules = 256 flops/lane), not yet RTL-measured.

**PPA comparison: SFU coefficient ROM options.** The full generated ROM is
3 456 entries × 64 bits = 27 KiB (original 2 688 × 64 = 21 KiB); a full
standard-cell synthesis does not finish in a sitting (it timed out in `opt_expr`
after 180 s), which itself argues for SRAM.  Measured sky130 slices
(`ppa/results/sfu_rom_small_sky130.csv`) show a single lookup port scales as
**6.28 GE/entry + 148.7 GE** at 64-bit entry width (256 entries =1 734 GE) and
**3.02 GE/entry + 45.5 GE** at 32-bit width (two FP16/BF16-width fields),
with an extra lookup port at N=128 costing ~983 GE (P1=1.00, P2=1.98,
P4=3.95 kGE).  Extrapolated to the current 3 456 entries and 16 lookups/cycle
(8 lanes × two granules): shared combinational table ≈**350 kGE logic** and
27 KiB nominal (logic is replicated per independent lookup in standard cells);
one-lookup low-throughput ≈**22 kGE** logic and 27 KiB but 16× serialisation;
32-bit narrowed table ≈**168 kGE** logic and 13.5 KiB (halves storage; would
need a narrower published error/format contract than the current FP32 P/A);
16 replicated single-port copies = 432 KiB nominal (original 336 KiB upper bound),
and 8 two-port lane copies =216 KiB.  A shared single-port 1R1W SRAM is 27 KiB
and mappable, but provides one lookup/cycle; a 16-lookup SRAM needs 16 copies
(or a multiport macro), which is the 336/432 KiB upper bound.  The measured
constant slices are data-dependent and are therefore labelled extrapolated.

**Reduction unit (standalone first pass).** `rtl/sxrv/sxrv_sfu_reduce.sv` implements
the distributed reduction helper with a streamed element interface and an
8-lane balanced heap tree. `SFU_RED_FREDOSUM` is strictly ordered FP32 addition
from the scalar seed in element order; `SFU_RED_FREDUSUM` accumulates per lane and
merges the lane partials through the tree, making reassociation observable (the
bench's crafted vector produces 48 ordered vs 46 unordered). `FREDMAX/FREDMIN`
include canonical qNaN propagation and signed-zero ordering; integer ops cover
`REDSUM`, `REDAND`, `REDOR`, `REDXOR`, signed `REDMIN/MAX` and unsigned
`REDMINU/MAXU` at a parameterised element width `EW` (32 and 64 supported by the
same RTL). FP32 arithmetic matches the SFU FTZ/qNaN/flags contract; ordered and
unordered flags accumulate `NX/OF/UF/NV` as appropriate. The standalone bench
covers all twelve operations, flags, and EW=32/64 integer paths; wiring reduction into the OP-V decode and
a streaming VRF read path remains the next integration step for the full Softmax
milestone (not claimed here).

**Verification evidence.**

| bench / target | coverage | result |
| --- | --- | --- |
| `tb_sxrv_sfu_math` (`make sim-sfu`) | 2 536 directed/sampled vectors incl. sin/cos/cosh, bounds/exact/flags | **3 checks, 0 errors** (bound=0, exact=0, flags=0) |
| `tb_sxrv_sfu_lane` (`make sim-sfu`) | same 2 536 vectors + full 64-elem RCP pipeline (34 cycles), vta=0/1 tails, elems=0 | **10 checks, 0 errors** |
| `tb_sxrv_sfu_micro` (`make sim-sfu`) | same 2 536 vectors + full 64-elem RCP (257 cycles), vta=0/1 tails, elems=0, packed distinct-half/special cases | **17 checks, 0 errors** |
| `tb_sxrv_sfu_reduce` (`make sim-sfu`) | ordered vs unordered sum, max/min, NaN/Inf/FTZ flags, 8 integer ops at EW=32 plus EW=64 sum/min | **23 checks, 0 errors** |
| `tb_sxrv_sfu_fpu` (`make sim-sfu-micro-fpu`) | real cvfpu two-stage multi-cycle, credit/backpressure, flush with outstanding FMA, packed FP32 true-FMA, FP64 OF\|NX, RUP | **18 checks, 0 errors** |
| `tb_sxrv_core` T33–T45, Path B | new sin/cos/cosh end-to-end, external-descriptor table load/select/faults (T40), SEW16 FP16/BF16 arithmetic with native `vle16`/`vse16` + BF16 overflow fflags (T41), compare/shift/mask group (T42–T44), SEW16/SEW8 memory path, width-fault matrix, masked vma policies (T45), old SFU suite, vl=0, VFU/SFU overlap, kill | **308 checks, 0 errors** |
| `tb_sxrv_core` T33–T45, Path A behaviour (`sim-sfu-core-micro`) | same suite plus zero VFU/SFU overlap and Path-A table-op faults | **302 checks, 0 errors** |
| `tb_sxrv_core` Path A real cvfpu (`sim-sfu-core-micro-fpu`) | T4c/T4d fflags/frm + T38 VFU→SFU→VFU handoff under RUP + T33–T45 | **302 checks, 0 errors** (real cvfpu) |
| `tb_sxrv_fp8cvt` (`make sim-fp8cvt`) | exhaustive FP8 widening (256 patterns × 3 formats × 2 variants), narrowing with inv_scale 1.0/0.5 incl. RNE ties/saturation/Inf/NaN/subnormals/flags, cap+SEW+vm+vs1 faults, narrow↔widen dependency chains, byte-layout | **103 checks, 0 errors** (behavioural and real cvfpu builds) |
| `sim-fpu` (`tb_sxrv_fp_fma` / `tb_sxrv_lane` / `tb_sxrv_core`) | 62 + 160 + 308 checks; real cvfpu Path-B core, L15/L16/L23 odd-vl masking, L24 packed FP16/BF16 lane checks, T40/T41/T45 | **all 0 errors** |
| `make gen-test` / `gen-check` / `make sfu-gen-check` | 16 generator unit tests + header/report drift + deterministic 3 456-entry ROM / 2 536-vector regeneration | **pass** |
| `make ppa-sfu` | V0–V4 small-point sky130 measurements + conflict model + ROM option extrapolation | **prints comparison tables** |

The SFU tests run inside `tb_sxrv_core` against the real HBLSU load/drain, VRF
readiness table, VIU dispatch, kill and retirement paths—not a mock. `sim-core32`
and the existing matrix/DMA benches remain the regression gate for the shared
backend changes.

**What is not claimed yet.** Table load fetches and validates the external
memory descriptor and binds its slot, but the coefficient-data transfer it
describes is not implemented (slots bind to the built-in tables), arithmetic
does not yet consume the selected slot; masked FP and SEW 64 SFU forms remain
illegal; the FP8 conversion group is a first-pass streaming engine
(granule-granular tail policy, no register-pair EMUL widening, conversion
`vl` counts output elements) rather than the full RVV widening/narrowing
model; Path A is
intentionally serialised at the backend; reduction is verified standalone but has
not yet been assigned OP-V decode entries or wired to a VRF streaming path; the full
GEMM+Softmax kernel therefore remains a follow-on integration item, while the
GEMM epilogue envelope is ready for element-wise SiLU/Sigmoid/exp2/sin/cos using
the SFU.

## 16.24 Attention on the explicit-panel path: milestone 4

The full attention kernel - eight queries, twenty-four keys in three chunks, head and
value dimension eight, TF32 - now runs on the explicit-panel DMA path described in
§16.21, with no RTL change and no new instruction: four `dma.2d` descriptors per chunk
(`A0 = K^T`, `B0 = Q^T`, `A1 = P`, `B1 = V`), one `vmmacc.k8` score pass into a cold
accumulator, the VMRB bridge reading the two half-tiles into the VRF, the online Softmax
reduced in the vector registers, and a value pass that accumulates into a **resident**
output accumulator across all three chunks.  The probability matrix is never
materialized: only the running maximum, the running sum and the resident accumulator
are kept, and the only probability block that ever exists is the 8 x 8 block of the
chunk in hand.

The write-up, the measured numbers (13 checks, 0 errors; max |P error| 1.201e-06, max
|output error| 2.689e-05; 52 cycles of DMA/MXU overlap) and the two silent
test-authoring faults the machine exposed - a panel source written as integer bit
patterns instead of binary32, and four-byte elements colliding inside the 64-bit
memory word - are in [`21`](21-integer-shift-compare-mask.md) §21.45.

What this adds to the panel path described earlier in this chapter:

* the explicit-panel path (four buffers, one descriptor each, the panel bit of
  `vmmacc` selecting the buffer pair) is now exercised by a *kernel* and not only by
  a GEMM, which is what makes the residency rules - the cold accumulator per chunk, the
  resident output accumulator, the copy-on-write rescale between chunks, and the fence
  that publishes a version - visible as a schedule rather than as an invariant;
* the TF32 panel format's precision cost is now measured on a real kernel: the matrix
  unit drops thirteen mantissa bits when it unpacks a panel, so the probabilities that
  enter the value product carry a 2^-11 relative error, and the reference models that
  truncation instead of hiding it in a tolerance;
* the key-major orientation (`C[key][query]`) is what makes the probability block a
  panel row without a transpose, at the price of one shared maximum for the whole tile
  instead of one per query.

Boundaries: the Softmax is a software sequence between the two passes, so the chunk's
probability block makes a round trip through memory; a fused epilogue that publishes the
exponentials from the matrix unit into the VRF is still roadmap.  The head dimension is
the K depth of one pass, so a head dimension above eight needs the multi-block K loop
the matrix stream already provides.  Target-node timing for this path remains
unavailable: no target Liberty/SDC exists in this repository, so the level counts
elsewhere in this chapter are structure evidence only.

## 16.25 SFU concurrency: the conversion gets a lane channel and the mask is fetched once

The SFU and the vector FP unit shared two resources that were arbitrated for a whole
operation rather than for a cycle, and the FP8 conversion engine shared a third with the
cross-lane engines.  All three are now arbitrated per cycle, and the mask vector the SFU
used to fetch on its own comes out of the cache the VFU already keeps:

* the FP8 conversion engine has **its own lane channel** (the VFU's engine mux is
  cross-lane engines only), so a conversion and a widening operation are in flight
  together; the lane arbitrates its shared SFU read port and `wr2` write port three ways
  (cross-lane engine, conversion, SFU lane engine) with a rotating priority pointer, and
  the groupscore gives the conversion its own producer lifetime on a new port D;
* path A (the micro-sequenced SFU) and the lane's own FP datapath now **arbitrate the FP
  macro per cycle** instead of taking turns for a whole operation, and the result's owner
  travels in a 16-entry FIFO, because the macro's latency is not a constant and cannot ride
  a shift register;
* the **one-entry mask cache moves to the backend** and gains a second lookup port and a
  second fill port: the VFU is port 0, the SFU is port 1, and a masked SFU operation that
  hits the cache issues **no drain request at all**;
* the SFU's mask prefetch now **holds a granted window until its beat is captured** (it used
  to drop the window and run with a zero mask when the beat was late), and a kill with an
  outstanding descriptor read **drains the orphaned beat** instead of stranding the shared
  AXI read channel;
* a physical register now has **one owner**: a dispatch that names a register another owner
  holds supersedes that owner in the same cycle, symmetrically, and the kill restores the
  table to the committed state.

The write-up, the measured check counts and the new unit bench are in
[`21`](21-integer-shift-compare-mask.md) §21.46.

## 16.26 Logical accumulator decoupling, value-dimension extension and MXU physical direction

### 16.26.1 Logical ids and physical home tiles are separate

The 3-bit accumulator id was the limit on the value dimension, not the compute array.  The map is
now parameterised twice: `NTILES` is the number of architectural (logical) accumulators, whose id
width is `$clog2(NTILES)` and whose state is only the map and completion bookkeeping; `PHYS_TILES`
is the number of physical SRAM home tiles in the accumulator pool, whose width drives the block and
bridge data ports and the home array.  `NSLOT = 2` PE-local shadow slots are unchanged.  The legacy
`8/8` identity layout remains the default in `sxrv_mxu`, `sxrv_backend` and `sxrv_core`; the small
configuration is `16/8` and the full Attention configuration is `32/16`.  The PE array, operand
registers and comparator arrays are *not* expanded to 32 entries: only the logical map, decoder
range check, request payload and completion tags carry the wider id.

The logical `acc_id` is five bits in the existing free encoding space, so `acc_id < 8` remains
bit-identical to the old encoding:

* `vmmacc`: `{inst[27], inst[26], inst[11:9]}`; the acquire-zero bit is `inst[21]` (the old
  `inst[12]` was funct3 bit 0); k, format, vm and tile fields keep their positions.
* bridge (`vmread`/`vmwrite`/`vmzero`/`vmflush`): `{inst[19:18], inst[17:15]}`; layout mode stays
  in `inst[22:21]`.

Legality is checked against `NTILES` with a 6-bit compare (`6'(NTILES)`), because `5'(32)` truncates
to zero and would reject every id when the logical map has all 32 entries.  The encoding window
alternative --- keeping a 3-bit `acc_id` interpreted inside a CSR/descriptor accumulator window
base --- was evaluated and not adopted: it would preserve the field but add per-window base state,
context save/restore and descriptor coordination, and it does not change physical capacity.  The
direct id uses otherwise-zero instruction bits, stays compatible with the existing programs, and
leaves the physical pool a separate area decision.

### 16.26.2 Decoupled residency, spill and recall

When `NTILES == PHYS_TILES` the map keeps the legacy identity reset behavior (valid/SRAM reset
like the old map).  When decoupled, every logical accumulator starts architecturally zero with no
home; a home is allocated lazily when a value is materialized to SRAM.  `store_eff` is
`~store_i || base_sram_i || free_home_count != 0`: a store over a resident shadow commits resident
with no SRAM write when all homes are occupied (deferred spill), and eviction write-back still
survives a kill.  Home pressure can trigger a reverse `recall` (committed home -> free shadow slot)
from an explicit `vmflush` or a waiting start; the bridge pin keeps an accumulator out of both
eviction and recall victims.  A bridge copy-on-write start carries the spill path across the
bridge start state, fixing the multi-value-tile coherence failure.

`verif/tb_sxrv_mx_tilemap_dc.sv` adds the decoupled map checks: lazy allocation, cold-store home
allocation, eviction to a non-index home, deferred spill, recall under flush pressure, pin immunity
and a counted allocation stall.  It passes **186 / 0 at 16/8 and 186 / 0 at 32/8**.  The identity
bench is **10 759 / 0**, and `make sim-mx` now runs both decoupled maps plus the unit benches for
**20 283 checks, 0 errors** (`mx_pe` 161, `mx_acc` 50, `mx_block` 699, `mx_operand` 69, tilemap
10 759, tilemap-dc 16/8 186, tilemap-dc 32/8 186, `mxu` 7 988, `vmrb` 142, `mx_feed` 43).
`tb_sxrv_mxu` adds the 5-bit id legality cases (`7 988 / 0`); `make enc-manifest` still reports
613 standard entries, 39 SX custom entries, 0 intersections and `make sim-enc-manifest` is
**670 / 0**; `make lint` is rc 0.

### 16.26.3 Measured attention, NDV64 and NDV128

`verif/tb_sxrv_mx_attn.sv` now takes 5-bit ids, `NVT` up to 16 and `NDV = 8 * NVT`; the two
phases (plain + causal) are 36 / 0 each.  Geometry is NQ = 8, HD = 8, NKEY = 24, native layout,
three NKEY chunks of 8 in the plain and causal paths; all runs use the final RTL and `-O3`
binaries.  `cycles` is plain + causal combined and tile-map counters are the cumulative values.

Batching is explicit in the bench so the small map can reach NDV 128 without widening its
physical pool or mechanically enlarging the matrix arrays:

* `batch_size` defaults to `nvt` (one pass).  If `nvt + 1 > MX_NTILES` it picks the largest
  divisor of `nvt` that leaves one logical id for the score accumulator (`b + 1 <= MX_NTILES`);
  `+BATCH=` overrides it and is rejected with a fatal if it does not divide `nvt` or leaves no
  legal score id (measured `+NVT=16 +BATCH=7` stops before simulation with the explicit
  message).  `nbatches = nvt / batch_size`.  Small 16/8 with `NVT=16` therefore selects
  `batch=8 nbatches=2`; the full 32/16 map keeps `batch=16 nbatches=1`.
* Value tiles inside the active batch map to logical ids `0..batch_size-1` and the score
  accumulator uses id `batch_size`; this is the old mapping when `batch_size == nvt`.  Each
  batch pass reruns the chunk setup/zero, scores/softmax and value passes for its value tiles,
  then flushes those value logical ids before the next batch reuses them.  Output, score, debug
  and guard memory remain indexed by the global value tile `t = cur_batch_base + j`, and the
  panel-commit check becomes `2 * nch * (nbatches * 2 * nkb + 2 * nvt)` because the score
  passes are repeated per batch while the total value passes stay `2 * nvt`.

Attention debugging also exposed an HBLSU-drain/SFU read-port conflict in `sxrv_lane`: a drain
beat reads four words on the datapath ports 0..3 in one cycle and advances without a per-read
retry, while the SFU port had higher bank priority on those ports.  A conflicting SFU read could
deny one drain word and wedge the store.  `sxrv_lane` now holds off `rd_en[SFU_PORT]` while
`drain_en_i` is active (the SFU side has an accept/retry handshake), fixing the deadlock.
`tb_sxrv_lane` is **166 / 0** and `make lint` is rc 0 with this change; every attention run
below is 36 / 0.

| logical / physical | NVT | NDV | batch / passes | cycles | `mxu_busy` | bridge bytes | commits | publish / evict / recall / alloc_stall | checks |
|---|---:|---:|---|---:|---:|---:|---:|---|---|
| 16 / 8 small | 2 | 16 | 2 / 1 | 327 142 | 15 640 | 75 776 | 36 | 44 / 18 / 0 / 18 | 36 / 0 |
| 8 / 8 identity | 2 | 16 | 2 / 1 | 327 142 | 15 640 | 75 776 | 36 | 44 / 18 / 0 / 18 | 36 / 0 |
| 16 / 8 small | 4 | 32 | 4 / 1 | 503 212 | 17 020 | 126 976 | 60 | 76 / 42 / 0 / 42 | 36 / 0 |
| 8 / 8 identity | 4 | 32 | 4 / 1 | 503 212 | 17 020 | 126 976 | 60 | 76 / 42 / 0 / 42 | 36 / 0 |
| 16 / 8 small | 8 | 64 | 8 / 1 | 856 126 | 19 914 | 229 376 | 108 | 140 / 92 / 8 / 92 | 36 / 0 |
| 32 / 16 full | 8 | 64 | 8 / 1 | 855 992 | 19 780 | 229 376 | 108 | 140 / 90 / 0 / 90 | 36 / 0 |
| 16 / 8 small | 16 | 128 | 8 / 2 | 1 701 870 | 39 924 | 458 752 | 216 | 280 / 184 / 16 / 184 | 36 / 0 |
| 32 / 16 full | 16 | 128 | 16 / 1 | 1 561 056 | 25 434 | 434 176 | 204 | 268 / 188 / 8 / 188 | 36 / 0 |

Same-bench before/after baseline for the VIQ independent S0 stage on the small 16/8 map at NVT 8
(NDV 64): the previous VIQ (`ebeb323`) with the current bench and fixed lane measures **36 / 0,
855 530 cycles** against **856 126 cycles** on the final RTL, **+596 cycles (+0.070 %)**; the
`mxu_busy` (19 914), bridge bytes (229 376), commits (108) and tile-map counters
(140 / 92 / 8 / 92) are identical, so the delta is dispatch timing, not matrix work (see
[`21`](21-integer-shift-compare-mask.md) §21.71.3).

NDV64 (NVT = 8, nine live logical accumulators: eight value tiles plus the score tile) passes in
both maps.  The small 16/8 map pays only two extra evictions, eight recalls and 134 cycles
(+0.0157 %) over the full 32/16 map at the same geometry; `mxu_busy` is 19 914 against 19 780.
The full 32/16 map carries NDV128 (NVT = 16, 17 live values) in a single pass at 36 / 0, with
268 publications, 188 evictions, 8 recalls and 188 allocation-stall cycles over 1 561 056
cycles.  The maximum `|P error|` is 2.235e-08 and the maximum `|output error|` is 2.073e-05 in every run,
matching the reference.

The small 16/8 map reaches **NDV128 at 36 / 0** with the two-pass schedule (`batch=8 nbatches=2`,
geometry print confirmed): 17 live values cannot be named and held at once on 16 logical ids and
10 resident slots (8 homes + 2 shadows), so the batch flushes and reuses its eight value ids
around the score id.  It measures **1 701 870 cycles** against **1 561 056** for the full
single-pass map, **+140 814 cycles (+9.02 %)**, because the score/softmax passes are recomputed
for each batch (commits 216 against 204, bridge bytes 458 752 against 434 176, `mxu_busy` 39 924
against 25 434, recalls 16 against 8, allocation stalls 184 against 188, evictions 184 against
188).  This replaces the earlier capacity boundary (the single-pass `+NVT=16` run used to stop at
the 11th resident `vmzero` with a `wait_idle` timeout); the batching schedule is a measured
program-level solution rather than an enlarged physical pool.

### 16.26.4 MXU physical direction before enlarging the array

The one measured full-MXU netlist remains the IHP sg13g2 area point of §21.58.6: `sxrv_mxu` maps
only with the explicit no-share/fast-ABC flow, **724 678 cells, 35 282 FFs, 1 728 422.8 um2
sequential, 9 009 555.9 um2 = 1 241.4 kGE at 7.2576 um2/NAND2**
(`ppa/results/asic_ppa.csv`, log `ppa/logs/asic_ihp-sg13g2_sxrv_mxu.host.log`).  That run maps the
operand buffers and the accumulator pool as **standard-cell registers, not SRAM macros**, and it is
area only: no timing, repair, STA, capacitance extraction or power analysis has been run on the
netlist.  The Sky130 run did not map, and the `SXRV_SRAM_IHP` macro path has not been simulated
here, so no target-node frequency, power or macro timing is claimed.

The physical direction therefore stays in the order below, before any enlargement of the Matrix
Array:

1. **Operand buffer SRAM-ization.**  Today both operand stores are flop storage (`PW = 2`,
   `KM = 8` -> 4 KiB total, §16.15.2).  The streaming target `PW = 2, KM = 512` is 64 KiB per
   operand pair, which is four times an accumulator tile and is not a flop design.  A real SRAM
   macro would make the read registered and move prefetch into the feed (§16.15.2); the feed is the
   place to adapt the interface, not the array.
2. **Accumulator pool layering and banking.**  The decoupled map already separates the logical
   namespace from the physical home pool: keep the two PE-local shadow slots as near-PE registers,
   and implement the `PHYS_TILES` homes as banked storage (macros in a target flow) rather than
   replicating every logical id.  One 32x32x32-bit tile is 32 768 bits; at the repository's
   Sky130 DFF calibration (5.33 GE/bit) one more slot is about 175 kGE and eight slots about
   1.2 MGE (§16.19.2), which is why the pool size is a macro decision.
3. **FEDP/MAC pipeline and local interconnect.**  Keep accumulator feedback and C local to the PE
   (no cross-PE fabric, §16.8.2) and pipeline the FEDP/MAC and operand broadcast locally before
   widening the array.  Section 16.8.1's measured residency schedule already shows the tile loop
   is dominated by operand delivery and control, not by adding more rows.

All verification logs for this section: `attn_final_id8_nvt2.log`,
`attn_final_id8_nvt4.log`, `attn_final_small_nvt2.log`, `attn_final_small_nvt4.log`,
`attn_final_small_nvt8.log`, `attn_final_full_nvt8.log`, `attn_final_full_nvt16.log`,
`attn_final_small_nvt16.log`, `attn_baseline_oldviq_small_nvt8.log`, `tb_sxrv_lane`
(`lane_final_run.log`) and `make lint` (`lint_final.log`).
