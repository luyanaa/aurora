# 15 — Correctness audit, M0 closure, and what the next four milestones are

> **Scope.** A review of the Phase 2 tree found ten defects that are not "features not built
> yet" but wrong behaviour in what is already committed: three of them corrupt architectural
> state, two make the memory system non-standard, and five are unbounded assumptions. This
> report records the audit item by item, fixes the ones that must be fixed before any new
> computation is added (M0), and writes down the milestones, research questions, benchmark set
> and generator work that follow — so that they are tracked rather than remembered.

## 15.1 The audit, verified against the RTL

Every row below was checked in the source, not accepted from the review. "Verdict" says what
happened to it in this milestone: **fixed**, **recorded** (design work, no code change here),
or **rejected** (the claim did not hold).

| # | Claim | Where | Verdict |
| --- | --- | --- | --- |
| 1 | OP-V `funct3 = 111` is used as a private space | `sxrv_pkg.sv` | fixed — standard RVV subset, SX ops moved to custom-0/1 |
| 2 | `alloc_req` is not gated by `push_ready`, so physical registers leak | `sxrv_sequencer.sv` | fixed |
| 3 | Tail merge reads an old mapping that no dependency check covers | `sxrv_sequencer.sv`, `sxrv_viq.sv` | fixed |
| 4 | A faulted instruction can commit its mapping | `sxrv_sequencer.sv`, `sxrv_rat.sv` | fixed |
| 5 | HOLSU puts an 8-byte payload at lane 0 regardless of address | `sxrv_holsu.sv`, `sxrv_axi_ram.sv` | fixed |
| 6 | Both LSUs move the whole register and ignore `vl` | `sxrv_hblsu.sv`, `sxrv_holsu.sv` | fixed for the HBLSU, recorded for the HOLSU until a mask exists |
| 7 | CVA6 presents a 2-bit id to a 16-entry VIQ | overlay `0004` | recorded — needs a tag policy, not a width patch |
| 8 | Fence ordering uses `seq >`, which wraps | `sxrv_viq.sv` | fixed |
| 9 | AXI address is truncated to 32 bits | `sxrv_core.sv` and both LSUs | recorded — 32 bits is a deliberate Phase 2 limit, documented |
| 10 | Scatter is verified at unit level but unreachable from the core | `sxrv_pkg.sv` decode | fixed — a scatter op now exists and routes to the HOLSU |

The two rejected-from-the-start claims are worth stating: nothing in the tree *silently*
succeeds on an unconnected bus any more (report `14` fixed that), and the `sxrv_fu_null` fault
timing is a single pulse in the retiring cycle, not "one cycle before" — that was a comment bug,
fixed in report `14`'s pass.

## 15.2 Three defects that corrupt state

These are the ones that matter, because each produces a wrong architectural value rather than a
stall, and none of them is visible in a directed test that does not look for it.

**The allocation leak.** `alloc_req` was `issue_valid && dec.valid && writes_vreg`, while the
RAT consumes a free bit whenever `alloc_valid && alloc_ok`. With the VIQ full, `push_ready` is
low, `issue_ready` therefore stays low, and the upstream CV-X-IF host keeps `issue_valid` high
— which burns one physical register per cycle with nothing enqueued. The failure mode is
delayed and total: the free list empties, every instruction then stalls in `issue_ready`, and
the symptom is a core that stops accepting work after N cycles of backpressure with no
structure visibly full. The fix is one term, and the invariant that goes with it: **the free
bitmap changes only on the event that enqueues the entry**, which is also the only event that
remaps the name. A register that is proposed but not accepted is not allocated.

**The tail-merge RAW.** `reads_vd` was set only for the fused multiply-add, on the theory that
it is the only read-modify-write form. It is not: **every** operation writing a vector register
reads the old `vd` when `vta = 0`, because the lane merges the tail from the destination. So a
`vadd` with `vl = 40` dispatched while the load that owns the tail of its destination was still
in flight, and the merge read a register nobody had written. The check in `sxrv_viq` was correct
for the hazard it knew about; the hazard it did not know about had no entry. `reads_vd` is now
`sxrv_reads_vd(instr, vtype[6], dec)` — RMW forms always, plus any writing op under `vta = 0`.

**The faulting commit.** `commit_valid` and `free_valid` were asserted on `retire_fire` alone.
A faulted operation therefore committed its destination mapping (a register no unit will ever
write, so every later read of that name returns whatever silicon noise is in it), and freed the
*old* mapping, which is the register that actually held the correct value. Both halves are
wrong and they are wrong in opposite directions. Now: a fault retires without committing, frees
`pr_dst` (the register it allocated), and rolls `spec[vd]` back to `pr_old` through a new
one-register rollback port on the RAT. The rollback is deliberately not a flush: flushing would
discard the mappings of every younger instruction, and a precise trap is raised by the commit
stage, which is what kills them.

## 15.3 The encoding namespace had to change before anything else

`funct3 = 111` in OP-V is the vector-configuration encoding (`vsetvli`, `vsetivli`, `vsetvl`).
The package claimed the space was ours and even asserted that "bit 31 of an OP-V word must be 1
because it is funct6[5]" — that assertion is why the integer ALU ended up at `funct6 = 0x2A`
instead of at RVV's `vadd`.

The tree now has three namespaces and no overlap:

| Space | Contents |
| --- | --- |
| `0x57` OP-V, `funct3` = OPIVV/OPFVV/OPMVV/OPIVI/OPIVX/OPFVF/OPMVX | the standard RVV subset the datapath executes: `vadd`, `vsub`, `vand`, `vor`, `vxor`, `vmul`, `vfadd`, `vfsub`, `vfmacc`, in their real encodings, SEW = 64, LMUL = 1 |
| `0x57` OP-V, `funct3 = 111` | vector configuration: `vsetvli`/`vsetivli`/`vsetvl`. Decoded, accepted, retired as a no-op until the vector CSR file exists |
| `0x07`/`0x27` with `mop` | `mop = 00` unit-stride and `mop = 10` strided to the HBLSU; `mop = 01` indexed to the HOLSU as `OP_VGATHER`/`OP_VSCATTER` |
| `0x0B` custom-0 | SX vector extensions: `vrec`, `vscan`, `vexpand`, `vbrev`, `vsfu`, `vld.acc`, `vst.acc`, `fence.v` |
| `0x2B` custom-1 | matrix and DMA: `vmmacc.k32`, `dma.2d`, `dma.wait`, `vrgather.acc` |

Two consequences worth stating. First, `op_e` had to widen from four bits to five: it was full
(`0`–`15`, all assigned) and a scatter plus a `vsetvl` need two more. That is a change to every
structure carrying an op code, which is why it belongs in a correctness milestone and not in the
sprint that happens to need a scatter. Second, `vsetvli` retiring as a no-op is honest and
useful: it lets a standard RVV ELF run to the point where it needs a CSR, instead of dying at
decode with an illegal instruction the compiler cannot explain.

### Field-level map, as built

Vector load (`0x07`) and store (`0x27`). The positions were taken from the assembler, not from
a diagram — `vle64.v v1,(x2)` is `0x02017087` and `vluxei64.v v1,(x2),v3` is `0x06317087`:

| bits | field | notes |
| --- | --- | --- |
| `[31:29]` | `nf` | `000` in the subset (one field) |
| `[28]` | `mew` | `0` |
| `[27:26]` | `mop` | `00` unit-stride, `01` indexed-unordered, `10` strided, `11` indexed-ordered (not decoded) |
| `[25]` | `vm` | `1` unmasked, `0` masked. **Not** bit 26 |
| `[24:20]` | `rs2` / `lumop` / `sumop` | register for `mop = 01`/`10`; `00000` for the plain unit-stride form |
| `[19:15]` | `rs1` | base address |
| `[14:12]` | `width` | `111` = 64-bit |
| `[11:7]` | `vd` (load) / `vs3` (store) | a store's data register lives here, which is the `vd` field |
| `[6:0]` | opcode | `0000111` / `0100111` |

OP-V (`0x57`) arithmetic. `funct3` is the format and `funct6` the operation, and neither alone
is an operation — `vadd` and `vfadd` are both `funct6 = 000000`, `vsub` and `vfsub` both
`000010`:

| funct3 | format | funct6 | instruction | note |
| --- | --- | --- | --- | --- |
| `000` | OPIVV | `000000` | `vadd.vv` | |
| `000` | OPIVV | `000010` | `vsub.vv` | |
| `000` | OPIVV | `001001` | `vand.vv` | |
| `000` | OPIVV | `001010` | `vor.vv` | |
| `000` | OPIVV | `001011` | `vxor.vv` | |
| `010` | OPMVV | `100101` | `vmul.vv` | |
| `001` | OPFVV | `000000` | `vfadd.vv` | |
| `001` | OPFVV | `000010` | `vfsub.vv` | not `000001`, which is `vfredusum.vs` |
| `001` | OPFVV | `101100` | `vfmacc.vv` | not `100100`, which is `vfmul.vv` |
| `001` | OPFVV | `100000` | `vfdiv.vv` | decoded, no datapath, faults at the VFU |
| `111` | — | bit 31 = 0 | `vsetvli` | retired as a no-op |
| `111` | — | `[31:30] = 11` | `vsetivli` | retired as a no-op |
| `111` | — | `[31:25] = 1000000` | `vsetvl` | retired as a no-op |

Configuration immediates: `vtypei` sits at `[30:20]` for `vsetvli` and `[29:20]` for
`vsetivli`, positioned so that bit `20+k` carries `vtype` bit `k` — `vma = [27]`, `vta = [26]`,
`vsew = [25:23]`, `vlmul = [22:20]`. AVL is `rs1` for `vsetvli`/`vsetvl`, a 5-bit immediate at
`[19:15]` for `vsetivli`, and `rs2` is the `vtype` for `vsetvl`.

SX operations, moved out of the standard space:

| major | funct3 | operation | `op_e` | unit |
| --- | --- | --- | --- | --- |
| `0x0B` custom-0 | `000` | `vrec` (`funct6 000000` vv, `000001` vf) | `OP_VREC` | VFU |
| `0x0B` custom-0 | `001` | `vscan` | `OP_VSCAN` | VFU |
| `0x0B` custom-0 | `010` | `vexpand` | `OP_VEXPAND` | SFU |
| `0x0B` custom-0 | `011` | `vbrev` | `OP_VBREV` | VFU |
| `0x0B` custom-0 | `100` | `vsfu` | `OP_VSFU` | SFU |
| `0x0B` custom-0 | `101` | `vld.acc` | `OP_VLD_ACC` | HBLSU |
| `0x0B` custom-0 | `110` | `vst.acc` | `OP_VST_ACC` | HBLSU |
| `0x0B` custom-0 | `111` | `fence.v` | `OP_FENCE_V` | — (retires in the queue) |
| `0x2B` custom-1 | `000` | `vmmacc.k32` (`k` in `[19:15]`, `fmt` in `[24:22]`, `vm` in `[25]`, tile index in `[11:7]` — see [`16`](16-nonlinear-and-matrix.md) §16.6) | `OP_VMMACC` | MXU |
| `0x2B` custom-1 | `001` | `dma.2d` | `OP_DMA2D` | DMA |
| `0x2B` custom-1 | `010` | `dma.wait` (`tag = inst[17:15]`) | `OP_DMA_WAIT` | — (waits on the DMA bitmap) |
| `0x2B` custom-1 | `011` | `vrgather.acc` | `OP_VGATHER` | HOLSU |

`op_e` is five bits: `0`–`15` unchanged (`OP_NONE`, `OP_VALU`, `OP_VREC`, `OP_VSCAN`,
`OP_VEXPAND`, `OP_VBREV`, `OP_VLD`, `OP_VST`, `OP_VLD_ACC`, `OP_VST_ACC`, `OP_VGATHER`,
`OP_VMMACC`, `OP_VSFU`, `OP_DMA2D`, `OP_FENCE_V`, `OP_DMA_WAIT`), then `OP_VSCATTER = 16` and
`OP_VSETVL = 17`. Keeping the first sixteen in place is what makes the widening a field-width
change rather than a renumbering of everything that quotes an op.

### Four premises this milestone had to correct

Each was checked against the assembler rather than against memory, because all four are the
kind of error the encoding change exists to remove:

1. `mop` is `[27:26]` and `vm` is `[25]`, not `[26:25]` and `[26]`.
2. `vfsub.vv` is `funct6 = 000010`; `000001` is `vfredusum.vs`.
3. `vfmacc.vv` is `funct6 = 101100`; `100100` is `vfmul.vv` (and `vfmul` has no accumulator,
   so "`vd += vs1*vs2` at `100100`" describes an instruction that does not exist).
4. `vta = 1` is the *tail-agnostic* policy, so the tail merge that reads the old `vd` happens
   at `vta = 0`. Encoding evidence: `vsetvli e64,m1,tu,ma` = `0x098170d7` and
   `vsetvli e64,m1,ta,mu` = `0x058170d7` differ only in bit 26.

One more consequence, which is RTL and not encoding: in the standard map a store's data
register is `vs3 = [11:7]`, the field a load uses for `vd`. Both LSUs take a store's data from
`pr_src2` instead, which was the private map's convention. Until that is changed,
`disp_req_i.pr_acc` — the renamed mapping of the register named in `[11:7]` — is the port a
store must read, and `sxrv_reads_vd` reports store forms as readers of `vd` so the queue
enforces the RAW on the data register.

## 15.4 Memory: two semantics that were only true of the model

**`vl` was not consulted.** Both LSUs moved the whole register, so a store with `vl = 40` wrote
1024 bytes of a 128-element register and clobbered 88 elements past the architecturally legal
range — silently, correctly-looking in a directed test whose buffer is padded. The HBLSU now
stops at `vl`, emits a shorter burst instead of a full one, completes without traffic at
`vl = 0`, and leaves elements at or past `vl` untouched in the file.

**The narrow-transfer lane rule.** An 8-byte AXI4 transfer at address `A` must use the byte
lanes selected by `A[5:3]` and `WSTRB = 8'hFF << (8*A[5:3])`, with read data returned on those
same lanes. The HOLSU drove lane 0 always, and `sxrv_axi_ram` decoded that same convention, so
the pair agreed with itself and with no AXI slave on earth. Both now implement the rule: the
unit from a function of the address, the model from `WSTRB` and the address low bits. The
full-width bursts the HBLSU issues are unaffected (rotation by zero).

## 15.5 Recorded, not built

Everything below is a design decision or an experiment, not a defect. It is written down here so
that the next milestone has a starting point that is not a chat log.

### Vector chaining is the real architectural gap

The 16-entry VIQ dispatches out of order but still requires a producer to have *completed*.
SX's whole performance story is the opposite: consume producer group `g` while it computes
group `g+1`. The recommended shape is VRF-mediated chaining, not FU-to-FU bypass:

* one ready bitmap per physical register, one bit per element group (32 groups per register at
  `VLEN = 16384` and 8 lanes with one FP64 element per group per lane);
* 192 physical registers × 32 bits = 6144 bits of readiness, which is a sum of small SRAMs and
  well inside what this project can build;
* a consumer waits only for the groups it is about to read, so the group index becomes part of
  the dependency check in `sxrv_viq`;
* an ALU/FMA/PERM/reduction split in the VFU, because one lane-wide function unit cannot chain
  with itself;
* in-order retirement stays exactly as it is — chaining is a dispatch-side mechanism.

Saturn is the reference to read first: it does VRF-backed element-group chaining rather than an
all-pairs bypass network, which is the only version of the idea that closes timing at 1.6 GHz.

### Interleaving, tail merge, and the FMA

The core issues 128 elements in **72 cycles**, which is 1.78 elements per cycle against a
four-lane ideal of 4.00 — **44.4%**, and the phase-to-phase improvement (0.76 → 1.78) came from
the operand collector, not from more lanes. The remaining gap is structural, not a matter of
adding lanes, so it needs three separate attacks in this order:

1. **Block interleaving wastes lanes on short vectors.** Element `i` of lane `l` is
   `l*ELEMS + i`, so a `vl` of 40 at 32 elements per lane leaves lanes 1–3 with eight elements
   each and the vector finishes at the speed of the lane that got a full slice. Cyclic
   interleaving (`l + L*i`) balances any `vl`. It touches the LSU and the permutation network,
   so it is a generator parameter with both layouts kept, not a swap.
2. **Tail merge rides the critical path.** Reading old `vd` for every writing op costs a third
   operand read, a bank slot, and VRF muxing even when `vta = 1` makes the read useless. The
   options are in report `14`; the cheapest immediate win is to *not* read `vd` when
   `vta = 1`, which is one term in the lane's collector request and is measurable.
3. **The FP wrapper accepts one operation every two cycles.** For 1.6 GHz and 102.4 GFLOPS the
   FMA needs initiation interval 1, per-instruction latency as a parameter, dynamic rounding
   from `frm`, and flags reduced to `fflags`. One FP64 FMA per lane per cycle is the only
   configuration in which `2 * lanes * f` is an honest peak number.

The 192-register choice is not frozen either: 192 × 2 KiB is **384 KiB per core** of vector
storage, four cores is 1.5 MiB, before ECC and metadata. The 64 KB in the specification is
architectural capacity, not silicon. Whether full renaming pays for itself at that size is
research question 2 below.

### Memory-level parallelism, and why the two LSUs must not be exclusive

At four outstanding credits per lane, eight lanes and a 110-cycle latency, the ceiling is
`8*4*8 B / 110 * 1.6e9 ≈ 3.7 GB/s` of random-access bandwidth — Little's law, not a tuning
knob. The AXI address channel accepts one request per cycle, which caps it again at
`8 B * 1.6 GHz = 12.8 GB/s` before any latency argument. The development order that follows from
that is: correct semantics (M0), credits 32–128 per lane as a sweep, a line coalescer that merges
same-cache-line gathers, more address generators, multi-outstanding PTW, more memory ports, and
address-stream prefetch last. The coalescer is likely worth more than raw depth for SpMV, FFT
and any gather with spatial locality.

Serialising the two LSUs on one AXI master was a Phase 2 simplification that costs exactly the
overlap the split exists for: a streaming coefficient read, an indexed gather, a streaming write
and a prefetch are the normal case in a scientific inner loop, and they now take turns. The
shared-master mux is honest (the units are serialised at dispatch anyway) but it is a
placeholder for a real memory scheduler with per-unit QoS.

### One address-translation path, not two

`BYPASS = 1` and the 32-bit AXI address mean the core is physically addressed today, while
`sxrv_l2tlb` exists on the side. The MMU, PMA/PMP, ASID, permissions, `sfence.vma` and fault
restart must become one path with one policy before the HOLSU can turn translation on; two
half-built translation mechanisms are worse than one missing.

### Verification has four layers and we had one when this was written

Directed tests brought the design up and will not find the next class of bug — the three state
bugs in §15.2 were all found by reading, not by simulation. The layers to build, in order:
Spike plus a custom-extension functional model (ISA reference), an instruction-by-instruction
differential runner comparing vector CSRs, VRF, memory and flags, a random instruction stream
mixing `vl`/`LMUL`/`SEW`/masks/register overlap/exceptions, and formal properties over the RAT,
VIQ, credits and retirement invariants. The clock-domain seeds, the instruction generator and
the Spike harness are shareable with other RVV work; the RTL is not. (§15.15 later delivered the
first two at the vector back-end level: Spike runs the program, the RTL runs the same words, and the
arrays are compared byte for byte.)

## 15.6 Milestones

| Milestone | Content | Exit criterion |
| --- | --- | --- |
| **M0 — correctness closure** (this report) | RAT allocation, tail RAW, fault retirement, AXI byte lanes, sequence wraparound, encoding namespace, `vl` in the LSUs | existing regression green plus new backpressure, fault, wraparound, short-`vl` and byte-lane tests |
| **M1 — standard RVV bring-up** | standard decoder, vector CSR file, SEW = 64 / LMUL = 1, standard load/store and arithmetic, whole CVA6 plus SX-RV running an ELF | a standard RVV ELF runs without private assembly macros and matches Spike |
| **M2 — execution throughput** | group scoreboard, chaining, independent ALU/FMA, II = 1 FMA, VRF optimisation, cyclic mapping | long-vector pure compute reaches ≥ 90% of the theoretical FMA rate |
| **M3 — memory architecture** | concurrent LSUs, coalescer, TLB/PTW, SPM, reduction, random-access depth sweep | STREAM, SpMV, stencil and FFT have both correctness and performance results |
| **M4 — research exploration** | VLEN / lanes / rename / chaining / memory topology / scalar width sweeps with real RTL PPA | quantified comparison against Ara2, AraXL and Saturn at equal resources |
| **M5 — SX extensions** | recurrence, scan, expand, bit reversal, async DMA, MXU, SFU, four-core cluster | the five research questions have answers, not opinions |

## 15.7 Research questions, benchmarks, generator work

**The five questions**, ranked by value: (1) does long-vector style still win in a modern
process once area, VRF capacity and total chip area are equalised — or does fewer scalar
resources for the same sustained throughput decide it; (2) does full vector renaming to 192
physical registers pay for 384 KiB per core; (3) what is the scalar supply requirement at a
fixed vector length, measured as critical-path share and stall attribution rather than as an
instruction-count ratio; (4) hierarchical chaining and the interconnect it implies above eight
lanes; (5) recurrence, scan and the other scientific extensions. Matrix units are last: the
literature is saturated. `VLEN = 16384` (256 FP64 elements) is a hypothesis under test in
question 1, not a frozen parameter.

**Benchmarks**, chosen to isolate a mechanism rather than to impress: vector add/multiply (VRF
and initiation interval), a dependent FMA chain (chaining), independent FMA streams (FPU
utilisation and dispatch), STREAM copy (HBLSU bandwidth), STREAM triad and DAXPY
(load-compute-store overlap), DOT and NRM2 (reduction), CSR SpMV (HOLSU, TLB, MLP), 1D/2D/3D
stencil (cache and SPM reuse), radix-2/4 FFT (permutation, bit reversal), prefix sum (scan),
tridiagonal solver (recurrence), then CG, HPCG and HPL once the mechanisms are understood.
Every run reports `fpu_active_cycles`, `vrf_bank_conflict_cycles`, `chain_wait_cycles`,
`issue_starvation_cycles`, `viq_full_cycles`, `lsu_credit_stall`, `tlb_miss_cycles`,
`useful_bytes`, `transferred_bytes` and `scalar_critical_cycles` — not just IPC and GFLOPS.

**Generator.** The `DesignPoint` tree grows from a coefficient table into a real structural
description: ISA (VLEN, ELEN, extensions, supported SEW/LMUL), execution (cores, lanes, DLEN, FU
count/latency/II, chaining granularity), VRF (physical registers, banks, word width, layout,
SRAM implementation), memory (ports, credits, MSHRs, TLB/PTW, SPM/cache/channels) and
technology. The parameters are not independent and the generator must enforce the relations:
lanes × DLEN ≤ VLEN, physical registers × VLEN is a real capacity, credits × lanes × element
size is a real bandwidth. PPA measurements should cover the blocks that matter (VRF SRAM
mapping and mux area, FP64 FMA Fmax and energy per FLOP, lane sustained throughput, VIQ critical
path, HOLSU depth scaling, cross-lane permutation wiring) on sky130, GF180 and IHP SG13G2 before
any advanced-node extrapolation — and a standard-cell VRF must never be used as the area proxy
for an advanced-node SRAM macro.

## 15.8 What M0 changed, measured

*Nine defects fixed, three recorded, one rejected.* The regression grew from 207 directed checks
to **351**, and every fixed defect has a check that fails without the fix. The counts, measured:

| Testbench | Before | After | What the new checks cover |
| --- | --- | --- | --- |
| `tb_sxrv_sequencer` | 34 | **80** | 32 decode-table checks for the new map; T11 no register consumed under stall; T12 a fault commits no mapping and rolls the speculative map back; T13 a barrier that crosses the 6-bit sequence wrap |
| `tb_sxrv_hblsu` | 56 | **141** | 85 vl-aware checks: short load/store, mid-beat `vl`, `vl = 0` traffic-free, full-width regression, 4 KiB crossing |
| `tb_sxrv_holsu` | 50 | **63** | gather/scatter register roles per the standard, and the eight narrow-transfer byte lanes |
| `tb_sxrv_core` | 17 | 17 | unchanged count; gather now arrives through the standard indexed encoding |
| `tb_sxrv_lane` / `periph` | 28 / 22 | 28 / 22 | encodings only |
| `tb_sxrv_shim` | 59 | **60** | rejection moved to a genuinely unknown opcode, because a well-formed but unimplemented RVV encoding is now *accepted* and faults; §15.38.6 rebases the bench onto the acknowledgement contract |

Defect injection, run deliberately so the new checks are not decoration:

* reverting `alloc_req`'s `push_ready` term and the fault-aware `commit_valid` turns
  `checks=80 errors=0` into `checks=80 errors=3` — T11's leak check and its drain check, and
  T12's free-list check.
* the vl-aware HBLSU testbench, run against the pre-change unit, gives `141 checks / 44 errors`,
  all of them new, while all 56 pre-existing checks still pass — which is precisely why the
  defect survived them.
* two mutation proofs in the HOLSU (removing the page tag from a walk request) at unit level.

What the fixes cost and bought, measured: a short load of `vl = 40` used to issue 16 R beats
and 4 bursts for 128 fills; it now issues **5 R beats and 2 bursts for 40 fills**, and a short
store used to write **1024 bytes** where 320 were legal. `vl = 0` used to touch memory and now
completes in 6 cycles with **0 beats**. The 128-element case is byte-identical before and after,
which is the point: correctness without a performance regression on the path that was already
right.

### The stall T13 found, and what it was

A 16-deep VIQ filled with sixteen back-to-back `vadd`s stalled and never drained:
`count = 16`, `free = 17`, `barrier = 0`, `seq = 46`. The root cause is a two-assignment bug
in the occupancy counter, exactly where it was suspected:

```
if (retire) begin ... count <= count - 1; end
if (push)   begin ... count <= count + 1; end      // wins
```

A retire and a push in the same cycle are the normal case once the pipeline is full — every
accept coincides with a retire — and the second nonblocking assignment silently won, so the
occupancy **incremented** while the queue was emptying. `push_idx = head + count`, so the same
error also mis-addressed the slot being written. `count` is now updated once per cycle from a
single expression (`case ({push_fire, retire_fire})`), the flush clear moved with it, and model
lint confirms one driver. Measured: the pattern that used to hang now drains, and the whole
testbench fell from 2612 to 1975 cycles because the test no longer needs a drain between
issues. Sequencer checks: 80 → 81.

### Four things a review of this commit found, recorded for M1

1. **One barrier register is not enough.** Only one `barrier_seq` exists and a new fence is
   recorded only when `barrier_valid` is 0, so two fences in the queue give one barrier: when
   the first retires, the second does not become the barrier. Compute the barrier from the
   oldest un-retired fence in the queue, or keep a fence bitmap.
2. **Fault recovery is not yet a precise exception.** Rolling back one mapping and freeing
   `pr_dst` is right for the faulted instruction, but younger instructions in the queue that
   depend on its uncommitted mapping are not discarded. The full transaction is: block
   dispatch and commit, drop every younger entry, restore `spec` from `arch`, reclaim the
   speculative registers, and quiesce the memory units — coordinated with CVA6's exception
   port.
3. **Gather/scatter is still an absolute-address gather.** The offset register's value is
   used as the address; standard RVV indexed accesses are `X[rs1] + V[vs2]`. The encoding and
   the routing are standard now, the address arithmetic is not. `vlse64.v`/`vsse64.v` decode
   and route but the HBLSU ignores the stride, and the masked forms have no mask. Until they
   are implemented, strided and masked memory operations must **reject or trap**, not execute
   with the wrong semantics.
4. **`vl` alone is not tail-undisturbed.** Not writing the tail of the freshly allocated
   physical register is not the same as preserving the tail of the architectural one: the
   destination is a new register, so the old mapping's tail has to be copied, merged, or
   handled by group-level copy-on-write. `vl = 0` is the same problem in its purest form — a
   register with no valid data must not be committed as the architectural register.

```
make check   # lint 13 modules / 0 warnings, 351 checks, area, anchors, overlay, generator
#             (the count is 381 after section 15.10)
```

## 15.9 HBLSU `vl` closure, measured

§15.4 states the contract; this is what implementing it cost and what it now measures. The unit
folds `vl` into two numbers per lane at the accept — `op_n[l] = clamp(vl - l*ELEMS, 0, ELEMS)`
and `op_beats[l] = ceil(op_n[l] / EPB)`, plus the index of the lane's last legal element — and
every counter, arbiter and channel then compares against those instead of `BEATS`. Consequences
that are not optional:

* The AR and AW arbiters skip a lane with zero beats, because AXI has no zero-length burst
  (`arlen = -1` is 255). A lane past `vl` therefore does not appear on the bus at all.
* `ARLEN`/`AWLEN` are the lane's own beat count, so a slice that ends inside the lane's window
  is a shorter burst, not a full one whose tail is discarded.
* The store's final partial beat is strobed byte-exactly: `WSTRB` masks the elements past `vl`.
  A burst-length fix alone is not enough here — the burst would be right and the beat would
  still write the four elements after `vl`. This is also why the store path needed a registered
  `st_cap_beat`: the push condition was "the element is number `EPB-1`", which is only true
  because every beat used to be full.
* The fill port retires a lane's last beat early, at the last legal element, so a load never
  presents an element at or past `vl` to the VRF and the tail of the destination keeps its
  value.
* `vl = 0` gives every lane zero beats, so `st_lane_done`/`ld_lane_done` are true immediately
  and the completion is two cycles after the accept, with no AR, no AW, no beat and no B.

Measured with `make sim`'s HBLSU binary, three memory latencies, one operation per row. Beats
are AXI handshakes; cycles run from the drive to the last quiet cycle.

| Operation | `vl` | Beats | Bursts | Cycles @ lat 4 / 28 / 110 |
| --- | --- | --- | --- | --- |
| load | 128 | 16 | 4 | 67 / 163 / 491 |
| load | 44 | 6 | 2 | 43 / 79 / 243 |
| load | 40 | 5 | 2 | 43 / 75 / 239 |
| load | 0 | 0 | 0 | 6 / 6 / 6 |
| store | 128 | 16 | 4 | 80 / 248 / 903 |
| store | 44 | 6 | 2 | 54 / 126 / 453 |
| store | 40 | 5 | 2 | 53 / 125 / 452 |
| store | 5 | 1 | 1 | 17 |
| store | 0 | 0 | 0 | 6 / 6 / 6 |

The full-width rows are identical to the pre-change numbers to the cycle (67/163/491 and
80/248/903), which is the regression statement: honouring `vl` costs nothing when `vl` is the
register width. `tb_sxrv_hblsu` went from 56 checks to **135**, and the 80 new ones sit where
the old test could not look — the AXI monitor derived its expectations from `LANES * BEATS`
and `WSTRB == '1`, so it could only ever confirm a full-width burst.

**Address arithmetic across a 4 KiB boundary.** `base + lane*LANE_BYTES` is computed once per
burst and no per-element address is ever formed, so the only failure mode is a carry out of the
low address bits. Checked at `base = 0xEF00`, where lane 1's window starts exactly at `0xF000`:
store and load are byte-exact for all 128 elements, and a `vl = 40` load at the same base
returns five correct beats across the boundary. It is correct; no fix was needed.

**Two latent defects in the same file, found while doing this.** The simulation-only
address-space check was `base + LANES*LANE_BYTES` for every request, so a legal short operation
near the top of the 32-bit space would have fataled; it now uses the `vl`-bounded footprint.
And the fill-count contract asserted `fills == LANES*ELEMS` on the completion of any operation,
which only worked because the guard skipped stores; it now compares against the accepted `vl`
and is reset on every accept.

## 15.10 The second M0 pass: barriers, recovery, legality, and the address arithmetic

The four items §15.8 recorded for M1 were not all the same size. Three of them turned out to be
state-machine work inside modules that already exist (`fence.v`, fault recovery, the HOLSU's
address), one was a decode decision, and one — the tail merge — is the only item on the list
that needs a new datapath. This section is what the first four cost and what they now measure.

`make check` is green at **381 checks** (sequencer 96, peripherals 22, lane 28, HBLSU 141,
HOLSU 77, core 17), 13 modules lint clean, six anchors, four patches, generator drift clean. The
area ledger still reads 511 integration + 1 182 execution kGE: it is a hand-maintained estimate and
this pass did not move it, so nothing here claims a measured delta — the adder and the `vl` latch
add a little to the HOLSU, the retired sequence comparator subtracts a little from the queue, and
the next ASIC run is what will say by how much.

### A regression this pass found in its own predecessor

`e84a7c7` was verified with `make lint` only. `make sim` was red at that commit, and not for a
design reason: the occupancy assertion it added computed the push slot as
`(4'(head) + 4'(count)) % 4'(DEPTH)`, and `4'(16)` is **zero**. The modulo was a divide by zero,
Verilator answered 0, and the assertion fired the first time the queue legitimately wrapped
(`head = 3, count = 14`, where slot 0 really is live). The message said "push into a slot which
is still valid" — a plausible-sounding design bug that did not exist.

The lesson is not "assertions are hard", it is that a check which re-derives an index instead of
using the one the logic uses can only ever be wrong in a way that looks like a finding. It now
asserts `!ent[push_idx].valid`, which is the same expression the push uses. Recorded here because
the previous section reported this commit as closed on the strength of a lint run, and the
sequencer bench is what would have said otherwise.

### Multi-fence ordering: the barrier is derived, not latched

`fence.v` latched the *first* fence and cleared it on that fence's retirement. A second fence
arriving while the first was live was never recorded, so the sequence

```
vadd, fence.v, vadd, fence.v, vadd
```

lost its second barrier entirely: the cycle the first fence retired, everything younger — including
what the second fence was meant to hold — dispatched.

The fix removes the latched state instead of extending it. `barrier_valid`/`barrier_age` are now an
`always_comb` scan for the *oldest live fence* (`ent[i].valid && ent[i].is_fence &&
age[i] < count`, minimum age wins), and eligibility blocks any entry whose `age` exceeds it. Two
consequences worth stating:

* Any number of fences in flight is correct with no extra state, and there is no per-fence bookkeeping
  to get wrong when three of them overlap.
* The 6-bit modular sequence comparison disappears from the barrier entirely. Entries live in the
  contiguous window `[head, head+count)`, so queue age orders them exactly; the sequence number
  needed a "the distance is below HALF" argument that the multi-fence case does not support. `seq`
  stays in the entry as an observability field and is no longer compared.

Three assertions were added with it: the barrier names a live fence, no live fence is older than the
barrier, and nothing younger than the barrier is dispatched. `tb_sxrv_sequencer` T14 drives
`vadd, fence A, load, fence B, vadd`, with the trailing `vadd` in a different unit and on disjoint
registers so that only the second barrier can hold it. Against the previous RTL the same test
fails three checks; against the derived barrier it passes, and the check that discriminates is that
the trailing `vadd` dispatched no earlier than the load's own latency after the load went out.

### Fault recovery is one transaction

`e84a7c7` rolled back one register — the faulting instruction's own — and left every younger entry
in the queue. Those entries then retired behind a trap, committing mappings whose dependencies had
been resolved against a speculative map that no longer existed. Concretely, for
`vadd v1 (faults), vadd v1, vmacc v2, v1`: the architectural map of `v1` returns to its pre-fault
value while the queue still holds consumers of the discarded mapping.

Recovery is now a whole-queue flush one cycle after the faulting instruction retires
(`fault_recover_q` folds into `flush_all`), which drops the younger window, restores `spec <= arch`
and rebuilds the free bitmap from the committed map. Every physical register the discarded
instructions had allocated comes back, and so does the faulting instruction's own destination. Issue
is held for the fault cycle and the flush cycle, so nothing slips into the gap.

`tb_sxrv_sequencer` T15 measures the architectural outcome rather than the mechanism: the committed
map of both registers the younger instructions wrote, the speculative map equalling the committed
map, the free list being whole, the queue being quiet, and a fresh operation committing normally
afterwards. Against the previous sequencer exactly one check fails — the committed map of the
younger write — which is the defect, stated as an architectural fact.

What this still does not do is quiesce the units: an operation dispatched in the fault cycle runs to
completion and its writeback is dropped by the queue's incarnation tag. CVA6's exception port is
what turns that into a pipeline redirect, and wiring it is an M1 item, not something to half-build
here.

### Strided and masked memory: rejected at decode, deliberately

§15.8 item 3 said these must reject or trap. They now reject, and the rule stays the one in the
`sxrv_pkg` header: an encoding whose *semantics* we do not implement is illegal rather than
executed as something else.

* `vlse64.v`/`vsse64.v` (`mop = 10`) used to decode to `OP_VLD`/`OP_VST` and the HBLSU never read
  `rs2`, so a strided load read a unit-stride vector from the base. The stride is not a refinement
  of the address, it *is* the address; the form stops decoding until the HBLSU's generator consumes
  `rs2` (M3).
* Masked forms (`vm = 0`) used to decode, and no unit has a mask operand, so a masked load executed
  unmasked. `vm = 1` is now part of the load/store decode condition. Arithmetic is unaffected:
  it still decodes and faults at the unit, which is the pre-existing legal-with-fault path.

The old decode-table check asserted the strided mapping (`vlse64.v -> OP_VLD`). It was replaced, not
deleted, by five checks: strided load and store are not decoded, masked load, masked store and
masked indexed gather are not decoded. That is a change of contract, not a weakened test, and the
report's own claim in §15.4 had already been wrong about which behaviour was implemented.

### HOLSU: `X[rs1] + offset`, and `vl` as a bound

Two standard semantics the unit did not have, both silent when wrong.

The offsets were being used as the element addresses. Standard RVV defines `A_i = X[rs1] +
V[vs2]_i`, so the register in `vs2` is a vector of byte offsets and the base is a scalar. This is
correct only for a zero base register — which is what every existing test supplied, so the defect
was invisible: a compiler that leaves a live pointer in `rs1` gets a gather to a wild address. The
unit now latches `rs1` at dispatch, forms `va_sel = base_q + idx_sel`, and freezes the *offset* in
`va_q` so a parked lane cannot add the base twice.

`vl` was reported and ignored; the operation moved the whole register. With block interleaving lane
`l` owns `[l*ELEMS, (l+1)*ELEMS)`, so the fix is `lane_ecnt(l) = clamp(vl - l*ELEMS, 0, ELEMS)`: a
lane whose window is entirely above `vl` never leaves `L_N`, the last-element test compares against
its own count, and `vl = 0` issues nothing at all. Elements above `vl` are never fetched, so they
are never filled — which is the property the destination's unchanged contents demonstrate.

Measured, in `tb_sxrv_holsu` (63 → **77** checks, one environment per parameterisation):

| Case | Before | Now |
| --- | --- | --- |
| gather, `rs1 = 0xE000`, identity offsets | reads address `offset` | 128 elements byte-exact from `0xE000 + offset` |
| scatter, `rs1 = 0xE800`, identity offsets | writes address `offset` | 128 elements byte-exact at `0xE800 + offset` |
| gather, `vl = 40`, 4 lanes × 32 | 128 AR, 128 fills | 40 AR, 40 fills, 88 elements untouched |
| gather, `vl = 0` | 128 AR | 0 AR, 0 fill, completes |
| scatter, `vl = 40` | 128 W beats, whole register | 40 AW/W, 88 elements keep their preload |

The unit's own fill-count assertion was written as `fills == LANES*ELEMS` and had to become
`fills == min(vl, LANES*ELEMS)`. Writing that exposed one more instance of the same bug class as the
VIQ assertion: the first version stored the expected count in `ECNT_W+1` bits, which is 7, and
`128 mod 128 = 0` — so every full-width gather then "expected 0 fills". The width is now its own
parameter. Two assertions in two modules, both wrong in the same way: a width or an index
re-derived by hand instead of taken from the logic that owns it.

### What is still open from the M0.1 list

* **HBLSU tail merge under renaming.** Unchanged and now the largest single item: the destination
  of a load is a fresh physical register, so not writing the tail is not preserving it. This needs
  either a copy of the old tail into the new register or group-level copy-on-write, and `vl = 0`
  needs the same answer in its purest form — a register with no valid data must not be committed.
* **Vector CSR file and `vsetvl` writeback.** `vsetvli/vsetvl`/`vsetivli` decode, retire in order
  and write nothing, so `vl`/`vtype` never leave the preload. Until this exists, a toolchain-generated
  RVV binary cannot get past its first `vsetvli` with a correct `vl`.
* **CVA6's exception port**, and with it the pipeline redirect that makes fault recovery a
  architectural trap rather than a sequencer-local transaction.
* **Stride and mask**, i.e. the two forms that now reject, and the HBLSU's per-element generator and
  the mask operand that would let them back in.

The next increment is the CSR file plus `vsetvl`, because it is the shortest path to the thing this
project has not done yet: run a standard RVV binary produced by a standard toolchain, and compare it
against Spike instruction by instruction.

## 15.11 The vector CSR file, and `vsetvl` writing `rd`

The configuration instructions were the last thing standing between this core and a
toolchain-generated RVV binary: `vsetvli`/`vsetivli`/`vsetvl` decoded, retired in order and
changed nothing, so `vl` never left whatever a testbench preloaded. That is now a real,
small piece of architectural state.

### What the file holds, and the two copies

`sxrv_vcsr` holds `vtype`, `vl`, `vstart` and `vlenb`. Two copies of the first two:

* **spec**, advanced at *accept*, is what the next instruction reads. Waiting for retirement
  would hand every vector instruction the `vl` of the instruction *before* the `vsetvl`, which
  is the classic way a vector loop runs the wrong number of elements.
* **arch**, written at *retirement*, is what a kill restores. `vstart` is zero and read-only —
  there is no precise restart yet — and `vlenb` is the constant VLEN/8.

The retirable value travels *in the instruction's queue entry*, so retirement commits what
that instruction computed rather than the newest speculative value. That distinction is the
one non-obvious rule in the module, and it is not decorative: with two `vsetvl`s in flight and
the second one blocked, committing `spec` writes the younger instruction's `vl` into the
architectural state while the younger instruction is still in the queue. `tb_sxrv_sequencer`
T16 constructs exactly that — A = 40, a held load, B = 7 — and expects `arch = 40` while
`spec = 7`. Replacing the commit ports with `csr_vl`/`csr_vtype` fails two checks, one of them
the kill that follows.

### The arithmetic, and the one choice the ISA leaves open

`vl` follows the spec's rules with one documented liberty:

| AVL | `vl` | Note |
| --- | --- | --- |
| `AVL <= vlmax` | `AVL` | exact |
| `AVL > vlmax` | `vlmax` | the ISA permits any value in `(AVL/2, vlmax]`; taking `vlmax` maximises the elements per strip-mine iteration |
| `rs1 = x0` | `vlmax` | `x0` is not a register read, it is "the maximum" |
| unsupported SEW or LMUL | `vill = 1`, `vl = 0` | a datapath that does not implement SEW = 32 must not claim the field exists |

`vtype` is resolved by the hardware, never trusted from software: `vtypei` is masked to the
eight defined bits and `vill` is computed from what this machine can do (SEW = 64, LMUL = 1).
`vtype[63] = vill` is the ISA's position for an XLEN-wide register, and `vill` forces `vl = 0`
— which now bites, because the HBLSU and HOLSU both obey `vl` (§15.9, §15.10). An unsupported
configuration therefore issues no transactions and writes no elements, instead of quietly
running at SEW = 64 with half the intended count.

### A defect found while wiring it

The decode's last statement was `d.wb = (d.op == OP_DMA_WAIT) && (d.rd != 5'd0)`. Setting
`d.wb` in the configuration-instruction branch had no effect: the post-processing line
overwrote it, `result_valid_o` never asserted for a `vsetvl`, and `rd` silently kept its old
value while `vl` was committed correctly. The check that caught it was the one that measures
the *result port*, not the CSR — the two halves of the instruction are independent, and only
one of them was broken.

### The one place the core does not use it yet

`sxrv_core` drives the sequencer's `vl_valid_i` from a parameter, `VL_FROM_PORT`, defaulting to
the side band: the core's `vl_i`/`vtype_i` boundary ports are the Phase 1 bring-up shape, and
its testbenches set `vl` per program rather than issuing `vsetvli`. With the parameter at
`1'b0` the core runs on the CSR file, which is the wiring a standard binary needs. Flipping the
default is a one-line change and belongs with the CVA6 overlay reading `vl` back from the
sequencer instead of keeping its own shadow copy (the 4-entry cache of `overlay/patches/0002`);
until then the honest statement is that the CSR works at the sequencer boundary and the core
boundary still offers the side band.

`make check` after this work: **398 checks** (sequencer 113, peripherals 22, lane 28, HBLSU 141,
HOLSU 77, core 17), 14 modules lint clean.

## 15.12 `vl = 0` under renaming, and what that says about the tail merge

§15.10 listed the HBLSU tail merge as the largest open item: under renaming the destination of a
load is a fresh physical register, so *not writing* the tail is not the same as *preserving* it.
The extreme case is `vl = 0`, where the whole destination should keep its value.

That case is now closed, and it closed at a different boundary than the one the item named. It is
not the LSU that has to fix it: an operation that moves no element should never have been given a
physical register in the first place. `eff_writes_vreg` in the sequencer drops the destination
allocation for a load or gather whose `vl` is zero, so nothing is allocated, nothing is committed,
nothing is freed, and `arch[vd]` keeps pointing where it did. The entry is still pushed and still
retires in order, so the memory-ordering rules still see the operation; it simply has no
destination.

The measurement is the committed map, not the free-list total: allocate → commit → free returns
the free list to the same number whether the rename happens or not, which is why the first version
of this check would have passed against the bug. T17 compares `arch[vd]` before and after, for a
load and for a gather, and reverting `eff_writes_vreg` to `dec.writes_vreg` fails exactly those
three checks.

### The general case is real, and it is narrower than it looked

For `0 < vl < vlmax` with a tail-undisturbed destination, the tail still has to be copied from the
old mapping to the new one - through the VRF, since `pr_acc` is a read port and `pr_dst` is the fill
port and the two regions are disjoint (`[0, vl)` written by the fill, `[vl, vlmax)` by the copy).
That is a copy engine, and this section does not build it.

What changes the priority is the tail policy the toolchain actually emits. `vsetvli e64, m1` with
no `tu`/`mu` suffix assembles to **tail-agnostic and mask-agnostic**: `vta = 1`, `vma = 1`. Under
`vta = 1` the tail of the destination is architecturally *unspecified*, so leaving the fresh
register's tail untouched is correct, not merely tolerated. Only code that explicitly asks for
tail-undisturbed (`vsetvli ..., tu`) requires the copy - and that is a smaller population than "any
short load", which is how the item was stated.

So the ordering changes: the tail copy moves behind the first milestone this project has not yet
reached - running a toolchain-generated RVV binary and comparing it against Spike - because that
binary will be `vta = 1` and does not depend on it. When the copy lands it will be for `tu` code,
and the honest statement until then is that `vta = 0` with a short `vl` is wrong for loads, which is
recorded here and in §15.10 rather than hidden behind a passing test suite. Nothing in the current
suite exercises it, because nothing in the current suite has a `vta = 0` load with a short `vl`; the
VFU path, which does merge its tail, is the one T4 of the core testbench covers.

`make check` after this work: **405 checks** (sequencer 120, peripherals 22, lane 28, HBLSU 141,
HOLSU 77, core 17).

## 15.13 Encodings from the toolchain, not from this repository

Every decode check in the suite used an encoder written *here*, which means it could only ever
prove that the decoder agrees with whoever wrote both. That is the failure mode §15.3 was about:
a private encoding space that was self-consistent and wrong.

The suite now carries a second table whose source of truth is outside the repository. clang 19
ships a RISC-V assembler with vector support, so `verif/toolchain/rvv_encodings.S` holds thirteen
real instructions and `scripts/check_toolchain_encodings.sh` (target `make tc-encodings`, part of
`make check`, skipped cleanly where no RISC-V assembler exists) assembles the file, extracts the
words from `.text`, and fails if any of them is missing from the decode table in
`tb_sxrv_sequencer`.

What it pins, all thirteen passing on the first run:

| Instruction | Expected |
| --- | --- |
| `vsetvli t0, a0, e64, m1, ta, ma` | `OP_VSETVL`, writes rd, `vtypei = 0xD8`, resolves without `vill` |
| `vsetivli t0, 4, ...` | `OP_VSETVL`, AVL from the immediate |
| `vsetvl t0, a0, a1` | `OP_VSETVL` |
| `vle64.v v1, (a1)` | `OP_VLD` on the HBLSU, `vd = v1`, `rs1 = a1` |
| `vle64.v v1, (a1), v0.t` | not decoded — masked, no mask datapath |
| `vle32.v v2, (a1)` | not decoded — SEW = 32 |
| `vadd.vv v2, v1, v1` | `OP_VALU`, `LOP_ADD` |
| `vfmacc.vv v2, v1, v3` | `OP_VALU`, `LOP_FFMA` |
| `vredsum.vs v6, v1, v0` | legal, `LOP_NONE` — faults at the unit |
| `vse64.v v2, (a2)` | `OP_VST`, no destination |
| `vluxei64.v v4, (a3), v1` | `OP_VGATHER` on the HOLSU |
| `vsuxei64.v v4, (a3), v1` | `OP_VSCATTER` on the HOLSU |
| `vlse64.v v5, (a1), a4` | not decoded — no stride |

Two things this changed in my own understanding. The assembler rejects
`vsetvli t0, a0, e64, m1` without an explicit tail/mask policy, so the shorter form that most RVV
examples still show is no longer what a current toolchain emits — and the default it implies when
written out (`ta, ma`) is exactly the tail-agnostic case §15.12 relies on. And `vredsum.vs` is
worth keeping in the table precisely because it produces `LOP_NONE`: it is the "legal, no
datapath, faults precisely" class, and a decoder that rejected it would be wrong in the other
direction.

This is not the Spike comparison. It establishes that our decode agrees with a real assembler
instruction by instruction, which is the half of a differential run that can be done without
installing anything; the execution comparison still needs Spike, which is not on this machine
(`spike` and `riscv64-*-gcc` are both absent), and that is a separate, network-dependent step.

`make check` after this work: **447 checks** (sequencer 134, peripherals 22, lane 35, HBLSU 141,
HOLSU 77, core 28, differential 10).

## 15.14 The reference toolchain, installed and used

The differential milestone needed two things this machine did not have: a RISC-V toolchain and
Spike. Both are now installed, and the installation itself produced a finding worth recording.

**GNU toolchain, from Debian trixie.** `gcc-riscv64-unknown-elf` (14.2.0) and
`binutils-riscv64-unknown-elf` (2.44). It assembles the same thirteen instructions as clang 19, word
for word — `vsetvli t0, a0, e64, m1, ta, ma` is `0x0d8572d7`, `vle64.v v1, (a1)` is `0x0205f087`,
`vadd.vv v2, v1, v1` is `0x02108157`, `vse64.v v2, (a2)` is `0x02067127`. Two independent
implementations agreeing with the table in §15.13 is the strongest statement available that the
decoder's field map is the ISA's and not ours.

It also confirms the policy-suffix finding from the other direction: GNU as rejects
`vsetvli t0, a0, e64, m1` exactly as clang does, so the two-field form is now a legacy spelling.

**Spike, from source.** There is no Debian package, so `riscv-isa-sim` is built and installed to
`/opt/riscv-spike`. Two things cost time and are worth writing down for the next machine:

* A `--depth 1` clone has no submodules, and the build fails immediately on
  `berkeley-softfloat-3/source/include/softfloat.h`. `git submodule update --init --recursive` is
  required *before* configuring, not after the first failure looks like a missing package.
* On two cores the build is roughly half an hour: spike compiles one translation unit per
  instruction, about 1 600 of them.

**The first program that is not a directed test.** `verif/toolchain/rvv_triad.S` is a strip-mined
STREAM triad — `C[i] = A[i]*B[i] + C[i]` with `A[i] = i`, `B[i] = 3`, `C[i] = 2i` as binary64, so the
answer is `5i` and is exact in IEEE-754. N = 300 is deliberately not a multiple of either vlmax
(Spike's VLEN is 128 bits, two elements; SX-RV's is 16384, 256), so the last iteration is partial and
the result must not depend on VLEN. `scripts/run_spike_golden.sh` (target `make spike-golden`) builds
it, advances Spike's console to the `done` label from the symbol table, dumps C one word at a time,
and refuses to write the golden file unless three elements match computed binary64 patterns. The two
files it produces — `verif/toolchain/golden/triad_c.hex` (300 words) and `triad_loop.hex` (the six
vector instructions of the loop body) — are committed, so the differential run itself needs neither
the toolchain nor Spike. Nothing in this repository computes them.

`make spike-golden` regenerates them and skips cleanly when the toolchain or Spike is absent; it is
not part of `make check`, because a check that silently skips is not a check. The *consumer* is: the
goldens are in the tree, so `make sim-diff` runs in `check` like any other testbench (§15.15).

**What is still missing for the differential, and it is the RTL side, not the reference side.** The
RTL has no scalar core in simulation: `sxrv_core` is the vector back-end behind the CV-X-IF
boundary, and the strip-mined program's pointer arithmetic, loop and `vsetvli` sequence are scalar
work that only CVA6 can execute. The comparison therefore needs one of two things, and the second is
the one to build first:

1. the CVA6 + Aurora SoC simulated together, which is the M1 integration item; or
2. a vector-trace driver: execute `rvv_triad.elf`'s scalar instructions in the testbench (they are
   a dozen instructions in a loop), hand each vector instruction to the sequencer with the scalar
   operands `rs1`/`rs2` and the `vl`/`vtype` the program established, then dump the VRF and memory
   and compare against `triad_c.hex`.

The second is a few hundred lines of testbench and it exercises exactly what a differential is for -
the vector datapath against a reference implementation - without waiting for the scalar core to
boot. It is the next increment.

## 15.15 The differential driver: a real program, and two defects it found

The toolchain and Spike are installed (§15.14), so the reference side exists. This section is the
RTL side: `verif/tb_sxrv_diff.sv`, a *vector-trace driver*. It reads the loop body's instruction
words out of the toolchain's own output, feeds each one to `sxrv_core` with the scalar operand
values the program would have in `rs1`, executes the loop's control flow in SystemVerilog (there is
no scalar core in simulation), and compares the C array against Spike's.

It passes. `vl = 256` then `44`, two iterations, 12 AR and 4 AW in the first, and all 300 elements of
`C` byte-identical to Spike's. That is the first time in this project that a program produced by a
real toolchain, using the standard RVV encodings, has run to completion on the RTL and agreed with an
independent ISA implementation. The path there found two defects, both of which are worth more than
the pass.

### The first run failed, and the bug was in the testbench

The first run wrote `2i` into `C` instead of `5i`, i.e. the accumulator's value rather than the sum.
The obvious reading - the store read the wrong physical register, or read it too early - was wrong,
and the trace said so in about ten lines:

| Trace observation | Value |
| --- | --- |
| FMA dispatch | `pr_dst = 3`, `vs1 = 32` (A), `vs2 = 1` (B), `pr_acc = 2` (C) - all as renamed |
| store dispatch | `pr_acc = 3` - the store reads the FMA's destination, one instruction later |
| FMA writes | register 3, element 0 of each lane: `0, 64, 128, 192` |
| expected `5i` | `0, 320, 640, 960` |
| accumulator `2i` | `0, 64, 128, 192` - an exact match |

So the rename, the ordering and the write port were all correct, and the value written was exactly
`c`. The reason is that the driver filled the arrays with **integer** bit patterns: `A[i] = i` as
`64'(i)`, not as a binary64. To an FP64 datapath `0x3` is not 3.0, it is a denormal of about
4e-323, so `a * b` underflows to zero and a correctly implemented `vfmacc` returns `c`.

The hardware was right and the bench was wrong. `verif/toolchain/rvv_triad.S` had the same mistake
in its fill loop, so both sides would have agreed on the wrong answer - which is the more
interesting failure: a differential test only tells you the two implementations agree, never that
either is computing what the source says. The fix is `$realtobits` in the driver and `fcvt.d.l` in
the program; the arrays are now binary64 on both sides.

### Defect 1: VLEN and the lane array disagreed

With the data fixed, the driver still could not pass, for a reason that had nothing to do with
arithmetic:

```
sxrv_hblsu: note: vl=256 is past the 128-element register; clamping
```

`vsetvli` answered `vlmax = 256` because VLEN is 16384 bits, while a vector register in the
four-lane simulation held `4 × 32 = 128` elements. Half of every vector was being dropped, and the
only sign of it was a note from the load unit. A program would have run to completion with a
silently wrong half.

The parameter that caused it was the one place where the lane count and VLEN were allowed to be
independent: `sxrv_core`'s `ELEMS` defaulted to the generated `ELEMS_PER_LANE` (32, correct for the
eight-lane design point) while the simulation instantiates four lanes. The core now derives it:

```
parameter int unsigned ELEMS = sxrv_pkg::VL_ELEMS / N_LANES,
```

so eight lanes give 32 elements per lane and four lanes give 64, and `VL_ELEMS × 64` bits of storage
per register is an invariant rather than a coincidence. This is the general form of the
generator-parameter complaint in report 14 §9: `VLEN`, `LANES` and `ELEMS` are not independent, and
the fix belongs in the derivation, not in a validator that complains after the fact.

### Defect 2: the golden-file pipeline failed silently

Regenerating the reference found three plumbing faults in a row, each of which produced an empty
file rather than an error:

* The linker script put the `LOAD` segment at `0x7fff_f000` while the symbols were at
  `0x8000_0000`, because `--section-start=.text` moves the section and not the segment; Spike
  refused to load the payload. `-Ttext-segment=0x8000_0000` moves both.
* The program never set `mstatus.FS` or `mstatus.VS`, so Spike trapped the first `fcvt.d.l` as an
  illegal instruction, ran off into a trap loop at `epc = 0`, and `until pc` never fired. Real
  hardware and Spike both require the state to be enabled; our program had never run anywhere that
  checked.
* Spike's interactive `mem <addr>` prints a single 64-bit word and takes no length, so the
  `mem <base> <bytes>` the script used was rejected, the dump came out empty, and the
  `grep | head` pipeline failed under `set -o pipefail` - which is how an empty golden file
  reached the tree twice without a single error message.

The dump is now one generated `mem` command per element, and the sanity check compares against
computed binary64 patterns instead of the literal `00000000000005dc` that was there before.

### What the run measures, and what it deliberately does not

| Quantity | Value |
| --- | --- |
| iterations | 2 (`vl = 256`, then `44`) |
| AR / AW handshakes | 12 / 4, then +3 / +1 |
| beats per load (vl = 256) | 4 - 2048 bytes over a 512-bit bus |
| elements compared | 300, byte for byte, no tolerance |
| store bytes per element | 8 (a `vl = 44` store moves 352 bytes, not 2048) |

One inefficiency is visible in the second iteration and is not a bug: `vl = 44` runs entirely on
lane 0, because the element partition is block interleaved and lane 0 owns elements 0-63. Three of
four lanes idle for the last iteration of every strip-mined loop. Cyclic interleaving (§4.1 of the
roadmap, report 09 §4.1) is the fix, and it now has a measured instance rather than an argument.

Two things this driver does not do, stated so they are not mistaken for coverage: there is no scalar
core in the loop (its control flow is executed by the testbench, so a scalar/vector interaction bug
cannot appear), and the addresses are physical, so the MMU path is bypassed exactly as everywhere
else in M1.

The trace used to find all of this is permanent and compiled in only on demand: `-DSXRV_TRACE` prints
dispatch pointers from the VIQ, register writes from the VRF and a per-cycle control view from lane
0. It cost one `ifdef` per module and earned its keep on the first bug.

### Against M1's exit criterion

M1 (§15.6) asks for "a standard RVV ELF runs without private assembly macros and matches Spike".
What passed here is the *matches Spike* half, and it is measured on the vector back-end alone: the
instruction words are the toolchain's, the encodings are standard, and the array agrees to the bit.
The other half needs two things this run deliberately stubs out - the CV-X-IF overlay driving the
sequencer from CVA6's real issue stage instead of a testbench, and a machine-mode software stack
with an address-translation policy. Layer 1 of §15.5 (ISA reference) and half of layer 2
(instruction differential) are now real; layers 3 and 4 are not.

## 15.16 The FP64 issue rate: one element per lane per cycle

The lane launched an FP operation only when no previous result was outstanding, and the
behavioural macro-cell accepted one operation every second cycle. Together those put a floor of two
cycles per element on every FP64 vector operation, which is the number the peak-FLOP argument
depends on: 32 lanes at 1.6 GHz reach 102.4 GFLOP/s only if a lane issues one fused multiply-add per
cycle, and at two cycles per element the ceiling is half that.

* **The macro-cell is pipelined.** `sxrv_fp_macro`'s behavioural path is now a `LATENCY`-deep pipe
  (default 3) that accepts an operation every cycle. It used to model the worst possible cell — one
  in flight — which is a fine model for a naive implementation and a wrong one for the target.
* **The lane keeps results in flight in a queue.** The single `fp_busy_q`/`fp_en_q`/`fp_elem_q`/
  `fp_c_q` set became an `FPQ_DEPTH`-entry FIFO. The element index, the "computed or copy" flag, the
  accumulator and the result itself all travel with the entry, because a result that arrives three
  cycles later belongs to a different element than the one being collected.

Writing that queue took two attempts, and the second is the one worth describing.

**Attempt one popped the result when it arrived.** It was immediately wrong in a way that no test in
the tree would have caught by itself: a result that arrived in the same cycle the *hold* register was
being written had nowhere to go, because the write arbitration gave the hold priority. The value was
popped from the queue and discarded. A diagnostic assertion in the core testbench then fired for an
unrelated reason — a held integer element coexisting with the same element retrying — and while
narrowing that assertion the hole became obvious.

**Attempt two keeps the entry until it is written**, with three pointers: `wr` (next launch slot),
`ret` (next entry waiting for its result) and `rd` (oldest entry not yet written). Results arrive in
launch order but are written when the port allows, so "arrived" and "written" are genuinely different
events, and one read pointer cannot express both. The count follows the push/pop pair in a single
`case` — the same shape as the VIQ occupancy fix in §3.1, applied before it could bite.

Depth then had to be chosen by measurement, not by intuition: an entry occupies its slot for
`latency + 2` cycles (one for the result to land in the entry, one for the write), so four entries do
not cover a three-cycle pipe in steady state and throttle the launch.

| Configuration | Lane: 32-element FP64 FMA |
| --- | --- |
| one result in flight, macro accepting every second cycle | 160 cycles (5.00 per element) |
| queue of 4, pop on write | 51 cycles (1.59 per element) |
| queue of 8, pop on write | **37 cycles (1.15 per element)** |

At the core level, with four lanes and the sequencer in the loop:

| Point | Before | After | Check |
| --- | --- | --- | --- |
| core, 128-element FP64 FMA, no memory | 167 cycles (1.30 per element) | 44 cycles (2.90 per cycle) | `T4b` |
| core, DAXPY with loads and stores | — | byte identical to the golden | `T3` |
| differential triad on Spike's array | — | still byte identical | §15.15 |

The "before" column is measured, not remembered: the old launch condition
(`fp_ready && fp_q_empty` instead of `fp_ready && !fp_q_full`) is one `&&`, and restoring it makes
`L14` (160 cycles) and `T4b` (167 cycles) fail while every correctness check keeps passing. The
distinction is the point: the arithmetic was already right, only the rate was wrong.

**What the numbers do and do not say.** 2.90 elements per cycle out of four lanes is 73% of the
four-lane peak, and the missing cycles are dispatch and drain around the operation, not datapath.
The 32-lane claim in report 02 assumes the same per-lane rate at 1.6 GHz, which this does not
demonstrate — it demonstrates the issue rule at four lanes and at simulation speed. Still missing
from the target list in the earlier critique (§4.3): FP32 packed (two binary32 per cycle), a dynamic
rounding mode from `frm`, and exception flags accumulated per instruction. None of them changes the
rate argument; the first would double the binary32 peak, the other two are bookkeeping the FSM has no
home for yet.

**The correctly-rounded path had a different limit, and it was the wrapper.** `make sim-fpu` runs the
same testbenches against `sxrv_fp_fma`, and before this work the same 32-element FMA took 97 cycles
there (3.03 per element) instead of 37. The cause was not the lane or the queue: `sxrv_fp_fma`
instantiates `fpnew` *combinational* (no pipe registers) behind a **single-entry** output buffer, so
the sequence was accept, buffer full, consume — one operation every third cycle, whatever the lane
could absorb.

Fixed by decoupling production from consumption: the wrapper's output is a four-entry FIFO, so an
accepted operation can always be parked and `ready_o` no longer depends on the consumer's timing.
That is the only pipelining a combinational computation can use, and it is enough:

| Path | 32-element FP64 FMA, lane | core, 128 elements |
| --- | --- | --- |
| behavioural macro, pipelined | 37 cycles (1.15/element) | 44 cycles (2.90/cycle) |
| `sxrv_fp_fma` with fpnew, decoupled | **35 cycles (1.09/element)** | 42 cycles (3.04/cycle) |

Which is a mildly embarrassing result for the behavioural model and worth stating plainly: the
*correctly rounded* unit is now the faster of the two, because fpnew is combinational here and
therefore has no latency to cover, while the behavioural cell was given a three-cycle pipe for
realism. Both testbenches now assert the same bound — one element per cycle per lane — instead of one
number per macro, and the bound is a property of the lane, not of which FPU is compiled in.

Two caveats that belong with that number. A combinational FP64 multiply-add is a simulation
economy, not a 1.6 GHz design: real silicon needs `PipeRegs > 0`, which costs latency (a few cycles)
but not throughput, and the wrapper's port list already supports it — `ready_o` reflects FIFO
occupancy and the lane back-pressures on its own queue. And the choice of FPU is not settled: cvfpu
is here because it is a known-good design with a vector-capable backend, not because its binary64
FMA is the right final cell; the numbers above say the *wrapper* was the problem, not the
arithmetic, so a replacement should be judged on power and area at 1.6 GHz rather than on this
simulation rate.

## 15.17 FP exception flags, from the macro-cell to the core boundary

`fp_status` was produced by the macro-cell and thrown away: the lane declared the signal and never
read it. RVV requires the five IEEE exceptions to accumulate in the scalar `fflags` CSR, and the
vector unit cannot own that CSR — the integrated machine's scalar core does — so the honest
arrangement is to accumulate on the vector side and export the value where the integration can wire
it, rather than keep a second copy of a scalar CSR inside a decoupled engine.

The chain is one field wide at each hop:

| Stage | What it does |
| --- | --- |
| macro-cell | returns `{NV, DZ, OF, UF, NX}` for every element |
| lane | stores the flags with the result in the FP queue, ORs them into a per-operation accumulator, exposes it combinationally (`flags_o`) |
| VFU | ORs the lanes that ran the operation into `done.flags` (a lane that was not started must be excluded: it still holds the previous operation's value) |
| VIQ | carries the flags with the rest of the completion, in the slot's own entry |
| sequencer | ORs them into a sticky accumulator at retire, exported as `fflags_o` with a `fflags_clear_i` for the software write |
| core | both ports, so the overlay can connect them to CVA6's `fflags` |

The `done_t` packet therefore gained a five-bit `flags` field, and a faulting instruction
contributes nothing: it produced no result, and flags from a partial operation would be a lie.

Measured on both macros:

| Check | Behavioural cell | cvfpu |
| --- | --- | --- |
| `L15`, 0.1 + 0.2 (inexact) | reports no flags (the cell computes in host `real` and models none) | `NX` set |
| `L15`, 2.0 + 3.0 (exact) | nothing | nothing |
| `T4c`, end-to-end through loads, a vector add, retire | no flags | `NX` at the core boundary |
| `T4c`, sticky then cleared | survives 3 cycles, clears on the pulse | same |

Two things this exercise caught, both worth the paragraph. `enc_opv` in the core testbench derives
`funct3` from `funct6` and defaults to the *integer* format, so `enc_opv(F6_VFADD, ...)` encoded an
instruction the lane cannot decode: the operation faulted, the accumulator stayed zero, and the
"sticky" check passed on that zero. A `check("... did not fault")` now precedes the flag assertion,
because a test that cannot tell "no flags" from "no operation" is worse than no test.

Reading the flags back through a *store* rather than a `vfmv.f.s` is a limitation of the current
subset, not a choice: there is no vector-to-scalar move yet, so the test observes the accumulator at
the port instead of having software read it. When the CV-X-IF overlay lands, the natural wiring is
CVA6's `fflags` CSR write driving `fflags_clear_i` and a read mux taking `fflags_o` — which is
exactly the two ports this section added.

The behavioural cell not modelling flags is worth stating as a defect rather than a limitation: a
test that passes on that path says nothing about `NX`, and any flag-dependent check has to be gated
on `SXRV_USE_CVFPU` until the model grows a proper rounding-and-flags implementation. That is the
next piece of work on this path, together with the dynamic rounding mode (`frm`), which is still
wired to RNE at the macro-cell.

## 15.18 Rounding mode: a side band, and a fault where the macro cannot honour it

`frm` was hardwired to RNE at the macro-cell. RVV takes the rounding mode for vector FP operations
from the scalar `frm` CSR, which the integrated machine owns, so the mode arrives the same way `vl`
and `vtype` do: as a side band, not as state the vector unit caches. The path is now
core `frm_i` → VFU → lane → macro-cell, three bits wide, and `sxrv_pkg` carries the five encodings
(`FRM_RNE`, `RTZ`, `RDN`, `RUP`, `RMM`) so nothing in the RTL spells them out as literals.

The interesting part is the macro-cell capability. `sxrv_fp_fma` passes the mode straight to
`fpnew`, which implements all five. The behavioural cell computes in host double precision, which
rounds to nearest and nothing else — so it cannot honour the request, and the honest answer is a
fault, not a silent RNE result. `sxrv_pkg` therefore publishes one bit:

```systemverilog
`ifdef SXRV_USE_CVFPU
  parameter bit FP_MACRO_ROUNDING = 1'b1;
`else
  parameter bit FP_MACRO_ROUNDING = 1'b0;
`endif
```

and the lane raises `fault_o` when an FP operation asks for a mode the compiled macro does not
implement. The VFU samples that on the dispatch cycle, *does not start the lanes* (starting them
would make them write results for an instruction that is about to fault), and turns it into the same
precise fault path as an undecodable opcode, with the instruction word in `tval`.

One design detail worth recording: the lane's `fault_o` must not be qualified by `start_i`. The VFU
has to know before it decides to start the lanes, and a start-qualified signal closes a combinational
loop through the start generation. The first version had that qualification, and the VFU's
"completion while a lane is still busy" assertion caught it on the first run.

Measured:

| Check | Behavioural cell | cvfpu |
| --- | --- | --- |
| `L16`, 1.0 − 2⁻⁶⁰ under RDN | faults (mode not modelled) | 0.9999999999999999, one ulp below 1.0 |
| `L16`, same under RNE | no fault | 1.0 |
| `T4d`, `frm = RUP` at the core boundary | precise fault, `tval` = instruction, id correct | no fault, result as requested |
| `T4d`, `frm` restored to RNE | clean, no new fault | clean |

That pairing is the point: the two columns differ, and each says what its macro can do rather than
what the ISA would like.

**A test-suite defect this exposed.** Inserting `T4c`/`T4d` between `T4` and `T6` broke `T6` and
`T7`, which had silently depended on `v1` and `v2` still holding the vectors `T2` loaded six tests
earlier. A fault recovery in between had reclaimed the physical registers behind those architectural
names, so `T6` read zeros and blamed the `fence.v`. `T6` now reloads its operands. The lesson is
cheap and general: a directed test that reads architectural state it did not write is a test that
breaks when the suite grows, and the failure points at whatever ran next rather than at the
dependency.

Still open on the rounding path: `frm` is not yet connected to anything on the CVA6 side (the
overlay will drive it from the CSR file), an *illegal* `frm` value (5–7) is treated as "not RNE" and
therefore faults, which is close enough to the architectural `illegal instruction` for now but not
identical, and `vxrm` — the vector fixed-point rounding mode — has no consumer yet because the
fixed-point instructions do not exist.

## 15.19 What FP32 packed actually costs, and why it is not in this round

The next item on the FP list is two binary32 per cycle per lane, which `fpnew` supports through
`EnableVectors` and which would double the binary32 peak. It is also the one remaining FP item that
is not local to the datapath, and the honest thing is to say what it touches before writing it.

**Where we stand.** `vtype` currently accepts exactly one configuration: `vsew = 011` (64-bit) and
`vlmul = 000` (LMUL 1). Anything else sets `vill`, and `vill` forces `vl = 0`:

```systemverilog
if (!((t[5:3] == VSEW_64) && (t[2:0] == VLMUL_1))) t = t | VTYPE_VILL;
```

So an SEW-32 program today gets `vl = 0` and executes nothing. That is a loud failure, not a silent
one — which is why it has been acceptable to leave it — but it means FP32 is not a `+define+` away.

**What has to change, in dependency order:**

| Layer | Change | Why it is not optional |
| --- | --- | --- |
| `vtype` / CSR | accept `vsew = 010`, and `VLMAX = VLEN/32` = 512 elements | `vl` arithmetic and every `elems` computation downstream |
| VRF element addressing | one 64-bit word holds **two** binary32; element *e* is word *e/2*, half *e%2* | the lane currently does one element per word; packing is the feature |
| write strobe | a packed store may write 4 of 8 bytes, or 8 without disturbing the upper half | `vl` odd, masks, and tail-undisturbed all land here |
| LSU | 4-byte element size: byte offsets, beat counts, `WSTRB` patterns, the per-lane burst length | the HBLSU's arithmetic is written for 8-byte elements |
| lane datapath | two results per word per cycle, `fmt = binary32`, flags OR-ed across both | the actual 2× |
| decode | which forms are legal at SEW 32 (`vfmacc.vv` yes, `vle64.v` no) | an SEW mismatch must fault, not read the wrong number of bytes |

Five of those six are shared with *any* second element width, not just FP32 — SEW-8/16/32 integer
support would need the same. That is the real cost: FP32 packed is not an FPU feature, it is the
element-width parameterisation of the VRF, the LSU and the lane, with an FPU that can consume it.

**The plan, in three landable stages** (each green on its own, none leaving a half-working SEW):

1. **Element width as a parameter, 64-bit only.** `elem_bytes` threaded through VRF addressing, the
   lane and both LSUs with the value fixed at 8. No behaviour change, and the whole suite has to stay
   green — which is the point: it proves the parameterisation is complete before anything depends on
   it.
2. **SEW-32 integer.** `vtype` accepts 32 bits, VLMAX doubles, LSU handles 4-byte elements and
   strobes, `vadd.vv`/`vle32.v`/`vse32.v` work. Verified against Spike, which is now installed and
   already runs the triad.
3. **FP32 packed.** `fpnew` with `EnableVectors`, two binary32 per word per cycle, the flags OR-ed
   across both halves, and a throughput check in the shape of `L14` that fails at the unpacked rate.

Stage 2 is the one that has to be right before stage 3 means anything: a packed FP32 lane writing
into a VRF that indexes 64-bit elements would pass a directed test and produce garbage on any
mixed-precision program.

**Decision.** Not started this round. Doing it as one coherent change rather than adding an `ifdef`
for a second element width is the difference between a parameterised design and two designs sharing
a file, and the branches of a half-finished SEW path tend to be exactly the ones nobody re-reads.
The ordering above is what the next round should follow.

## 15.20 Element width as a parameter: stage 1 of the FP32 work

§15.19 listed three stages and said stage 1 was the one with no behaviour change. This is that
stage, and the useful thing it produced is a test that can tell a parameterised datapath from one
that merely looks parameterised, which no other check in the repository can.

**The problem with "it is 64 everywhere".** At the baseline width, a datapath that derives its
element address from `WORD_BITS/ELEM_BITS` and a datapath with `64` written into the same place
execute identical programs. Every one of the 447 checks passed before this round with literals
scattered through the lane, and they would all still pass with an `ELEM_BITS` parameter that
nothing honours. Parameterising without a check that exercises a *second* width buys a claim, not a
property.

### What is now a parameter, and where it comes from

The generator emits the geometry in bits and the architectural maximum, because the element count
of a register is a view of a bit capacity rather than an independent number:

```
`define SXRV_CFG_VRF_REG_BITS       2048     // bits per architectural vector register, per lane
`define SXRV_CFG_ELEN               64       // widest element the datapath carries (vsew)
`define SXRV_CFG_VL_ELEMS           256      // 64-bit elements per architectural vector register
`define SXRV_CFG_ELEMS_PER_LANE     32       // elements a lane holds at ELEN=64
```

`sxrv_pkg` turns that into `ELEN_BITS`, `ELEN_BYTES`, `ELEN_MAX` (64) and a function
`sxrv_elems_at(bits) = VRF_REG_BITS / bits`, and the width then flows down as an ordinary
parameter: `sxrv_lane.EBITS`, `sxrv_vrf.ELEM_BITS`, `sxrv_hblsu.ELEM_BITS`,
`sxrv_holsu.ELEM_BITS`, `sxrv_vfu.EBITS`, and one `EBITS` local in `sxrv_core` for the fill and
drain paths. Both LSUs already *computed* everything from `ELEM_BITS` — elements per beat, the lane
window, `AXSIZE`, `WSTRB` and the burst length — but did so from a `localparam` set to 64, which is
a constant that cannot be overridden, not a parameter.

The FP path is deliberately **not** following `EBITS`. The macro-cell is binary64 (`fmt_i` tied
low), so its operands are `FP_BITS = 64` whatever the integer element width is; a narrower element
would have to be unpacked before it reached the cell, and that is stage 3's job. Naming the two
widths differently keeps the packed case from silently reinterpreting a binary64 operand pair as two
binary32 values.

### The invariant, and the module that can actually check it

A lane's slice is `VLEN / N_LANES` bits and the file's storage is `ELEMS × ELEM_BITS` bits, so the
two must agree. The check lives in `sxrv_core` and not in `sxrv_vrf` for a concrete reason: the
simulation runs four lanes where the die has eight, so a lane holds 4096 bits in simulation and
2048 on the die. The *capacity* is what is invariant; the element count is not, and putting the
check anywhere that cannot see `N_LANES` would either be wrong in simulation or force the file to
assume the die's lane count. The file keeps what it can decide alone — the word divides the element,
the element count divides the elements per word, the hash's per-register word count divides the
bank count, the width is within `ELEN_MAX` — and the core keeps the cross-module one.

### The check that would have failed

`verif/tb_sxrv_vrf_geometry.sv` instantiates the real register file at three widths with the same
2048-bit capacity: 64 bits (32 elements per register), 32 bits (64) and 16 bits (128). Each
configuration does two things:

1. **Injectivity of the address rule**, computed in the testbench from the documented equations
   rather than read out of the RTL: `(bank, word_in_bank, sub)` must be distinct for every
   (register, element) pair. This is a check on the algebra, so it fails for a different reason than
   the round trip does.
2. **A full round trip**: write every element of every register with a value that is a function of
   (register, element), read every element back through the single read port and compare. Aliasing,
   an element index one bit too narrow, and a sub-word write that misses its half all show up as a
   named element.

Result at three widths: 256, 512 and 1024 elements, every one written and read back, 0 errors.

**Defect injection, which is the part that says the test works.** Changing one line in
`sxrv_vrf` — `sub = elem % EPW` to `sub = elem % 2`, exactly the 64-bit assumption a leftover
constant would leave — gives:

| Configuration | Elements | Mismatches under the injected defect |
| --- | --- | --- |
| 64-bit | 256 | 0 |
| 32-bit | 512 | 256 |
| 16-bit | 1024 | 768 |

The 64-bit configuration is untouched, which is why the defect would have survived every other check
in the suite. The two narrower ones fail on half the elements: the aliasing is invisible at the
width the design currently runs at and total at any other.

### The invariant I got wrong first, and the defect it exposed

The first version of the core check asserted `ELEMS x EBITS == VLEN_BITS / N_LANES` for every
instance. It fired immediately, on the four-lane core in `tb_sxrv_core`, which is built as
`N_LANES = 4, ELEMS = 32`: a 2048-bit slice under four lanes, where the package's 16384-bit VLEN
divided by four is 4096. The testbench is not wrong - it deliberately runs a 128-element machine to
keep programs short - so the invariant was mine, not the design's.

Chasing it turned up something that *is* a defect. `sxrv_sequencer` passed
`sxrv_pkg::VL_ELEMS` (256) and `sxrv_pkg::VLEN_BITS` straight into the vector CSRs, so the
four-lane core advertised `VLMAX = 256` while holding 128 elements. Nothing failed, because the
directed programs in that testbench drive `vl` through the CV-X-IF side band and never exceed 128.
A `vsetvli a0, x0` on that core would have returned 256, the sequencer would have dispatched a
256-element operation, and lanes 0-3 would have covered elements 0-127 with the rest simply never
issued: silent truncation, in the same family as the VLEN/lane-array disagreement recorded in
§15.15.

The fix is that VLMAX is now a property of the instance:

- `sxrv_sequencer` takes `VL_ELEMS` as a parameter and passes it to `sxrv_vcsr` (and
  `VL_ELEMS x ELEN` as the register width in bits, so `vlenb` follows the same number).
- `sxrv_pkg::sxrv_vset_vl` takes the limit as an argument with the die's value as its default, so
  the clamp and the CSR cannot disagree.
- `sxrv_core` passes `N_LANES * ELEMS` and checks at elaboration that an instance claiming the
  die's lane count really has the die's slice, and that any slice is a whole number of 128-bit
  words.

The four-lane core now reports `VLMAX = 128`, which is the truth, and the eight-lane core still
reports 256 - the differential run prints `vlmax=256` and compares 300 elements against Spike
unchanged. This is the second time in this milestone that making a geometry explicit has caught a
constant that had been describing the die to a machine that was not the die.

### What stage 1 does *not* make true

Stage 1 is a change of shape, not of function, and the difference is worth stating plainly rather
than leaving to be inferred from a green suite:

- `vtype` still accepts only `vsew = 011` and `vlmul = 000`; an SEW-32 program still gets `vill`
  and `vl = 0`. Nothing in this round makes a narrower element reachable from software.
- `vl` arithmetic, `VLMAX` and every downstream `elems` computation still assume `VL_ELEMS` at 64
  bits, which is stage 2.
- The FP macro-cell is binary64 only, and the behavioural model still models `RNE` alone.
- The same three widths are exercised on the register file alone. The lane, both LSUs and the core
  are parameterised but only *elaborated* at 64 bits, so their stage-2 work is untested by this
  check by construction — the point of the order is that stage 2 now has a file whose geometry
  provably moves with the width, instead of one that has to be taken on trust.

`make check` after this work: **453 checks** (sequencer 134, peripherals 22, lane 35, HBLSU 141,
HOLSU 77, core 28, differential 10, geometry 6), plus 1 792 element comparisons inside the geometry
walk that the tally counts as two assertions per width rather than one per element.

## 15.21 SEW 32 in the lanes: two elements per granule, measured

Stage 2 of the FP32 work: a 32-bit element is now a real configuration, not a `vill`. The address
arithmetic of the register file did not change to get there, and that is the design decision this
section records.

**Granule versus element.** The register file stores 64-bit *granules*; an element is `SEW` bits of
one. At SEW 64 the two are the same object, which is why every earlier section could conflate them.
At SEW 32 a granule carries two elements, so:

- a lane's slice is `ELEMS` granules = `2 x ELEMS` elements, and the element index space the
  sequencer hands down doubles with the width;
- the lane reads one granule and computes *both* elements in the same cycle, each with its own
  32-bit ALU (a 64-bit add over the granule would carry out of the low half into the high one);
- the write is a granule write with byte strobes, so an element past `vl` keeps what it held.

That last point is where the register file needed a new port: `wr0_be_i`/`wr1_be_i`, one bit per
byte of the granule. A partial granule is exactly what a narrower element produces at an odd `vl`,
and without strobes the tail of one element would overwrite the head of the next.

**Measured, not asserted.** The 32-granule SEW-32 add in `tb_sxrv_lane` retires 64 elements in 33
cycles — 0.51 cycles per element, against 1.03 for the 32-element SEW-64 add in the same lane. The
doubling is the point of the change: the same storage, the same ports, twice the elements.

| Operation | Elements | Cycles | Cycles/element |
| --- | --- | --- | --- |
| `vadd.vv` SEW 64 | 32 | 33 | 1.03 |
| `vadd.vv` SEW 32 | 64 | 33 | 0.51 |
| FP64 FMA `vfmacc.vv` SEW 64 | 32 | 37 | 1.15 |

**The defect this stage produced, and how it presented.** The completion test in `sxrv_lane`
compared the next granule index against `walk_q`, which is an *element* count. At SEW 32 that
comparison is 32 < 64 — true — so the index ran one past the last granule and `EW'(32)` truncated it
to zero. The lane then re-walked the same 32 granules for ever: 166 981 repetitions of the same
operation in 40 seconds of simulation before I stopped looking at the log and started looking at the
trace. The fix is that the bound is `walk_g`, the granule count, and the same stale comparison in
the "collector did not advance" assertion had to be corrected with it — an assertion that would
have fired on the last granule of *every* SEW-32 operation, which is worse than not having it.

This is the same class of defect as the VIQ occupancy bug (§15.5) and the FP queue pointer bug
before it: two counters in different units, and the code assuming they are one.

**What is deliberately still a fault.** Nothing in this repository should silently do the wrong
thing, so the parts that are not implemented refuse the operation precisely:

| Operation at SEW 32 | Behaviour | Why |
| --- | --- | --- |
| integer arithmetic | computes, 2 elements/granule/cycle | this round |
| `vle32.v` / `vse32.v` | precise fault on the instruction word | the LSUs' address, strobe and burst arithmetic is written for 8-byte elements |
| gather / scatter | precise fault | same, plus the base+index semantics are still outstanding |
| FP (`vfmacc.vv` etc.) | precise fault | the macro-cell is binary64; packed binary32 is stage 3 |
| SEW 8 / SEW 16 | `vill`, so `vl = 0` | the lanes split a granule in two, not in four or eight |

**One check had to change its contract.** `T16` in the sequencer testbench asserted that SEW 32
"is a legal RVV configuration this datapath cannot honour" and therefore sets `vill`. That was true
when it was written and is not true now, so it is replaced rather than deleted: the same
`vsetvli e32,m1,ta,ma` now has to resolve *without* `vill` and return `VLEN/32` as `vlmax`, and a new
check keeps the half of the old contract that still holds — SEW 8 still sets `vill` and still forces
`vl = 0`.

`make check` after this work: **471 checks** (sequencer 137, peripherals 31, lane 41, HBLSU 141,
HOLSU 77, core 28, differential 10, geometry 6), lint clean, area/anchors/overlay/generator green.

## 15.22 Four-byte elements on the bus: SEW 32 reaches memory

Stage 2b. The lanes learned to split a granule in §15.21; this makes the memory path carry the
same width, so `vle32.v` / `vse32.v` stop being encodings the decoder refuses and start moving
bytes.

**Why it is a smaller change than it looks.** A lane's window is a number of *bytes* — 32 elements
of 8 bytes and 64 elements of 4 bytes are the same 256 bytes — so the address, the burst length,
the beat count and the buffer layout are all unchanged. What depends on the width is exactly two
things:

- **the element count**, which decides where `vl` ends: `ceil(elements / 2)` granules per lane and,
  for every lane, whether its last granule carries one element or two;
- **the strobes**, both on the bus (`WSTRB`) and into the register file (`fill_be`), because an
  element past `vl` must keep what it held rather than be written by the neighbour's half.

So the unit keeps counting granules internally and takes the element count as an annotation. That
is the same split the lane uses, and it is what keeps the change reviewable.

**Two defects, both on the accept edge.** The first: `op_fills` — the number of fills an operation
owes — was computed from the *registered* width, and it is evaluated on the same edge that sets
that register, so it answered for the previous operation. A 128-element 64-bit load following a
SEW-32 sequence therefore arrived with a fill expectation of 128 against a granule count of zero,
and the unit's own invariant caught it (`load of vl=128 completed with 0 fills`).

The second is the same mistake in the other direction: the per-lane granule count was derived
combinationally from a latched *element* count in the cycle after the accept, by which time the
width register had already changed, so a 32-element lane computed 64 granules and truncated them to
zero in a 6-bit counter. Both are now settled on the accept edge from the width carried by the
request itself. This is the third time in this milestone that a value computed one cycle away from
its source has been wrong (§15.5, §15.21) — the pattern is worth naming: **anything derived from a
register that the same edge is writing is a bug waiting for a second width.**

**The check that caught it, and two contracts that changed.** `T10` in the core testbench runs two
loads, an add and a store at SEW 32 — eight elements and then five — and reads the result back four
bytes at a time. The odd-length case is the one that matters: element 5 is the low half of granule
2, and the word after it must still hold the sentinel the testbench poked.

Two decode checks had asserted that a 32-bit width is *not* decoded (`T0`), and that `vle32.v` is
illegal (`TC`). Both encoded "no datapath here has one", which is no longer true. They are replaced
rather than deleted: a 32-bit load must now decode to `OP_VLD` on the HBLSU, and a 16-bit width must
still be refused — the half of the old contract that stays true.

**What is not done, and is not claimed.** The width in the *encoding* and the SEW in *vtype* have to
agree, and RVV makes a mismatch illegal. There is no check for that in the RTL yet. I wrote one, and
withdrew it: it decides on `req_i.vtype`, and the side-band vtype in the testbenches is a *level*
signal whose value for a given instruction is only defined at issue — a store dispatched after a
SEW-32 sequence saw the stale value and faulted. That is a testbench-plumbing gap that turns into a
functional one, and it is the next thing to settle before the check can exist. It is recorded here
rather than left as an unnoticed absence.

Also still outstanding, unchanged by this round: gather/scatter at SEW 32 faults (the indexed path
needs `base + index` and the element width together), FP at SEW 32 faults, and the SEW-32 path has
no Spike differential yet — `T10` compares against an expectation this repository computed, not
against a second implementation of the ISA.

`make check` after this work: **477 checks** (sequencer 139, peripherals 31, lane 41, HBLSU 141,
HOLSU 77, core 32, differential 10, geometry 6), lint clean, area/anchors/overlay/generator green.

## 15.23 The SEW-32 differential: a toolchain program, agreed with Spike

The last two sections built the width. This one is the check that they were built correctly against
something other than my own expectations, and it is the first time a four-byte element travels the
whole way: assembly source → toolchain encoding → decoder → loader → lane → store → memory, with a
second implementation of the ISA saying what the answer is.

**The program.** `verif/toolchain/rvv_add32.S`, the same shape as the SEW-64 triad and deliberately
dull:

```
loop:
        beqz    a0, done
        vsetvli t0, a0, e32, m1, ta, ma
        vle32.v v1, (a1)
        vle32.v v2, (a2)
        vadd.vv v3, v1, v2
        vse32.v v3, (a3)
        sub     a0, a0, t0
        slli    t5, t0, 2          # four bytes per element, not eight
        ...
```

with `A[i] = i`, `B[i] = 3` as `int32`, so `C[i] = i + 3` exactly. Integers, not binary32: the lane
has no packed binary32 datapath yet, and a program it cannot execute would test the fault path
rather than the width. The property under test is the element width.

**The goldens.** `scripts/run_spike_golden32.sh` builds it with the same toolchain, runs it in
Spike, and dumps 150 words — two elements per word, because Spike's `mem` prints 64 bits. It checks
`C[0..1]`, `C[2..3]` and `C[298..299]` against `i + 3` before writing the file, so a plausible but
wrong golden fails here rather than silently agreeing with the RTL.

**The run.** One iteration, because our VLMAX at SEW 32 is 512 and the array is 300 elements. Spike
runs the same binary at VLEN 128 and therefore strips eight times. Both produce the same 300
elements, which is the property the differential exists to check: the answer does not depend on how
wide the machine is. The comparison is per 32-bit element, read out of memory two at a time, so a
sum written into the wrong half of a granule — the defect a packed datapath actually has — shows up
as a neighbour mismatch rather than being hidden by a 64-bit compare.

| | SEW 64 (triad) | SEW 32 (add) |
| --- | --- | --- |
| Loop instructions from the ELF | 6 | 5 |
| Elements compared | 300 | 300 (150 words) |
| Our VLMAX | 256 | 512 |
| Spike's VLMAX | 2 | 4 |
| RTL iterations | 2 | 1 |
| Result | matches Spike | matches Spike |

`make check` after this work: **484 checks** (sequencer 139, peripherals 31, lane 41, HBLSU 141,
HOLSU 77, core 32, differential 17, geometry 6), lint clean, area/anchors/overlay/generator green.

## 15.24 The side-band contract, and the legality check it was hiding

§15.22 recorded a check I wrote and withdrew: the encoded element width and the SEW in `vtype` must
agree, RVV says so, and the check faulted on stores that had done nothing wrong. This section is why,
and it turned out not to be an RTL bug at all.

**The contract.** `vl_valid_i`, `vl_i` and `vtype_i` are the CV-X-IF side band: the overlay's early
copy of the configuration an instruction is being issued under. They describe *the transaction in
front of them*. The sequencer does the right thing with them - `vtype_src = vl_valid_i ? vtype_i :
csr_vtype`, captured into the queue entry at accept, so every instruction carries the configuration
it was issued under.

What was wrong was the testbenches. `i_vtype` is a level, and `issue()` left it at the value of the
last instruction for the rest of the simulation; `sxrv_core` ties `vl_valid_i` high when
`VL_FROM_PORT` is set, so every later instruction was issued under the previous one's SEW. A SEW-32
test therefore reconfigured the tests that ran after it, and my legality check - correctly comparing
each instruction against the vtype it carried - faulted on a store that had been issued under a
configuration nobody intended.

**The fix is in the drivers**, and it is the contract rather than a workaround: `issue()` and
`push()` now drop `i_vtype` back to zero once the handshake completes, so the side band is only
meaningful while valid is high - which is what the port means. The RTL did not have to change.

**The check, reinstated and tested both ways.** `T10` now issues a 64-bit load under an e32
configuration and a matching 32-bit load, and requires the first to fault with the instruction word
in `tval` and the second not to fault at all. Both pass, so the check is not merely present: it
discriminates.

One thing the fault path did need: a fault taken in the accept cycle has to do the completion
bookkeeping too. It did not, so the *next* operation's fill expectation was compared against the
faulted one's and the unit's own invariant reported a load that "completed with 0 fills". The fault
branch now clears the expectation, which is what "accepted and completed without moving anything"
means.

The lesson is worth keeping next to the other three in this milestone: a signal whose validity is
defined by a handshake is not a level, and a testbench that pretends otherwise will eventually
misconfigure a test that has nothing to do with it.

`make check` after this work: **487 checks** (sequencer 139, peripherals 31, lane 41, HBLSU 141,
HOLSU 77, core 35, differential 17, geometry 6), lint clean, area/anchors/overlay/generator green.

## 15.25 Stage 3: two binary32 per granule, measured, and two defects it exposed

§15.19 listed stage 3 as "`fpnew` with `EnableVectors`, two binary32 per word per cycle, the flags
OR-ed across both halves, and a throughput check in the shape of `L14` that fails at the unpacked
rate". This is that stage, and it came out better than the plan: `fpnew` needed no new operation
encoding, only a wider feature mask and one correct flag, so the packed path is the same arithmetic
that already passes the FP64 vectors.

**How `fpnew` expresses packing.** It has no `VEC2` operation. `max_num_lanes(width, cfg, vec)`
returns `width / min_fp_width(cfg)` when `vec` is asserted, so a 64-bit datapath with `FP32` in
`FpFmtMask` and `EnableVectors = 1` is **two binary32 lanes**, and `vectorial_op_i` selects them.
Three consequences fall out of that and all three had to be handled:

| Consequence | Where | What it means |
| --- | --- | --- |
| `simd_mask_i` widens from 1 to `NumLanes` = 2 bits | `sxrv_fp_fma.sv` | `EnableSIMDMask` is 0, so `simd_mask_i` is OR-ed with all-ones and never masks; it still has to be the right width |
| `fpnew_top` forces `is_boxed = 1` when `vectorial_op_i` is high | upstream | packed operands go in **verbatim**; scalar FP32 must still be NaN-boxed, and the wrapper now chooses per format instead of unconditionally |
| FP64 must not become "one lane of a wide op" | `sxrv_fp_fma.sv` | `vectorial_op_i` is driven from `fmt_i = 2` only, so a binary64 operation is still issued scalar and still uses the whole datapath |

**What the lane had to learn.** The FP result queue held "which granule, computed or copied, the
accumulator, the result". Three things were missing for a packed format, and each one is a
correctness item rather than an optimisation:

- a **write strobe per entry** (`fp_q_be`), because at SEW 32 a granule whose high element is past
  `vl` must write its low half only. This is the FP counterpart of the existing integer `el_be`;
- an **element count per entry** (`fp_q_hi`), because a packed operation that computes both halves
  retires *two* elements and `perf_compute` is what the core-level checks compare against;
- the removal of the fault: `fault_o` used to include `sew32_i` with the comment "the cell is
  binary64", which was true and is now false.

The macro-cell's format port went from one bit to two: 0 binary64, 1 one binary32 in the low half,
2 two packed binary32. The lane drives 2 whenever `epg2_q` is set and 0 otherwise, and the cell
decides; nothing else in the datapath changed.

**Measured.** Same shape of test, same lane, same 32 granules: `L14` is a 32-element FP64 FMA,
`L20` is the SEW-32 counterpart, which is 64 elements in the same 32 granules.

| Operation | Elements | Granules | Cycles (behavioural) | Cycles (cvfpu) | Cycles/element (cvfpu) |
| --- | --- | --- | --- | --- | --- |
| `vfmacc.vv` SEW 64 | 32 | 32 | 37 | 35 | 1.09 |
| `vfmacc.vv` SEW 32 packed | 64 | 32 | 37 | 35 | **0.54** |

The cycle count is the *same* and the element count doubled, which is the whole claim: two
correctly rounded binary32 results per lane-cycle. `L20` also checks that the lane counted 64
computed elements out of 32 granule writes, so a version that computed one half and copied the
other cannot pass it. Compared with the unpacked rate the bound is strict: 64 elements must finish
within 40 cycles, and one element per cycle needs at least 64.

At the frozen tile (32 lanes, 1.6 GHz) that is `2 · 2 · L · f` = 204.8 GFLOP/s of binary32 against
102.4 GFLOP/s of binary64 — the packed path doubles the binary32 roofline without a second FPU, and
that number is now measured at the lane rather than assumed.

### Two defects, both of the "test agrees with the bug" kind

Neither of these was a packing problem. Both were latent, and both would have shipped.

**The binary32 pattern conversion was wrong, and had never run.** The behavioural macro-cell
converted a narrow operand with `$bitstoreal({32'h0, bits[31:0]})` and narrowed with
`{32'h0, $realtobits(v)[31:0]}`. A binary32 pattern is not a truncation of the binary64 pattern of
the same value: the pattern has to be decoded (sign, 8-bit exponent rebased from 127 to 1023,
mantissa shifted) and the narrowing has to round. As written, every binary32 operand became a
double denormal near 1e-315 and every result came back as zero. It had never been exercised because
`fmt_i` was tied to 0 in the lane and an SEW-32 FP operation faulted before reaching the cell, so
the branch was dead from the day it was written.

The fix is not a local patch: the conversions now live in `sxrv_pkg` (`sxrv_f32_to_real`,
`sxrv_real_to_f32`) and both the macro-cell and `sxrv_fp_fma_behav` call them, so there is one
implementation of a bit-level conversion in the tree instead of two that can drift. The narrowing
path was already correct and already tested by the FP32 vectors in `tb_sxrv_fp_fma`; only the
macro-cell's copy was wrong, which is exactly the failure mode duplication produces.

**The testbench's own conversion was also wrong, and it hid the first defect.** `L20`'s expected
patterns were built with `$shortrealtobits(value)`. On this simulator that function returns the
*64-bit* double pattern (0x3ff0000000000000 for 1.0), so truncating it to 32 bits gives zero for
almost every value. `L20` compared the DUT's zero against the helper's zero and passed. `L19` is
the check that caught it, because `L19` compares against hand-written literals
(0x3FE00000, 0x40400000) instead of the helper, and it failed while `L20` passed.

The lesson is the one worth keeping: a test that computes its expectation with the same mistake the
implementation makes is not a test, and the way to notice is to have at least one check per feature
that spells the expected answer out in literals. `f32()` in the testbench now calls
`sxrv_pkg::sxrv_real_to_f32`, i.e. the same rounding the hardware must produce, and the docstring
says why it is not `$shortrealtobits`.

### What is still not there

- **Flags across the two halves.** `status_o` from `fpnew` is one vector per operation, and RVV
  accumulates `fflags` per instruction too, so an OR across lanes and across the two packed halves
  is the correct behaviour and is what the flags path already does. There is no separate check that
  the *high* half raises a flag, because the model cannot raise a flag at all on the behavioural
  path and the cvfpu path reports them per operation, not per element.
- **Subnormals in the model.** `sxrv_pkg::sxrv_real_to_f32` rounds binary32 subnormals correctly;
  the *behavioural* macro-cell still computes in binary64 and narrows once, so a packed fused
  multiply-add can differ from a true binary32 FMA in the last bit. This is the same divergence
  the file has documented since stage 1, and the same reason every exact-pattern check here uses
  exactly representable operands and passes on both macro-cells.
- **SEW 8 and 16.** The lane is parameterised for 32 and 64. A third and fourth width would be
  four packed lanes in a 64-bit granule, which `fpnew` cannot express for integer formats at all;
  that is a separate decision, not a `+define+`.

`make check` after this work: **493 checks** (sequencer 139, peripherals 31, lane 47, HBLSU 141,
HOLSU 77, core 35, differential 17, geometry 6), `make sim-fpu` 36 + 49 + 33 against the real
`fpnew`, lint clean, area/anchors/overlay/generator green.

## 15.26 The tail copy: what a tail-undisturbed load owes under renaming

§15.12 recorded the largest remaining correctness item and deferred it: under renaming the
destination of a load is a *fresh* physical register, so "the fill port never wrote past `vl`" is
not the same as "the tail kept its value". It argued, correctly, that the toolchain's default
`vsetvli` is tail-**agnostic** (`vta = 1`), where the tail is architected as unspecified and doing
nothing is legal. What it left open is the case the ISA still defines: `vta = 0`, tail-undisturbed,
where the tail must keep its previous architectural value — and at SEW 32, where an odd `vl` ends
inside a granule, half of one.

This section builds it, and it fits in the unit that already had the ports for it.

**Where the copy belongs.** Not in the sequencer, which cannot read the register file; not in a new
engine, which would need a second port pair. The HBLSU already owns the store datapath's drain port
(a synchronous VRF read: address in cycle T, data in T+1) and the load datapath's fill port. A load
never uses the drain port, so a load *can* copy: read the old mapping, write the new one, two cycles
per granule, all lanes in parallel.

**What it costs and when it runs.** Only for a load whose `vta` is 0, whose `vl` is neither 0 nor
the full register, and only for the granules the transfer did not reach — which is why the common
path is untouched. Measured on `vl = 40` of 128, SEW 64:

| | Cycles | R beats | R bursts |
| --- | --- | --- | --- |
| `vta = 1` (agnostic, no copy) | 43 | 5 | 2 |
| `vta = 0` (tail copied) | 108 | 5 | 2 |

`65` cycles for a 32-granule longest tail: two cycles per granule plus the pipe, and *no* additional
bus traffic, because the copy reads the register file and not memory. The three lanes with a full
tail copy in parallel with lane 0's 28 granules, so the cost is set by the longest tail and not by
the register.

**The half granule, which is the part that is easy to get wrong.** At SEW 32 with an odd `vl`, the
transfer writes the low element of its last granule and the high element belongs to the tail. A copy
that started at "granules written" would leave that upper half holding the fresh register's garbage —
the one place where the tail is not a whole number of granules. So the copy starts one granule
earlier, writes that granule with the *upper* half strobe, and every later granule whole. The check
is a SEW-32 load of `vl = 41` compared against a pattern that appears in no other register: element
40 must come from memory, element 41 from the old mapping, and granules 21–31 from the old mapping
in full.

**Three things this exposed, in the testbench rather than in the RTL.**

- The HBLSU testbench's register-file model ignored the fill strobe and wrote the whole granule. It
  had never mattered, because every earlier SEW-32 transfer ended on a full granule in the model's
  eyes; with a half-granule copy it silently destroyed the loaded element. The model now applies the
  strobe byte by byte. It also declares the strobe with the port's own shape —
  `[LANES-1:0][7:0]`, not `[LANES-1:0][63:0]` — because a wider signal is connected as a flat vector
  and every lane but 0 then reads zero, which is the same class of mistake one level up.
- The unit's own duplicate-fill detector was per granule: "no element written twice" is the wrong
  invariant once a granule can legitimately be written in two halves. It is now per half, which is
  what "no byte written twice" means, and it is what caught the first version of the copy.
- The fill expectation had to learn the same arithmetic. `exp_fills_op` is now the transfer's
  granules plus the copy's, both from the same helper the accept path uses, and an odd lane counts
  its half granule once more. The first version disagreed by exactly one fill on exactly the odd
  case, which the unit reported as `load completed with 129 fills, 128 expected`.

One more contract line, because it is a real constraint and not an oversight: `vl = 0` never reaches
the copy. It cannot — the sequencer deallocates the destination for an operation that moves nothing
(§15.12), so `pr_dst` names a register the operation does not own, and writing it would be worse than
leaving the tail alone. The unit gates the copy on `vl != 0` and the check confirms that a `vl = 0`
load with `vta = 0` writes no granule at all.

`make check` after this work: **504 checks** (sequencer 139, peripherals 31, lane 47, HBLSU 152,
HOLSU 77, core 35, differential 17, geometry 6). The HBLSU's eleven new checks are the copy in both
widths, the agnostic case that must not copy, the cycle cost, and `vl = 0`.

## 15.27 Masked stores: the mask as a source operand, and the strobe as the datapath

Masking was rejected at decode from the day the decoder was written, and §15.10 recorded why: the
units had no mask operand, so `vse64.v` with `vm = 0` used to execute as the *unmasked* store. The
honest interim contract was "does not decode". This section replaces half of it, for the half where
masking really is a control question rather than a datapath question.

**A masked store needs no new datapath.** The beat is still issued with the same data; what changes
is which bytes of it are strobed. `axi_wstrb_o` was already a per-element function of `op_last_sub`
and `op_odd` (a short lane's last beat is strobed byte-exactly), so masking composes with it: the
existing strobe is AND-ed with one derived from the mask, element by element. At SEW 64 that is
eight bytes or none per granule; at SEW 32 it is four bytes per *element*, so a beat is half-strobed,
which is the case a per-beat mask cannot express and the reason the strobe is built per element.

**A masked store does need the mask as a source operand,** and that is the part that touches the
front end:

| Layer | Change |
| --- | --- |
| decode | the store's `vm` bit is accepted either way; `uses_mask = !instr[25]` |
| rename | the RAT grows a fourth lookup. v0's architectural index is the constant 0, so it costs one map read and no extra decode |
| queue | the entry carries `uses_mask` and `pr_mask`, and the dependency scan orders a masked operation against any *older writer of v0* — v0 is a vector register, not a special case |
| dispatch | the two fields ride the dispatch packet, so the unit reads the mask from the register file like any other operand |
| HBLSU | a mask phase before the transfer reads v0 through the drain port, one granule per lane per cycle, into one bit per element |

The mask phase is what the drain port makes possible: a load never uses it and a store uses it only
after the mask is in. Thirty-two cycles at SEW 64 (`ELEMS` granules), one granule per lane per cycle,
and it does not depend on `vl` — the mask is read whole, because a beat's strobe needs the bits of
every element it carries and beats are issued in parallel across lanes.

**Measured.** A 128-element `vse64.v` with every other element selected: 16 W beats in 4 AW bursts and
4 B responses, byte-identical to the unmasked store on the selected elements, with every other byte
still holding the poison the region was filled with. At SEW 32 with only the low element of each
granule selected, every beat is half-strobed and the high half of every granule is untouched. An
all-zero mask writes nothing, still issues its beats, and still completes — an AXI write with a zero
strobe is legal and the alternative (suppressing the burst) would need the unit to know the mask
before it decided how many addresses to generate.

**Two contracts that had to change, and why.**

- `T0 masked vse64.v (vm = 0) is not decoded` was correct while nothing could read a mask. It now
  asserts the opposite, plus the fields that make it true (`OP_VST`, `FU_HBLSU`, `uses_mask`, no
  destination allocation), and a companion check asserts that the *unmasked* form decodes with
  `uses_mask = 0`. A check that asserted the old contract while the datapath changed underneath it
  would have been the same defect the report keeps finding in the other direction.
- The mask register's granularity had to be handled per width. The first version wrote both layouts
  into the element-bit vector unconditionally, so at SEW 32 granule `g` of v0 set element `2g` *and*
  element `g` — and element `g` is the high half of granule `g/2` whenever `g` is small. The
  half-strobed SEW-32 check caught it (`masked store (e32) ... high element 0 byte 4: 02`, i.e. the
  high half written when the mask said not to), and the capture is now width-selected.

**What is still not there, and what it would take.** A masked *load* is still rejected at decode, and
that is a datapath question: an element the mask clears must be retired without a fill, so the fill
path has to advance on "element consumed" rather than on "fill granted", and the unit's fill-count
invariant has to learn that some elements below `vl` are never written. With `vma = 0` it also needs
the masked-off elements copied out of the old mapping, which is the tail copy of §15.26 generalised
to an arbitrary per-element pattern. Masked arithmetic is the third piece and it is a lane change
(one bit per element in the operand collector), not a memory one.

`make check` after this work: **512 checks** (sequencer 140, peripherals 31, lane 47, HBLSU 159,
HOLSU 77, core 35, differential 17, geometry 6).

## 15.28 The masked load: consuming an element the mask clears

§15.27 ended with the reason the load half was harder than the store half: a masked store only has to
change which bytes it strobes, while a masked load has to *retire an element it does not write*. That
is one more condition in the fill path, and it is now in.

**The rule.** A granule whose mask bits are all clear is *consumed*: no fill request is issued, and
the beat's element counter advances anyway. That is the whole change on the datapath side —
`ld_skip` next to `ld_fill_en`, and the advance condition becomes `(fill_en && ready) || skip`.
Everything downstream follows: a masked-off element costs one cycle, writes nothing, and cannot stall
on a register-file grant that will never come.

**The strobes compose.** A granule whose mask selects one element of two writes that half only, which
is the same byte-strobe machinery the store side now uses, so the fill's existing `BE_LOW` (an
odd-length SEW-32 transfer's last granule) is AND-ed with the mask rather than replaced by it.

**Three contracts had to move again.** A masked unit-stride load now decodes, so
`T0 masked vle64.v (vm = 0) is not decoded` and its assembler-encoding twin assert the opposite. The
masked *indexed* forms stay undecoded and that needed an explicit guard: the decoder's `vm` test had
been in the common prefix of the load/store major opcodes, and lifting it to admit the unit-stride
form silently admitted `vluxei64.v`/`vsuxei64.v` too — the HOLSU has no mask port, so those would
have executed unmasked. The check that caught it was the one asserting they do *not* decode, which is
the fourth time in this report that a check written for the old contract turned out to be the one
guarding the new one.

**`vma = 0` is refused, precisely.** Mask-undisturbed would have to leave the cleared elements holding
their previous architectural value, which is the §15.26 copy generalised from a tail to an arbitrary
per-element pattern. The unit cannot do that, so it faults in the accept cycle with the instruction
word in `tval` — the same shape as a SEW mismatch, and a better answer than an unspecified one. The
check drives a masked load with `vma = 0` and requires `fault` plus `tval`.

**Measured.** A 128-element `vle64.v` with every other element selected: 64 fills for 64 selected
elements, the other 64 granules still holding the poison, and 16 R beats in 4 bursts — the same bus
traffic as the unmasked load, because the transfer cannot know the mask before it has read it. At
SEW 32 with the low element of every granule selected, each fill is a half-granule write and the high
halves keep their poison. An all-zero mask fills nothing, leaves the destination alone and completes.

The unit's own fill invariant had to move with it: `exp_fills_op` is knowable at accept for an
unmasked load, but for a masked one only after the mask phase, so the check settles it at completion,
where the mask is certainly whole, as "one fill per selected granule, plus the copy". That is the
invariant worth asserting — it catches a fill for a masked-off element *and* a missing one, and it
does not depend on how the phase and the transfer overlap.

**What is left of masking.** The gather/scatter units (mask port plus per-element address gating), the
lane (one bit per element through the operand collector, so masked arithmetic), and `vma = 0` on both
paths, which is the copy engine generalised. None of them is a decode question any more.

`make check` after this work: **523 checks** (sequencer 140, peripherals 31, lane 47, HBLSU 170,
HOLSU 77, core 35, differential 17, geometry 6).

## 15.29 The mask was not a packed bit vector, and neither was the access

§15.28 shipped a masked load that passed every check it had. Two of its premises were wrong, and both
are the kind that a test which only ever selects element 0 of a granule cannot see.

### 15.29.1 The layout

RVV 1.0 defines the mask as a **packed bit vector**: the predicate of element *i* is bit *i* of `v0`,
at every SEW and every LMUL, and changing SEW does not move a bit. What §15.28 implemented was the
layout a datapath produces if it never leaves the datapath — one flag in the low bit of each SEW-wide
element, read back by walking every granule of every lane:

```systemverilog
if (sew32_q) begin
    mask_q[l][2*cg]     <= drain_data_i[l][0];
    mask_q[l][2*cg + 1] <= drain_data_i[l][32];
end else begin
    mask_q[l][cg]       <= drain_data_i[l][0];
end
```

The two layouts agree exactly while a lane owns at most 64 elements *and* every element starts a
granule. At SEW 32 with 64 elements per lane, element *i*'s flag sits at bit 0 of element *i* while the
architectural bit *i* lives in granule *i*/64 — so the first 64 elements read correctly and the rest do
not, and a mask produced under one SEW is misread under the other. The checks could not tell: every one
of them selected element 0 of each granule, which is the one element where the layouts coincide.

**Storage follows the bit vector.** A mask bit is a bit of the register's bit vector, so it lives where
a byte of that register would: bit *i* is at lane *i*/(64·ELEMS) of that lane's slice. With
VLEN = 16384 every mask bit — 256 at SEW 64, 512 at SEW 32 — fits inside lane 0. That has two
consequences worth stating because they are the reason this layout is the right one: storing `v0` with
a byte store now emits the architectural bytes, and the fetch reads one lane instead of all of them.
The mask phase fell from 32 cycles (a granule per lane per cycle) to two at SEW 64 and four at SEW 32.

**Distribution has one owner.** `rtl/sxrv/sxrv_mask_unit.sv` turns the packed words into a per-lane
element predicate and a per-lane granule select; the run scan that the memory units build bursts from
is `sxrv_pkg::sxrv_mask_run`. HBLSU instantiates the first and calls the second, and HOLSU, the lane's
ALU/FMA and the permutation unit are meant to consume the same two. It is combinational, so the cost
is wiring rather than state.

`verif/tb_sxrv_mask_unit.sv` now probes the layout directly — bit *i* selects exactly element *i* of
lane *i*/ECUR and nothing else, at both widths, across the word boundary, plus the granule fold and
eight run-scan cases. **27 checks.** This is the test that would have caught §15.28's bug in a second
rather than in a review.

### 15.29.2 The access

§15.28's masked load issued the *same bursts* as an unmasked one and decided per element whether to
keep the data. That is correct only while every byte of the range is readable. Under a mask, RVV
requires that a cleared element not fault, and a burst that covers it is an access: an unmapped page,
a PMP/PMA-denied range, an MMIO window or a bus-error address under a cleared element would all raise
an exception the architecture says must not happen.

**The mask decides the burst.** A lane's beats are grouped into runs of consecutive beats that hold at
least one selected granule, and one AR is issued per run: address = lane window + first beat, length =
run length. A lane has at most one run in flight, so the beat slot inside a run is `run first beat +
beat in run` — no ring, no credit loop, because the per-lane beat buffers cover a whole lane window
anyway. Precision is at the beat, and that is exact for the fault question rather than merely
convenient: a beat is 64 bytes, so it cannot straddle a 4 KiB page, and a granule sharing a beat with a
selected one can never be the reason a mapping is consulted.

With `v0` all ones the scan finds one run covering the lane, which is the single burst per lane the
unit has always issued — so the unmasked path is the masked path with a degenerate mask, not a second
engine. The four lanes of the testbench issue 16 beats in 4 bursts either way.

| Case (128-element `vle64.v`, latency 4) | Beats | Bursts | Cycles |
| --- | --- | --- | --- |
| every other element selected | 16 | 4 | 71 |
| low half of every granule (SEW 32) | 16 | 4 | 57 |
| one element selected | 1 | 1 | 47 |
| empty mask | 0 | 0 | 42 |

The last row is worth reading twice: an empty mask used to move a whole register's worth of bus
traffic to discover it had nothing to keep.

### 15.29.3 Agnostic is ones, not whatever was in the register

The destination of a load is a fresh physical register. §15.28 left every element it did not write
holding that register's previous content, and called it agnostic. No policy allows that: tail-agnostic
permits *the old architectural value* or *all ones*, and mask-agnostic does the same, so stale data
from an unrelated register is neither. The same argument applies to the masked-off elements inside a
fetched beat, and to a tail under `vta = 1`.

**The copy engine became a completion engine.** Instead of walking a tail range, it now walks a
per-lane written bitmap (`2·ELEMS` halves per lane) and writes whatever is missing, choosing the
granule with a priority encoder so a complete destination costs one cycle to discover and nothing
more. A missing granule is new-value ones when its policy is agnostic and a copy from the old mapping
(`pr_acc`) when it is undisturbed; `vta` decides the tail, `vma` decides the masked-off halves, and the
half the odd-length SEW-32 transfer stopped in is a tail element rather than a masked one. Because the
walk is driven by the bitmap rather than by a range, it is also exact for a masked load — the granules
inside a fetched beat come from the transfer, the ones in beats the mask kept off the bus come from
here.

It also starts per lane, as soon as that lane's own transfer is done, which is why making it *do more*
made the undisturbed tail cheaper:

| `vle64.v`, vl = 40 | §15.26 | now |
| --- | --- | --- |
| tail undisturbed (`vta = 0`) | 108 cycles | 75 cycles |
| tail agnostic (`vta = 1`) | 43 cycles, tail left stale | 51 cycles, tail = ones |
| full length (vl = 128), either policy | 67 cycles | 67 cycles |

The 24-cycle difference between the two policies is now exactly the copy's extra read per granule of
the longest tail, and a full-length load pays nothing at all.

### 15.29.4 What moved, and what the checks had to stop asserting

Four checks encoded the old contract and now encode the new one. None of them was deleted, and each
reason is stated here as well as in the commit:

- `short load (vl=40) left the tail 40..127 undisturbed` → `wrote ones in the tail`. Asserting that a
  `vta = 1` tail keeps its poison is asserting stale data, which is the §15.29.3 defect.
- `mid-beat load (vl=44) left the tail 44..127 undisturbed` → same.
- `check_fill_hits(..., 40)` → `..., VL_ELEMS`: the fill count is no longer `vl`, because a masked load
  writes elements it never fetched. The unit's own invariant moved with it: the completion-count check
  is replaced by "every granule half of the destination is written and no half is written twice",
  which is stronger — it holds for every mask, both widths and both policies.
- `tail-agnostic (e64, vl=40) leaves the tail alone` → `writes ones in the tail`, and the cycle
  relation it asserted (two cycles per granule of the longest tail, *difference* ≈ 64) became one cycle
  per granule of the difference (≈ 24), because the copy and the fill no longer run in series.

Two defects in the new code were caught by these checks before the review was, and one by the review's
own logic being right:

- The mask capture was one word behind — `mk_cnt_q` was already incremented when the data arrived — so
  word 0 was never written and every lane's predicate came from its neighbour's word. Symptom: 8 beats
  instead of 16.
- `vta_q` was inverted. The old code carried `vta_q <= !vtype[6]`, i.e. the register meant "undisturbed"
  under a name that reads as "agnostic", and it was only *assigned*, never read, so nothing had ever
  noticed. The completion engine read it, and copied the mask register into the destination. It is now
  two registers, `ta_q` and `tu_q`, with the inversion confined to one line.
- `vl = 0` must not touch the destination, and the bitmap-driven engine would have written 32 granules
  of ones into a register the operation does not own. `ld_touch` gates the whole engine on "the
  operation has an element somewhere".

### 15.29.5 What is still imprecise

The **store** side. A masked store still announces the range it would have announced unmasked and
strobes zeros inside it, so an inaccessible page under a cleared element would still fault. Making AW
run-based the way AR now is needs the same beat-selection bitmap and a per-run announcement, and the
machinery is already there (the W stream is lane-serialised and locked to one burst at a time), but it
is the store's write path, and the WLAST/strobe/B bookkeeping has to move with it. That is the next
piece of this work and it is written into the unit's header comment rather than left implicit.

`vma = 0` on a masked load stays refused at accept. The completion engine can now express it — a
cleared half is a copy from the old mapping instead of ones, and the bitmap already knows which halves
those are — so this is a policy switch rather than new machinery, but it needs the sequencer to keep
`pr_acc` alive for a masked load, which today it only does for a tail-undisturbed one.

The mask *writer* does not exist yet. No implemented instruction produces a mask (compares,
`vmand.mm`, `vlm.v` are all absent), so the layout is currently exercised only by the testbenches. When
a compare arrives it has to place bit *i* at lane *i*/(64·ELEMS), which is a cross-lane write for a
vector-wide result and will want the same re-slice in reverse.

`make check` after this work: **553 checks** (sequencer 140, peripherals 31, lane 47, mask unit 27,
HBLSU 173, HOLSU 77, core 35, differential 17, geometry 6). The mask unit's 27 are new; the HBLSU's
went from 170 to 173, because three checks became four and one of the four is a bus-traffic assertion
that only a run scan can satisfy.

## 15.30 What the review listed that this round does not close

The review that produced §15.29 named six items and three of them P0. Two of the three are closed
above. The rest are recorded here in the order they should be taken, because the difference between a
roadmap and a claim is worth keeping visible.

**1. `fault recovery` stops at the rename layer (P0, open).** The whole-queue flush of §15.10 restores
the speculative RAT from the committed one and recycles the speculative physical registers, and
`sxrv_core` still hands the *external* flush to the VFU and the HOLSU. A fault that arrives while a
younger FMA is in flight can therefore land its write-back on a physical register that rollback has
already recycled, and a younger store can have committed memory that no RAT rollback undoes. The fix is
one execution epoch, counter-based: every unit tags its work with the epoch it was dispatched in and
drops any write-back or response whose tag is stale; retirement advances the epoch; a store's write
phase is gated on the store being the oldest operation, which is what makes "a store is not
speculative" true rather than a hope. That work touches `sxrv_core`, `sxrv_vfu`, `sxrv_holsu` and the
sequencer's fault path, and it is the next thing to build.

**2. A masked store still announces the range it would have announced unmasked.** §15.29.5. The
mechanism is the AR run scan applied to AW; the reason it is not in this round is that the W stream,
WLAST, the byte strobes and the B accounting all key off `op_beats`, so the change is not local to the
address side.

**3. `vma = 0` on a masked load is refused rather than implemented.** The completion engine can express
it today; what it needs is a sequencer that keeps `pr_acc` alive for a masked load, which is a property
of the rename policy, not of the unit.

**4. The vector CSR file is partial.** `vl`, `vtype` (SEW 32/64, LMUL 1) and `vlenb` are implemented;
`vstart` is fixed at zero, `vxrm` and `vxsat`/`vcsr` are not, and the `vill` behaviour (a vector
instruction after a `vill` `vsetvl` must trap) is not asserted anywhere. `vsetvli x0, x0, …` (AVL
unchanged) is also unchecked. Each of those is a differential test away rather than a design question.

**5. A pipelined FMA needs credit, not occupancy.** `sxrv_fp_fma` admits an operation on "the queue is
not full", which is correct while `PipeRegs = 0` and wrong the moment a real pipeline is registered: an
operation in the FPU's pipes has not yet reached the queue and is invisible to that test. Admission has
to become `queued + in flight ≤ depth`.

**6. There is still no full CVA6 + Aurora program.** The differential runs (`make sim-diff`) drive the
vector core from a SystemVerilog testbench that plays the scalar program, so nothing yet measures scalar
instruction supply, CV-X-IF transaction identity, scalar/vector memory ordering or CSR coherence — which
are exactly the questions the SX-RV argument rests on. That is the M1.3 item and the largest single
piece of work left in M1.

## 15.31 Three findings from the review of §15.29, and the check that should have caught one

The review of the mask work named three P0s. Two are structural, one is a claim this report made and
should not have. The structural ones are closed, and the first of them is closed *with a check*, because
the tool that should have caught it was silent.

### 15.31.1 Two sequential owners for one register

Five registers in §15.29's HBLSU were assigned from two `always_ff` blocks each: `mk_cnt_q`, `mk_cap_q`,
`packed_q` (the main control FSM's reset and accept path, and the mask capture), `cp_phase_q` and
`wr_half` (the FSM, and the completion engine). Both assignments cleared to the same value and the two
blocks were mutually exclusive by construction, so the simulation could not tell.

**Verilator cannot tell either.** It is the tool this project lints and simulates with, and it does not
implement a multiple-driver rule: a three-line module with two `always_ff` blocks assigning one
register passes `--lint-only -Wall` without a word, which was checked before the script was written. Yosys would reject it, but
it cannot read `sxrv_pkg` — the package uses `function ... return`, which Yosys 0.71's SystemVerilog
frontend does not parse, so a synthesis gate is not available for free either.

So the check is `scripts/check_drivers.py`, run by `make drivers` inside `make check`: for every module
it attributes each assignment to its block and fails when a signal has two `always_ff` owners, a flop
and an `always_comb` assignment, two `always_comb` owners, or a procedural and a continuous driver. It
knows about block-local declarations (including `for (int unsigned i = ...)`), struct fields
(`disp_req_o[p].gen` is not the signal `gen`) and assertions (`assert (a <= b)` is not an assignment),
because without those three rules it reported ten false positives across the tree.

On the §15.29 code it reported exactly the five real ones. After the fix it reports none, across all
twenty modules — and it is worth saying that this is the *first* time the tree has been checked for this
at all: the same script found no other instance, which is a statement about 8k lines of RTL written
under a lint that cannot see the defect.

The fix is the one the review asked for: the mask phase owns its own four registers, the completion
engine owns `cp_phase_q`, the written-bitmap block owns `wr_half`, and the control FSM no longer touches
any of them, reset included. The rule is written next to the declarations so the next person does not
have to infer it from the check.

### 15.31.2 The AR payload, under a dynamic arbiter

The run scan made the AR arbiter's eligible set dynamic: a lane announces its second run as soon as its
first has drained, where before `ld_ar_done` froze the set until the handshake. AXI forbids changing
ARADDR/ARLEN/ARID while ARVALID is high and ARREADY is low, and the payload was combinational from the
arbiter.

**Not reproduced, and locked anyway.** `verif/tb_sxrv_hblsu_ar.sv` is a focused testbench — four lanes,
a slave that parks addresses and streams one burst at a time, so an address genuinely waits — that
sweeps the per-beat delay over five points and checks four things per pass: the payload does not move
while an address waits, exactly the beats the runs owe are read, the operation completes, and the data
is the masked data. **20 checks, and the payload never moved.** The reason is visible in a cycle trace:
the burst that blocks the address channel is also the burst whose completion could change the arbiter's
mind, so the two events cannot overlap in a slave of that shape. That is an argument about this slave,
not about the design — a slave that accepts addresses while streaming, or two that do, would remove it.

So the payload is latched (`ar_lock_q` with lane, address and length) until the handshake completes,
and while locked no other lane can be preferred. The cost is three registers plus a mux; the property
is now structural rather than incidental, and the testbench stays as the regression that would catch a
change which made the hazard real.

### 15.31.3 Beat precision is not element precision, and the report said otherwise

§15.29.2 argued that reading the 64 bytes of a beat under a mask is precise enough because a beat cannot
straddle a page. That is true for the case it addressed — a 4 KiB page mapping — and it is not true in
general. The honest version, and the one that now appears in the unit's header:

| Case | Beat-granular masked access |
| --- | --- |
| page-granular mapping and protection | sufficient: a 64-byte beat cannot straddle a page |
| PMP/PMA with sub-beat granularity | **not** sufficient: a denied 8-byte element inside a permitted beat |
| MMIO with read side effects | **not** sufficient: a byte the operation does not want is still read |
| base address not beat-aligned | not supported at all: the burst requires bus-width alignment, which is stricter than RVV's element alignment |
| AXI SLVERR/DECERR | not converted to an architectural fault; the simulation treats it as fatal |
| precise `vstart` restart | not implemented |

So the current unit is the **fast path**: a wide, mask-aware, beat-granular burst engine for ordinary
cacheable memory, with a documented list of cases it does not serve. The strict path — element-exact
addresses, per-element permission checks, sub-beat splitting, and the fault conversion — is a second
engine that can share the address generation and the access checks with the HOLSU rather than being a
third LSU. That is the shape the review proposed and it is now the plan rather than a footnote.

### 15.31.4 The mask unit's geometry, stated

`MASK_WORDS` used truncating division, and the "every mask bit fits in lane 0" property is a constraint
rather than a fact. One register's mask is VLEN/SEW bits; one lane's slice holds `64·ELEMS` of them, so
the property holds exactly while

```
LANES <= SEW
```

which at ELEN 64 and the narrowest width this datapath carries (SEW 32) is `LANES <= 32`: satisfied by
every configuration the generator emits today, and *not* by a 32-lane SEW-16 design, which would need the
re-slice to walk lanes. The unit now says so in an elaboration check with the reason in the message, and
`MASK_WORDS` rounds up so a geometry whose bit count is not a multiple of 64 cannot silently lose the
tail of a mask.

What is still missing from a complete mask subsystem is the producer: no implemented instruction writes
a mask (`vmseq`, `vmslt`, `vmand.mm`, `vlm.v` are all absent), so the layout is exercised only by
testbenches, and a compare will need the re-slice in reverse plus a cross-lane write. Masked arithmetic,
masked gather/scatter and a Spike mask differential are the rest of it.

## 15.32 The deadlock that was in the testbench: a slave may not accept what it reports not-ready

The AR stall added in §15.31.2 was wired into the full HBLSU testbench as well as the focused one, and
the full run then hung: `ar_lock_q` high, `axi_arvalid_o` high, `axi_arready_i` low, `rd_out` zero, lane 0
of the load already drained, and three lanes with a run announced by the scanner but never taken. The
failure-only dump that prints on the "no completion within budget" path is what made the state readable;
it stays in the testbench for that reason.

The unit was correct. The stall knob was not: it computed

```systemverilog
assign arready = ram_arready && !ar_hold;
```

and left the memory model plugged straight into `arvalid`, so on every held cycle the model saw
`arvalid_i` high, went to `RD_DATA`, and latched a burst the unit had been told was not taken. The model
then began streaming beats for a lane whose run had never been registered, `axi_rready_o` stayed low —
it is gated on `ld_run_vld[rx_lane]` and on the beat count of that run — the model could not reach its
last beat, so it never returned to `RD_IDLE`, so `ARREADY` never came back. A deadlock made of one
mislabeled ready.

This is not an exotic mistake; it is the shape of AXI credit coupling. A beat can be accepted only in a
place that was reserved for it, and here the reservation is the announced run. A slave that invents a
burst creates a beat with nowhere to go, and the master is under no obligation to make room.

The fix keeps the two views of acceptance identical by construction:

```systemverilog
assign arready     = ram_arready && !ar_hold;   // what the master sees
assign ram_arvalid = arvalid && arready;        // what the model is allowed to act on
```

The mask now withholds the address from the model instead of lying to the master, so the model's notion
of "accepted" cannot diverge from the unit's.

Two checks came out of the incident, both cheaper than the one they replace:

1. **A payload monitor on every transfer**, not only inside the AR-stall test: while `ARVALID` waits on
   `ARREADY`, `ARID`/`ARADDR`/`ARLEN` are compared against their previous cycle and any change is counted.
   Reading it only where a test remembers to look would have missed the arbiter re-entry this was written
   for.
2. **A non-vacuity check on the stall itself**: the test now fails if the address channel never actually
   waited (`ar_stall_cycles == 0`), and prints how many cycles it waited. A backpressure test that passes
   because no backpressure occurred is the failure mode this whole round is about.

The full HBLSU testbench is 176 checks with this in place, and the AR stall now completes rather than
aborting the run. What the earlier diagnosis could not separate — a defect in the address lock versus a
defect in the observer of the address lock — the state dump separates: `ar_lock_q` was holding the
*right* address, and the model was holding a burst nobody had asked for.

`make check` after §15.31 and §15.32: **597 checks** (sequencer 140, peripherals 31, lane 47, mask unit
27, HBLSU address-channel 40, HBLSU 177, HOLSU 77, core 35, differential 17, geometry 6). The
`tb_sxrv_hblsu_ar` bench is new and contributes 40 — four checks at each of ten beat-delay points, two
hold shapes. The HBLSU's own count went from 173 to 177: the address-stall test contributes four, one of
which is the non-vacuity check that the channel really waited. `make drivers` runs 20 modules with one
driver per signal, and it is in `make check`, because the defect it exists for (§15.31.1) is invisible to
lint, to elaboration and to every functional test.

## 15.33 One kill, and the four places a write has to stop

§15.30 item 1 named the gap in one sentence: `sxrv_core` handed the *external* flush to the units, so a
fault the sequencer recovered from internally never reached them. The unit kept executing, and its
write-backs landed on physical registers the rollback had already recycled. That is a corruption that no
scoreboard bookkeeping repairs, because the register file cannot take a write back.

The fix is a signal and a rule about where it is applied.

`sxrv_sequencer` now exports `flush_o`, defined as the same expression it already used internally plus the
retiring fault:

```systemverilog
assign flush_all = flush_i | kill_valid_i | fault_recover_q;
assign flush_o   = flush_all | fault_recover;
```

`fault_recover` is in there for the same reason it gates `issue_ready_o`: the cycle the fault retires is
already too late to accept an instruction, so it is already too late to let a lane write an element. The
core takes this one signal, names it `seq_kill`, and gives it to the vector unit, both memory units and the
reserved-unit nulls. Nothing downstream reconstructs it from `flush_i` any more.

A kill on a register is applied at four points, and each has a different reason:

| Where | What closes | Why there |
| --- | --- | --- |
| `sxrv_core`, the lane port mux | `lane_fill_en`, `lane_drain_en` | one gate where every unit's port is muxed, so no unit has to be trusted with its own last-cycle suppression |
| `sxrv_lane` | `wr0_en` | the compute write port has no mux in front of it |
| `sxrv_hblsu` | `ar_stop` gates the fill and the announcement | a load cannot be recalled once its bursts are on the bus |
| `sxrv_sequencer` | dispatch, accept, allocation | already there since §15.10 |

### 15.33.1 Quiesce, not reset: what a killed load owes the bus

The tempting implementation - clear the unit and report done - is a deadlock. A load whose AR the slave
has already taken has beats on the way, and a master that stops accepting them leaves the slave holding a
beat nobody will take. §15.32 is a worked example of exactly that shape arriving from the other direction.

So the kill does three things and only three: it stops announcing new addresses (`ar_stop`), it stops
writing granules to the register file at once - including in the cycle the kill *arrives*, because a grant
computed from state the same edge is discarding has already been written - and it keeps absorbing the
beats of the bursts already accepted. When the last of them has closed (`rd_out == 0`, nothing locked,
no beat arriving) the operation retires with a completion the queue drops by its incarnation tag.

One rule falls out of it that is easy to get wrong: **a presented address is not withdrawable.** The first
version of this gate dropped `ARVALID` in the kill cycle and the unit's own protocol assertion caught it
("ARVALID withdrawn before ARREADY"). AXI requires the payload to hold until the handshake, so the kill
stops *new* announcements and lets a locked one complete. `ar_stop` therefore has no authority over
`ar_lock_q`; the quiesce waits for it instead.

A store is deliberately not killed. Its AW may already be on the bus, and a store that has announced an
address has to finish its W beats or break the protocol. Making a store undoable is the write phase
waiting until the store is the oldest operation - a commit gate this unit does not have, and item 2 of
§15.30 rather than something this section closed.

### 15.33.2 What the checks can and cannot distinguish

Two of the four gates are covered by an injection, and two are not. Saying which is which matters more
than the count.

**Covered, by a check that fails without the fix.**

- `kill_test` in the full HBLSU bench (5 checks): a kill armed five busy cycles into a full-register load
  must still retire exactly once, must have delivered the kill, must leave *every* granule of the
  destination holding its pre-test value, must leave the unit idle, and must not disturb the next load.
  The "no granule reached the register file" check failed until the fill was gated by `ar_stop` rather than
  only by the registered `kill_q` - the kill cycle itself was still writing.
- `L13` in the lane bench gained two checks: that the lane was actually writing when the kill arrived, and
  that no element was written in the kill cycle. Removing `!flush_i` from `wr0_en` makes exactly the second
  check fail, `checks=49 errors=1`, and nothing else in the suite notices - which is the definition of a
  check worth having.

**Not distinguished, and why.** The fault path cannot produce the window these gates exist for. Retirement
is in order and a unit that refuses an instruction refuses it at accept, so a faulting instruction retires
before any younger operation on the same unit has started. What the fault path needs is the *kill*, and
that is checked directly: the sequencer's `T12` now asserts `flush_cycles > 0`, and the core's `T5b` asserts
that the recovery raises `seq_kill` and leaves the vector unit idle. The window belongs to the redirect, so
`T5c` builds it - a full-register add, the vector unit observed busy, then `flush_i` pulsed - and checks
that the kill is raised, the unit is idle eight cycles later, no result came out, and the queue and free
list are whole. `T5c` would have passed before this change as well, because an *external* flush was already
reaching the units; its job is to keep it that way if the wiring is ever rearranged, not to prove the fix.

That is the honest disposition: one of the two sources of the kill was a live defect, the other is guarded
against regressions, and the four gates are each covered somewhere that would fail if the gate were removed.

### 15.33.3 What is still open on this axis

- **Stores are not precise.** §15.30 item 2 is untouched: a masked store announces the range it would have
  announced unmasked, and a killed store completes. Both need the same thing - a store buffer with a commit
  pointer - and that is the next piece of work on this axis rather than a fourth gate.
- **The epoch is a single bit, not a counter.** One kill is enough while the only effect of a stale consumer
  is a suppressed write within one cycle. A pipelined FMA with `PipeRegs > 0` will hold work for more than a
  cycle, and it will need to compare a tag against a counter rather than against a level; the field to carry
  it is `disp_req_t.gen`, which already exists.
- **`vma = 0` on a masked load** is still refused rather than implemented (item 3).

`make check` after §15.33: **613 checks** (sequencer 141, peripherals 31, lane 49, mask unit 27, HBLSU
address-channel 40, HBLSU 182, HOLSU 77, core 43, differential 17, geometry 6). The sequencer, lane, HBLSU
and core benches each gained; the lane's two and the HBLSU's five are the ones the injections above turn
red.

## 15.34 A store waits until nothing older can take it back

§15.30 item 2 is the last correctness hole in the memory path: a store put its bytes on the bus while
older vector operations were still in flight, and a write is the one effect the RTL has no mechanism to
undo. The register file can be protected by closing a port for a cycle (§15.33). Memory cannot.

The rule now is one sentence: **a store writes memory only when no entry older than it can still fault or
be squashed.** Inside the vector backend that condition is precise and cheap to compute - it is "the store
is the head of the queue and has not completed" - and it is exported as a level naming the entry:

```systemverilog
// sxrv_viq
assign commit_valid_o = (count != '0) && ent[head].valid && !completed[head] &&
                        sxrv_pkg::sxrv_is_store(ent[head].op);
assign commit_idx_o   = 4'(head);
assign commit_gen_o   = ent[head].gen;
```

`commit_valid` is masked by the sequencer's own kill, so a grant and a flush cannot both be true. The two
memory units latch it against the `(idx, gen)` of the operation they hold - the same incarnation tag that
already drops stale completions - so a grant for another entry, or for an earlier incarnation of the same
slot, cannot release this one. A load ignores it: a read may always be discarded.

What the gate actually closes, in the HBLSU:

| Closed | Why it has to be |
| --- | --- |
| `st_dr_en`, the drain from the VRF | draining fills the W fifo with bytes the operation is not allowed to write, and the fifo is smaller than a lane's slice on purpose |
| the AW arbiter (`w_gnt`) | an address on the bus is a promise to send the data behind it |
| `axi_wvalid_o` | belt and braces: the W state machine cannot leave `W_DATA` without an AW, but the gate is stated where the wire is |

The HOLSU scatter path takes the same two gates on its AW and W.

### 15.34.1 Why this cannot deadlock

A store waiting for a grant occupies the only unit that can serve a memory operation, so the obvious
worry is a cycle: the store waits for older entries to retire, and an older entry waits for the unit the
store is holding. Three properties rule it out.

1. **Memory operations dispatch in order** in the VIQ (`!dispatched[j]` on any older memory entry), so a
   store cannot overtake an older load or scatter - the unit it takes is free by construction.
2. **An older non-memory entry never needs a memory unit.** It is in the VFU or in a reserved unit, so it
   retires on its own and the head advances to the store.
3. **Retirement is in order and the head is what the grant names**, so the grant arrives exactly when the
   store becomes the oldest entry - not after it completes. Had the grant been tied to retirement, a store
   would wait for its own completion, which is the circular version of this design and does not terminate.

### 15.34.2 The evidence, and the injection

`store_commit_test` in the HBLSU bench, 10 checks, both directions of the gate:

- **Withheld.** The grant is held low and a full-register store is accepted: no AW, no W beat, and all
  1 024 bytes of the destination still hold the pattern poked before the operation. Then a kill retires
  the store - one completion, its own idx, no fault - with the AW counter still unchanged, and the unit
  goes idle.
- **Late.** The grant is withheld for twelve cycles after accept. No address appears on the bus while it
  is withheld, and once released every byte of the 1 024 lands with the right value.

The injection that shows those checks are the gate and not the shape of the testbench: forcing `st_go_q`
high (the pre-fix behaviour, where a store begins writing as soon as it is accepted) fails exactly six
checks - the two "withheld grant keeps AW/W off the bus", "leaves memory untouched", "a killed store
retires without writing", "the killed store sent no AW at all", and "no address appears while the grant is
withheld" - with `checks=192 errors=6` and nothing else in the 192 moving.

The sequencer's `T18` checks the other end of the wire: a store at the head is granted, the grant names
`i_viq.head`, and the grant is withdrawn once the queue drains.

### 15.34.3 What this does and does not close

Closed: a vector store can no longer write while an older *vector* operation is in flight, and a store
killed before its grant writes nothing at all.

Not closed, and the reason is architectural rather than local: the grant is computed inside the vector
backend, so it says "nothing older *in the queue*". CVA6 can still squash the instruction that dispatched
the store, after the store has become the vector head. Closing that needs the vector store's
non-speculative point to be CVA6's commit, which is the overlay's `x_result`/`x_commit` boundary and the
M1.3 integration item - the same boundary that would also give the vector backend a real interrupt path
instead of the whole-queue flush. Until then the honest statement is: **precise with respect to the vector
queue, not with respect to the scalar core.**

Also still open on this axis: `vma = 0` masked loads (item 3), the vector CSR gaps (item 4), FMA admission
credit (item 5), and the full CVA6 + Aurora program (item 6).

`make check` after §15.34: **626 checks** (sequencer 144, peripherals 31, lane 49, mask unit 27, HBLSU
address-channel 40, HBLSU 192, HOLSU 77, core 43, differential 17, geometry 6). The sequencer gained three
at the granting end of the store commit, the HBLSU ten at the latching end, and the injection above turns
six of the ten red while the other 186 stay green.

## 15.35 Mask-undisturbed is the same engine as tail-undisturbed at a different place

§15.30 item 3 recorded that a masked load under `vma = 0` was *refused* rather than implemented: the unit
faulted at accept, precisely, with the instruction word in `tval`. That is defensible for a prototype and
wrong for a processor that claims to run RVV, because mask-undisturbed is what a compiler emits whenever it
merges a masked result into a live accumulator - a reduction, a masked select, a conditional update.

The refusal was also unnecessary. The completion engine already knew how to write a granule from the old
mapping: it has done that for a tail-undisturbed destination since §15.26. The only thing missing was the
answer to "which half is this?" - and that question has two parts, not one:

```systemverilog
cp_lo_below[l]    = ((ELEM_W + 1)'(cp_g[l]) < op_n_q[l]);
cp_hi_below[l]    = cp_lo_below[l] && !(op_odd[l] && (gi + 1 == op_n_q[l]));
cp_need_old_lo[l] = cp_lo_below[l] ? !vma_q : tu_q;
cp_need_old_hi[l] = cp_hi_below[l] ? !vma_q : tu_q;
```

*Inside* the operation's own count, a half the mask cleared is governed by `vma`. *At or past* it, the half
is the tail and is governed by `vta`. Both policies say the same thing when they say undisturbed - copy the
old mapping - and the same thing when they say agnostic - write ones. So the completion engine did not grow
a second path; it grew a selector. `mask_ok` is gone, and only the width agreement can refuse an operation
at accept.

The one structural consequence is a dependency the queue has to keep. A masked load under `vma = 0` reads
vd, exactly as a tail-undisturbed operation does, so `sxrv_reads_vd` gained the case:

```systemverilog
if ((d.op == OP_VLD) && d.uses_mask && !vma) return 1'b1;
```

Without it the copy engine can read a physical register whose producer has not written it yet - the same
class of bug §15.10 fixed for the tail merge, arriving through the other vta/vma combination, and the reason
the two policies are one function rather than two.

### 15.35.1 What the checks now assert, and the control that keeps them honest

The old two checks asserted the refusal. They are replaced by four:

- masked load under `vma = 0` completes;
- **and every cleared element still holds the value the destination had**, element by element, against a
  destination pre-filled with a distinctive pattern (`0x1234_5678_9ABC_DEF0 + 7·i` so a copy from the wrong
  register cannot match by luck);
- the same operation with `vma = 1` completes;
- **and writes ones where `vma = 0` kept the old value.**

The last one is the control, and it earned its place immediately: the first version of this test passed
`acc_reg = 0` instead of the destination's own index, so the copy engine read v0 and the check compared
against the wrong register. The `vma = 1` leg is what made that visible, because it does not read the old
mapping at all and therefore disagreed with the `vma = 0` leg. A single-leg test would have looked like a
passing implementation of a feature that was reading a register it does not own.

The bench is 194 checks; the sequencer's `T0` group gained the two `reads_vd` assertions, at 146.

### 15.35.2 What is still refused, and what that costs

Nothing in the masked-load path is refused any more. What remains on this axis is *masked arithmetic*: the
lane decoder has no masked form, so `vadd.vv` with `vm = 0` is still not executed - and by the same
construction it would need `vma = 0` to read the old destination through the lane's operand collector, which
is the piece §15.30 item 5 (a physical FMA pipeline with operand credit) will touch anyway. Masked
gather/scatter waits for the HOLSU's mask port, and the mask producers (`vmseq`, `vmslt`, `vmand.mm`,
`vlm.v`) are still absent, so every mask in this report is written by a testbench.

`make check` after §15.34 and §15.35: **630 checks** (sequencer 146, peripherals 31, lane 49, mask unit 27,
HBLSU address-channel 40, HBLSU 194, HOLSU 77, core 43, differential 17, geometry 6). The sequencer gained
two more on `reads_vd` and the HBLSU two net (two refusal checks replaced by four semantic ones).

One infrastructure note, because it cost two failed runs: the C++ compiler's temporaries are now placed in
`build/tmp` rather than `/tmp`. Verilator's generated code for `tb_sxrv_core` is large enough to fill a 6 GB
tmpfs, and the failure arrives as "error writing to /tmp/cc....s: No space left on device" - which reads as a
compiler bug and is a full disk.

## 15.36 vill is an illegal instruction, and `vsetvli x0, x0` keeps vl

Item 4 of §15.30 listed four CSR gaps. Two of them are arithmetic inside this datapath and are now closed;
the other two are not, and the difference is worth stating precisely rather than as a percentage.

### 15.36.1 vill traps instead of quietly executing at vl = 0

`sxrv_vcsr` has computed `vill` correctly for a while: an unsupported request - SEW 8 or 16, LMUL other
than 1 - sets bit 63 and forces `vl = 0`. What the pipeline did with that was worse than not having it: the
next vector instruction *executed*, at `vl = 0`, which for a load means a completion with no element moved
and for an arithmetic operation a register that keeps its old value. Software cannot distinguish that from a
processor that took the configuration seriously, which is exactly the failure mode "we implement vill"
should be protecting against.

RVV makes a vector instruction under `vill` an illegal instruction. The pipeline now raises it in a shape the
retire path already had:

- the queue entry carries `fault_imm`; such an entry is never dispatched (`cand = 0`), completes at the head
  the way a fence does, and retires with `retire_fault = result_fault | fault_imm`;
- the sequencer sets it at accept when the *entry's own* vtype has vill, so the answer travels with the
  instruction instead of being re-read at dispatch;
- `fault_tval` is the instruction word, which is what a unit fault carries. Two sources of exception, one
  shape, so nothing downstream needs to know which one it saw.

`vsetvl`, `fence.v` and `dma.wait` are exempt: the first is what clears vill, and the other two touch no
vector state. The exemption is written where the flag is set, because "which instructions are vector
instructions" is a question that will be asked again when the MXU and SFU land.

The check replaced one that asserted the old behaviour ("vill reaches the datapath as vl = 0"), and the
replacement is three checks rather than one because three things can go wrong independently: the fault can
fail to appear at all, it can be attributed to the wrong transaction, and it can carry the wrong `tval`.

### 15.36.2 `vsetvli x0, x0` is the keep case, not VLMAX

`sxrv_vset_avl` returned VLMAX whenever `rs1 = x0`. That is right for `vsetvli rd, x0, ...` and wrong for the
encoding a strip-mining loop actually uses to change vtype without disturbing the element count it just
computed: `vsetvli x0, x0, ...`, where *both* fields are zero and the AVL is the current `vl`. The function
now takes `vl_cur` and answers that case first.

The test sets `vl = 40`, then issues `vsetvli x0, x0, e64, m1`, and checks that `vl` is still 40 - followed
by a vector operation that must not trap, because a keep that accidentally landed on a vill configuration
would be a different bug with the same symptom.

### 15.36.3 The two gaps that are not arithmetic

`vxrm`, `vxsat` and `vcsr` are not implemented, and adding storage with no consumer would be worse than the
gap: `vcsr` is a *scalar* CSR, so `csrrw` to it is decoded and executed by CVA6's CSR file, not by this
block. Wiring them means a path from the overlay's CSR write into `sxrv_vcsr` and a rounding mode into
whatever consumes it - and nothing consumes `vxrm` yet, because the fixed-point narrowing forms that would
are not implemented. The honest ordering is: implement the narrowing forms, then the rounding mode that they
need, then the CSR that controls it.

`vstart` stays hardwired to zero. Restarting an instruction at element *k* means every unit can be entered
mid-operation, which is a property none of them has: the lane's element walk, the completion engine's
write bitmap and the HBLSU's run scan all start from a known state. `vstart = 0` is *correct* as long as a
trap leaves no partial side effect, and that is what §15.33 (no register write in the kill cycle) and §15.34
(a store writes only when it is the oldest entry) exist to provide: software that takes a trap and
re-executes the instruction from the beginning gets the right answer. It becomes incorrect the moment a unit
can be interrupted after moving some elements and before the trap - which is the same "execution epoch"
boundary §15.33.3 records for the pipelined FMA.

`make check` after §15.36: **635 checks** (sequencer 151, peripherals 31, lane 49, mask unit 27, HBLSU
address-channel 40, HBLSU 194, HOLSU 77, core 43, differential 17, geometry 6). The sequencer's T16 group
lost the check that asserted the old vill behaviour and gained six: three for the trap, three for the keep
case.

## 15.37 Admission is a credit, and the measurement that could not demand it

§15.30 item 5 is the last latent bug in the execution path: `sxrv_fp_fma` admitted an operation when "the
output FIFO is not full", which is correct exactly while `PipeRegs = 0`. With registers in fpnew, an
accepted operation spends `PIPE_REGS` cycles in the pipe with nothing in the FIFO to account for it, so a
producer that keeps presenting operations because the FIFO has room overruns it on the cycle the results
land. The rule is Little's law, not occupancy:

```
queued + in flight <= depth
```

`inflight_q` now counts exactly the interval between acceptance and result, and admission is
`fifo_cnt_q + inflight_q < FIFO_DEPTH`. `PIPE_REGS` became a parameter so the depth can be chosen per target,
and the sum is a named signal (`fpu_credit_used`) rather than an expression inside an `assign`, because a
credit that is off by one is invisible from outside the block.

**The measurement, and what it could not demand.** The FPU bench now instantiates the unit twice: the
combinational one it always had, and one with `PIPE_REGS = 2`, presented one operation per cycle for forty
cycles. It checks four things: the burst was long enough to matter, the invariant `queued + in flight <= 4`
held on every cycle, every accepted operation came back, and every result was correct. All four pass, and
`accepted = 40, returned = 40`.

What the run *also* showed is that this fpnew configuration is latency-0 even with `PIPE_REGS = 2`:
`out_valid` is high in the acceptance cycle, the sum `queued + in flight` never exceeds one, and the
non-degenerate branch of the credit is therefore implemented but not demanded by this bench. That is
recorded rather than papered over: the property check stays because it is the property, and it costs one
comparison per cycle; the day fpnew honours `PipeRegs` - or the day the lane grows a real FP64 pipeline of
its own, which is the M2 item §15.30 item 5 belongs to - it becomes the check that catches the overrun.

This is the difference between a fix and a verified fix, and it is worth one paragraph because the temptation
was to write "credit implemented and tested" and move on. The credit is implemented; the test exercises the
interface under sustained pressure and confirms nothing is lost, duplicated or miscomputed; the specific
overrun branch is unproven until the pipeline exists.

All six items of §15.30 are now closed except the one that is not a defect but an integration milestone:
item 6, the full CVA6 + Aurora program (M1.3). `make check` is **635 checks** on the sources after §15.37, and
`make sim-fpu` is 40 in the FPU bench, 51 in the lane and 41 in the core, all passing.

## 15.38 The SoC: CVA6 fetches, decodes and issues, and the vector unit answers

Everything before this section drove the vector core from a testbench task. The instruction stream was
SystemVerilog, so the scalar core never fetched, decoded or issued anything: `CV-X-IF` was a port list, not
an interface. M1.3 is the milestone that removes that exemption, and it is now closed: a program built by
`riscv64-unknown-elf-gcc` with `-march=rv64gcv` runs on the patched CVA6 with the SX-RV sequencer inside it,
drives the HBLSU and the lanes, and stores correct results into memory that the testbench then checks.

    make soc-target    # built/cva6/tree + the four overlay patches + soc/sxrv_c64a6 into config/target/
    make soc-elab      # lint-only elaboration of the whole SoC in one compile
    make soc-prog      # assemble verif/toolchain/soc/soc_smoke.S into the two hex images
    make soc-sim       # build and run: PASS tb_sxrv_soc, checks=20 errors=0

### 15.38.1 What the SoC is

Five pieces, each of which was already verified on its own and none of which had been connected to the
others:

| Piece | What it is | Where it came from |
| --- | --- | --- |
| Scalar core | CVA6 at the pinned commit, `SXRV_CVXIF` on, RV64GC, 16 KB I$, 32 KB D$, Sv39, 8-entry PMP, 64-bit AXI4 | `deps/cva6` plus `overlay/patches/0001..0004` |
| Target | `soc/sxrv_c64a6`, a copy of `profile_perf64_axi` with `CvxifEn = 1` | this repository, installed into the tree by `scripts/install_soc_target.py` |
| Sequencer | `sxrv_sequencer`, instantiated by the shim *inside* `core/cva6.sv` | patch 0004 |
| Backend | `rtl/sxrv/sxrv_backend.sv`: port router, VFU, HBLSU, HOLSU, reserved nulls, AXI4 master | new file, extracted from `sxrv_core` |
| Memory | `verif/sxrv_soc_mem.sv`: one array, two AXI ports, 64-bit for the core and 512-bit for the vector unit | new file |

`sxrv_backend` exists because the sequencer has two possible owners. In a standalone build `sxrv_core` owns
it; in a CVA6 build the shim owns it, and the units are still the SoC's. Extracting the backend is what lets
both builds run the *same* unit RTL instead of a testbench model of it, and `make check` staying at 635
checks across the extraction is the evidence that the move changed nothing.

The two AXI ports are deliberately different widths. The scalar port is whatever the core is configured
for (64 bits here); the vector port keeps the die's 512 bits, because the HBLSU's beat geometry is
parameterised in *elements per beat* and at 64 bits a beat is one element, which collapses its sub-beat
indices to zero width - the elaboration says so out loud (`SUB_W = $clog2(EPB)` with `EPB = 1`). Adapting
the port instead of configuring it would put a bridge between the unit under test and its memory.

### 15.38.2 Four defects that only a real core could find

Each of these was invisible to the unit testbenches and each was found by the first SoC run, in the order
they appeared. They are the argument for the milestone, not an embarrassment about it.

**1. A non-writing coprocessor operation never becomes committable.** CVA6's scoreboard sets `sbe.valid`
at *writeback*, not at issue (`core/scoreboard.sv`, the `wt_valid_i` branch). The sequencer produces a
CV-X-IF result only for the operations that write a scalar register - the `vset*` family and `dma.wait` -
and retires everything else inside the VIQ with no x-result. So the first `vle64` was accepted, queued and
executed, and the head of the ROB waited forever for a result that was never coming. Patch 0003's
original answer was to loosen the commit condition to `valid || sxrv_x_nonwriting`, which tripped CVA6's
own assertion `commit_ack |-> commit_instr.valid` - correctly: the entry was not valid.
The fix is at the protocol layer, where CV-X-IF defines it: the shim acknowledges every accepted
transaction that will not produce a result, one cycle after the accept, with `we = 0`
(`overlay/sxrv_cvxif_shim.sv`). The entry is valid before it reaches the head, the upstream commit
condition releases it unchanged, and patch 0003's commit-stage hunk is gone - what remains there is the
store-buffer drain gate, which is a different requirement. `sxrv_pkg::sxrv_writes_scalar()` is the single
definition both sides use, because a disagreement means either a result that never comes or two results
for one transaction.

**2. The operand side band was captured while the source read was stalled.** CVA6 presents the issue
transaction as soon as the instruction is in ID and guarantees only that the register transaction carries
the same id *in the same cycle* - not that the source reads have finished. The shim accepted on
`issue_valid && issue_ready` alone, so the first run dispatched `vle64.v v1, (t0)` with `rs1 =
0x8000_00a0`: the operand A of some earlier instruction. The HBLSU's own alignment assertion caught it
(`unaligned burst address ... (bus 64 bytes)`). The handshake now waits for `&register.rs_valid`; a
coprocessor that is not ready simply holds the instruction.

**3. `use_pc` is not a spare bit.** Patch 0001 needed to carry "this is a vector memory operation" to the
commit stage and chose `use_pc`. It is not free: `issue_read_operands` replaces operand A with the
instruction's own address when `use_pc` is set, so *every* vector load and store handed the coprocessor a
PC where its base address belonged. The marker moved to `ex.tval`, which nothing reads while `ex.valid` is
clear, and the `rs1` of an SX-RV operation is its `rs1` again. Both patches carry an amendment paragraph
saying so.

**4. The linker put `.text` 176 bytes above its load address.** With `-Ttext-segment=0x80000000` the
program is linked at 0x8000_0000 but `.text` starts at 0x8000_00b0, so `objcopy -O binary` produced an
image that the testbench loaded 176 bytes low. It ran - PC-relative code does not care - and the only
symptom was a trace where the vector instructions appeared at addresses that did not match the
disassembly. `scripts/build_soc_prog.sh` now links with `-Ttext` and *fails the build* if `.text` is not
at exactly 0x8000_0000.

The first three are core/integration defects and the fourth is a tooling defect; all four are the kind that
a unit testbench cannot produce, because a unit testbench is the thing that encodes the assumption.

### 15.38.3 What the run demonstrates

`make soc-sim` runs `verif/toolchain/soc/soc_smoke.S` and checks twenty things. The interesting ones:

| Observation | Value | Why it matters |
| --- | --- | --- |
| CV-X-IF accepts | 7 | one `vsetvli`, two `vle64.v`, two `vadd.vv`, two `vse64.v` - the whole vector block of the program |
| Dispatches from the VIQ | 5 events, 4 cycles | two registers were renamed per accept, and one cycle dispatched **two** operations |
| Same-cycle dual dispatch | 1 | the 1i-2p claim, observed in a CVA6 build rather than argued for |
| Vector elements computed | 16 | two `vadd.vv` of eight elements each at `vl = 8` |
| Queue at the end | `count = 0`, `empty = 1` | everything drained; nothing was abandoned |
| `C[0..7]` | 3 | `A + B = 1 + 2` |
| `C2[0..7]` | 5 | `C + B = 1 + 2 + 2`, consumed from a register no scalar instruction ever saw |
| Faults | 0 | no `sxrv_fu_null` slot was touched |
| Cycles | 676 | from reset to the trap loop, including both scalar stage-1 checks |

The result arrays are the evidence, deliberately: the vector unit writes them straight to memory, whereas
the program's own done flag ends up in the write-back data cache and the testbench's back-door read never
sees it. Checking the array rather than a scalar copy of it is also the stronger statement - it is the
architectural result of the vector unit, not the cache's opinion of it.

What the run does *not* demonstrate: coherency. The D$ is write-back and the vector unit is a separate AXI
master, so a **scalar store followed by a vector load of the same line reads stale bytes**. The program is
written to stay inside the direction that works (vector stores, then scalar and testbench reads of lines
the scalar core never touched), and §15.38.5 records the open item. Marking the data area uncached through
the PMA was tried first and does not work in this core: with `pma.cacheable = 0` the store drains and the
load never returns, and the run stops after eleven commits. That regression is recorded here rather than
deleted from the history, because the next person to reach for the PMA deserves to know the load unit
hangs there.

**Read §15.39 before trusting the numbers in this section.** They were measured on a tree state that
was not the one committed: the shim changed afterwards, and rebuilding this commit deadlocks after two
CV-X-IF transactions. The defect and the two fixes are in §15.39; the paragraph above stands as what
the run showed, not as a description of the commit it was written into.

### 15.38.4 Two open defects

**A physical register leak.** `sxrv_free_pr_o` reports 30 free registers of 64 at the end of the run, where
the reset value is 32 and every one of the six vector operations completed and retired. Two registers are
not returned. The program is unaffected - it does not reuse the same destinations in a loop - so the leak
does not hide behind a wrong answer, but it is a real defect in the retirement path of the RAT and it is the
first thing to fix before a loop-based kernel runs. It is recorded here, not worked around.

**`vstart` is zero, `frm` is tied to RNE, and the vector FFLAGS never reach the scalar `fflags` CSR.** All
three are the same shape: state that lives on the CVA6 side of the boundary and has no path across it yet.
A fault cannot restart a vector operation mid-way, a non-default rounding mode cannot be selected, and an
FP exception raised by a lane is invisible to software. None of them blocks the program here; all three
block numerical software.

The first of the two is closed in §15.39.2 - it was a rename leak, not a testbench artefact, and its
mechanism also explains why this section's `free_pr = 30` was exactly two registers short.

### 15.38.5 What this closes and what it opens

M1.3 wanted "the full CVA6 + Aurora program". It exists: a real toolchain, a real core, a real program, and
a check on the architectural result. The next step it enables is the one the research plan asks for and
this section cannot answer: **scalar supply**. The 1i-2p decision rests on "the scalar core is not the
bottleneck", and this SoC is the first place that claim can be measured on a real instruction stream rather
than asserted from a model. `sxrv_perf_accept_o`, `sxrv_perf_dispatch_o`, `sxrv_perf_dual_o` and
`sxrv_perf_fence_stall_o` are already exported for exactly that, and the smoke program is deliberately too
short to say anything about them.

The immediate work list, in the order the defects want (§15.38.6 rebased the shim bench onto the new
acknowledgement contract, so that item is closed):

1. the two-register leak in the RAT retirement path, found by this run;
2. a loop-based kernel (STREAM triad) with a real `vl` strip-mine, which is what makes the leak fatal;
3. coherency: either the vector unit behind the cache, or a software-visible flush in the PMA/ISA, decided
   in the memory map rather than in the testbench;
4. `vstart`, `frm` and `fflags` across the boundary, which is where the CV-X-IF side band has to grow.

### 15.38.6 The unit suite, and one testbench that the new contract left behind

`make check` is **635 checks, all passing** on the sources after this section, and `make soc-sim` is 20. The
backend extraction changed no unit behaviour, which is what the identical count is evidence for.

`make sim-shim` went the other way first: at the moment §15.38.2's fix landed it reported 52 of 59,
because the shim's contract had changed underneath its testbench. That bench encoded the pre-§15.38 world
in two assumptions: a non-writing transaction never produces a result (it asserted `results == 0`), and
`result_ready` may be held low indefinitely (it tied it low and only raised it where a test wanted a
write-back). With the acknowledgement, both are false - every accepted non-writing transaction produces
one result, and holding `result_ready` low stalls the issue port one cycle after every accept, because a
second acknowledgement cannot start before the first is taken.

The bench has been rebased onto the contract, and its count is **60 checks, all passing**, up from 59 at
the previous commit. The rebase was not a loosening; three of the changes made the checks stricter, and
one changed the *question* they ask:

* the result monitor now counts acknowledgements **per transaction id** (`ack_cnt_id`, `ack_we_id`) rather
  than in one running total. That is the substantive change: "did this operation write back?" is a
  property of one transaction, and a running total cannot answer it while an earlier acknowledgement may
  still be on the port. It is what turns the failure into a fix rather than a relaxation - the old
  `results == 0` assertion was unanswerable in the new protocol, not merely inconvenient;
* `T5` no longer claims the faulting operation produces no acknowledgement. It claims the acknowledgement
  it *must* produce carries no register write (`ack_cnt_id[2] == r_base + 1 && ack_we_id[2] == w_base`).
  Silence would hold the ROB head; that is exactly the defect §15.38.2 fixed, so a check asserting
  silence would have re-encoded the bug;
* `T6` answers "the entry retires" from the queue (`count == 0`) and adds a separate check that the
  writeback for id 3 was the one that carried `we`;
* `issue()` now latches `accept` in the cycle of the handshake and holds `issue_valid` one posedge past
  it - the queue push happens on that edge, and a driver that drops `valid` immediately after the
  handshake modelled a master no real core is.

So the bench is green because the bench asks better questions, and the two properties the work list asked
for are both in it: a rejected issue is never acknowledged (T3, per id), and a writeback is counted
exactly once per transaction (T6, per id). What is *not* yet in it is the second property as an invariant
rather than a per-test count - "two acknowledgements are never outstanding" is still checked only where a
test happens to look, and belongs in a protocol monitor (`assert` on `result_valid` stability under
`!result_ready`, and on `accepts - results <= 1`) next time this bench is opened.

## 15.39 The rebuild refused to be green: a latch in the handshake and a leak behind it

The commit that closed §15.38 was measured, its numbers were recorded, and then, at the start of the
next session, the same sources were built again and `make soc-sim` **failed**: two CV-X-IF transactions
accepted, one dispatch, `free_pr = 0` of 32, and a simulation that ran to its 204 003-cycle cap with the
core's commit stage pinned. The recorded run and the rebuild are the same commit, the same CVA6 tree
(verified by applying `overlay/patches/0001..0004` to a pristine clone and diffing all three files) and
the same golden images. So one of the two measurements is wrong, and since the rebuild is reproducible
and the recorded one is not, the rebuild is the truth.

The accounting is coherent once the two defects are separated, and it explains the number §15.38.4
recorded as "two registers missing":

* at the time of the recorded run, the shim did not yet have the latch described below, so the
  handshake completed and the program finished, leaking exactly two physical registers - the two cycles
  of `hold_i` that each acknowledgement costs. That is `free_pr = 30`, which §15.38.4 records as an
  unexplained anomaly;
* the latch was then added to fix a real hazard (a master that keeps `issue_valid` asserted across the
  acknowledgement was accepted twice, taking two queue slots and two physical registers), and
  committed without re-running the SoC. That is what turned an anomaly into a hang, and it is the
  process defect the rebuild exposed: **a change to the CV-X-IF boundary was committed after the only
  test that reaches that boundary had last been run.**

### 15.39.1 Defect A: a latch that gates the handshake that clears it

`overlay/sxrv_cvxif_shim.sv` drove

```systemverilog
hold_i = ack_valid_q || seq_res_pending || issue_held_q;
```

and `issue_held_q` was set on `issue_accept` and cleared **only** by `!issue_valid`. `hold_i` reaches the
sequencer, where it takes part in `issue_ready_o`. A master whose only move is to hold `issue_valid`
until it sees ready - which is what the protocol permits and what CVA6 does while a candidate waits in
ID - therefore keeps `issue_ready` low forever, never drops valid, and never clears the bit. The
acceptance the master is waiting for is the only event that could clear the latch, and the latch is
what prevents it.

Measured, on the rebuild: `accepts=2` (the `vsetvli` at `0x64` and the `vle64` at `0xa0`), `dispatches=1`,
then 204 003 cycles of nothing. `free_pr` fell to 0 - that is defect B, below, which is visible as a
number only because the hold lasted 32 cycles.

The replacement is the response window, not a latch:

```systemverilog
hold_i = ack_valid_q || seq_res_pending;
```

CV-X-IF gives the core one result per accepted transaction, and the core cannot present the next
transaction before that result has been taken. A `valid` that persists across an acknowledgement is
therefore the same transaction, and holding ready for exactly the cycle the acknowledgement (or a
sequencer result) is outstanding is enough. The property that must hold is stated as a deadlock check
in `tb_sxrv_shim` T20: present two transactions back to back with `issue_valid` held continuously - the
payload moves from the first to the second at the cycle of the first handshake, which is what CVA6 does
when the next coprocessor instruction reaches ID - and require both acceptances. A bench that gives up
after a fixed number of cycles and calls the result a pass cannot see this class of bug, which is why T20
is bounded by the two handshakes and not by a timeout.

What the new form does **not** protect against, stated rather than assumed: a master that keeps
`issue_valid` asserted for more than one cycle *after* the acknowledgement cycle, with an unchanged
payload, would be accepted twice. The first version of T20 did exactly that by keeping valid one cycle
too long, and the bench counted a third acceptance for a two-instruction test - so the hazard is real and
the bench demonstrates it rather than this paragraph asserting it. CVA6 does not do it: the smoke program
presents seven CV-X-IF instructions and produces exactly seven accepts. No latch can be made safe against
a master that waits, so the assumption is documented at the code and observed through the accept count
instead of enforced by a bit that can deadlock.

### 15.39.2 Defect B: the allocation was requested before the instruction existed

`rtl/sxrv/sxrv_sequencer.sv` requested a physical register with

```systemverilog
alloc_req = issue_valid_i && dec.valid && eff_writes_vreg && !flush_all && push_ready;
```

which is *almost* the accept. It is true in every cycle in which the queue has room but the port is not
taking the instruction: `hold_i` high, `fault_recover` high, or `alloc_ok` low. The RAT consumes a free
bit on `alloc_valid_i && alloc_ok`, so each such cycle burned a register for an instruction that was
never enqueued. Nothing about the data path notices - the register is simply gone - so the only symptom
is a free list that is smaller than it should be, and the only way to see it is to assert what the free
list should be.

This is the defect §15.38.4 recorded as an unexplained "two registers missing", and the mechanism also
explains the number: with the deadlocking latch in place the hold was permanent, so every cycle burned a
register and the list emptied to zero; with the latch removed the hold is one cycle per acknowledgement
and exactly two were burned.

The fix is one line and one definition:

```systemverilog
alloc_req = accept_fire && eff_writes_vreg;      // accept_fire implies push_ready, !flush, !hold, alloc_ok
```

`accept_fire` already implies `push_ready`, `!flush_all`, `!fault_recover`, `!hold_i` and `alloc_ok`, so
the new request can only ever allocate less than the old one; and it is the same signal the rename
itself uses, which is the property worth having - one definition of "this operation happened", shared by
the allocator and the map it updates. The RAT keeps its own `alloc_ok` check as a second line, which is
now redundant and stays because its absence would be a silent leak if the sequencer ever changes.

The trace that found it is now part of the RTL, behind `-DSXRV_TRACE`: the sequencer prints the retire
line as `op, wr, dst, old, free` rather than `op, flags, acc, fault`, because the fields that decide a
physical register's lifetime are these, and `free` is sampled *before* the retire returns anything - a
leak then shows up as a count that fails to come back to where it started.

### 15.39.3 Two checks, and the reason neither existed

Both defects are invisible to data checks. A leaked register moves no data; a deadlocked handshake
moves no data either, it just stops. The suite had 635 checks and none of them asked either question.

| Check | Where | What it asserts | Fails without the fix |
| --- | --- | --- | --- |
| T19 (5 checks) | `tb_sxrv_sequencer` | with `hold_i` high and the queue empty, no register is consumed, nothing is enqueued, and the request is taken once the port is released | yes: `free_pr` falls by one per held cycle |
| free list at quiescence (1 check) | `tb_sxrv_soc` | after the program's queue drains, `free_pr` is `PHYS - ARCH`, printed with both numbers | yes: 30, and 0 before defect A was fixed |
| T20 (3 checks) | `tb_sxrv_shim` | two transactions presented with `issue_valid` held continuously across them are both accepted, both retire, and the free list balances | yes: the second is starved forever |

`tb_sxrv_sequencer` had `hold_i` tied to `1'b0`, which is why T11 - the check that a stalled
`issue_valid` consumes nothing - passed against the leak: it stalls through `push_ready`, not through
`hold_i`, and the two paths were believed to be the same path. They are not, and the parameter is now a
signal so that the second path is reachable from a test.

### 15.39.4 Measured

| Quantity | Recorded in §15.38 | Rebuild of that commit | After both fixes |
| --- | --- | --- | --- |
| `make soc-sim` | 20 checks, 0 errors | 20 checks, 17 errors | **21 checks, 0 errors** |
| CV-X-IF accepts | 7 | 2 | **7** |
| dispatch events (dual cycles) | 5 (1) | 1 (0) | **5 (1)** |
| `free_pr` at quiescence | 30 (unexplained) | 0 | **32** |
| cycles | 676 | 204 003 (cap) | **670** |
| vector elements | 16 | 0 | **16** |
| `make check` | 635 | 635 | **640** |
| `make sim-shim` | 60 | 60 | **63** |

The cycle count is 6 lower than the recorded run for the same program: two fewer hold cycles on the
handshake, and four fewer cycles of the leak's back-pressure. It is not a performance result - the
program is 27 instructions - but it is the right direction and it is the only number in this table that
is not a correctness statement.

### 15.39.5 What this says about the way the SoC was closed

M1.3's exit condition was "a real program runs on CVA6 + Aurora". It does, and it did at the recorded
commit too - on the tree state that was measured. What failed is narrower and worth naming: the *last*
change to the CV-X-IF boundary was made after the last run of the only test that exercises that
boundary, and the report recorded the earlier number without a note that the tree had moved. The
rebuild is the check that catches this, and it is the cheapest check in the project - `make soc-sim`,
five minutes, no toolchain, no Spike. It should be run before a section is written about the SoC, not
after.

The other conclusion is about where a leak of this kind belongs. The free list is the only structure
whose *arithmetic* is an invariant of the machine: every allocation has exactly one matching release,
and the total is a constant at quiescence. That is now asserted in the unit bench and in the SoC, and
the numbers are printed rather than only compared, because "two registers missing" is a diagnosis and
"the free list is wrong" is a bug report.

## 15.40 The first loop: sixteen strips, and what a burst store exposed

`soc_smoke.S` is twelve instructions and one vector operation per instruction. It cannot fail for
anything that needs repetition: a register that is never returned, a pointer advanced by the wrong
amount, a vsetvli whose result is stale by one strip. §15.39 showed what a *twelve-instruction* program
can still find, but the leak it found would have killed a loop in four iterations and the program could
not have said so.

`verif/toolchain/soc/soc_stream.S` is the first loop. One vsetvli and one strip of 64 binary64 elements
per iteration, sixteen iterations, `C[i] = A[i] + B[i]`, with the three pointers advanced by
`vl * 8` where `vl` is what vsetvli returned in a scalar register - not by a constant, and not by
VLMAX. It is STREAM's *add* and not its *triad*: the triad form needs a scalar broadcast into a vector
register (`vfmv.v.f` or the `.vf` arithmetic forms) and neither is in the datapath. What the triad
form would add is one more operand class; what it would not add is another way to exercise the loop,
the strip-mine or the rename.

The inputs are not a committed image. `tb_sxrv_soc` fills A with `i` and B with `2i` through the
memory's back door and computes the expectation, `3i`, itself, so that the input and the check cannot
drift apart in a file - and every element differs from every other, so an off-by-one strip, a swapped
array or a permuted lane fails on the element it corrupted rather than landing on the right answer.

### 15.40.1 Two defects, both in the model and neither in the RTL

The first run of the kernel hung: 1024 elements expected, 64 computed, `viq_count = 2`, the queue
frozen, and the core pinned. The store of the first strip was dispatched and never completed.

The trace added for this (`+trace`, now printing the vector AW/W/B/AR channels and the HBLSU's
lane-0 store state) showed an AW with `len = 7`, one W beat, and then nothing: the write data channel
had delivered one 64-byte beat of an eight-beat burst and stopped. Two defects in
`verif/sxrv_soc_mem.sv`, the SoC's memory model:

* **The write engine only implemented `AWLEN == 0`.** It latched one AW and one W beat, applied one
  write and answered. Its own comment said "the HBLSU stores one element per AW", which was true of
  the first HBLSU and is not true of this one: a full vector store is one burst of
  `ELEMS/EPB` beats. The model now latches the address with its length, advances the address by the
  transfer size per beat, defers the response to the last beat, and refuses a non-INCR burst rather
  than aliasing it.
* **The write grant could not reach port 1.** It was `p1_wr_grant = wr_last_port`, and `wr_last_port`
  was set only when *port 0 fired* - so the vector port had to wait for the scalar core to write
  something before it could write at all. The smoke program happened to satisfy that (the core writes
  its stage-1 sentinel early), which is exactly why the defect survived twelve instructions. It is
  now a grant over requests (`wr_req_o` from each port), so an idle port cannot starve the other.

Both are model defects, and the distinction matters: the HBLSU's burst write is what AXI requires of a
512-bit master storing 512 bytes, and the RTL was right. What was wrong was the thing that claimed to
be a memory, and the comment that recorded an assumption nobody had re-checked.

### 15.40.2 The smoke program's read-back was a race, and is gone

Fixing the model made `soc_smoke` fail its *own* internal check: `FAIL_VRESULT`, the scalar read-back
of `C[0]` after the vector store. The testbench's checks of the same bytes passed, so memory was
correct and the program's load had read it too early.

That read-back had always been a race. A vector store retires only after its B response, but a later
*scalar* load does not wait for it: there is no coherency between the vector master and the write-back
D$, and no completion primitive the core can wait on. If the load reaches memory first the D$ fills with
the old line and no amount of later waiting changes it. The pair passed at one commit and fails at the
next, with two changes in between that have nothing to do with ordering - which is the definition of a
check that was being won rather than one that was passing.

The read-back has been removed from the program, and the paragraph that used to stand there - "the
addresses are chosen so that the load does not depend on the store" - is replaced by why it does. The
evidence for the architectural result is the testbench's back-door read after the queue drains, which
is where it always actually came from. What the hardware is missing is now an open item instead of a
check that depends on timing:

* a completion primitive a scalar instruction can wait on (`vse64` plus a scored wait, or `vmv.x.s`
  after a store), **or**
* coherency between the vector master and the D$.

One of those is needed before any program can consume a vector store from the scalar side, which is
most programs. §15.38.5 recorded the coherency half; this records the primitive that would avoid
needing it.

### 15.40.3 Measured

| | `make soc-sim` (smoke) | `make soc-stream` (the loop) |
| --- | --- | --- |
| checks / errors | 21 / 0 | 7 / 0 |
| cycles | 567 | 5516 |
| CV-X-IF accepts | 7 | 80 |
| dispatch events (dual) | 5 (1) | 64 (0) |
| vector elements | 16 | 1024 |
| `free_pr` at quiescence | 32 | **32** |
| `perf_stall_o` (bank denials, summed over lanes) | 0 | 512 |

`accepts = 80` is exactly 16 vsetvli plus 64 vector instructions: the strip-mine issues what it should,
and no transaction was accepted twice. `free_pr = 32` after 48 allocations is the leak fix of §15.39
holding under repetition, which the twelve-instruction program could not demonstrate.

The throughput number is the honest one and it is not good: 1024 elements in 5516 cycles is
**0.19 elements per cycle**, against four lanes of peak. Each strip is strictly load, load, add, store,
with no overlap between them - 345 cycles per 64-element strip, of which the two loads and the store
account for nearly all of it (eight 64-byte beats each, at the model's per-beat latency). `dual = 0` for
the whole kernel: the two dispatch ports never fire together, because the loop's four operations are a
dependency chain and nothing in the machine yet lets the *next* strip start while this one drains.

That is the M2 problem stated as a measurement rather than a design intent. Two things it wants, in the
order the numbers point at them: chaining at element-group granularity, so that a load feeds the add
before the load's last beat and the next strip's load can start while this strip's store drains; and a
second look at why two HBLSU operations cannot overlap even when they are independent.

### 15.40.4 What this closes and what it opens

Closed: the loop-based kernel that §15.38.5 asked for as item 2, and with it the demonstration that the
rename survives repetition. `make soc-stream` is a target, `soc-build` is separated from the runs so
that a kernel can be re-run in five seconds instead of rebuilt in six minutes, and a run against a
binary older than the RTL is refused rather than warned about.

Opened, in order:

1. **scalar-side completion for vector stores** (§15.40.2) - coherency or a scored wait, decided in the
   memory map rather than in a program;
2. **overlap between strips**: chaining and HBLSU concurrency, which is the whole 0.19-to-4 gap;
3. `vstart`, `frm` and `fflags` across the boundary, unchanged from §15.38.5;
4. the STREAM *triad* form, which needs the scalar broadcast that the `.vf` forms would provide.

## 15.41 Element-group chaining, and the three defects the regression found in it

§15.40.3 ended with a number and a diagnosis: 1024 elements in 5516 cycles, 0.19 elements per cycle
against a four-lane peak, because each strip is strictly load, load, add, store, and every one of the
four waits for the previous one's last beat. The queue's dependency rule was the cause. It released a
consumer when its producer *completed*, which is correct and costs a whole operation of latency per
link in a chain. This section replaces that rule with element-group readiness and reports what the
replacement broke before it worked.

### 15.41.1 The table, and why it is a frontier and not a bitmap

The design notes describe a bitmap per physical register, one bit per element group, and 192
registers × 32 groups would be 6144 bits per lane. What is implemented is a counter per register: the
number of elements at the *front* of the register that its producer has written. Two observations make
that equivalent here, and one of them is a property of this datapath rather than a convenience:

* every writer writes the elements of a register in increasing order — the lane computes them in order
  and writes them in order, the loader fills them in order;
* a consumer reads them in increasing order too, because it walks its own element index forward.

So "which elements are present" is never a set here, it is a prefix, and a prefix is a number. The
saving is 6 bits instead of 64 per register, and a query is a comparison rather than a bitmap read and
a priority encoder.

`sxrv_groupscore` is instantiated once per lane, because the writes are per lane: element `e` of a
register lives in lane `e / ELEMS_PER_LANE`, so "written in order" is a per-lane statement and one
global frontier would be wrong the moment the lanes run at different rates. Four rules, each
load-bearing, each with a check in `verif/tb_sxrv_groupscore.sv`:

| Rule | Why it is there |
| --- | --- |
| A write advances the frontier only when it lands exactly on it | An out-of-order write — a tail copy above a hole a masked load left — must not let a consumer cross the hole |
| A write at element 0 restarts the frontier at one | The table clears itself when a register is reused, without a broadcast from the renamer |
| **A dispatch clears the register it owns** | See §15.41.2. This is the rule the first version was missing |
| A finished operation saturates its destination | A short operation never writes the elements above its `vl`; a consumer walking further must not wait forever |

The lanes gate three operand reads and the drain read on their own query, so a denied read is not an
error: `rd_en` is masked, no data arrives, the operand stays missing, and the collector asks again next
cycle — the same retry a denied bank read already took. That is what makes chaining work without adding
a stall state to the element walk.

### 15.41.2 The first defect: the frontier has to be cleared by the dispatch, from both sides

The first version had no dispatch clear. It relied on the two neighbouring rules — "architectural
registers start whole" and "a write at element 0 restarts" — and both are true, and together they are
not enough. `tb_sxrv_core` T3 (`Z = X*Y + Z` over 128 elements) failed with `c00b000000000000` where
`c003000000000000` was expected at element 0, which is exactly `1.5 × -2.25 + 0`: the FMA had
accumulated a zero instead of `Z[0]`.

The trace says why. The three loads and the FMA are four allocations, and by the time T3 runs the
renamer has handed out the low physical indices too — `disp p0 op=1 dst=35 s1=1 s2=2 acc=3`, with the
Z load dispatched in the same cycle as `dst=3`. Register 3 is below `ARCH_VREGS`, so the table called it
whole, the FMA's accumulator read was granted at once, and it read the register's *previous* lifetime.
Two separate holes, in fact:

* a register below `ARCH_VREGS` can be both "reset contents" for its identity mapping and "a fresh
  destination" for a later operation, and only the dispatch knows which;
* a register that has finished an operation is saturated by rule four and stays saturated when it is
  recycled, so the hole is not limited to low indices at all.

The fix is a `start_i` port on the table, driven by the *dispatch* of the operation that owns the
register, and it has to have two sources:

* the compute side: the VFU's dispatch pulse, already broadcast to every lane;
* the memory side: a load or gather takes ownership of its destination at the backend, and no lane sees
  that dispatch at all. `sxrv_backend` now broadcasts `(valid, pr_dst)` for a memory dispatch that
  writes a register, and `sxrv_groupscore` clears on it. Without this the window between a load's
  dispatch and its first fill — the first element of every chained consumer of a load — reads the
  previous lifetime.

### 15.41.3 The second defect: a store may not be dispatched before it is the head

With chaining in place `tb_sxrv_core` T10 (the SEW-32 program) stopped passing, and the failure was not
a wrong number but a hang: `wait_idle: timed out after 2000 cycles`, with four entries in the queue and
`free_pr = 29`. Instrumenting the memory unit's dispatch handshake showed a store holding the unit for
the rest of the run with `st_go_q = 0`, `st_done = 0000`, `w_state = W_IDLE` — accepted and unable to
drain.

The store's data path needs the commit, and the commit is the queue head's (`commit_valid_o` is
asserted for `ent[head]`). A store that is dispatched while an older load is still queued therefore
holds the only unit that load needs, and the head can never advance to the store: a cycle of the queue
against the unit, entered by a rule that only looked correct while consumers waited for their producers
to finish. The rule now is that a store is dispatched only when it is the oldest entry
(`age[i] == 0`), which costs nothing — a store may not drain before its commit in any case, so there is
no overlap to lose — and the SEW-32 program completes.

It is worth stating what this says about the chaining rule as a whole. "Dispatch the consumer when its
producer is dispatched" is safe only if every unit can make progress on an operation it has accepted
without waiting for an event that depends on an older operation. The HBLSU's store path cannot, because
its commit is ordered; the VFU and the load path can. The queue therefore carries the exception
explicitly instead of relying on the ordering the old rule happened to give it.

### 15.41.4 The third defect: a half-granule strobe is not a tail copy

The lane bench's stimulus then had to change, because it drove `pr_acc = pr_dst` — "no renaming here,
so vd's previous mapping is the destination register itself" — which the machine never does and which
the new clear makes a deadlock by construction. `verif/tb_sxrv_lane.sv` now carries a miniature renamer:
32 architectural names, a pool of 32 physical destinations, fills and drains routed through the map.
The lane asserts the property the replacement depends on:

```
assert (pr_acc_i != pr_dst_i)   // on every start with writes_vreg_i
```

That change alone turned L18 red — the SEW-32 check that writes five elements into a granule whose high
half is past `vl` — and the failure was a real RTL defect rather than a bench artefact. The granule was
assembled as `{accumulator_high, computed_low}` and written with a *low-half* strobe, leaving the high
half to whatever the destination already held. That is the same value as the accumulator for exactly as
long as the destination and the accumulator are the same register; a renamed destination is a fresh
register holding zero or another operation's leftovers, so every SEW-32 tail was a hole. The strobe is
now full: writing the assembled granule is what the ISA asks for either way, since the element below
`vl` is the accumulator's and the element above it may keep its old value, which the copy supplies. L18
now reads `deadbeef33333333` — the computed low half and the accumulator's high half — and the check
that says so is unchanged.

### 15.41.5 Two contracts superseded, and what replaced them

Neither is a weakened check; both are checks whose statement had become wrong.

| Where | Was | Is |
| --- | --- | --- |
| `tb_sxrv_sequencer` T6 | "the consumer waited for the load to complete" — the consumer's dispatch at least `LAT_HBLSU` after the producer's | two properties: the consumer goes after the producer and *before* it completes, and the consumer's source is the producer's destination. A chained consumer that never chains is a regression, and the old check would have called it a pass |
| `tb_sxrv_lane` register stimulus | accumulator = destination | a miniature renamer (§15.41.4), plus the assertion above |

### 15.41.6 What it measures

`make check` is 640 checks in `make sim`, 6 in the register-file geometry and 17 against Spike — 663 in
total, 0 errors, with `tb_sxrv_groupscore` new (22 checks) and the lane bench at 49. `make soc-sim` is
unchanged at 567 cycles and 21 checks: the twelve-instruction smoke program has no chain in it longer
than a store's dependency, and the sequencer's dispatch count moved from 5 to 6 because a store is now
dispatched at the head rather than earlier.

The loop kernel is the measurement that matters:

| | §15.40 (completed-only release) | now (element-group chaining) |
| --- | --- | --- |
| cycles | 5516 | **4468** |
| elements | 1024 | 1024 |
| elements/cycle | 0.186 | **0.229** |
| dispatch events (dual) | 64 (0) | 64 (0) |
| `free_pr` at quiescence | 32 | 32 |
| `perf_stall_o` (bank denials, summed) | 512 | 536 |

19.0% fewer cycles for the same kernel, and the honest reading of it is that chaining removed the
*latency* per link and not the *serialisation*: `dual = 0` is unchanged, because the four operations of
a strip are still a chain and the HBLSU still accepts one operation at a time. A strip's load B cannot
start while load A drains, and the store cannot start before the add's last element. Chaining is now a
property of the machine rather than a design note, but it is not yet the property that pays: the next
cycle count comes from letting two memory operations be in flight, not from shortening this chain.

### 15.41.7 What this opens

1. **Two memory operations in flight.** The HBLSU's `req_ready_o = !busy_q` is the next wall, and the
   group table already answers the question that blocked it: a second load may fill a different register
   while the first is draining, and a consumer of either is released per group. This is the change that
   should turn 0.229 into something that is not dominated by one unit.
2. **`dual` is still zero in the loop.** With two serialising memory operations, the second dispatch
   port has nothing independent to take. Any measurement of the 1i-2p design on a real kernel needs this
   fixed first.
3. **The gather path is still on the completion rule** (`chainable[j]` requires `ent[i].fu != FU_HOLSU`),
   because the HOLSU reads its index register through the drain port, which the table does not gate.
   Wiring the drain's readiness through the index walk is what removes the exception.
4. **Masked operations are also still on the completion rule.** A masked fill leaves holes in a way the
   frontier refuses to cross — correct, and slow. Chaining a masked producer needs the table to know
   which elements the mask selected, which is the same structure the mask unit already computes.

## 15.42 Where the memory path's cycles go, and why "two operations in flight" is not the next change

§15.41.7 named two memory operations in flight as the next wall. That was a hypothesis with one number
behind it — 0.229 elements per cycle against a four-lane peak — and this section tests it before
building it. The answer is that the hypothesis is wrong, and the measurement is cheap enough that there
is no excuse for having written it down as a plan.

### 15.42.1 Four counters, so the claim can be checked

Two blocks were added to `verif/tb_sxrv_soc.sv`, both permanent because both answer a question that will
be asked again:

* **per-class accounting.** Every dispatch records its queue index and class (load, store, compute); every
  completion adds `now − dispatch` to its class's total. A second counter adds a cycle for every cycle in
  which a *ready* operation of that class was presented to a unit that could not take it
  (`disp_valid && !disp_ready`). The first is the latency of a chain's links; the second is the number
  that says whether a unit is the critical resource or merely busy.
* **the vector port's occupancy**, in beats and in register-file cycles: R and W handshakes, and cycles
  in which any lane's fill or drain port is active. Their ratio is the conversion factor between what the
  bus carries and what the register file can absorb, and it is the number this section is about.

### 15.42.2 The measured kernel

Sixteen strips of 64 binary64 elements, `C = A + B`, 4468 cycles (§15.41.6):

| Class | Ops | Mean dispatch→done | Total | Cycles a ready op was blocked |
| --- | --- | --- | --- | --- |
| load | 32 | 68.00 | 2176 | **1056** |
| store | 16 | 71.00 | 1136 | 0 |
| compute | 16 | 105.50 | 1688 | 0 |

The load's mean is 68 cycles because the *chain* is inside it — a load's latency as this counter sees it
starts at the dispatch and ends when the last granule is in the register file, and for the add's sake
some of that is unavoidable. The useful number is the ratio the port counter reports:

```
port: r_beats=256 w_beats=128 fill_cycles=2048 drain_cycles=1024 ratio=8.00
```

256 R beats is 32 loads × 8 beats, and 2048 fill cycles is exactly 8 per beat. The same ratio holds in
the smoke kernel (2 beats, 16 cycles). So:

* **one 512-bit beat costs eight cycles of one lane's fill port**, because a beat is 64 bytes, an
  element is 8 bytes, and the lane's fill port takes one element per cycle;
* **and only one lane works at a time**, because the element-to-lane map is block-interleaved: lane 0
  owns elements 0–15, so a 64-byte beat — eight consecutive elements — lies inside a single lane's
  window. The next beat belongs to the next lane. The four lanes' ports are never busy together.

Arithmetic follows the measurement exactly. 32 loads × 8 beats × 8 cycles = 2048 fill cycles, 16 stores ×
64 = 1024 drain cycles, and their sum is 3072 of the kernel's 4468 cycles — **68.8% of the kernel is
one 64-bit port moving one granule per cycle.**

### 15.42.3 What that does to the plan

* **Two operations in flight is bounded by the blocked count.** 1056 cycles of ready loads waiting for a
  busy unit, 23.6% of the kernel, is the ceiling for that change — and the ceiling is not reachable in
  full, because the second operation still needs the same port for every beat it moves.
* **`dual = 0` is a symptom, not a cause.** The second dispatch port has nothing independent to take
  because the loop is a chain, but even a perfect scheduler could not overlap two memory operations
  beyond their *latency*, because both are limited by the same 8-cycles-per-beat port.
* **The next change has to widen the element-to-lane geometry.** Halving or quartering the cycles per
  beat multiplies the whole kernel, not a 24% slice of it.

### 15.42.4 The three ways to widen it, and what each touches

| Option | Cycles per beat | What it touches | Risk |
| --- | --- | --- | --- |
| Granule-interleaved lane map (element `e` in lane `e mod N_LANES`) | 2 at 4 lanes | the element-to-lane geometry everywhere: the VRF bank addressing, the mask unit's "every bit in lane 0" assumption, the HBLSU's window and byte-enable logic, the tail copies, and every bench that hard-codes a lane's slice | highest — it is an architectural change, and the design notes already name it as the SX-traditional layout (§4.1 of the notes: SX interleaves) |
| Wide fill/drain port (2 granules, 128 bit) | 4 | the lane's register-file port, the HBLSU's fill sequencer (a whole beat's worth in one request), the lane's drain path, the VRF's write-port arbitration | medium — local to two modules, but the VRF port is where the area is |
| Both | 1 | all of the above | the sum of the two |

The recommendation is the **second first**, for a reason that is about evidence rather than elegance: the
128-bit port is a change inside `sxrv_vrf`, `sxrv_lane` and the HBLSU's fill sequencer, and the ratio
counter above measures its effect directly (8.00 → 4.00, then 2.00 if the port goes to four granules).
The cyclic map's benefit is the *same ratio* reached from the other side, but with a diff-test and a
mask-geometry consequence in every bench, so it belongs behind a generator parameter as the notes
already propose — both layouts, one switch — rather than as an emergency rewrite of the datapath.

### 15.42.5 What is not claimed

Nothing in this section changed any RTL. The kernel is still 4468 cycles and 0.229 elements per cycle, and
the two counters that say so are now part of `make soc-stream` and `make soc-sim` output rather than a
one-off probe. The next commit is either the 128-bit port with a ratio of 4.00 to prove it, or an
explanation of why the port cannot be widened at the area it costs.

## 15.43 The lanes were idle, and the kernel was the reason

§15.42 measured a ratio of 8.00 fill cycles per beat and concluded that the *port* was the next
change. The measurement was right and the conclusion was wrong, and the correction is worth more than
the original: a full-length strip in the same kernel takes **1870 cycles instead of 4468**.

### 15.43.1 The evidence that was already in the trace

The AR trace of the loop carried one line per load:

```
[329] vec AR addr=0000000080002000 len=7
```

One burst of eight beats for a 64-element load, at the base address of the strip, and only one such
burst per load — not four bursts of two beats, one per lane. Add the geometry: this build has four
lanes and `ELEMS_PER_LANE = 64`, so lane 0's slice of a register is elements 0–63, and a 64-element
strip *is* lane 0. Lanes 1–3 have `op_n = 0` for every operation in that kernel — no beats, no fills,
no work. §15.42's own numbers said so and I read them as a port property: `fill_cycles / r_beats = 8`
is one lane's port cost per beat, and with four lanes working it would be 2.

The port is 64 bits wide and always was. What was missing was a strip long enough to reach four of them.

### 15.43.2 The change, and what it moves

`soc_stream.S` now uses `VL = 256`, which is VLMAX at SEW 64 / LMUL 1, and four strips instead of
sixteen. Nothing in the RTL changed, and every check still compares all 1024 elements against an
expectation the testbench computes — the strip length is stimulus, not coverage.

| | §15.42 (16 strips of 64) | now (4 strips of 256) |
| --- | --- | --- |
| cycles | 4468 | **1870** |
| elements/cycle | 0.229 | **0.548** |
| accepts / dispatches | 80 / 64 | 20 / 16 |
| load ops (mean dispatch→done) | 32 (68.0) | 8 (95.0) |
| store ops (mean) | 16 (71.0) | 4 (125.0) |
| compute ops (mean) | 16 (105.5) | 4 (132.5) |
| R / W beats | 256 / 128 | 256 / 128 |
| fill cycles | 2048 | **728** |
| drain cycles | 1024 | **256** |
| fill cycles per R beat | 8.00 | **2.84** |

The beats are the same 256 — the data volume did not change. What changed is that four lanes' fill
ports now work at once, so 2048 port cycles became 728, and the drain's 1024 became 256. The 2.84 is
the measured cost of a beat across four lanes, and it is close to the 2.00 that the arithmetic asks for:
the remainder is the last beat of each lane's window arriving when the other lanes have already
drained, plus the run scheduler's one-burst-at-a-time AR discipline.

Per-operation latencies *rose* (68 → 95 for a load), which is the expected consequence and not a
regression: an operation is now four times the work.

### 15.43.3 What this says about §15.42

* The measurement stands, and its arithmetic — `fill_cycles / r_beats` — is the number that identified
  the problem. Its *interpretation* did not: block interleaving does put a 64-byte beat inside one
  lane's window, but four beats of four different lanes are independent, so the ports overlap whenever
  the operation reaches them.
* The 128-bit port is therefore a **second-order** change: it would take 2.84 to about 1.4, which is
  worth having, but it is no longer the difference between 0.23 and 0.55 elements per cycle.
* The first-order item was a **test-geometry** defect, and it is the kind that a unit bench cannot find:
  every operation was correct, every check passed, and three quarters of the machine never ran.

### 15.43.4 What is left, measured

1870 cycles for 1024 elements is still 0.548 of a 4-elements-per-cycle peak. Of those cycles, 984
(53%) are still fill and drain port cycles, so the port is *now* the honest next item — at ratio 2.84,
where the ceiling for halving it is 26% of the kernel. The rest:

* **`dual = 0` still.** Four strips of four dependent operations each; the second dispatch port has
  nothing independent to take, and this kernel cannot say otherwise.
* **A store's mean latency of 125 cycles** against a 16-cycle drain: it waits for the commit, which
  waits for the add to finish, which waits for the loads. Chaining removed the completion wait, not the
  ordered commit — and a store may not start its drain before it, by design.
* **The strip length is now a compiler decision with a measured boundary.** At `VL < ELEMS_PER_LANE`
  the operation does not reach the second lane; the vectoriser and the STREAM driver should strip-mine
  at VLMAX unless the trip count is shorter, which is exactly the opposite of the SX convention of
  short vectors for short loops.

The next commit measures the 128-bit port against the 2.84 baseline, and the one after that has to find
a workload whose second dispatch port has something to do.

## 15.44 A second output stream, and a rule I removed on evidence that was not evidence

The 1i-2p issue model — one scalar issue, two decoupled vector issue ports, a 16-entry queue — is the
structural claim this design rests on, and until now the only evidence for it was one cycle of same-cycle
dual dispatch in the twelve-instruction smoke program. §15.43 left `dual = 0` in the loop and named two
causes: a chain has nothing independent to dispatch, and a rule holds every store until it is the head.
This section builds a kernel that has something independent — and keeps the rule, after an attempt to
remove it failed in a way worth writing down.

### 15.44.1 The rule I removed, and the stale binary that said I could

The store rule of §15.41.3 waits until the store is the head because a store cannot drain before its
commit and would otherwise hold the only memory unit an older load needs. Since the group-scoreboard fix
of §15.41.2 removed the deadlock that motivated it, I removed the rule, rebuilt `tb_sxrv_core`, saw
43 checks and 0 errors, and wrote a paragraph here explaining why the rule had been redundant.

It was not. A `make check` run later in the same session failed the same four SEW-32 checks, and a
**clean rebuild** — `rm -rf build/obj_core` first — reproduces the failure exactly: a `wait_idle` timeout,
four checks red. The run that passed had been linked from a stale binary, because the rebuild that
preceded it had failed and the log I inspected did not contain the failure: I grepped for `%Error` in a
stream that had been filtered already, and a Verilator build that dies in the C++ stage leaves the
previous binary in place.

A trace of the failure narrows the search without closing it. With the rule off, `SXRV_TRACE` shows
the **previous** program's store dispatched at cycle 57645 while the add ahead of it retires at 57657 —
the exact overlap the rule forbids, and the one the second dispatch port would want — and that store
then drains and retires normally at 57909. The **next** program never dispatches a single instruction:
its four entries are in the queue, its loads depend on nothing, and no `disp` line appears for the whole
of the following run. So the damage is not in the store's own path; it is in what the early dispatch
leaves behind for the next operation, and neither the queue's own rules nor the unit handshake explain
it on inspection.

Two things are worth more than the paragraph I deleted:

* **The rule is load-bearing and the reason is not fully known.** The argument I gave for removing it —
  "the memory-operation rule plus the unit handshake cannot close a cycle" — is not refuted by the
  failure, it is *unexplained* by it: the failing program's store reaches the unit, the unit is then
  busy and cannot take an older load... which is the deadlock the rule exists to prevent, so the
  memory-operation rule is evidently not preventing that ordering. Finding out which ordering escapes it
  is open work, and until it is understood the rule stays with this note attached.
* **A rebuild that is not verified is not a rebuild.** The Makefile already refuses to *run* a binary
  older than its sources for exactly this reason (§15.40.4). The same discipline applies to reading a
  build log: the check is not "no error in what I grepped" but "the binary is newer than the sources it
  claims to be built from", which `make soc-stale-check` does for the SoC and nothing does for the unit
  benches.

### 15.44.2 A kernel with two output streams

`soc_dual.S` computes both `C = A + B` and `D = A - B` from the same two loads, four strips of 256
elements at VLMAX, and the testbench compares both arrays element by element (`kernel=dual`,
`make soc-dual`), so the second stream is verified data rather than a second store that nobody checks.

```
kernel=dual cycles=2778 accepts=28 dispatches=24 dual=0 faults=0
class=   load ops=8 completed=8 latency_total=760  mean=95.00  blocked=372
class=  store ops=8 completed=8 latency_total=1000 mean=125.00 blocked=0
class=compute ops=8 completed=8 latency_total=818  mean=102.25 blocked=526
port: r_beats=256 w_beats=256 fill_cycles=728 drain_cycles=512 ratio=2.84
checks=8 errors=0
```

2048 element-outputs in 2778 cycles is **0.74 elements per cycle**, against 0.548 for the single-stream
kernel: 35% more per element from the same machine, and the reason is the one §15.43 gave — the two
output streams overlap, so a strip stops being four dependent links.

### 15.44.3 Why `dual` is still zero, and what that says about the 1i-2p claim

`dual` counts cycles in which both dispatch ports fire. Both ports cannot name the same unit, so a
pairing needs a *memory* operation and a *compute* operation eligible in the same cycle. In this kernel
neither side is ever eligible at the same time, and the counters show it precisely: the stores' blocked
count is **0**, so no store is being refused by a busy memory unit. The stores are simply not *offered*.

The mechanism is the two ordering rules, and it is worth stating because it constrains the architecture
rather than this kernel:

* a store may only be dispatched when it is the head of the queue (§15.44.1), which is to say after
  every older operation has **retired** — so a store can never be the pairing partner of a compute that
  is still running;
* a memory operation may not be dispatched past an older undispatched memory operation, so the *next*
  strip's loads wait behind the current strip's stores.

The only pair left is a load and a compute — and the loads are behind the stores, which are behind the
whole strip. The second dispatch port therefore cannot fire in a loop of this shape, and no amount of
kernel rearrangement will change that: the pairing it needs is forbidden by the ordering, not by the
scheduling.

What that means for the claim: **1i-2p as implemented pays nothing on a memory-bound loop, and the
reason is that the memory side is strictly in order.** Making it pay is a memory-ordering project, not a
dispatch project — a store buffer with load-vs-store address checks, so that a younger load may be
dispatched past an older store that cannot retire yet (the same shape as CVA6's own store buffer, and
the same shape §15.40.2 said was missing for a different reason). Until that exists, `dual > 0` in a loop
is unreachable and should not be claimed.

### 15.44.4 What this makes the next item

The 128-bit fill/drain port (§15.43.3) is still the largest single number on the board: 728 fill and 512
drain cycles of 2778. It is also the only item whose effect the harness can attribute to one module. The
memory-ordering project above is bigger and its first milestone is a measured one — a younger load
dispatched past an older store with no address overlap, and a check that a load *with* overlap still
waits — but it should not start before the port, because a disambiguating store buffer feeding a port
that is already the bottleneck buys a queue and no bandwidth.

Order, with the number that decides each: wide port (728 + 512 → about half), then the store buffer with
disambiguation (`dual > 0` in `make soc-dual`), then re-measure both kernels.

### 15.45 The word-wide fill port, and what it was not

§15.44.4 put the 128-bit port first and gave it a number: 728 fill and 512 drain cycles of 2778, halved.
The port is in and the number was wrong — not the cycle count, which did halve, but what it meant. This
section is the measurement that separates the two.

#### 15.45.1 What changed

* **`sxrv_vrf`**: the fill write port is a whole 128-bit word with sixteen byte strobes, and a read port
  returns the word it addressed together with the sub-word index it was addressed with. The sub-word mux
  that used to sit between the array and the port now sits between the port and the collector. That is
  deliberately a *move* and not a saving: it costs the same gates and buys the one thing the old shape
  could not do, which is a consumer that wants both granules of one word — the store drain, when it is
  widened — without a second read of the same word. The sub index is registered beside the data rather
  than recomputed from the address, because a collector that advances its element index while a read is
  in flight would otherwise select the neighbour element in exactly the cycle the data arrives.
* **`sxrv_groupscore`**: a third fill-granule port. A word is two granules and whether each is *present*
  is decided by its own strobes — a masked-off element of an undisturbed masked load leaves its granule
  alone while its neighbour in the same word is written — so the frontier takes two separate advances, the
  second seeing the first's result. Two new checks pin both directions: a two-granule fill advances by
  two, and a fill that strobes one granule advances by exactly one and leaves the other a hole.
* **`sxrv_lane`** and **`sxrv_backend`**: the port is a word everywhere it is routed, including through
  the VFU. The gather unit still fills one granule per cycle, so the backend places that granule in the
  half its index selects and strobes the other half off; the load path presents both granules itself,
  which keeps its word alignment something the register file can check and fault on.
* **`sxrv_hblsu`**: the beat cursor now counts the *first granule of the word it is presenting* and steps
  by two, so a beat of eight granules takes four grants instead of eight. The last word of a short beat
  can have one granule past the end, and that half is written with zero strobes rather than skipped,
  because skipping it would leave the cursor with nothing to present.

#### 15.45.2 The two defects the regression found, both in the bookkeeping

Both were found by an assertion that already existed — the HBLSU's per-half duplicate-fill detector —
and neither by a value comparison, which is the point worth recording.

1. **The written bitmap marked the wrong granule.** `wr_half` was set with `fill_elem_o` as the granule
   index, which was right while a fill was one granule. With a word-wide port `fill_elem_o` is the *word
   base*, so the second granule of every word was never marked as written. The completion engine then
   wrote it again, and `tb_sxrv_hblsu_ar` failed with "fill of lane 2 element 0 half 0 repeated". The fix
   derives both the granule and the half from the byte's position in the word, which is one rule for both
   engines rather than one rule each.
2. **The completion engine placed an even granule in the upper half.** The branch that selects the half
   was inverted, so a tail copy for granule 8 wrote granule 9 — over a granule the transfer had already
   filled. The same assertion caught it, one message later. This is the defect I would not have found by
   reading: the placement and the guard that selects it were written in the same edit, and a test that
   compared final arrays would have passed whenever the neighbour was written later or never read.

Both are the kind of error that a wide port invites and that a narrow one cannot express, which is an
argument for the duplicate detector being per byte rather than per granule: it was written to catch a
SEW-32 tail copy landing on half a granule, and it caught a word boundary it knew nothing about.

#### 15.45.3 Measured

`make check` is 661 checks, 0 errors (four more than §15.44: the two frontier properties and their two
directions). `make lint` is clean, `make drivers` finds one owner per register. The area ledger still
carries 1 188 kGE of execution cost and has **not** been updated for the widened port: the expectation is
that it is a wash on the read side, because the mux moved rather than vanished, plus a doubled
marshalling block per lane — and guessing that number would be the same mistake the ledger exists to
avoid, so it goes to the next synthesis instead.

| measure | §15.44 | now |
| --- | --- | --- |
| `make check` | 657 | **661** |
| smoke: fill cycles / r_beats | 8.00 (arithmetic, not measured) | **4.00** |
| stream: cycles (1 024 elements) | 1 866 | **1 746** |
| stream: elements/cycle | 0.548 | **0.586** |
| stream: fill / drain cycles | 728 / 256 | **472 / 256** |
| stream: fill cycles per beat | 2.84 | **1.84** |
| dual: cycles (2 048 element-outputs) | 2 778 | **2 654** |
| dual: elements/cycle | 0.74 | **0.77** |
| dual: fill / drain cycles | 728 / 512 | **472 / 512** |
| dual: load mean latency / blocked | 95.0 / 372 | **63.0 / 244** |
| dual: compute blocked | 526 | 530 |

The smoke kernel is the clean statement of the port itself: two beats now cost eight fill cycles, which
is four grants per beat, and a beat is eight granules — so the port is doing exactly what its width says,
because in that program nothing else is in the way. The 8.00 in the table is that arithmetic applied to
the old port rather than a measurement of the old binary; the two loop kernels' 728 → 472 are measured,
and they are the numbers that matter because they say the port is not what was in the way there.

#### 15.45.4 Why the loop kernels moved 6% and not 25%

The port halved its occupancy and the kernel gained 6.4% (stream) and 4.5% (dual). The fill counter says
why. 256 beats of eight granules is 1 024 word grants, and they were issued over the 472 cycles in which
*any* of the four lanes was filling — 2.2 of 4 lanes per cycle. Before the change the same transfers
needed 2 048 grants over 728 cycles, 2.8 of 4, and that is the number that made the port look like the
bottleneck in §15.42: 70% occupancy is close enough to saturation to be read as saturation. It was not.
The port is *offered* work only when a beat has arrived, and beats arrive at the memory's pace, so a
two-times wider port shortens the window in which the fills happen and leaves the window's position
where it was.

Which means §15.44.4's ordering argument was right about the mechanism and wrong about the size: the port
was second-order even at 70%, and what is left of the 1 746 cycles is not a port. The load class's mean
latency did drop from 95 to 63 cycles and its blocked count from 372 to 244, which is the port's real
contribution: a load's own strips finish sooner, so the strip after it starts sooner. The store drain
still costs 512 of the dual kernel's cycles because it was left granule-wide on purpose — it walks
`wr_half`-style state that has no pair structure — and it is now the largest single port number on the
board, with the same warning attached: it will shorten the store's window, not the kernel.

The next item is therefore the one §15.44.3 named, unchanged and now clearly first: a store buffer with
load-versus-store address disambiguation, so that a younger load can be dispatched past an older store
that cannot retire. Its acceptance criterion is still `dual > 0` in `make soc-dual`, and the interesting
number is not the cycle count but whether the second dispatch port ever fires.

### 15.46 The store deadlock, explained — and the defect it was hiding

§15.44.1 recorded a rule it could not justify: *a store is dispatched only when it is the head*, with a
note saying the mechanism of the deadlock it prevents was not understood. This section finds the
mechanism, tests the obvious relaxation, and reports the two things that came out of it: the rule is
right, and the reason it cannot be relaxed yet is not the rule at all.

#### 15.46.1 The experiment, and what it rules out

Removing the rule entirely (and rebuilding: the stale-binary mistake of §15.44.1 is not repeated) gives:

| run | with the rule | without it |
| --- | --- | --- |
| `make soc-sim` | 21 checks, 567 cycles | 21 checks, **567 cycles** |
| `make soc-stream` | 7 checks, 1 746 cycles | 7 checks, **1 746 cycles** |
| `make soc-dual` | 8 checks, 2 654 cycles, `dual=0` | 8 checks, **2 646 cycles**, `dual=0` |
| `tb_sxrv_core` T10 (SEW 32) | 43 checks, 0 errors | 43 checks, **4 errors, 4 `wait_idle` timeouts** |

Two conclusions, and the second is a correction to §15.44.3. The rule is not what suppresses the dual
dispatch: with the rule gone `dual` is still zero, so the earlier claim that the ordering rules alone
forbid the pairing was incomplete — the single memory unit is what forbids it, because in a strip loop the
compute that consumes a load finishes long before the load's last beat. And the rule *is* load-bearing for
T10, in the way the old note said and for a reason it did not.

#### 15.46.2 The mechanism: a cycle, with the queue as the victim

The wedged state, from a per-cycle dump of the queue's eligibility and both dispatch ports' readiness:

```
VIQ 70235 count=4 head=15 ready=00 st_commit=0:
      [0 a1 op6 fu3 d0 c0 k0] [1 a2 op1 fu0 d0 c0 k0] [2 a3 op7 fu3 d0 c0 k0] [15 a0 op6 fu3 d0 c0 k1]
```

and the same line, unchanged, for six thousand consecutive cycles. The head is eligible (`k1`); nothing
else is; and *both* ports report "unit not ready". The queue is refusing nothing — the memory unit is
holding a store whose commit will never come:

* a dispatched store holds the memory unit until it is committed, and it cannot drain before that;
* the commit grant names the *head* (`commit_valid_o` is `ent[head]`'s);
* the head is a load, and it cannot be dispatched because the store is holding the unit;
* so the store never becomes the head, never gets its grant, and the unit is held for ever.

That is the cycle the rule breaks, and it is exactly "a store may only be dispatched when nothing older
can still need the unit".

#### 15.46.3 The relaxation is not enough, and the reason is the tag

The rule's own negation — *a store may be dispatched when every older live entry has already been
dispatched* — closes the cycle by construction: once dispatched, an entry never asks for the unit again,
and a fence or a vsetvl retires without asking. It passes the six new T20 checks and all three SoC kernels,
and it still wedges T10. The trace of that failure is the interesting one:

```
HB ... 42213 accept idx=14 gen=9 ld=0 st=1
HB ... 43655 accept idx=14 gen=9 ld=0 st=1
HB ... 43655 done   idx=14 gen=9
HB ... 69857 waiting idx=14 gen=9 grant=0 idx=15 gen=10
```

The same store accepted twice under the same tag, with a completion between the two that it could not
have earned, and then six thousand cycles of waiting for a grant that names a different entry. The
completion `done idx=14 gen=9` belongs to a *different* instruction: the incarnation tag is
`idx[3:0]` and `gen[3:0]`, sixteen slots and a four-bit counter, so `(idx, gen)` repeats every sixteen
pushes. A store that sits in the unit for thousands of cycles outlives its tag. The foreign completion
marks its entry complete, the entry retires — with its data never written — the retire clears
`dispatched[14]`, and the slot is dispatched a second time.

So the strict rule is not merely conservative: it keeps every dispatched store's lifetime short enough for
an eight-bit tag, and the tag is the real defect. Widening it is the prerequisite for dispatching a store
early, and for a two-operation memory unit in general — an operation that occupies a unit for a whole
strip cannot share an eight-bit namespace with fifteen other slots.

#### 15.46.4 Three defects fixed on the way

Each was found by an invariant the unit already carries, and each is independently correct:

1. **A killed, uncommitted store was never dropped.** It waited for a commit that a flushed queue can
   never issue, holding the unit for ever. It is now dropped by the kill (`st_drop`), which is sound
   precisely because the drain is gated on the commit: nothing has been announced.
2. **A kill withdrew the write permission after the address had left.** `st_go_q` was cleared by any
   flush, and the W channel is gated on that same latch, so a kill mid-burst stopped the data in the
   middle of a write and left the slave waiting for a beat that never came — while the comment two lines
   above said a store that has announced an address must finish. The permission is now withdrawn only
   while `st_aw_done == 0`. Pinned by four new checks in `tb_sxrv_hblsu`, which kill a store after its
   first W beat and require the whole region to be byte-exact.
3. **A flush in the accept cycle was swallowed.** The kill latch gives `accept` priority over the flush,
   so a flush coinciding with an accept started an operation whose queue entry was already gone. It now
   completes at once, touching neither memory nor the register file. And the load's quiesce path was
   completing stores too, which reported one operation twice; it is now gated on `ld_active_q`.

#### 15.46.5 State

`make check` is **671 checks, 0 errors**: sequencer 163 (six new, T20, which pin the strict rule in both
directions — a store does not start behind a live older entry, does start once it is the head, and waits
behind an older undispatched memory operation), HBLSU 198 (four new, the store kill), and every other
bench unchanged. `make lint` is clean and `make drivers` finds one owner per signal. The SoC kernels are
cycle-identical to §15.45.

The next item is therefore not the store buffer but the tag: a unique transaction id per dispatched
operation, wide enough that no instruction can outlive it, with the completion matched on it rather than
on `(idx, gen)`. Then two memory operations in flight, and then `dual > 0` — which stays the acceptance
criterion for the memory-ordering work and is now known to be unreachable while one memory operation at a
time is the rule.

### 15.47 The transaction id, the guard that makes it airtight, and the bug the relaxation was hiding

#### 15.47.1 What the tag becomes

§15.46 left one item: a tag that cannot alias while an operation is live. The old one was
`idx[3:0]` + `gen[3:0]` — a four-bit counter against a sixteen-slot queue, repeating every sixteen
pushes — and it is now `sxrv_pkg::XID_W`, the slot index plus twelve bits of reincarnation, sixteen bits
in all. Three things changed beyond the width:

* **The counter never moves backwards and never jumps.** It increments on *push* and nowhere else. It
  used to be bumped on flush as well, which was the narrow counter's way of retiring a namespace by
  force; with a monotonic counter a flush needs no help, because the entry it kills is gone (a late
  completion finds nothing) and a slot reused afterwards carries a different id (a late completion finds
  the wrong one). Both rejections are the ones the completion path already performs.
* **Every consumer matches on it.** `disp_req_t`, `done_t` and the VIQ entry carry `xid`; the queue
  matches `(idx == xid's slot)` and `xid` on completion; both memory units latch it, and the store
  commit grant compares it. `done_t.idx` and `commit_idx_o` were `logic [3:0]` literals and are now
  `sxrv_pkg::IDX_W`, so the two halves of the name cannot drift.
* **A guard, which is the actual argument.** The width is a margin; the guard is what makes a
  misattributed completion impossible at *any* width. A push that would hand out the id of an entry
  still in the queue is refused until that entry leaves:

  ```systemverilog
  for (int unsigned i = 0; i < DEPTH; i++)
    if (ent[i].valid && (ent[i].xid == sxrv_pkg::XID_W'(xid_ctr + 1'b1))) xid_collision = 1'b1;
  assign push_ready_o = (count < CNT_W'(DEPTH)) && !flush_i && !xid_collision;
  ```

  Sixteen 16-bit comparators on the accept path, and nothing at all in a cycle where no id collides,
  which is every cycle of every kernel measured below. It is not a livelock argument either: the entry
  holding the id is live, and a live entry either completes and retires, or is killed — and a kill
  clears the queue without consulting any id. The `xid_unique` assertion (240 comparisons, simulation
  only) states the same property about live entries, so a violation is reported rather than believed.

#### 15.47.2 The width, measured instead of argued

An operation's lifetime is a number, so it was measured rather than reasoned about. Under
`-DSXRV_VIQ_STATS` the queue reports the largest number of pushes it ever made while any entry was
live:

| run | id space | max pushes while an entry was live | max occupancy |
| --- | --- | --- | --- |
| `tb_sxrv_core`, 4 lanes | 65 536 | **6** | 6 |
| `tb_sxrv_core`, 8 lanes (`dut8`) | 65 536 | **4** | 4 |
| `make soc-sim` | 65 536 | **6** | 6 |
| `make soc-stream` | 65 536 | **5** | 5 |
| `make soc-dual` | 65 536 | **7** | 7 |

Seven pushes against an id space of 65 536 is a factor of nine thousand. The old four-bit tag gave 16,
which is a factor of 2.3 over the same measurement — and that is the honest explanation of why it
survived so long: on any *correct* run it never aliased. It aliased only in the run where an operation
lived fourteen hundred cycles because a unit was holding it, which is §15.47.4.

#### 15.47.3 The relaxation retried, and a correction to §15.46.3

§15.46.3 said the relaxation — *a store may be dispatched when no older live entry still owes the memory
unit a request* — "passes the six new T20 checks". **It does not.** It fails T20's first half, and
correctly so: that check issues a compute, then a store, and requires the store not to start while the
older entry is still in the queue; under the relaxation a compute is not a memory operation, so the
store starts at once. The sentence in §15.46.3 was wrong and is superseded by this paragraph.

§15.46.3 also said widening the tag was the prerequisite for early store dispatch. It was *necessary and
not sufficient*: with the sixteen-bit tag the relaxation still wedged T10 — 4 errors, two of them
`wait_idle` timeouts — and the wedge was not the tag. What the trace showed:

```
HBV 42125 push  slot=14 xid=0025
HBA 42213 acc   idx=14  xid=0025 st=1     <- accepted, and no dispatch was recorded
HBA 43653 finish idx=14 xid=0025 st=1
HBA 43655 acc   idx=14  xid=0025 st=1     <- accepted again, same entry
HBV 43657 retire slot=14 xid=0025
```

The store was accepted by the memory unit while the queue still had it marked as *not dispatched*. It
was therefore still eligible, and forty cycles later the same entry was offered again and accepted
again, replacing the unit's context underneath an operation nobody would ever complete. That is why the
queue then wedged with `count=4`, an eligible head, and both ports reporting "unit not ready" for two
thousand cycles: the unit was holding a store whose entry the *second* accept had already retired.

#### 15.47.4 The bug behind it: the backend gated the ready and not the valid

```systemverilog
assign unit_ready[FU_HBLSU] = hblsu_ready && !holsu_busy;   // what the queue is told
unit_valid[FU_HBLSU]        = present;                      // what the unit is offered
```

The two memory units share one bus, so at most one may be busy, and the exclusion was expressed in
`unit_ready` only. Whenever the HOLSU was busy and the HBLSU idle, the HBLSU saw a valid request and its
*own* ready, and accepted; the queue saw the port's ready low, and recorded nothing. The unit ran an
operation that the queue would offer again, and no assertion covered the gap, because the gap is between
two modules and each of them was internally consistent.

The fix is to gate what the unit is offered with the same term as the ready (`unit_gate[]`, one per
function unit), so that *a unit accepts exactly what the queue counted as dispatched*, and an assertion
in the backend that a unit's accept implies `unit_ready` — which is the property, stated where both
signals exist. This is a pre-existing defect: the strict store rule makes it rare, not impossible, and
any memory unit that ever gains a second context would hit it far more often than a dispatch rule would.

#### 15.47.5 The other bug: a flush in the accept cycle, for a store

§15.46.4 item 3 fixed the accept-with-flush case for operations the unit will never start. A *store*
accepted while `flush_i` was high was still armed and then never saw another flush: no commit can arrive
for an entry that no longer exists, and `st_drop` needs a flush that has already passed. The unit held it
for ever and answered every later request with "not ready" — a second way to build the state §15.46
describes. The accept branch now completes any operation at once when the flush is coincident, touching
neither memory nor the register file, and `tb_sxrv_hblsu` pins it with five new checks: one completion,
no AW, no W beat, memory untouched, unit idle.

#### 15.47.6 State, and what the store buffer is actually waiting for

`make check` is **676 checks, 0 errors** — sequencer 163, HBLSU 203 (five new: the accept-with-flush
case), and every other bench unchanged; `make lint` is clean and `make drivers` finds one owner per
signal. The SoC kernels are cycle-identical to §15.46 — 567 / 1 746 / 2 654 cycles, `dual=0` in all
three — which is what the backend fix should do: it removes accepts that should never have happened,
and none of them happened in a correct run.

The strict dispatch rule stays. The relaxation now *works* (T10 passes with it, 43 checks, 0 errors),
which changes the argument for keeping the rule but not the conclusion: it buys nothing yet, because
with one memory context a store cannot overlap anything anyway. `dual` is zero for the same reason
§15.46.1 found — the memory unit is busy — and that is the item: a second context in the unit, which is
the store buffer's prerequisite, and which the two fixes above have to precede rather than follow. The
dispatch rule can be reopened *with* the buffer, when the thing it protects has somewhere to be.

### 15.48 What the issue queue actually costs, and the boundary a check cannot see

#### 15.48.1 Why measure now

The ledger's `sxrv/viq_array` row has read 95 kGE since before the queue existed, labelled
`extrapolated`, and the last measurement of the block was 145.8 kGE in report 11 — taken before the
chaining frontier, the barrier-from-the-queue derivation, the fault replay and the transaction id.
Every one of those writes the queue. So the queue was re-synthesised on sky130A (docker, ABC 5 ns,
`sky130_fd_sc_hd`, typical corner), and so was the top that contains it.

Two failures came out first, and both are worth recording because they are failures of the *flow*:

* The sequencer's source list did not have `sxrv_vcsr.sv` in it, so the run died with
  `error: unknown module 'sxrv_vcsr'`. It died loudly, which is the right behaviour, but it means the
  sequencer number in the CSV (148.8) predates the CSR file and was stale by construction rather than
  wrong. The list is fixed; a block definition that drifts from the RTL is a flow defect even when it
  fails.
* The first attempt at an A/B on the transaction id was built against the *new* package with the *old*
  queue and failed to elaborate (`no member named 'gen' in 'disp_req_t'`). A rename is a
  package-and-RTL pair; the A/B has to move both.

#### 15.48.2 The queue, measured three ways

| variant | cells | flops | kGE |
| --- | --- | --- | --- |
| `fb7eaad^` — 4-bit incarnation tag, 64-bit vl comparison | 83 297 | 8 381 | **189.8** |
| `fb7eaad` — 12-bit transaction id, wrap guard | 88 378 | 8 585 | **198.5** |
| `fb7eaad` + saturated 12-bit vl key | 78 515 | 8 777 | **183.1** |

**Correction to the cell column.**  Every cell count in this report that came from
`ppa/flows/asic_ppa.py` was **twice the true instance count**: the flow's parser counted yosys's
"17653 1.11E+05 cells" summary row as if it were a cell type and added it to the sum of the
cell table, so every count it produced was the table plus the table.  The parser now skips that
row, the ledger has been re-halved, and the cell counts in this report have been halved with it.
The area, the flop counts, the kGE, the budget ratios and every percentage were read from other
fields of the same output and are unaffected.  The generic cell counts in §15.47 and §15.48
come from `ppa/flows/rename_group_generic.py`, which reads a different part of yosys's output and
was never affected.

The transaction id costs **+8.7 kGE** and 204 flops. Sixteen extra bits per entry is 192 flops, worth
about one kGE; the rest is the wrap guard's sixteen 16-bit comparators and the wider muxing of the
dispatch and completion packets. That is the price of §15.47, and it is small.

The second row is not the interesting one. The interesting one is the third, because it started as a
hypothesis and the hypothesis was *wrong in its size*: the chaining test compares the producer's and
consumer's `vl`, it runs for every pair in the queue, and `vl` is 64 bits wide — 256 pairs of 52-bit
comparators, which by arithmetic should have been most of the block. Substituting a saturated 12-bit
key (`sxrv_pkg::sxrv_vl_key`; 2048 is VLMAX at SEW 8, so anything above it clamps to the same register
and is the same length for the purpose) returns **15.4 kGE and 9 863 cells** — 7.8% of the block, not
the 30% the arithmetic suggested. The estimate was wrong because a synthesis tool does not build a
64-bit equality where the high bits are provably constant, and the entry's `vl` is bounded by the
configuration register it came from. Worth doing, worth measuring, and not the answer it looked like.

Net: the queue is **6.7 kGE smaller** than before this turn despite the wider tag.

#### 15.48.3 The number that matters is the instantiated one

| top | cells | flops | kGE |
| --- | --- | --- | --- |
| `sxrv_rat` | — | — | 20.5 |
| `sxrv_viq` standalone | 78 515 | 8 777 | 183.1 |
| `sxrv_sequencer` (rat + viq + dispatcher) | 81 248 | 9 167 | **184.1** |

The sequencer contains the register file and the queue, so it must cost at least their sum, and
20.5 + 183.1 is 203.6. It measures 184.1. The 19.5 kGE difference is not an error: `synth -flatten`
removes the wires that exist only to be a port and propagates the constants that a standalone block has
to treat as unknown inputs. **A block measured on its own is an upper bound.** Report 11 read the same
pair as agreement (148.8 measured against 145 predicted from the parts) and the reading was right for
the wrong reason — the parts sum *inside* a flattening parent; they do not sum against the parent's own
measurement.

So the queue plus its dispatcher, as they sit in the design, cost 184.1 − 20.5 = **163.6 kGE** against
the 123 the two rows guessed (95 + 28). The ledger now carries one measured row of 164 in place of the
two estimates, and the integration total moves from 511 to **552 kGE** against the 520 plan: six percent
over, inside the check's ±10% band, and with no slack left.

#### 15.48.4 What this changes

`rtl/area/area_budget.csv` carries the measured row and `make area` passes at 552. The report that owns
the table, 09, is corrected in place (§9), and report 11's `sxrv_viq` row of 145.8 is superseded by this
section rather than edited, because it was a true measurement of a smaller block.

Three items come out of it, in order:

1. **The queue is now the block to argue about**, not the TLB (3× under its row) or the DMA queue. Two
   reductions are plausible and both need measuring before they are believed: the 16 × 16 dependency
   matrix replaced by a per-register last-writer table (32 × 5 bits, one 16-way tag compare per
   consumer — `O(DEPTH)` instead of `O(DEPTH²)`), and pruning the pair terms to the entries that can
   matter. The `vl` key was the cheap one and it is in.
2. **Standalone block numbers are upper bounds.** Every remaining `extrapolated` row was written with
   the same arithmetic that missed by 7.8% on a block whose structure is fully known, so the rows are
   good to ±10% at best. The check's band is ±10% and that is now the honest resolution of the ledger.
3. **The execution blocks are still unmeasured** — the lane, the register file, both load/store units and
   the backend are not in this flow's scope, and the 1 188 kGE execution figure is a model. Nothing in
   this section changes that, and the frozen tag is not evidence about it.

### 15.49 The store buffer I was about to build is worth 0.2%, and the drain numbers were the testbench

#### 15.49.1 The measurement, before the design

§15.44 through §15.48 all end at the same next item: a second memory context, justified as the prerequisite
for the store buffer, whose acceptance criterion is `dual > 0`. Before designing it, the SoC bench now
counts what a store buffer would actually collect. Four counters, all of them taken from the unit's own
state every cycle, so none of them depends on a model of what the unit is doing:

| counter | meaning |
| --- | --- |
| `busy` | the memory unit is occupied at all |
| `load_occ` / `store_occ` | which datapath owns it |
| `store_hold` | a store is in the unit and has **not** been granted: the state a store buffer removes |
| `ready-load waits` | a load was presented and the unit would not take it, split by the occupant's class |

| kernel | cycles | busy | load_occ | store_occ | **store_hold** | ready-load waits |
| --- | --- | --- | --- | --- | --- | --- |
| smoke | 567 | 158 | 130 | 28 | **2** | 64 (behind a store 0) |
| stream | 1 746 | 992 | 496 | 496 | **4** | 244 (behind a store 0) |
| dual | 2 654 | 1 488 | 496 | 992 | **8** | 244 (behind a store 0) |

Two numbers, and both of them argue against the design I was about to write.

**A store spends four cycles in the unit unable to drain, not the hundred I assumed.** It enters the unit
only when it is already the head of the queue, and the head is exactly what the commit grant names, so the
grant arrives within a cycle or two of the accept. The cycle §15.46 describes is real but the rule that
breaks it also keeps the wait microscopic. A store buffer would collect **0.22% of the stream kernel** and
**0.30% of the dual kernel**. It is not worth building, and §15.45's "the store drain still costs 512 of the
dual kernel's cycles" was about *work in progress*, not about *waiting*.

**No load ever waits behind a store.** 244 of the stream kernel's cycles are a ready load waiting for the
unit, and all 244 of them are behind another *load*. So the mutual exclusion of the two memory units - the
thing §15.47.6 expected to matter - never binds in these kernels at all. The binding resource is the load
datapath's own throughput: 62 cycles per load, one load at a time.

#### 15.49.2 The drain number was partly the memory model

`store_occ` is 124 cycles per store in the stream kernel, for 2 KB against a 64 B/cycle channel: 32 beats'
worth of work in 124 cycles. Before calling that a defect, the slave has to be able to accept a beat every
cycle, and it could not: the model's write path was a single beat register, `w_ready = !w_have && !b_valid_q`,
cleared only when the shared array granted the write. That admits a beat **every other cycle at best**, so
every drain figure this project has reported was measured against a slave that could not go faster.

It is now a four-entry beat queue. The kernels:

| kernel | before | after | change |
| --- | --- | --- | --- |
| smoke | 567 | 567 | — |
| stream | 1 746 | **1 662** | −4.8% |
| dual | 2 654 | **2 486** | −6.3% |

and `store_occ` per store in the stream kernel falls from 124 cycles to 103. So roughly a sixth of the
"drain" was the bench, and the rest is real. §15.45's 512-cycle figure is superseded: at the time it was
partly a property of this model.

What remains is still **3.2 cycles per beat** where the bus allows one, and it is *not* diagnosed here. The
suspects, in order of plausibility, are the per-lane refill gate (`st_dr_en` needs `st_cnt[l] < ST_FIFO`,
with `ST_FIFO = BEATS = 4`) and the W-channel lane arbitration, which advances one lane at a time. Both need
a measurement against the model that can now sustain a beat per cycle, and this section deliberately stops
short of claiming which one it is.

#### 15.49.3 What this changes in the plan

The next item is no longer the store buffer. In order:

1. **The load datapath's own concurrency** — 496 cycles of occupancy plus 244 cycles of ready-load waiting is
   44% of the stream kernel, and both numbers are the load path against itself. Two loads in flight, or a
   fill that does not need the lane's whole burst to complete before the next operation is accepted, are the
   candidates; the second is cheaper and the measurement says the first load's remaining beats are what the
   next load waits for.
2. **The store drain at 3.2 cycles per beat**, with the two suspects above and a bench that can now tell the
   difference.
3. `dual` stays 0, and this section says why it will stay 0 until the kernel or the machine changes: with no
   store-versus-load contention and both streams identical in shape, there is nothing for a second port to
   pair with. That is a statement about the benchmark as much as about the RTL, and the honest fix is a
   kernel in which two independent chains are live at once - a third stream that does not read the loads.

### 15.50 Where a load's 62 cycles go: the memory port is a quarter of the bus

#### 15.50.1 The buckets, and why a cycle has to belong to exactly one

§15.49.3 left two items and both were statements about what a cycle is spent on: the load path's own
concurrency and the store drain. Neither had a number. `store_occ` says a *store* owns the unit for 103
cycles, and the two candidate causes §15.49.2 named - the per-lane refill gate and the write-channel lane
arbitration - predict the same total, so the total cannot choose between them.

The SoC bench now charges every cycle in which a load or a store owns the unit to exactly one bucket, in a
fixed priority order. The buckets partition the occupancy the previous section printed, and each one is read
from the unit's own state rather than from a model of it:

| load bucket | meaning |
| --- | --- |
| `head` | accepted, no address announced yet |
| `beat` | a read beat was accepted - the bus is moving |
| `fill` | the *transfer* wrote a word of the destination |
| `addr` | an address was accepted |
| `copy` | the completion engine moved a granule (fill, or the old-mapping read it needs first) |
| `denied` | the fill port had a word to write and the register file did not take it |
| `wait` | a run is open with beats to come, and none arrived |
| `quiet` | none of the above |

| store bucket | meaning |
| --- | --- |
| `aw` | an address was accepted |
| `beat` | a write beat was accepted |
| `drain` | the register file granted a word to the drain port |
| `bres` | a write response arrived |
| `starve` | the write channel was on the bus, had no beat to send, and the drain is why |
| `wstall` | a beat was offered and the bus refused it |
| `quiet` | none of the above |

`fill` and `copy` are counted apart because they are different faults with different fixes: a `fill` cycle is
the bus outrunning the port, a `copy` cycle is the tail that a *renamed* destination has to be made complete
with before it can retire - and the second is proportional to the register, not to `vl`.

#### 15.50.2 The full-register load: 32 cycles of bus and 28 of port

| kernel | loads | occupancy | per load | R beats | head | beat | fill | copy | denied | wait | quiet |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| smoke | 2 | 130 | 65.0 | 2 | 2 | 2 | 8 | **116** | 0 | 0 | 2 |
| stream | 8 | 496 | 62.0 | 256 | 8 | 256 | 224 | 0 | 0 | 0 | 8 |
| dual | 8 | 496 | 62.0 | 256 | 8 | 256 | 224 | 0 | 0 | 0 | 8 |

In the stream kernel the 32 cycles charged to `beat` are 32 beats of 64 bytes in 32 cycles: **64 B/cycle,
which is the bus at one beat per cycle**. The bus is not the problem. Two cycles are control - one to
announce the first address, one to notice the destination is complete - and the remaining **28 are the
register-file port**.

The arithmetic is a rate argument, not a capacity one. A lane's window is 8 beats (64 elements at the SoC's
four-lane geometry), a beat is 8 elements, and the fill port moves one 128-bit word per cycle, which is 2
elements. A lane therefore absorbs a beat **four times slower** than the bus delivers one. The arbiter gives
one lane the whole burst before the next lane gets a turn, so when the last lane's burst finishes that lane
still owes 32 words of port time; the earlier lanes' fills overlap the later lanes' bursts, which is why the
tail measures 28 rather than 32. A full-register load is 32 (bus, saturated) + 28 (port tail) + 2 (control).

#### 15.50.3 The clip I tried, and why the sum did not move

The obvious cheap fix is to cut each lane's burst short so the arbiter rotates the lanes: with four lanes
each getting a beat every four cycles, a port that takes four cycles per beat exactly keeps up. The scan was
clipped to two beats per run and measured:

| kernel | before | after | change |
| --- | --- | --- | --- |
| smoke | 567 | 567 | — |
| stream | 1 662 | 1 566 | −5.8% |
| dual | 2 486 | 2 390 | −3.9% |

and per load 62 → 56: the tail fell from 28 to 8, as predicted. It did not fall to zero, and the trace says
why. Addresses were accepted at cycles 329, 332, 335, 338 - one every *three* cycles for a two-beat burst,
because the slave holds one read transaction at a time and clears its busy flag only after the last beat is
taken. Sixteen bursts therefore cost sixteen idle beat cycles, and 16 + 8 ≈ 0 + 28: **cutting the burst
converts port tail into address-channel idle, and the sum is invariant.** The clip is reverted rather than
kept, because its value depends on a property of the slave - how many read transactions it will hold - and
not on a property of the machine. It is a parameter worth revisiting against a slave with four outstanding
reads, where it would be a pure win; the measurement is recorded here so that decision does not have to be
made again from scratch.

#### 15.50.4 The short vector, where the bus is irrelevant

The smoke kernel loads 8 elements at VLMAX 256: `head` 1 + `beat` 1 + transfer `fill` 4 + **`copy` 58**.
The transfer is over in six cycles and the other 58 are the completion engine.

That is not a defect in the engine, it is the price of renaming combined with a tail policy. A load's
destination is a *fresh* physical register, so the elements the operation does not write hold whatever was
there - and no policy allows that. Under `vta = 1` every one of them is written with all ones, one granule
per cycle per lane, in parallel across lanes: 64 granules per lane is 64 cycles for an 8-element load. The
cost is proportional to the register (256 elements) and not to `vl`, so a strip-mined loop at `vl` = 64 pays
it on every strip, and the 62-cycle full-register load pays nothing at all because it has no tail.

§15.45 named three ways to avoid writing a tail that is only agnostic and measured none of them. The
measurement now says the prize: at a strip length of 8, 89% of a load is the tail. Two of the three survive
as candidates - write the whole beat in one cycle (the same port change below), or do not write agnostic
granules at all and carry per-granule validity so a read of an undefined granule returns ones.

#### 15.50.5 The store, and the two suspects of §15.49.2

| kernel | stores | occupancy | per store | W beats | aw | beat | drain | bres | starve | wstall | quiet |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| smoke | 2 | 28 | 14.0 | 2 | 2 | 2 | 14 | 2 | 2 | 0 | 6 |
| stream | 4 | 412 | 103.0 | 128 | 16 | 128 | **224** | 16 | 4 | 0 | 24 |
| dual | 8 | 824 | 103.0 | 256 | 32 | 256 | **448** | 32 | 8 | 0 | 48 |

Per store: 4 `aw` + 32 `beat` + **56 `drain`** + 4 `bres` + 1 `starve` + 6 `quiet`. The bus never refused a
beat (`wstall` = 0) and the write channel was never short of data for a reason other than its own lane
(`starve` = 1). So neither the bus nor the model is the limit any more - the model fixed in §15.49.2 can now
sustain a beat per cycle, and this is what the store looks like against it.

The 56 is the same statement as the load's 28. A lane needs 32 words of drain for its 8 beats, one word per
cycle, so 32 is the floor; the other 24 are serialisation. `ST_FIFO` lets a lane queue four beats - sixteen
words - ahead of the write channel, and the write channel carries one lane's burst at a time, so while lane 0
is on the wire the other three lanes can each prefetch sixteen words and then have to wait. Of §15.49.2's two
suspects, **the refill gate is the binding one and the lane arbitration is what it serialises behind**: the
gate is why a lane cannot run further ahead, the arbitration is why it would matter if it could.

#### 15.50.6 What this makes the next change

All three numbers - the load's 28, the short load's 58, the store's 56 - are the same quantity: **the
register file's memory port moves 2 elements per cycle per lane while the bus delivers 8.** The port, not the
bus, not the arbiter, not the model. So the next change is to make the memory port a beat wide: 8 granules =
512 bits per lane per cycle on the fill side, and the same on the drain side.

What that is expected to buy, from the same arithmetic: the load's tail 28 → 8 (the last lane's 8 beats, one
per cycle), the short load's copy 58 → 8, the store's drain 56 → 32 if the gate stays at four beats and → 8
if it grows with the burst. The stream kernel would go from 1 662 cycles to roughly 1 150.

What it costs, and why it is not a second write per bank: the bank hash is `bank = (reg + word) mod 8`, so a
beat's four words land in four *consecutive* banks. The array stays 1R1W per bank; what grows is the write
data muxing into each bank and the decoder fan-out, plus the same again on the read side for the drain port.

The alternative - two memory operations in flight - is not additive with this, and the numbers say why: in
the stream kernel the aggregate port time is 256 cycles and the aggregate bus time is 256, so overlapping one
load's tail with the next load's bus time recovers the same ~230 cycles the wider port does, but it
multiplies the per-lane beat buffers by the number of contexts (2 KB per lane each) and it does nothing for
the short vector, whose 58 cycles are the tail copy and would still be there.

### 15.51 The memory port is a beat wide, and the load is 38 cycles

#### 15.51.1 The change

§15.50.6 named the next change and this is it: the register file's fill port went from one 128-bit
word - two granules - to one bus beat, **eight granules, 512 bits, with a byte strobe per byte of the
window**. It is one statement in three places:

* `sxrv_vrf`: write port 1 takes `FILL_GRANS` granules from a window-aligned base. The four words of
  a window land in four consecutive banks under the hash `bank = (reg + word) mod BANKS`, so the
  array stays one write per bank per cycle; what grew is the input muxing into each bank, the write
  decoder fan-out, and the collision test against the datapath's own write port, which is now a
  four-way comparison rather than a one.
* `sxrv_groupscore`: the readiness frontier is advanced once per granule of the window instead of
  twice, from one valid bit per granule taken from the byte strobes. A windowful of calls to the same
  rule, in order, is what keeps a partially written window from advancing the frontier past a hole.
* `sxrv_hblsu`: a granted fill retires a whole beat, so the sub-word walk (`ld_sub`, `ld_sub_end`,
  and the two-granule payload) is gone. The granules the operation does not own inside its last beat
  are strobed off rather than skipped, which is the same rule as before one level up.

The gather unit and the completion engine still present one granule per cycle; the backend places it
at its own offset inside the window and rounds the address down to the window base, so the port's
contract is one width for everybody.

#### 15.51.2 What it measures

| kernel | cycles before | after | change |
| --- | --- | --- | --- |
| smoke | 567 | 567 | — |
| stream | 1 662 | **1 564** | −5.9% |
| dual | 2 486 | **2 388** | −3.9% |

and the load itself:

| per load | before | after |
| --- | --- | --- |
| occupancy | 62.0 | **38.0** |
| head / beat / fill / quiet | 1 / 32 / 28 / 1 | 1 / 32 / **4** / 1 |

The tail fell from 28 cycles to 4, which is what the arithmetic said it should: the last lane's
eight beats now drain in the eight cycles they arrive in, and four cycles are the last beat's own
port time plus the two control cycles the load has always had. The bus is unchanged at one beat per
cycle - it was already saturated - so **the load is now 34 cycles of the 38 doing work**.

#### 15.51.3 The prediction that was wrong

§15.50.6 predicted the short load's tail copy would fall from 58 to 8 with the same change. It did
not: `copy` is 61 cycles per load, *one more* than before, and the smoke kernel is cycle-identical at
567.

The reason is that widening the port did not widen the *engine*. The completion engine still walks
one granule per cycle and presents it in a window whose other seven granules are strobed off, so a
tail of 64 granules costs 64 grants no matter how wide the port is. §15.50.6 read the measurement
"one cycle per granule per lane" and assumed the granule was the port's unit; it is the engine's.

So the short-vector case needs a different change - find a whole windowful of missing granules per
cycle, which is legal for an all-agnostic tail because every granule of it is written with ones, and
needs a per-granule decision where the old mapping has to be copied - and that is now an item of its
own rather than a consequence of this one.

#### 15.51.4 What is left, in order

| item | measured now | what it would take |
| --- | --- | --- |
| the store drain | **56 cycles per store** of 103, the largest single bucket in the kernel | the same widening on the read side, plus a `ST_FIFO` that scales with the burst |
| the short-vector tail copy | **61 cycles per load** at `vl` = 8 | a windowful walk in the completion engine |
| the load's own concurrency | 38 cycles per load, 34 of them useful | two operations in flight; worth ~4 cycles per load now, not 28 |

The store is now the largest object in the kernel: 412 of the stream kernel's 1 564 cycles are
store occupancy at 103 cycles each, and 56 of those 103 are the drain port. That is where the next
change goes, and it is the same change as this one on the other side of the register file.

### 15.52 The drain is a beat wide too, and the store falls from 103 cycles to 47

#### 15.52.1 The change, and the port it did not need

§15.51.4 put the store drain first, and it is the same statement as §15.51 on the other side of the
register file: a store drained one granule per cycle while its bus sent one beat per cycle, so a
four-lane store needed 64 cycles of port time against 32 of bus time.

The drain port now answers a **window**: the address is the first granule of a beat and all
`FILL_GRANS` of them arrive the cycle after it is addressed. It costs no new port. The register file
answers four read ports per cycle and consecutive words are consecutive banks under the existing
hash, so the four words of a beat are four grants in one cycle and the array stays one read per bank
per cycle. The lane drives all four ports for a window read and assembles them; while it does, the
datapath's ports are not asked for, which is the trade the narrow drain already made explicit - the
drain cannot retry, so it wins - now paid in one burst instead of one granule at a time.

Three consumers share that port and each takes what it needs out of the window: the store takes all
eight granules, the mask fetch takes eight packed words at a time instead of one (the whole mask of a
16384-bit register is now a single request), and the tail copy takes the one granule it asked for.

#### 15.52.2 What it measures

| kernel | before | after | change |
| --- | --- | --- | --- |
| smoke | 567 | 567 | — |
| stream | 1 564 | **1 340** | −14.3% |
| dual | 2 388 | **1 940** | −18.8% |

| per store | before | after |
| --- | --- | --- |
| occupancy | 103.0 | **47.0** |
| aw / beat / drain / bres / quiet | 4 / 32 / **56** / 4 / 6 | 4 / 32 / **1** / 4 / 6 |

The drain is not merely smaller, it is *gone*: one cycle of it, because the beat's window is read in
the same cycle the previous beat's W is on the wire. What is left of a store is 32 cycles of bus, the
four address handshakes, and six cycles of nothing in particular. The stream kernel now runs
1 024 elements in 1 340 cycles - **0.76 elements per cycle** - and the dual kernel 2 048 in 1 940,
**1.06**, the first time this machine has been above one element per cycle end to end.

`dual` is still 0, and that is unchanged and still expected: the two kernels have the same shape and
nothing contends.

#### 15.52.3 Three defects the widening found, and how they were caught

The wide drain was written three times before it was right, and each failure was a real one that the
regression caught rather than a model detail:

1. **A collector took the store's granule for its own operand.** A window read comes back on all four
   ports, and the datapath latches whatever `rd_valid` names; with the drain using ports 0-3, a
   compute sharing the lane latched the drain's word as its vs1. The SEW-32 five-element case showed
   it as a one-granule shift in the stored data. The datapath now sees `rd_valid` qualified by the
   registered drain request, so a port a compute did not ask for cannot feed it.
2. **The mask counter wrapped.** It advanced by a window and was as wide as the word count, so
   against the address-channel bench's small geometry (`ELEMS` = 32, two packed words at SEW 64) one
   window stepped past the count and wrapped to zero, and the mask phase never ended. The counter now
   stops *at* the count.
3. **Readiness meant two different things.** The store needs the whole window present; the tail copy
   and the mask fetch need only the granule they asked for. Querying the window for everybody refused
   a tail copy the frontier allowed, and the copy then advanced its phase without data. There are now
   two queries on the drain port - the granule and the window - and each consumer uses the one it
   means.

All three were found by tests that already existed: an SEW-32 store check in the core bench, the
masked-load sweep in the address-channel bench, and the SEW-32 case again. None of them needed a new
test to be caught, which is the argument for having kept the small geometries.

#### 15.52.4 What is left

| item | measured now | note |
| --- | --- | --- |
| the short-vector tail copy | **61 cycles per load** at `vl` = 8, unchanged | the copy engine still walks one granule per cycle; the port is wide, the engine is not |
| the load's own concurrency | 38 cycles per load, 34 useful | worth ~4 cycles per load |
| a store's four address handshakes and six idle cycles | 10 of 47 | the store is now mostly bus |

The stream kernel is 304 cycles of load, 188 of store and about 850 of everything else. The memory
path is no longer the largest object in it, which is the first time that has been true since the SoC
bench existed.

### 15.53 The completion engine writes a window at a time: a short load is 11 cycles, not 65

#### 15.53.1 The prediction §15.51 got wrong, and what it actually needed

§15.51.3 recorded a prediction that failed: widening the fill port did not widen the *engine*, so the
tail copy of a short vector stayed at 61 cycles a load. The engine walked one granule per cycle and
presented it in a window whose other seven granules were strobed off - a wide port doing one
granule's work, 64 times.

The fix is not a wider port; it is to let the encoder answer a whole window. The priority encoder
still finds the *lowest* missing granule, and from it the window that granule lives in; then, for each
of the eight granules of that window, the same two policy questions are asked as before - is this half
inside the operation (so `vma` owns it) or past it (so `vta` does), and does the undisturbed choice
mean the old mapping or ones - and the whole window is written in one cycle with per-granule,
per-half strobes. A granule the transfer already wrote gets no strobe; a granule that needs the old
mapping gets one read window, and the write follows it a cycle later.

What this buys is exactly the ratio between the two granularities: a 32-granule tail is four windows,
so four writes instead of 32, and a copied tail is four reads on top instead of 32.

#### 15.53.2 What it measures

| per load | §15.51 | now |
| --- | --- | --- |
| occupancy at `vl` = 8 | 65.0 | **11.0** |
| head / beat / fill / copy / quiet | 1 / 1 / 2 / **61** / 1 | 1 / 1 / 2 / **7** / 1 |

and the bench's own cost check, which asserts the relation rather than the number:

```
  tail completion: vta=0 26 cycles, vta=1 23 cycles, delta 3
```

The delta between an undisturbed and an agnostic tail was 24-32 cycles when the copy walked granules;
it is 3 now, and the check that measures it was rewritten to bound it from *above* (a per-granule
engine would exceed the bound) instead of asserting a minimum. That is a stronger test than the one
it replaced, and the reason is in the commit message and here: the contract did not weaken, its unit
changed.

#### 15.53.3 The smoke kernel did not move, and that is the finding

The short load is now 11 cycles and the smoke kernel is **still 567 cycles**. Its load occupancy is
22 cycles and its store occupancy 14; the other 530 are the scalar core and the CV-X-IF handshake.

That is not a defect in the memory path - it is the machine's *scalar supply* being the limit on a
19-element program, which is the quantity this project set out to measure in the first place
(report 01's $\rho$ and the 3% scalar-share target in report 15's milestone P3). A strip-mined loop
at a short `vl` will pay it per strip, and the two levers are the ones the design notes already name:
a longer strip, or a cheaper dispatch path. Neither is a memory change, so neither is in this
section; what is in it is that the number is now measurable without the memory path standing on it.

### 15.54 The scalar share, measured: 0.4% inside the loop, 31% at the door

#### 15.54.1 What the number has to mean before it can be quoted

Milestone P3's exit criterion is that the scalar side is at most 3% of a kernel. The project has been
unable to measure it for as long as the memory path was the limit: with a load at 38 cycles and a store
at 47, that is over, and the criterion can be answered. Answering it needs a definition, because there
are two ways to compute a "scalar share" and only one of them is a measurement.

The wrong way is a ratio of counts: scalar instructions retired against vector instructions retired.
It is wrong because the two sides' instructions are not comparable - a vector instruction occupies its
unit for tens of cycles - so the ratio says nothing about time.

What is counted here is time: the cycles in which the vector side had no work at all, divided by the
cycles of the program. The sequencer already exports the statement - `empty_o` - and it means what it
is taken to mean here, which is worth checking rather than assuming: an entry occupies the issue queue
from *accept* to *completion* (`retire_valid_o` requires `completed[head]`), so "empty" is "nothing
accepted and unfinished", not "nothing waiting to be dispatched". The testbench keeps a second,
independent statement of the same thing - dispatches minus completions - and the two agreed on every
cycle of all three kernels. A disagreement between them would have been the bug; the agreement is what
lets the number be quoted.

The window is the program: reset to the trap loop, and closed on the trap rather than on `$finish`,
because the last stores drain *after* the program stops and those cycles belong to neither side. Two
closing rules were tried and both are reported. The first closes on the first repeated program counter,
which is the trap loop's second iteration. The second is the testbench's own notion of "done": fifty
consecutive retires of one PC. They differ by the trap-and-drain tail only, and the tail is not idle -
stores from the loop are still completing during it - so both give an identical numerator (329 cycles
on the stream kernel) and denominators of 1 060 and 1 160, i.e. 31.0% and 28.4%. Neither is kinder than
the other to the conclusion.

#### 15.54.2 The measurement, split where the two questions are

| kernel | window | prologue (idle) | body (idle) | body share |
| --- | --- | --- | --- | --- |
| `smoke` | 465 | 368 / 365 | 97 / 40 | 41.2% |
| `stream` | 1 060 | 329 / 326 | 731 / **3** | **0.41%** |
| `dual` | 1 435 | 338 / 335 | 1 097 / **3** | **0.27%** |

The prologue is everything before the first vector operation reaches a unit, and it is almost entirely
idle: 326 of 329 cycles on `stream`, 335 of 338 on `dual`. It is also nearly independent of the kernel
- three programs of different lengths land within 40 cycles of each other - which is what a fixed
fetch chain looks like: the program is 30 words in a memory the instruction cache has never seen, the
model's AXI latency is 28 cycles, and there is no prefetch. 240 bytes at two words a fetch is fifteen
transactions, and fifteen times twenty-something is the prologue.

The body is the part a sustained-throughput claim is about. At four lanes, with 256-element strips,
`stream`'s body has **three idle cycles in 731** and `dual`'s **three in 1 097**. Both are inside P3's
3% ceiling with a factor of seven to spare, and the criterion is met not because the scalar core is
fast but because there is so little for it to do: the loops retire 9 to 19 instructions per completed
store, and on `stream` consecutive store completions are 197 to 259 cycles apart.

#### 15.54.3 Correcting §15.53, by name

§15.53 ended: "the other 530 are the scalar core and the CV-X-IF handshake". That reading is wrong, and
this section's instrument is what shows it. 368 of the smoke kernel's 530 non-memory cycles are the
prologue's cold instruction fetch; most of the remainder is the six vector operations' own occupancy
(36 cycles of load, 14 of store, 33 of compute) and the trap. The CV-X-IF handshake does not appear as
a measurable gap anywhere: in the two loop kernels the body has three idle cycles in total, and a
handshake that cost cycles per instruction would put hundreds there.

What survives from §15.53 is its concluding sentence - the share is measurable now. What does not
survive is the explanation it offered for a number it had no instrument behind. The smoke kernel is not
bounded by scalar supply; it is bounded by the fetch of a program the cache has never seen, which is a
property of this testbench and this memory model, not of the design.

The related finding is that the scalar side runs *ahead*. On `stream` the program reaches its trap loop
at cycle 1 059 while stores it issued are still completing at 1 235 and 1 340; the program is done
between 176 and 281 cycles before the vector side is. So `stream`'s 197 to 259 cycles per strip are
not the scalar core at all. They are the serialized chain the strip expresses: load A (38), load B (38,
and 148 cycles of the two loads' waits are behind each other), compute (133), store (47). Only 133 of
the 197 are computation, and the pointer updates and the branch fit in the gaps. That is the next factor of two,
and it is why `dual` exists - two independent chains that a second dispatch port could overlap - and
why `dual` still counting zero paired dispatches is the defect to attack next, not the scalar core.

#### 15.54.4 What the instrument does not say

- Four lanes, one queue, one vector unit, one strip length. Nothing here is a statement about P3's
  16-32 lane build or about a real workload; it is a statement about a microkernel on this machine.
- Idle is a *subset* of scalar-limited: a cycle in which the queue holds work that is not yet ready is
  not charged to the scalar side, so 0.4% is a lower bound and 3% a ceiling it clears.
- The prologue is a property of the testbench and the memory model - cold I-cache, 28-cycle AXI, no
  prefetch - and not of CVA6. It is reported because a kernel's end-to-end share includes it and the
  two have to be separated to mean anything: `stream` looks 75 times worse than its own body.
- The 41% body share on `smoke` is not a counterexample to any of this. A nineteen-element program has
  no steady state; its "body" is six operations and a trap.

The invariant is unchanged: `make check` 680 checks, 0 errors, and the three kernels at 567 / 1 340 /
1 940 cycles. The instrument is testbench-only, and it costs the design nothing.

Reproduce with `make soc-sim`, `make soc-stream` and `make soc-dual`; each prints the window, the
prologue and the body on three lines after the memory unit's counters, and per-store intervals under
them. `make soc-stale-check` refuses a run against a binary older than the sources, which is the reason
this section's numbers can be trusted to come from the RTL it describes.

### 15.55 A pipelined kernel: 128 cycles a strip, and why the second port still does not fire

#### 15.55.1 The schedule, and what it is worth

§15.54 left two numbers on the table: a strip of `soc_stream.S` costs 197 to 259 cycles of which
133 are computation, and `dual` counts zero paired dispatches. Both are statements about the *order*
the loop issues its operations in, so both are reachable from software, and `soc_pipe.S` is that
software:

```
strip n:   C[n] = A[n] + B[n]          the computation
           load A[n+1], load B[n+1]    younger than the computation, older than its store
           store C[n]                  older than the next strip's loads
```

Same arithmetic, same four 256-element strips, same arrays, same checks - so the comparison is a
comparison of schedules and nothing else.

| kernel | cycles | elements / cycle | a strip | compute latency | body idle (§15.54) |
| --- | --- | --- | --- | --- | --- |
| `stream` | 1 340 | 0.76 | 197-259 | 133.0 | 3 of 731 |
| `pipe` | **1 046** | **0.98** | **128 / 128 / 71** | **101.8** | 0 of 103 |

That is 22% off the kernel and a strip that is 35% shorter, and the reason is not a faster unit: the
loads are 38 cycles and the store 47 in both kernels, unchanged. What changed is that the loads of
strip *n*+1 now run during the computation of strip *n* instead of after it, so the memory unit and
the lanes work at the same time instead of taking turns.

The computation's own latency also falls, from 133 to 101.8 for the same 256 elements, and this
section does not fully separate the two candidates for that. One is chaining: in `stream` the
computation is dispatched one cycle after its own second load and spends part of its life waiting for
element groups of the registers it is reading to be filled, while in `pipe` it reads registers filled
a strip earlier and never chases a fill. The other is port contention on the register file, where the
fill of the *next* strip's registers in `pipe` targets registers the computation is not reading. What
the counters do say is that neither is the unit being busy: the computation's own `blocked` count is
0 in `stream` and 27 in `pipe`, so in both kernels the ALU was free when the operation was eligible -
27 cycles of `pipe` is the ALU finishing the previous strip's computation, not the pattern §15.55.2
is about. Separating the two would take per-lane stall counters, which this machine does not have
yet, and the number is not quoted anywhere else.

The steady-state period is 128 cycles per 256-element strip, i.e. **two elements per cycle** on four
lanes, and the end-to-end 0.98 is that period diluted by the same 409-cycle cold prologue §15.54
measured (512 cycles of window for a program that finishes issuing at ~455 and drains to 1 046).

So the machine's remaining serialization was worth 22% and the report should not have needed a
correctness review to find it: a strip is a schedule, and the compiler owns the schedule.

#### 15.55.2 The second dispatch port still does not fire, and now we know why

`pipe` was also written to make the pairing happen: when the store of strip *n* finally becomes the
oldest entry and dispatches, the computation of strip *n*+1 is already eligible and sits on the other
unit. The count is **zero**. A `+disptrace` option was added to the SoC testbench to say why, printing
one line per dispatch, per refusal and per candidate the port filter removed, and the answer is a
skew of one or two cycles:

```
[448] disp p0 idx=3 op=1 fu=0        the computation dispatches, ALU free
[448] disp p1 idx=4 refused: unit busy    a load was *selected* for port 1 and its unit was not free
[449] disp p0 idx=4 refused: unit busy    the load is now port 0's pick, still refused
[449] disp p1 idx=6 refused: unit busy    and the next computation is port 1's pick, refused too
```

Read at 448: the second port made a legal selection - a different unit, a different operation, no
register conflict - and the memory unit was still absorbing the load dispatched one cycle earlier. Read
at 449: the two refusals swap, the ALU is now busy and the memory unit still is. The two units' busy
windows tile the timeline end to end, so an operation for one of them comes ready exactly when the
other is occupied. `dual` shows the same shape with twice the work between the boundaries - load,
load, compute, compute, store, store, one dispatch per unit per turn - which is what
"one memory context and one vector ALU, both continuously fed" looks like from the queue.

The statements that follow are the useful ones:

- The second port pays only when a unit is *idle* while an operation for it is *ready*. These kernels
  never produce that, because each unit is fed continuously and the operations are not
  interchangeable: a load cannot use the ALU, a computation cannot use the memory unit.
- The configurations that would change it are the ones the roadmap already names: a second memory
  context (store buffer, or the two LSUs no longer mutually excluded), or a vector unit split into
  independently schedulable ALU, FMA, permute and reduction units. Either turns "one unit per
  operation class" into "more units than classes", which is the only way two ready operations can
  find two free units in the same cycle.
- Until then, `dual = 0` is not a defect: it is a measurement of how narrow this machine's unit set
  is. §15.44.3 said more than that - "the second dispatch port therefore cannot fire in a loop of this
  shape, and no amount of kernel rearrangement will change that: the pairing it needs is forbidden by
  the ordering, not by the scheduling". The first half is right for `soc_stream.S` and the second half
  is wrong: `soc_pipe.S` is exactly such a rearrangement, and at cycle 448 the queue offered a load
  and a computation on the two ports in the same cycle - the ordering did not forbid it, and the
  selection was legal. What stopped it was the memory unit still absorbing the load dispatched one
  cycle earlier. §15.46 had already measured the count staying at zero when the memory rule was
  removed; this is the mechanism that number was missing.

The testbench therefore prints the count and asserts nothing about it. A check that requires pairing
would have to be deleted the day the store buffer lands, which is the day the count should become
non-zero; what is worth guarding is the *data*, and the four arrays are checked element by element.

#### 15.55.3 What is measured and what is not

- Four kernels, one binary: `make soc-sim` 21 checks, `make soc-stream` 7, `make soc-dual` 8,
  `make soc-pipe` 7, all green; `pipe` runs 1 046 cycles against `stream`'s 1 340 for byte-identical
  output.
- The pipelined kernel is *not* a new benchmark of the architecture: it is the same four-strip
  microkernel twice, and the prologue is most of its total. What it establishes is the size of the
  schedule's contribution and the shape of the limit that remains - the memory unit at 38 + 38 + 47 =
  123 cycles and the ALU at 101.8 per strip, against a period of 128.
- The 22% is a property of this kernel shape, not a general claim. A kernel with no cross-strip
  independence (a reduction, a recurrence) cannot be scheduled this way at all, and the SX extensions
  in the milestone list are exactly those.

Reproduce with `make soc-pipe`; add `+disptrace` for the interleaving, and `+ldtrace` for the memory
unit's own cycle buckets. `make check` 680 checks, 0 errors.

### 15.56 The element-readiness frontier costs as much as the lane datapath it is budgeted inside

#### 15.56.1 Why this number did not exist

The execution ledger - 1 188 kGE for lanes, register files, both memory units and the router - has
been a *model* from the day it was written, and this report has said so each time it quoted it
(§15.28, §15.45). The PPA flow could synthesise the integration blocks (rename, queue, sequencer, L2
TLB) because each of them is one file of plain logic; the execution blocks are not, and the reason is
different in each case:

| block | why it had never been measured |
| --- | --- |
| `sxrv_lane`, `sxrv_vfu` | they instantiate `sxrv_fp_macro`, the *behavioural* FP model, which is written on `real`. slang refuses it for synthesis, and the real FP datapath (cvfpu) is a submodule this flow does not read |
| `sxrv_vrf` | it elaborates and ABC does not finish: one lane's 8 KiB of registers plus its read muxes is past what two cores will map in a sitting |
| `sxrv_hblsu` | its ANSI port list refers to localparams declared below it (`EPB`, `MASK_BITS`), which Verilator accepts and slang does not |
| `sxrv_groupscore` | nothing. It was simply never added to the flow |

The last row is the one this section fixes, and it is the one worth fixing first.

#### 15.56.2 The measurement

`python3 ppa/flows/asic_ppa.py --block sxrv_groupscore --pdk sky130 --toolchain host`:

```
sky130: NAND2 = 3.7536 um2, ABC target 5000 ps
  sxrv_groupscore: 26818 cells, 448 FF, 169709.0 um2 = 45212 GE = 45.2 kGE
```

Sky130, 130 nm, a 200 MHz ABC target, one lane's frontier without the register file it gates, and
**448 flip-flops** - which is the point of the number. The element-readiness scoreboard is
`NQ` queries over `ELEMS_PER_LANE` granules at up to `ELEMS_PER_LANE` outstanding steps, and its cost
is 26 818 mapped cells for those 448 bits of state: 60 cells per bit of state. It is almost all
comparison and priority logic.

Against the ledger:

| block | measured (sky130) | budget row | ratio |
| --- | --- | --- | --- |
| `sxrv_groupscore` | **45.2 kGE** | `sxrv/lane_datapath_per_lane` = 46 kGE | **0.98** |

The frontier is *one part* of a lane - the ALU, the shift/permute path, the FP interface, the write
port arbitration and the drain window logic are all outside it - and it consumes 98% of the row that
is supposed to pay for the whole datapath. The execution ledger's 1 188 kGE is therefore not merely
unmeasured, it is too small by roughly one lane-datapath row per lane: 4 × 46 = 184 kGE of the
1 188 should be at least twice that, and the second half is the frontier.

That is also the most interesting sentence in this section for the research programme, because it is
the first *measured* evidence for the claim report 01 makes about renaming and readiness: the cost of
long-vector element tracking is not in the registers, it is in the comparisons. A design that wanted
to cheapen it would reduce the number of queries or the granularity of the frontier - which is exactly
the parameter sweep §15.48 proposed for the queue, applied one level down.

#### 15.56.3 What is still not measured, and the cost of each

- **The register file.** ABC did not finish one lane's 8 KiB in ten minutes on two cores; the run was
  killed rather than reported. That is the argument for the macro in the budget row, made by
  experiment rather than by assertion, and the flow now says so where someone would look for the
  block.
- **The lane and the vector unit.** They cannot be synthesised at all while the behavioural FP model
  is what they instantiate. Measuring them needs the flow to read cvfpu, or a `SYNTHESIS` guard that
  swaps the macro for a black box - and a black-boxed FPU answers the wrong question, because the FP
  datapath is a large part of what is being measured.
- **The memory unit.** `sxrv_hblsu` needs its port-list parameters moved above the ports. That is
  mechanical, it is the same class of defect as the two the lane had, and it is the next thing this
  flow should be able to do: the `hblsu` row is 47 kGE against a unit with two AXI masters' worth of
  state, and it is the row most likely to be wrong in the optimistic direction.

Two of those are now written into the flow as comments where the block would be listed, so the
absence is a statement with a reason instead of a gap. `make ppa-check` passes with 23 result rows and
0 failures; the frontier's row is the only measured execution line in the ledger.

#### 15.56.4 The RTL that had to change, and the one thing it did not

`slang` also rejected `sxrv_lane.sv` and `sxrv_fp_macro.sv` for using three and two identifiers before
declaring them. SystemVerilog does not permit that; Verilator does. The declarations moved above their
first use, which is a pure reordering - no behaviour change, no signal renamed - and it is the kind of
defect that stays invisible until a second tool reads the file, which is what happened here.

The registers in the frontier were not touched. A number that disagrees with a budget is not a reason
to change the design in the same commit that first measures it.

### 15.57 The memory unit is 184 kGE, four times its row, and it is 71% flip-flops

#### 15.57.1 What it took to measure it

§15.56.3 listed `sxrv_hblsu` as unmeasurable because its ANSI port list referred to localparams
declared below it. That is now fixed, and the fix is worth describing because it is the shape of every
other tool-readiness defect in this RTL:

- the geometry block (bus bytes, elements per beat, beats per lane, the strobe masks, the mask words,
  the write FIFO depth) moved from a `localparam` block below the ports into the parameter list, where
  a port can see it. Inside a parameter list the separators are commas, not semicolons, which is why
  the first attempt produced a syntax error at the last one.
- `sxrv_mask_unit` had the same defect with `MASK_BITS`, and its `MASK_WORDS` now rounds up instead of
  truncating (`(bits + 63) / 64`), which is what its own comment always said it did.
- fifteen more identifiers in the memory unit are declared next to the logic that owns them, and moving
  those is a layout rewrite, not a lint fix. The flow now passes `--allow-use-before-declare` to slang
  and says so where it passes it. It is the only relaxation the flow uses; the two files where the fix
  was cheap (the lane and the FP macro, §15.56.4) were fixed rather than excused.

#### 15.57.2 The measurement

```
sxrv_hblsu, sky130, 130 nm, 200 MHz ABC target
43 269 cells, 17 255 FF, 690 105.6 um2 = 183 852 GE = 183.9 kGE
```

| block | measured (sky130) | budget row | ratio |
| --- | --- | --- | --- |
| `sxrv_groupscore` | 45.2 kGE | `sxrv/lane_datapath_per_lane` = 46 | 0.98 |
| `sxrv_hblsu` | **183.9 kGE** | `sxrv/hblsu` = 47 | **3.91** |
| both | **229.1 kGE** | **93 kGE** | **2.46** |

The two measured execution blocks cost two and a half times what the ledger pays them, and that is
before the register file, the lane datapath, the FP path, the HOLSU, the DMA queue and the router -
the other 1 095 kGE of the 1 188 - have been measured at all.

#### 15.57.3 It is not logic, it is state

The cell breakdown says where the 184 kGE goes, and it is not where a memory unit's budget usually
assumes it goes:

| cell | count | area (µm²) | share |
| --- | --- | --- | --- |
| `sky130_fd_sc_hd__edfxtp_1` (DFF, enable) | 16 412 | 493 000 | **71%** |
| `sky130_fd_sc_hd__dfrtp_1` (DFF, async reset) | 841 | 21 000 | 3% |
| logic (the rest) | ~69 000 | 176 000 | 26% |

Seventeen thousand flops in a unit-stride loader/storer is not a rounding error, it is the design as
built: per lane, the operation's element and beat counters, the issue and accepted-beat arrays, the
address latch, the AR lock, and a write-side beat buffer `ST_FIFO = BEATS` deep - 32 beats per lane at
the default geometry. Four lanes of that is 128 beats of write buffering, and it is what §15.52's
window drain and §15.53's window completion were built on: the unit is fast because it keeps a lot of
state, and the ledger's 47 kGE row was written for a unit that keeps much less.

That is the honest statement, and it is also the design question this measurement opens: the beat
buffer is a candidate for a shared SRAM (one buffer for the whole unit instead of four deep ones), and
the counters are a candidate for narrowing now that a beat is the unit of transfer. Neither is done
here - a number that disagrees with a budget is not a licence to redesign in the same commit - but
both are now stated with the price attached, which they were not before.

#### 15.57.4 What the ledger should say now

The area check still passes, because it compares the ledger against itself and the ledger is still a
model. That is no longer a comfortable position for a report that has spent three sections correcting
numbers, so here is the arithmetic the ledger would carry if the two measured rows replaced their
budget rows and nothing else changed:

| | model | with the two measurements |
| --- | --- | --- |
| `sxrv/lane_datapath_per_lane` (4 lanes) | 184 | 184 - 4x46 + 4x45.212 = 180.8 |
| `sxrv/hblsu` | 47 | 183.9 |
| execution total | 1 188 | **1 321.7** |
| P3's execution ceiling | 1 200 | **1 321.7, over by 121.7** |

`make area` now prints that second total beside the ledger's ("`measured rows 1321.7 (hblsu 47->183.9,
lane_datapath_per_lane 46->45.2)`") without checking it, which is the distinction this section wants:
the ledger is a budget, the measurement is evidence, and a gate that swapped one for the other would
either move the ceiling silently or hide a regression silently.

So the ceiling that milestone P3 names is met by the model and missed by the measurement, with three
of the nine execution rows - the register file, the lane datapath's own logic, and both remaining
memory units - still modelled. That is the finding, and it is stated rather than applied: the ledger
in `rtl/area/area_budget.csv` is unchanged in this commit, because changing it also changes the
`552 + 1 188 = 1 740 kGE` total README quotes and the CVA6-side headroom arithmetic, and a budget is
a decision that deserves its own section rather than an edit inside the one that measured it.

What that section has to decide is already visible from these two numbers: 45 kGE of tracking logic
per lane and 184 kGE of memory unit are what "long vectors, deep buffering, one context" costs, and the
levers are the ones the report keeps naming - a shared SRAM beat buffer instead of four deep flop
arrays, fewer readiness queries (§15.48's sweep, one level down), and a second memory context that
would at least buy throughput for the state it costs. Whether the ceiling moves or the design does is
a question for P3's area target, not for this section.

### 15.58 The obvious lever does not work: five readiness queries cost 3.7% of the frontier

§15.57.4 ended with two candidate ways to shrink the measured 45 kGE frontier and 184 kGE memory unit:
fewer readiness queries, and a shallower beat buffer. The measurement answers the first, and the answer
is no.

The flow now takes `--param NAME=VALUE`, which overrides a module parameter for one measurement - the
way a structural question gets an area answer without editing the RTL - and the frontier's query count
is its `NQ` parameter:

| `NQ` | cells | area (µm²) | kGE | against the 46 kGE lane row |
| --- | --- | --- | --- | --- |
| 5 (default) | 26 818 | 169 709 | 45.2 | 0.98 |
| 3 | 26 304 | 163 263 | **43.5** | **0.95** |

Two queries out of five cost **1.7 kGE**, which is 3.7% of the frontier and 0.4% of the execution
ledger. So the tracking logic is not several comparators expensive because it runs several queries; it
is expensive because each query is a `ELEMS_PER_LANE`-step sequential comparison with a priority hop,
and there are four lanes' worth of them inside the 448 flip-flops. Reducing the *granularity* - one
readiness bit per two or four granules instead of per granule - is the lever the arithmetic points at,
and it is a different change: it trades chaining resolution for area, which is exactly the
chaining-granularity axis report 01 puts in the middle of its design space. That is now the experiment
to run, and `--param` is how it will be run.

**Correction, same section, one commit later.** It did finish. The `ST_FIFO=8` run was slow, not dead:
it completed after this paragraph was written, and the result is the one the paragraph said would not
be claimed:

| `sxrv_hblsu` | cells | FF | kGE |
| --- | --- | --- | --- |
| `ST_FIFO = BEATS` = 32 (default) | 43 269 | 17 255 | 183.9 |
| `ST_FIFO = 8` (`--param ST_FIFO=8`) | 27 714 | 9 031 | **105.6** |

So **78.3 kGE - 43% of the memory unit - is the depth of the write beat buffer**, and 8 224 of its
17 255 flip-flops. That is the lever §15.57.3 hypothesised and could not price; it is now priced, and it
is the largest single number in the execution ledger that has a design parameter attached to it.

It is an area result and not a validated configuration: the unit's own comment says the buffer must not
be shallower than `BEATS`, because the gate that decides whether a new beat may be assembled is
evaluated a cycle before the previous beat is pushed, so a shallower FIFO can wrap its write pointer onto
the slot the W channel is reading. Making `ST_FIFO = 8` legal is a change to that gate, not a parameter
setting - and it is now worth doing, with 78 kGE as the prize and a streaming-correctness argument as
the cost.

The rest of this paragraph stands as written, including the part that was wrong: it is left in place
because a report that edits its own mistakes out of the record is not a record. The original text
follows.

The second candidate did not finish - twice. `--param ST_FIFO=8` on the memory unit was started and
produced no result; the second attempt reached yosys's `opt_mem_priority` pass and was killed there, the
pass that took 26 of the first successful run's seconds and holds the whole beat-array network in memory
at once. So the 183.9 kGE number stands from the run that completed, but it is *not* reliably
reproducible on a two-core, 8 GiB machine: one run of three finished, which is recorded here rather than
left for the next person to discover as a flake and distrust every measurement in this file. The run is
reproducible
(`python3 ppa/flows/asic_ppa.py --block sxrv_hblsu --pdk sky130 --toolchain host --param ST_FIFO=8`)
and the committed CSV keeps the default-geometry rows, so nothing in this repository claims a number
that was not measured. Recording a failed experiment as a failed experiment is the point of this
paragraph: the alternative is a section that quotes an estimate as if it were a synthesis.

There is a workaround, and it doubles as a scaling measurement. The same block at two lanes completes
every time, because the beat arrays `opt_mem_priority` holds are half the size:

| `sxrv_hblsu` | cells | FF | kGE |
| --- | --- | --- | --- |
| `LANES = 2` (`--param LANES=2`) | 23 885 | 8 725 | **97.2** |
| `LANES = 4` (default) | 43 269 | 17 255 | 183.9 |

That is 1.89x the area for twice the lanes, so the unit is very nearly linear in lane count with a small
fixed cost - the useful thing to know before choosing a lane count for an area-constrained point, which
is §15.48's sweep seen from the other side of the machine. The two-lane run is the one to quote when
reproducibility matters; the four-lane run is the one that describes the machine this project runs, and
it is a single sample.

Two things this section does change, both small:

- `--param` exists and is documented, so a parameter sweep of any block is one command rather than an
  edit-and-revert cycle.
- The frontier's row in `ppa/results/asic_ppa.csv` stays at the default geometry, because that is the
  configuration the machine runs.

### 15.59 The granularity experiment, specified before it is run

§15.58 showed that the frontier's cost is not its query count: five queries cost 1.7 kGE more than
three, i.e. 0.85 kGE each, while the frontier as a whole is 45.2 kGE. Each query is a sequential scan
over `ELEMS_PER_LANE` = 64 granules with a priority hop, so the arithmetic points at the *number of
granules the scan steps over*, not at how many scans there are. That is the chaining-granularity axis
report 01 puts in the middle of its design space, and it is the next measurement.

The change, stated so that it can be reviewed before it is coded:

- `sxrv_groupscore` gains a `GRAN_PER_BIT` parameter (default 1, the present behaviour). A readiness
  entry covers `GRAN_PER_BIT` consecutive granules; the frontier's step count becomes
  `ELEMS_PER_LANE / GRAN_PER_BIT` and its state `ELEMS_PER_LANE / GRAN_PER_BIT` bits per tracked
  register, so granularity 2 halves both.
- A read of granule *g* is ready when entry `g / GRAN_PER_BIT` is complete, so a consumer waits for at
  most `GRAN_PER_BIT` - 1 granules it could have had: chaining resolution is traded for area, and at
  granularity 4 a consumer of the last granule of a group waits for the whole group.
- Everything downstream is unchanged: the fill already writes whole windows (§15.51-15.53), the drain
  already queries windows, and `sxrv_reads_vd`/chaining legality do not look at readiness at all.

Acceptance criteria for the commit that runs it, written here so the numbers cannot be chosen after
the fact:

| | criterion |
| --- | --- |
| area | granularity 2 at least 8 kGE below 45.2, granularity 4 at least 14 below - the frontier's step array is most of it, and a change that moves less than that is not worth the chaining it costs |
| function | `make check` 680 checks, 0 errors, unchanged |
| performance | `make soc-stream` and `make soc-pipe` within 2% of 1 340 and 1 046 cycles; the long strips are where chaining resolution is supposed to matter, so a *loss* there is the interesting result and has to be reported as one |
| honesty | whichever way it goes, the section states which of area or chaining the measurement says this machine should prefer, and quotes the configuration the committed machine actually runs |

It is not run in this commit. The readiness frontier is the one block every vector read depends on, and
a parameter that changes what "ready" means is a correctness change first and an area experiment
second: it belongs in a commit with its own full regression, not appended to the one that specified it.

#### 15.59.1 The spec above is wrong about the data structure, and that changes the price

Reading the module before coding it (§15.59 says it is 175 lines, so reading it first costs nothing)
disproves the premise the parameter was specified on. `sxrv_groupscore` does not keep a readiness
*bitmap*; it keeps **one counter per physical register**:

```systemverilog
logic [CW-1:0] front [PHYS];                        // CW = $clog2(ELEMS) + 1
q_ready_o[q] = (front[PW'(q_pr_i[q])] > CW'(q_elem_i[q]));
```

That is why it costs 45 kGE with only 448 flip-flops: 192 registers x 7 bits of state, and then 192
instantiations of a combinational `step` that compares the incoming granule against the current count
and does a `+1` - the area is in the comparison tree, not in the state, which is exactly what §15.58
measured from the other end when it found that two of five queries cost almost nothing.

So a `GRAN_PER_BIT` that halves the state does not exist. To make a group ready when its last granule
arrives, each register needs *pending* bits within the group as well as the group count:

| `GRAN_PER_BIT` | state per register | state per lane (192) |
| --- | --- | --- |
| 1 (today) | 7 bits (count) | 1 344 bits = 448 FF over the module's 3-way split |
| 2 | 6 + 2 = 8 bits | more, not less |
| 4 | 5 + 4 = 9 bits | more again |

The saving, if there is one, is in the `step` logic (a mask-accumulate instead of a count-compare),
not in the registers - and the specification above claimed the state would halve, which would have
made the acceptance criteria ("at least 8 kGE below 45.2") trivially satisfiable for the wrong reason.

Two conclusions, and the second is the one that matters:

- The experiment has to be re-specified against the real structure: a mask-accumulate frontier at
  granularity N, with the area measured against a *logic* baseline rather than a state baseline.
- The acceptance criteria stand. They were written before the measurement for exactly this reason: a
  target picked after looking at the arithmetic is not a criterion, it is a rationalisation. The 8 kGE
  and 14 kGE numbers are unchanged, and the section that runs the experiment still has to explain a
  result that misses them.

This is the third time in four sections that reading the code before quoting a number changed the
number (the ledger's 1 188, the frontier's query cost, and now the frontier's structure). It is also the
cheapest of the three: reading a 175-line module cost one commit and no RTL.

### 15.60 The open items, in the order their numbers decide

Written so that the next session does not need this one's transcript. Each line carries the number that
sizes it and the test that accepts it; nothing here is started.

| # | item | the number | acceptance |
| --- | --- | --- | --- |
| 1 | `ST_FIFO = 8` made legal: move the assemble gate one cycle later so a shallower write beat buffer cannot wrap onto the slot the W channel reads (`sxrv_hblsu.sv:132`) | **78.3 kGE**, 8 224 FF, measured | `make check` 680/0; `soc-stream` 1 340 +- 2%; `soc-pipe` 1 046 +- 2%; and a store-heavy kernel whose 1 024-element array still compares equal |
| 2 | Mask-accumulate readiness frontier at granularity 2 and 4, against a *logic* baseline (§15.59.1: the state grows, the `step` tree is what can shrink) | 45.2 kGE, criteria already committed (>= 8 / >= 14 kGE) | 680 checks; kernels within 2%, and a loss on the long strips reported as the interesting result |
| 3 | Second memory context: a store buffer with address disambiguation, so a younger non-overlapping load may run while a store waits for its grant (§15.44.3, §15.55.2) | `dual = 0` today; the trace in §15.55.2 shows the selection is legal and the unit is busy | `make soc-dual` pairs at least once, plus a check that an overlapping load still waits |
| 4 | The register file as an SRAM macro rather than flops - the one execution row that has never been measured because ABC does not finish 8 KiB of flops here | ledger 196 kGE per lane, unverified in either direction | a macro-based area, or a documented macro model with its source |

Two things this session learned about the flow itself, worth carrying: `--param NAME=VALUE` makes any of
these one command, and a synthesis that looks dead may only be slow - §15.58 declared the shallow-buffer
run failed and §15.59's correction had to retract it. Check for a result before writing that there is
none.

### 15.61 The write-beat buffer was two defects in one parameter

§15.60's first item read: *make `ST_FIFO = 8` legal by moving the assemble gate one cycle later, so a
shallower write beat buffer cannot wrap onto the slot the W channel reads.* The item's premise was wrong
in a way that turned out to be worth more than the item, so the record goes first.

**A lane burst is four beats, not sixteen.** `BEATS = ELEMS_PER_LANE / EPB = 32 / 8 = 4` at the shipped
geometry, so "shallower than a burst" means 2 or 3, and 8 - the number §15.58 and §15.59 experimented
with, and the number commit `d7074ec` reported as **105.6 kGE / 9 031 FF** - is *deeper* than a burst.
Measured now, same geometry, same flow, that depth is **261.8 kGE and 25 455 flip-flops**. The earlier
figure cannot be a depth-8 beat buffer for a unit whose depth-4 buffer is 17 255 FF: more depth is more
state, and less state was reported for more depth. That number is left in the record as unexplained
rather than re-derived into something it was not; the sweep below replaces it, and §15.60's prize line
("78.3 kGE, 8 224 FF") is superseded by the measured range in the table.

**Two defects, and the second one bit me, not the first.** Attempt one ran depth 8 and deadlocked on the
very first store: zero W beats, `st_dr_en` low with an empty queue. The cause was not the wrap. The
admission gate cast the depth into the counter's width - `CNT_W'(ST_FIFO)` is `3'(8) = 0` when the count
is three bits wide - so `(0 + 0) < 0` refused every beat. Then the invariant written to hold the fix
(`st_cnt <= ST_FIFO`) carried the same cast and fired at depth 8 on a queue of *one* beat. Both
comparisons are now written in `int`, and the RTL says why.

The wrap itself is the other defect: a beat addressed in cycle N-1 is pushed at the end of cycle N, so a
lane's occupancy is `st_cnt` plus the beat in flight, and the write pointer is the first free slot only
while that sum is below the depth. The old gate tested `st_cnt` alone, which allows `ST_FIFO + 1`. At the
shipped depth of 4 that was a latent corruption nobody's test reached; at 2 it is immediate.

**The fix, in three lines and one check.**

```systemverilog
st_dr_en[l] = st_active_q && st_go_q && (st_iss_beat[l] < op_beats[l]) &&
              ((int'(st_cnt[l]) + int'(st_cap_vld[l])) < int'(ST_FIFO)) &&
              drain_win_ready_i[l];
```

plus a live invariant per lane, `st_cnt <= ST_FIFO`, which prints the count and the depth it exceeded.

**Injection, because a check that has never fired is a check nobody has tested.** With the old gate put
back into a copy of the source (in `build/`, not the repository), depth 2 dies on the *existing*
check `store beat assembly overwrote a queued beat on lane 0` and depth 4 passes all 203 checks. So the
old code was correct only because the buffer happened to be exactly one burst deep - the RTL comment that
turned that into a requirement was describing the bug - and the two new lines are what make the depth a
parameter instead of a coincidence.

**The sweep** (sky130, `--param ST_FIFO=N`, the §15.57 flow, cells/flip-flops from `stat -liberty`):

| depth | cells | FF | kGE | store `vl=128`, latency 4 |
| --- | --- | --- | --- | --- |
| 2 | 34 917 | 13 151 | **144.9** | 60 cycles |
| 4 (default) | 43 362 | 17 255 | **183.7** | 56 cycles |
| 8 | 58 298 | 25 455 | **261.8** | 56 cycles |

The arithmetic closes: a beat of depth is `LANES x EPB x ELEM_BITS = 4 x 8 x 64 = 2 048` bits, and the
measured differences are 4 104 FF for two beats and 8 200 FF for four - the same buffer plus eight
control flops - at a flat **19.5 kGE per beat of depth**. At the shipped depth the buffer is 8 192 of the
unit's 17 255 flip-flops, 47% of them, and about 39 of its 183.7 kGE.

**What the numbers say, and what this commit therefore does not do.** Halving the buffer takes 21% of the
memory unit's area and costs four cycles on a sixteen-beat store; doubling it buys nothing at all, because
the W channel serves one lane's burst at a time and the buffer is not the constraint. On this evidence
depth 2 is the better operating point and depth 8 is pointless. The default is nevertheless left at 4 in
this commit: with a single memory context the channel feeds one lane per burst, and item 3 of §15.60 adds
a second context in which two lanes stream at once - the slack requirement changes there, so the depth is
chosen with that number in hand rather than before it. The measurement is the input to that choice, and
the choice is now dated to item 3.

**Verification.** The testbench's depth is a parameter (`-GST_FIFO`), and the same directed sequence now
runs at three depths: **203 checks each, 0 errors**, with the depth printed in the summary line so the
three runs cannot be confused for one. `make check` runs all three, because a geometry parameter that is
only ever exercised at its default is a parameter with no regression; the two extra builds cost about
sixteen minutes on this box, which is most of the increase in `make check`'s wall time.

The rest of the regression holds the numbers §15.60 asked for: `make check` **1 086 checks, 0 errors**
(680 plus the 406 of the two added runs), `soc-stream` **1 340**, `soc-dual` **1 940**, `soc-pipe`
**1 046** cycles - all three exactly where they were, with `drain_cycles = 32` for the store phases, so
neither the wrap fix nor the extra admission cycle costs the kernels anything. `make area` prints the
measured execution side at **1 321.5 kGE** against the modelled 1 188 and P3's 1 200 ceiling (it was
1 321.7 with the previous depth-4 measurement; the row is re-measured in this commit, 183.7 rather than
183.9), and `make ppa-check` passes 24 rows over 3 PDKs and 2 toolchains with no failures.

### 15.62 The frontier costs 0.705 kGE per tracked register, which dominates the granularity axis

§15.60's second item was the granularity experiment §15.59 specified and §15.59.1 re-specified against
the real structure. This commit does not run it. It measures the axis that the numbers turned out to sit
on instead, and the reason is in the table.

`sxrv_groupscore` tracks `PHYS` physical registers; the shipped default is **64**
(`sxrv_pkg::VRF_PHYS_SIM`, the Phase 1 allocation point), not 192. Sweeping that parameter is two
minutes per point and needs no RTL change:

| `PHYS` | cells | FF | kGE |
| --- | --- | --- | --- |
| 24 | 9 976 | 168 | **17.1** |
| 64 (default) | 26 818 | 448 | **45.2** |
| 192 | 80 574 | 1 344 | **135.4** |

Linear to three significant figures: **0.705 kGE, 420 cells and 7 flip-flops per tracked register**
(17.1 -> 45.2 is 0.703 kGE per register, 45.2 -> 135.4 is 0.705). The 64-register point reproduces the
committed `ppa/results/asic_ppa.csv` row cell for cell, which is the control that the parameter's default
is the machine that ships.

**Correction to §15.59.1.** That section said the module keeps "192 registers x 7 bits of state, 1 344
bits = 448 FF over the module's 3-way split". Two of those three numbers are wrong. The shipped table is
64 registers, 448 bits, **448 FF** - the flip-flop count is the state, one to one, with no split to
divide by. 192 registers is the *architecture's* physical count at the larger configuration, and at that
geometry the table is 1 344 FF and 135.4 kGE, measured above, not 448 FF. The structural conclusion of
§15.59.1 stands - the cost is in the per-register `step` chain, not in the address arithmetic - but its
arithmetic was off by a factor of three in the direction that made the target machine look affordable.

**What that does to item 2.** Item 2's criteria were "granularity 2 at least 8 kGE below 45.2,
granularity 4 at least 14 below". At 45.2 kGE the whole per-register `step` chain - ten steps of a 7-bit
compare-and-increment, 420 cells per register - is 26 818 cells. A mask-accumulate frontier *adds* state
(§15.59.1: 8 bits per register at granularity 2, 9 at 4) and replaces that compare with a
pending-mask update plus a group compare, so the 8 kGE saving it was asked for is a claim about relative
cell counts that the sweep above does not support: the saving would have to come out of a chain that is
already 420 cells per register wide, while the alternative below removes 40 of the 64 entries
outright - 12 165 cells, 45 % of the block.

**The axis that dominates it.** If cost is 0.705 kGE per tracked register, then *how many registers are
tracked* is worth more than *how finely each one is tracked*, and unlike granularity it costs no chaining
resolution at all. A live set - track only the registers with an in-flight producer - keeps per-granule
readiness (granularity 1) and shrinks the table to the number of registers that can be in flight at once.
At the shipped 64 the queue depth (16) bounds that live set; the table above prices 24 registers at
17.1 kGE, i.e. **28.1 kGE below the shipped frontier with the chaining resolution untouched**. Against the
target 192-register machine the same move is worth ~90 kGE before its own cost.

That move is not free and is not measured: a live set needs a slot table (24 slots x a 6-bit register tag
and a 7-bit count, ~104 FF), the allocation and free of slots on dispatch and completion, and an
indirection on each of the `NQ` queries - five comparators against 24 slots instead of five against 64
registers. The next experiment is specified here so it cannot be fitted to its result, in the same form
§15.59 used:

| | criterion |
| --- | --- |
| construction | instantiate `sxrv_groupscore` at `PHYS = 24` and add the slot table and its indirection around it; granularity stays 1 |
| area | the whole block, table included, at least **12 kGE** below 45.2. That is 28.1 kGE of table removed minus up to 16 kGE for the slot machinery; a scheme that spends most of its saving on its own indirection has not found a lever |
| function | `make check` unchanged at 1 086 checks, 0 errors, with a new check that a query for a register with no slot is *ready* (nothing in flight, so nothing to wait for) and one that slot reuse cannot resurrect a stale frontier |
| performance | `make soc-stream` and `make soc-pipe` within 2% of 1 340 and 1 046 - the frontier is on every vector read, so a cycle here is a cycle everywhere |
| honesty | if it misses 12 kGE, the section says which of the table or the indirection ate the saving, and item 2 is then answered on the granularity axis as originally specified rather than replaced |

Nothing in this commit changes RTL: the module is unchanged, `make check` is unaffected, and the
committed `sxrv_groupscore` row in `ppa/results/asic_ppa.csv` stays at the default geometry's 45.2 kGE.
The sweep is an experiment and is not written into the CSV, for the same reason the depth sweep in
§15.61 is not.

### 15.63 The live set: 45.2 kGE to 25.6, and it keeps the granularity

§15.62 priced the frontier at 0.705 kGE per tracked register and specified this experiment with its
criteria written down first. The change is the one it specified: the table keeps one entry per register
*being produced*, not one per register in the file.

**What the table is now.** A register needs a counter only while a producer is writing it. When the
producer finishes, the register is whole - ready for every element - and its entry is freed; when the
next producer is dispatched the entry comes back with a zero count. "Whole" therefore has to be derived
rather than stored per register: a register with **no entry** that has been written at least once in this
lifetime is whole, and one bit per register (`started_q`, 64 of them) keeps that answer. It is also the
module's `started_o`, so the derivation costs nothing the interface did not already need. The queries
follow from the same fact - a query port already knows whether its own register matched an entry, so

```systemverilog
q_ready_o[q] = hit ? (cnt > elem) : started_q[q_pr];
```

is the whole of it: one comparator per port plus the select, and no per-register scan anywhere.

**Why it is affordable.** The old table paid the step chain - ten compare-and-increments, 840 cells -
64 times. The live set pays it 24 times, and the indirection is per *port* rather than per register:
seven ports x 24 tag comparators and one count select each, not 64 x 24 of anything. Measured
(sky130, the §15.57 flow):

| | cells | FF | kGE |
| --- | --- | --- | --- |
| one entry per register (`NSLOT = PHYS`) | 26 818 | 448 | 45.2 |
| live set, 24 entries | **14 653** | **400** | **25.6** |

**19.6 kGE, 43% of the block**, against a criterion of 12 kGE: met with 7.6 kGE to spare. The flip-flop
count closes arithmetically as well - 64 `started` bits plus 24 entries of (1 valid + 6 tag + 7 count) =
400, which is 48 fewer than the 448 the per-register counts needed. Nothing was traded for it: the
granularity is still one granule, so the element a consumer waits for is the element it asked for. The
axis that had been specified as the experiment (a mask-accumulate frontier at granularity 2 or 4, which
*adds* state and loses resolution) is not needed to meet the same criterion, which is what §15.62
predicted and this commit now measures.

**Two behaviours that used to be structural.** With entries freed and reused, two invariants that the
old table got for free are now things the hardware has to get right, and both are checked:

- a register with no entry answers *ready* - because with nothing in flight there is nothing to wait
  for - and the bench proves the entry is really gone before asking (§15.63's first new check);
- an entry handed to a second lifetime starts at zero, or the consumer of a reused register reads the
  previous lifetime's elements. The bench dispatches the same register twice around a finish and
  requires the second lifetime's element 0 to be un-ready until it is written.

Injected back (`base = slot_cnt_q[s]` instead of `'0` on allocation, a copy of the source in `build/`),
those checks fail - 2 of 32 - so they are live rather than decoration.

**Allocation.** One entry per cycle, priority: the dispatch's destination, then the memory side's
(`fill_start_i`, a load's destination), then a write that lands on element 0 of a register that has
neither an entry nor a `started` bit - the module's third rule, observed where it happens. A dispatch to
a register that still holds an entry restarts that entry rather than allocating a second, which is the
one-entry-per-register invariant. `NSLOT` is 24 against a queue depth of 16: the second port can be
filling a load's destination while a compute owns another, and the margin is there for that overlap. The
size is not silently forgiving - if a configuration ever dispatches more producers than there are
entries the module says so (`$fatal`, simulation only; the synthesis front-end rejects that shape, so the
flow passes `SXRV_SYNTH` and the RTL says which check is invisible to it. That is the one place the flow
and the simulation disagree and it is written down rather than hidden).

**Verification, against the criteria §15.62 committed to before the RTL existed.** `make check`
**1 092 checks, 0 errors** - the 1 086 of `5aebd12` plus six new ones in the frontier's own bench (which
is 32 checks now, and whose injection run is above). The three kernels are *identical*, not merely
within 2%: `soc-stream` 1 340, `soc-dual` 1 940, `soc-pipe` 1 046 cycles. That is the expected result
and worth stating plainly - the frontier is on every vector read, but it answers combinationally and its
latency did not change, only what it stores, so a read costs the same cycle it did before. Anyone
predicting a speed-up from a smaller table would have been wrong; the table is area, not time.

The machine-level figure follows from the lane count, which is the part worth underlining: the frontier
is *per lane*, so 19.6 kGE per lane is **78.4 kGE for the four-lane machine**, and `make area` now prints
the measured execution side at **1 243.1 kGE** rather than 1 321.5 - still 43 kGE over P3's 1 200 kGE
ceiling, but the first time that number has moved in the right direction since the execution side started
being measured in §15.56/§15.57. `make ppa-check` passes 24 rows over 3 PDKs and 2 toolchains.

### 15.64 The store park: written, integrated, deadlocked, reverted

§15.60's third item is the second memory context. This commit starts it and stops where the measurement
says to stop, which is the point of writing the numbers down.

**What was built.** `rtl/sxrv/sxrv_memctx.sv`, a context module between the dispatch ports and the
memory engine: a store parks in it instead of occupying the engine while it waits for the sequencer's
grant, the engine stays free for a younger load, and a load is admitted only when its bytes are not
covered by the parked store - `[rs1, rs1 + vl*sew)` compared as two intervals, saturating at the top of
the address space, with `vl = 0` overlapping nothing. The engine is untouched: it still sees one
operation at a time and still enforces its own ordering. The module is lint-clean and carries the
invariant that the engine never sees a store without a grant.

**What happened when it was wired in.** All three kernels still compared byte-exact and reported zero
faults, and two of them paid four and eight cycles (`stream` 1 344 against 1 340, `dual` 1 948 against
1 940) - the park costs a cycle of latency before the store reaches the engine and buys nothing yet.
`soc-pipe` did not finish in any meaningful time: **400 714 cycles against 1 046**, ten dispatches out of
seventeen accepts, the run ending on its timeout rather than on the comparison. That is a scheduling
deadlock, not a slow path: the parked store's grant arrives, the engine is busy with the load the park
was supposed to enable, and the store that would free the queue never runs - while the queue will not
dispatch past it.

**What this commit does about it.** The integration is reverted (`sxrv_backend.sv` is back to the
direct connection) and only the module and its reasoning are kept, with the lint hook that compiles it.
Shipping a deadlocking memory path to gain four cycles of regression would be a worse trade than
leaving the item open. Item 3 stays open, and the next attempt starts from the failure instead of from
the design: the hypothesis to test first is that the grant is produced only while the store is inside
the engine - the sequencer asserts `st_commit` for the oldest entry, and whether "oldest" also requires
"dispatched and held by the unit" decides whether parking can work at all. That is a question about the
sequencer's grant, not about this module, and answering it is cheaper than the wiring was.

**The revert is verified, and the verifying is worth a paragraph because it cost two wrong runs to get
to.** A clean rebuild of the reverted tree (`build/obj_soc` removed first, `make soc-build`, then the
three kernels) prints **`rc=0`, `stream` 1 340, `dual` 1 940, `pipe` 1 046**, `dual = 0`, `faults = 0` -
the pre-`sxrv_memctx` baseline exactly. Two earlier attempts to measure the same tree did not: one
rebuilt nothing and re-printed the integrated numbers from the previous log, and the other ran a binary
linked from objects compiled before the revert. The lesson is not new to this report (§15.58 and §15.59
both retracted a "failed" run that was only slow) but it is sharper here: **a rebuild that reuses objects
answers a different question than the one asked**, and the only defence is to delete the object directory
and read the log's own `kernel=` lines rather than a file that may not have been rewritten. The
`make check` figure for this commit is 1 092 checks and 0 errors, re-run on the same tree.

`sxrv_memctx.sv` should therefore be read as a design with a measured failure attached, not as a landed
mechanism: it compiles, it is lint-clean, its ordering rule is written down and its deadlock is
reproducible, and nothing in the datapath instantiates it.

#### 15.64.1 The grant does not require the unit, so the deadlock is elsewhere - and it has a cause

§15.64 left one question to answer before any RTL moved again: does the sequencer produce `st_commit`
only while the store is held by the unit? Read, not guessed, and the answer is **no**:

```systemverilog
// rtl/sxrv/sxrv_viq.sv
assign commit_valid_o = (count != '0) && ent[head].valid && !completed[head] &&
                        sxrv_pkg::sxrv_is_store(ent[head].op);
```

The grant is a level function of the queue: the head is a store, it is valid, it has not completed, the
queue is not being flushed. Nothing about where the store is, and nothing that a parked store would fail
to satisfy. §15.64's stated hypothesis was wrong, which is why it was written as a hypothesis.

So the deadlock has a different cause, and re-reading the admission rule written in that commit shows it
without needing a waveform. **A store may be dispatched before it is the head** - the queue dispatches on
operand readiness, and being the oldest is what the grant waits for, not what dispatch waits for. The
park slot is one entry, and the rule was "a store always parks". Two stores therefore collide: the
younger one is dispatched first and parks; the older one, still in the queue, cannot be dispatched
because the park is occupied; the younger one is never granted, because it is not the head and the head
is the store that cannot get out. `soc-pipe` reaches exactly this - ten dispatches of seventeen accepts,
then nothing until the timeout.

The fix is small and it uses a signal the module already has: park a store **only when the grant already
names it** (`st_commit_valid_i` and the index and transaction id of the incoming request), i.e. only when
it is the head at the moment it is accepted. Every other store goes into the engine and waits for its
grant there, which is precisely the pre-`sxrv_memctx` behaviour and therefore no regression; the engine
stays free only in the case that pays - the head store parked, a load admitted behind it. A store
arriving while one is parked must still be refused, because it is younger and the parked store has not
written.

That is a three-line change to `sxrv_memctx.sv`'s admission block and a re-run of the three kernels. It
is **not** made in this commit: this one records the answer to the question, so that the next attempt
starts from a cause instead of from a design. `sxrv_memctx.sv` remains uninstantiated and the three
kernels remain the baseline they were verified at in §15.64.

#### 15.64.2 The head-store rule does not fix it, and the failure moved

§15.64.1 predicted that parking only the store the grant names - the head at accept - would remove the
deadlock. It was implemented and measured, and the kernel says it did not:

| kernel | baseline | park v1 (always park) | park v2 (head only) |
| --- | --- | --- | --- |
| `stream` | 1 340 | 1 344 | 1 344 |
| `dual` | 1 940 | 1 948 | 1 948 |
| `pipe` | 1 046 | **400 714** | **400 714** |

The integrated tree was reverted again, and this time the revert is exact rather than argued: the only
files that changed are `sxrv_backend.sv`, which is restored byte for byte to the state commit `bc93503`
verified at 1 340 / 1 940 / 1 046 and 1 092 checks, and `sxrv_memctx.sv`, which nothing instantiates.
`git diff` on the tracked tree is empty apart from the report.

Two things are worth more than the number. First, the v2 run reports the *same* 400 714 and the same
`dispatches=10 accepts=17`: the queue stops dispatching with seven entries it has accepted and never
issued. That is a queue-side signature, not a memory-engine one - the engine in v2 is idle whenever the
parked store is waiting, so the engine is not the thing that is stuck. Second, the hypothesis in
§15.64.1 was derived from reading the admission rule and the grant, and it was still wrong in the
direction that matters: the deadlock is downstream of both. The next question is therefore not about
`st_commit` or about admission but about the *port filter*: whether a store refused at a dispatch port is
ever offered again when it becomes the head, or whether the filter records the refusal and moves on. A
refused store that is not retried explains 10 of 17 without any memory involvement at all, and it is a
`+disptrace` run away rather than a rebuild.

`sxrv_memctx.sv` is kept, uninstantiated, with both admission rules in its history. Item 3 stays open and
its cost is now three measurements rather than an argument.

#### 15.64.3 The deadlock was the handshake: one arbitration, one handshake, and pipe runs again

The review of §15.64.2 named a defect that could be read straight out of the module, ahead of any port
filter theory: `fwd` and `accept_load` were computed independently and then combined, so a cycle with a
parked store being forwarded *and* a load arriving asserted `up_ready_o` for the load while handing the
engine the store. The queue marked the load dispatched; the load was never executed; nothing completed and
the queue stopped. That is exactly the `dispatches=10 accepts=17` signature §15.64.2 could not attribute.

Fixed by resolving the arbitration once and deriving the handshake from its result - `accept_load` now
carries `!fwd`, and `!load_blocked` sits inside both branches instead of outside the `||` - so the
upstream is only ever told "taken" about the request the downstream is actually fed. Measured on the
wired-in tree:

| kernel | baseline | park v2 (independent handshake) | park v3 (one arbitration) |
| --- | --- | --- | --- |
| `stream` | 1 340 | 1 344 | **1 344** |
| `dual` | 1 940 | 1 948 | **1 948** |
| `pipe` | 1 046 | 400 714 timeout | **1 049**, `rc=0` |

So the diagnosis was right and the port filter was a red herring: with one arbitration the pipe kernel
completes, byte-exact, zero faults, and the module's ordering rules - park only the head store, admit a
load only when its bytes are outside the parked one - hold for the whole kernel.

And `dual` is still **0**. The park removes a deadlock the park itself had introduced; it buys no pairing,
which is what §15.60 item 3 hoped for and what the 0.2-0.3% store-wait measurement should have predicted.
It also costs 4, 8 and 3 cycles on the three kernels - the park's latency - for that nothing.

So the integration is reverted a third time, now for a reason that is a measurement rather than a bug:
the mechanism is correct, costs three cycles, and buys no dispatch pairing in the workloads this machine
has. `sxrv_memctx.sv` keeps the corrected arbitration and stays uninstantiated. The verdict the same
review reached - a **second load context** rather than a store park - is now the item with evidence
behind it: the 244 load-blocked cycles in `stream` are loads waiting for loads, not loads waiting for
cuts, and two loads in flight is the shape that matches the kernels.

### 15.65 The three review findings, and how far each one actually got

**5.1, the store park's handshake: fixed and measured.** `fwd` and `accept_load` were combined rather than
arbitrated, so a cycle forwarding a parked store while a load arrived told the queue the load was taken
and handed the engine the store. One arbitration, one handshake: `accept_load` carries `!fwd` and
`!load_blocked` sits inside both branches. Wired in, `soc-pipe` returns from 400 714 cycles to **1 049**
with byte-exact output, and `stream`/`dual` pay 4 and 8 cycles for a park that produces no pairing
(`dual` stays 0). The integration is therefore reverted a third time, for a measured reason rather than a
bug: the module is correct, costs three cycles, and buys nothing in these kernels. It stays
uninstantiated with the corrected arbitration.

**5.2, one allocation per cycle: fixed, verified at unit level.** Two allocators, the compute destination
and the memory side's `fill_start` served independently, a first write at element 0 taking whichever is
free. `make lint` clean, `tb_sxrv_groupscore` 32 checks 0 errors.

**5.3, recycling on kill: the defect is real, the fix is written, and it is *not* verified.** Reading
`sxrv_lane.sv` settles the question the review raised: on `flush_i` the lane assigns `done_o <= 1'b0`
and `busy_o <= 1'b0` - it clears the completion rather than pulsing it - so a killed compute producer
**never** reaches the frontier's `finish_i`, and its entry is held forever. The memory side does pulse
(the HBLSU's `st_drop` and `ld_kill_done` paths), so the leak is compute-only, which is exactly the case
the review said was unconfirmed. The fix: `sxrv_groupscore` takes `flush_i` and empties the table in one
cycle, because after a kill no entry describes a producer that will still write; `started_q` is left
alone, since "has this register been written in its lifetime" is not changed by a squash and the
register is cleared at its next dispatch anyway. A directed test - seven producers live, kill, require
zero entries, then dispatch again - is added to the frontier's bench.

None of that is measured yet: the bench run and the full regression for this commit did not complete, and
the `make check` that was running when the edit landed was invalidated mid-run. **So this commit carries
unverified RTL, which is against this report's own rule, and says so rather than implying otherwise.**
The first action next is `make check` from a clean `build/` - expect 1 092 plus the four new frontier
checks - then the three kernels at 1 340 / 1 940 / 1 046, then the frontier's own bench. If the flush fix
is wrong the kernel comparisons will say so loudly, because a table emptied at the wrong moment makes
present elements look absent, which stalls a copy rather than corrupting it.

#### 15.65.1 Both frontier changes failed verification and are reverted

`make check` on commit `5e62ac0` came back with an error before it finished, and both of its RTL changes
are implicated:

- the new directed check failed **on its own stimulus**: "seven producers in flight hold seven entries"
  did not hold. The bench drives `start` across seven cycles while changing `pr_dst` underneath it, which
  is not seven dispatches at all - the same `start` stays high and the earlier destinations are never
  released. A test that fails for a reason in the test proves nothing about the hardware, and this one is
  written that way.
- `tb_sxrv_core` did not **compile** (`make -C build/obj_core ... exited with 2`), which is the one signal
  that cannot be a stimulus error: the lane's new `.flush_i` connection to the frontier is either out of
  scope in that instance or its shape does not match. Lint passing and the core testbench building are
  different questions, and only the second one is load-bearing.

So both changes are reverted - `rtl/sxrv/sxrv_groupscore.sv`, `rtl/sxrv/sxrv_lane.sv` and the frontier
bench are restored to `de5f9f1`, which is the state `make check` last passed at 1 092 and the kernels last
matched at 1 340 / 1 940 / 1 046. What survives is the *diagnosis*, which is the part that was read out of
the source and cannot be undone by a build: a killed compute producer never reaches `finish_i`
(`sxrv_lane.sv` clears `done_o` on a flush), so the live set leaks one entry per killed producer and
must be emptied by the kill rather than by the finish. And the two-allocator change is a bandwidth fix
whose need is real - two destinations, one allocator - but whose RTL was never regression-tested.

Both are open, with their failure recorded rather than their intent. The next attempt at either should
start by building `tb_sxrv_core` before writing a check, and by writing the directed stimulus so that
each dispatch is a separate `start` pulse - the two mistakes this commit made.

#### 15.65.2 The second attempt at the kill fix, and the two facts it produced

The fix was re-applied with the lane's port name checked (`flush_i` really is the lane's kill input), the
stimulus rewritten so each dispatch is its own single-cycle `start` pulse, and the bench built before any
claim was made this time. Two checks failed, and both are informative:

- **`started_q` cannot survive a kill.** The design left it alone on the theory that a squash does not
  change whether a register has been written in its lifetime. The bench says otherwise in the only place
  that matters: after a kill, the architectural registers hold their *committed* contents, and a query for
  element 0 of pr 0-3 must answer ready. Leaving `started_q` cleared by the killed dispatch makes those
  reads come back not-ready, which is the "four query ports" check failing after the kill test. So the
  kill must restore `started_q[p] = (p < ARCH)` - the same value reset gives - and clear the rest.
- **Seven dispatches did not produce seven entries.** The count was wrong with a stimulus that is now
  correct, so the difference is in the hardware path, and the candidates are narrow: `NSLOT` was not
  passed by the bench (it takes the module's default of 24, clamped to `PHYS` = 8), or one of the seven
  dispatches did not allocate because its register already held an entry from the earlier part of the
  bench. Both are worth one debug print before the next edit, not another rewrite.

Reverted again to `de5f9f1`. The lesson this time is narrower than the last one and worth keeping: the
first failure was a test that could not pass, this one is a design that could almost pass - and the
difference was found by building the bench before believing the diff. `sxrv_groupscore` remains without a
kill input and the live set remains leaky on a killed compute producer; the fix now has a specified shape
(empty the table, *restore* `started_q` for the architectural set) and two known traps.

### 15.66 The table was never short and the build was never broken; the kill needed the map

Both remaining review findings (§5.1 was closed in §15.64, §5.2 and §5.3 were open) are implemented
in this commit and measured. The path to them went through two of this project's own earlier claims,
and both were wrong.

#### 15.66.1 First, the claim that could not be checked: `tb_sxrv_core` did not compile

§15.65.1 recorded that the core testbench "did not **compile** (`make -C build/obj_core ... exited
with 2`)" and read that as evidence about the lane wiring: *"the lane's new `.flush_i` connection to
the frontier is either out of scope in that instance or its shape does not match."* §15.65.2 repeated
it as the load-bearing justification for reverting both changes. **Both readings were wrong.** The
build log, which was never opened, says:

```
%Error: Verilator threw signal 15. Suggest trying --debug --gdbbt
%Error: Command Failed ulimit -s unlimited ... verilator_bin ...
RC=255
```

Signal 15 is `SIGTERM` to `verilator_bin` in mid-elaboration, not a compile error and not
`g++` exhausting memory. The evidence for that reading was collected before any edit was attempted
again: the kernel log has no OOM kill (its only `SIGTERM` entry is `journald` from days earlier),
`systemd-oomd` and `earlyoom` are both inactive, the session's cgroup exposes no `memory.max`, and
`free -m` reports 9.5 GiB available of 11.9 GiB. A retry under `strace -f -e signal=all` - the
instrument that would name a sender - recorded **no signal at all** and built to `RC=0`, and the
binary ran `checks=43 errors=0`. The same tree, the same command, one SIGTERM.

So the correct statement about that commit is narrower and less useful to a reader looking for a
design defect: *one build was killed from outside and I did not read the log before drawing a
conclusion about the RTL.* The lesson is the one this report keeps relearning in new clothes -
`make lint` clean, a testbench that passes, and a testbench that *builds* are three different claims,
and only the third one was being made, from a log that says something else.

#### 15.66.2 §5.2: two allocators, and a coverage hole found under them

The live set allocated one entry per cycle, in a priority chain that puts the compute dispatch
first. With two dispatch ports a lane can be told two things in the same cycle - a compute operation
and a memory operation dispatched to fill a register - and the second one's register was left
untracked. An untracked register answers "nothing written yet" for every element, so the consumer
that waits on it waits for the whole kernel; §15.63 already noted that the *capacity* was not the
limit, and this is the bandwidth case next to it.

The module now has two allocators: A takes the compute side (`start_i`) and falls back to its own
write port, B takes the memory side (`fill_start_i`) and falls back to the write port that fills a
window. Each suppresses itself when the other already names the same register, because that is one
lifetime and not two - the queries match on the tag, and a second entry would answer for the first.
The free-slot search is a single ascending pass that hands out the lowest two free entries.

The bench changed more than the RTL. It never drove `fill_start_i` at all - the port was dangling,
so the *memory-side allocation path had never been exercised* in 32 checks that all passed, including
one named "a same-cycle pair of writes advances the frontier by both" (which drives the *write* ports,
not the dispatch ports). The bench now drives both dispatch ports and checks the pair, the
same-register case, and the independent advance afterwards. It also passes `NSLOT` explicitly, at 7,
so the parameter has to reach the table for the seven-dispatch check below to mean anything.

#### 15.66.3 §5.3: the kill empties the table, and the "seven dispatches" mystery was the bench

`sxrv_groupscore` takes `flush_i` and, on it, empties the live set and *restores* `started_q`. The
restore is not a formality: the lane clears `done_o` on a kill instead of pulsing it
(`sxrv_lane.sv`, the flush branch), so a killed compute producer never reaches `finish_i` and its slot
-leaks; and the architectural registers must read as whole immediately afterwards, because a squash
leaves their committed contents in the file. A kill therefore has to do what reset does, for the same
reason reset does it.

The count that failed in §15.65.2 - "seven dispatches did not make seven entries" - is now measured
rather than diagnosed: **seven** single-cycle dispatches into an empty table make **seven** entries,
and the check prints the number it saw (`saw 7`) so a future reader sees the state and not a claim.
The earlier shortfall was the bench's own table, which was not empty: a dispatch to a register that
already holds an entry *resets* that entry rather than allocating a second one - the table's invariant,
now checked directly as "one register named by both dispatches holds exactly one entry" - so seven
dispatches over a table already holding two of those tags cannot make seven new ones.

Then the restore itself was wrong, and the core testbench said so in the most expensive way available.
`started_q[p] = (p < ARCH)` is the committed map only *before* the first rename. Afterwards the
architectural contents are scattered across the physical file - `v3` was pr 34 in the run - and the
consequence is not subtle, because a tail merge reads exactly such a register: `vadd` with
`vta = 0` merges the committed destination of its own operation, so if that register reads as empty
the lane blocks on an operand that will never be written, forever. Four checks in the SEW-32 block
failed on `wait_idle: timed out after 2000 cycles`, and the dump added to `wait_idle` for exactly this
purpose named it in one run: `q_pr=1/2/34/0/0 q_ready=11011` - the accumulator port, pr 34, not ready.

So the mask comes from the renamer. `sxrv_rat` exports `arch_bm_o`, the committed map's image, decoded
one register at a time (ARCH comparators into a PHYS-wide OR) - the same set its own flush path
already builds to rebuild the free bitmap; the sequencer, the core, the backend, the VFU and the lane
carry it with the kill, and the frontier samples it in the kill cycle. Sixty-four bits of broadcast
per lane, sampled on one event, is the price of not guessing which registers are defined.

This is the second time this item produced a fact that only a full-machine run could have produced,
and the third time it produced one that a *directed* frontier test could not: the table's own bench
passed throughout, because it models the committed map as the identity. §15.65.2 closed with "the fix
now has a specified shape (empty the table, *restore* `started_q` for the architectural set)"; the shape
was right and the *source* of the set was wrong.

#### 15.66.4 What the three findings cost, and what is verified

| measurement | before | after |
| --- | --- | --- |
| `make check` | 1 092 checks | **1 105 checks, 0 errors** |
| frontier bench | 32 checks | **45 checks, 0 errors** |
| `sxrv_groupscore` (sky130) | 25.6 kGE / 400 FF | **26.8 kGE / 400 FF** |
| `sxrv_rat` (sky130) | 20.6 kGE / 704 FF | **21.8 kGE / 704 FF** |
| measured execution side | 1 243.1 kGE | **1 247.9 kGE** |
| `stream` / `dual` / `pipe` | 1 340 / 1 940 / 1 046 | **1 340 / 1 940 / 1 046** |

The kernels do not move by a cycle, which is the honest result: both changes are about states those
three kernels never enter (no same-cycle dispatch pair - `dual = 0` is still 0 - and no kill in the
loop). What they buy is that a machine which *does* enter them stops being wrong, and the two blocks'
areas are now known: 1.2 kGE for the second allocator, 1.2 kGE for the committed mask. The RAT
measures 21.8 kGE against its 22 kGE ledger row, so it still fits its own budget after the addition;
the frontier's growth lands in the one execution row that is measured rather than modelled, four lanes
of it, which is the 4.8 kGE between 1 243.1 and 1 247.9.

The three review findings are now closed in the only sense this report accepts: 5.1 in §15.64 with a
measured deadlock-to-1 049-cycle fix, 5.2 and 5.3 here with regression and kernel numbers from a clean
rebuild. What is *not* claimed: the frontier still has no way to distinguish a killed producer from a
finished one *within* a cycle - the kill is a whole-table event, which is correct for a squash and
useless for anything narrower - and the second memory context (`stream`'s 244 load-blocked cycles are
loads waiting for loads) remains the next item, untouched.

### 15.67 The second load context is worth 48 cycles, so it is not built

§15.66 ended by naming the next item: a second load context, on the evidence of §15.44.3 and
§15.49.3 that `stream`'s ready loads wait 148 cycles and every one of them waits behind another load.
This section prices that item before designing it, and the price is 3.6% of the kernel - so it is not
built, and the reason it looked bigger is that "a ready load waits" is not the same statement as "the
unit it waits for is idle".

#### 15.67.1 Three counters, and the question each one answers

The SoC bench already counted occupancy (`busy`, `load_occ`, `store_occ`, `store_hold`) and the
blocked cycles of a presented load, split by which class owned the unit. Neither can tell bus time
from unit time, which is the whole question here. Three more:

| counter | what it proves |
| --- | --- |
| `r_beat_cyc` | cycles the unit accepted an R beat: the bus, doing work |
| `r_stall_cyc` | cycles a beat was offered and the unit could not absorb it: the unit, not the bus |
| `ld_idle_cyc` | cycles a load owned the unit with no burst outstanding: the fixed cost the unit adds per load |
| `ar_credit_cyc` | cycles a run was ready but the outstanding-burst credit was spent: a self-imposed limit |

All four are read from the unit's own state every cycle, so none of them is a model of what the unit is
doing.

#### 15.67.2 The measurement

| kernel | cycles | load_occ | r_beats | `r_beat_cyc` | `r_stall_cyc` | `ld_idle_cyc` | `ar_credit_cyc` |
| --- | --- | --- | --- | --- | --- | --- | --- |
| stream | 1 340 | 304 | 256 | **256** | **0** | **48** | 0 |
| dual | 1 940 | 304 | 256 | **256** | **0** | **48** | 0 |
| pipe | 1 046 | 304 | 256 | **256** | **0** | **48** | 0 |

Three facts follow, and they are not the ones the earlier sections expected.

**The load path never fails to absorb a beat.** `r_stall_cyc` is zero in all three kernels: every beat
the memory model offered was accepted in the cycle it was offered. The fill path that §15.50 suspected
of gating the transfer is not gating it at all; a beat is eight granules and the port takes all eight at
once.

**The load path transfers in 256 cycles and occupies 304.** The difference is 6 cycles per load of
"occupied, nothing outstanding" - the AR round trip at the head of each load, plus the last beat's
retirement. That fixed cost, not the transfer, is what a second context could overlap: with load 2's
address out while load 1's last beats are arriving, the 48 cycles would be hidden.

**Therefore the ceiling for two load contexts is 48 cycles, not 148.** The 148 blocked cycles are
cycles in which the unit was moving beats; two loads in flight would still have to move the same 256
beats over the same channel, and at 256/256 that channel is already saturated. Concurrency cannot
shorten a transfer whose rate is fixed by the bus. 48 cycles of 1 340 is **3.6%**, and that is the
best case - the head-of-load AR round trip is only partly overlapable, because the second load's own
first beat cannot arrive before its address does.

The `pipe` kernel deserves a note because its blocked count is larger (283, of which 94 behind a
store). §15.49 established that no load waits behind a *store's grant* in the other two kernels; in
`pipe` the software pipeline puts a store in the unit while the next strip's load wants it, so the
store-behind-load exclusion does bind there. But the store's own beats use the same channel, so the
argument is identical: the shared resource is `r_beats + w_beats`, and a second context would move the
same total.

#### 15.67.3 What this supersedes, and the item that replaces it

§15.44.3 wrote that "496 cycles of occupancy plus 244 cycles of ready-load waiting is 44% of the
stream kernel" and §15.49.3 made the load path's own concurrency the next item on that basis. The
occupancy figure stands; the second half does not. **A blocked load is not recoverable time when the
unit it waits for is transferring a beat every cycle**, and the counters now say so directly. The
second load context is therefore not built, and the criterion that would reverse that decision is
written down instead: `r_stall_cyc > 0`, or `r_beat_cyc` well below `load_occ` with the beats not
movable any other way. Neither holds.

What the same measurement puts first instead is the compute path:

| class | ops | latency total | mean | share of `stream` (1 340 cycles) |
| --- | --- | --- | --- | --- |
| compute | 4 | 532 | 133.0 | **39.7%** |
| load | 8 | 312 | 39.0 | 23.3% |
| store | 4 | 192 | 48.0 | 14.3% |
| ready-load waits | - | 148 | - | 11.0% |

Each compute moves 256 binary64 elements over four lanes: 64 granules per lane, and it takes 133
cycles where the lane's design point is one granule per cycle. That is **2.08 cycles per granule per
lane**, or 1.93 elements per cycle machine-wide against a 4.0 theoretical - 48%. `vector_elems=1024
stall=752` says the operand collector's own stall counter accounts for 752 lane-cycles of it, so the
loss is in the lane and not in the queue: the same place §15.43's 32-elements-in-33-cycles single-lane
measurement said was clean when the lane had no neighbour. The next item is therefore the gap between
those two measurements - one lane alone at 1.00 element/cycle, four lanes in the machine at 0.48 - and
it is worth up to 20% of `stream` (266 cycles), eight times the load context this section refuses.

### 15.68 The bank hash aliased whole operations, and half a `vfadd`'s cycles were one collision

§15.67 ended by ranking the compute path first and noting that the operand collector's stall counter
explained 752 lane-cycles of `stream`'s 532 compute cycles while ~0.35 cycles per element were
unattributed. This section finds what both numbers are, fixes one of them, and measures the result:
**`stream` 1 340 → 1 216 cycles**, with `dual` and `pipe` inside 0.3% and 1.4%.

#### 15.68.1 Where a lane's cycles go, counted from the lane

Five counters per lane, read from the lane's own state every cycle, so every busy cycle lands in
exactly one bucket: `retire` an element finished, `stall` a bank grant was denied, `wait` operands
outstanding with no denial, `fpfull` operands ready but the FP queue full, `idle` busy with nothing
requested and nothing retiring. The lane is reached through a genvar in the bench, which is what makes
the hierarchical reference a constant.

Measured on the *first* build, over the whole kernel (256 granules per lane, four computes):

| lane | busy | retire | stall | wait | idle |
| --- | --- | --- | --- | --- | --- |
| 0 | 412 | 256 | 8 | 130 | 18 |
| 1 | 448 | 256 | 44 | 130 | 18 |
| 2 | 484 | 256 | 80 | 130 | 18 |
| 3 | 520 | 256 | 116 | 130 | 18 |

`wait` is *identical* on all four lanes, 130 cycles each, and it is half a cycle per element: the
fixed cost of a request that is never overlapped, not a per-lane accident. `stall` instead steps by
exactly 36 per lane, and **this section does not explain that**. Each lane has a private register file,
so nothing in one lane's banks can deny another's; the lanes are started staggered by the queue's
order, which shifts their busy windows but cannot change how many grants they are denied; and the trace
below shows every lane encountering the same collision. The stair-step is left as an open observation
with a number on it (36 cycles per lane) rather than given a story it has not earned.

#### 15.68.2 The trace: alternate operations run at exactly twice the cost

The lane already carries a per-cycle trace behind `SXRV_TRACE`, and one build with it on names the
mechanism:

| operation | operands (physical) | banks | cycles | per element |
| --- | --- | --- | --- | --- |
| 1 | `s1=33 s2=32 acc=3` | 1, 0, 3 | 70 | **1.09** |
| 2 | `s1=2 s2=1 acc=34` | 2, 1, **2** | 132 | **2.06** |

The slow operation has two operands in one bank - `vs1` and the accumulator - and a pair of operands
that map to one bank can never be granted in the same cycle, on *any* element. It is not an occasional
conflict: it is the operation's cost, doubled, from end to end. Two of the four computes in `stream`
were of this kind, which is where the per-lane stair-step came from: every lane sees the same collision,
and the lanes that finish their share later carry more of it inside their busy window.

The cause is the hash. `bank = (reg + eword) mod BANKS` rotated by the register's **low bits only**, so
any two registers an exact multiple of `BANKS` apart collided permanently - and that is the pairing
renaming produces constantly, because a destination's previous mapping and its sources come from
opposite ends of the pool. The lane bench had a check for this (`L10`) that *required* the stalls: it
was measuring the defect and calling it the cost of aliasing.

#### 15.68.3 The fix, and the check that had to be inverted

`bank = (reg + reg/BANKS + eword) mod BANKS`. The fold keeps the map a bijection - for one register
the `BANKS` ewords of a word group still take `BANKS` distinct banks, and two registers never share a
word group - so no `(bank, offset)` pair is claimed twice, and it costs one shift and one add in the
address decode. Registers less than `BANKS` apart now land in different banks, and registers an exact
multiple apart land in banks that differ by one.

Three test changes, all of them deliberate:

- **`L10` is inverted.** It used to check `perf_stall - stall_before >= 16` for registers `v1`/`v9`;
  it now checks the answer only, and the cost claim moved to where it can be stated exactly. The
  reason is that a lane-level bench *cannot choose its accumulator's bank* - the miniature renamer
  hands out the destination - so a stall count there measures whichever three registers happen to be
  live. That is how the old check passed: it happened to be measuring the defect.
- **`tb_sxrv_vrf_banks` is new** and checks the property at the ports, where registers can be named:
  four consecutive registers grant all four ports; four registers a multiple of `BANKS` apart grant
  all four, and still do sixteen elements later; two sources eight apart plus an accumulator grant
  three; two ports on one register still arbitrate to exactly one. Six checks.
- The element-width bench's *model* of the address rule carries the fold too, so its injectivity proof
  and the RTL cannot drift apart.

The mutation run is what makes the new bench worth its name: revert the hash to `(reg + eword) mod
BANKS` and three of the six checks fail - the three that name registers a multiple of `BANKS` apart -
while the two control checks still pass.

#### 15.68.4 Measured, and what the residual is

| kernel | before | after | change |
| --- | --- | --- | --- |
| stream | 1 340 | **1 216** | **−9.3%** |
| dual | 1 940 | 1 944 | +0.2% |
| pipe | 1 046 | 1 061 | +1.4% |

`stream`'s compute occupancy falls from 532 cycles to 408 and `wait` on lane 0 from 130 to 4: the
unoverlapped-request bubble and the permanent collision were the same defect seen from two sides.
`dual` and `pipe` stay inside the 2% band this project uses for a performance experiment, and they are
reported rather than hidden - `pipe` is 15 cycles *worse*, because a hash is a permutation: it removes
one aliasing class and can create another, and in `pipe` four of the eight operand triples changed
class in the wrong direction.

That is exactly why this is not the end of the item. With three operands and eight banks, *no* hash can
guarantee three distinct banks; the fold removes the class that renaming makes systematic, and the
residual is a coin flip per operation. The trace shows what the real fix is, and it is not a hash at
all: the lane reads `vs1`, `vs2` **and the accumulator on every element**, `req = 111`, even for a
`vfadd` whose `vl` equals `VLMAX` - an operation with no tail to merge and therefore no use for the old
`vd`. Dropping that third read when the tail is empty halves the collision probability, frees the port,
and is the next item; it needs the mask and merge paths to say exactly when the old `vd` is read, which
is why it is specified here rather than patched in.

### 15.69 The third operand was asked for and never used

§15.68 ended by naming the residual: with three operands and eight banks no hash can guarantee three
distinct banks, and the trace showed the lane reading `vs1`, `vs2` **and the accumulator** on every
element - `req = 111` - even for a `vfadd` whose `vl` equals `VLMAX`, an operation with an empty tail
and therefore no use for the old `vd`. This section stops the read, and the kernels say what it was
worth.

#### 15.69.1 When the accumulator is actually used

Two reasons, and the source says so in two places: an accumulating operation (`vfmacc`, where vd is an
addend), and a merge. A merge is an element at or past `vl` under `vta = 0`, which writes the old vd
back, and at SEW 32 a granule whose high half is past `vl`, which assembles that half from the old vd
on the integer path - the FP path strobes only the low half and does not really need it there, but the
predicate asks for it anyway so that one rule covers both paths.

So `acc_needed(granule)` is a function of the operation and of the granule index:
`vfmacc || granule >= vl || (SEW32 && granule's high element >= vl)`.

#### 15.69.2 Two predicates, because one would close a loop

The obvious implementation reads the predicate for "the element this request is for", which is
`issue_next ? elem_next : elem_q`. It does not work: `issue_next` depends on `element_done`, which
depends on `all_here`, which - once an unused operand is treated as present - depends on the
predicate. The first version of this change aborted the lane bench with *"Active region did not
converge"*, which is the simulator's way of reporting exactly that loop.

The split that works:

| predicate | names | used for |
| --- | --- | --- |
| `need_acc_req` | the element the request is for | masking the request (`req[P_ACC]`) |
| `need_acc_cur` | `elem_q`, the element being collected | masking the *requirement* (`opv_now[P_ACC]`) |

`compute_q` is fixed for the operation, so both agree on any given element; the difference is only
which element they name, and that is what keeps the collector acyclic. An operand the operation does
not need is present by definition, or the collector waits forever for a port it deliberately never
enabled.

#### 15.69.3 The check is on the port, not on the clock

`L21` counts cycles in which the module's own `rd_en[P_ACC]` is high, over two operations:

| operation | accumulator reads |
| --- | --- |
| `vfadd`, `vl = VLMAX`, `vta = 0` (empty tail) | **0** |
| `vfadd`, `vl = 5`, `vta = 0` (27 elements merge) | 30 |

and the merged element is compared against the old destination *captured before the run*, with
element 4 compared against the two sources captured the same way - so the check does not encode
another test's data, which is how the first version of it failed.

A timing check was rejected for this: whether a given operation runs at 1.0 or 2.0 cycles per element
depends on which banks its three registers were given, which is a coin flip, and a bench that asserts
on it is asserting on luck. The port count is the property; the cycle count is the consequence, and
the kernels measure that.

#### 15.69.4 Measured

| kernel | before this section | after | against the session's starting point |
| --- | --- | --- | --- |
| stream | 1 216 | 1 216 | 1 340 → **1 216** |
| dual | 1 944 | **1 816** | 1 940 → **1 816** (−6.4%) |
| pipe | 1 061 | **1 046** | 1 046 → **1 046** |

`dual` gains the most: its compute occupancy falls 824 → 696 cycles and lane 0's `wait` 134 → 8, so
the third read was costing it both a bank access and the unoverlapped request that goes with it.
`pipe` returns to its best figure, which the hash change had cost it. `stream` does not move: its two
slow operations were already fixed by the hash, and its remaining collision - lane 3's 116 stall
cycles - is between the *two sources*, which no operand gating can remove.

Across the three kernels the session's two changes are 4 326 → 4 078 cycles (−5.7%), with `make check`
at 1 115 checks and the register-file layout unchanged.

### 15.70 There is no bank conflict left; the stair-step is chaining, and §15.69.4 was wrong

§15.69.4 ended with a sentence that this section retracts: *"its remaining collision - lane 3's 116
stall cycles - is between the two sources, which no operand gating can remove."* That was an
inference from the lane's stall counter, and the counter cannot support it. This section splits the
counter and finds that **every one of those cycles is the readiness frontier, none is a bank denial**.

#### 15.70.1 The counter conflated two events

`sxrv_lane`'s `perf_stall` counts `req & ~rd_gnt`. But `rd_en[P_VS1] = req[0] && src_ok[0]`, where
`src_ok` is the *frontier's* answer for that operand: a read the frontier refuses is never presented
to the register file, so `rd_gnt` is low for a reason that has nothing to do with banks. "The producer
has not written this element yet" and "another port wants this bank" both show up as one number.

Three counters now separate them, all read from the lane every cycle: `front` (`req & ~src_ok`),
`bank` (`req & src_ok & ~rd_gnt`), and `drain` (cycles the drain engine owns all four ports).

#### 15.70.2 The measurement

| kernel | lane | busy | retire | stall (old) | **front** | **bank** | drain |
| --- | --- | --- | --- | --- | --- | --- | --- |
| stream | 0 | 288 | 256 | 8 | **8** | **0** | 0 |
| stream | 3 | 396 | 256 | 116 | **116** | **0** | 0 |
| pipe | 0 | 314 | 256 | 6 | **6** | **0** | 24 |
| pipe | 3 | 393 | 256 | 89 | **89** | **0** | 24 |

`bank` is zero in every lane of both kernels. §15.68's hash fold and §15.69's operand gating removed
the conflicts so completely that the register file now never denies a datapath read. Every cycle the
old counter called a stall is the frontier saying "element not written yet".

#### 15.70.3 What those cycles are, and why removing them would be the regression

They are chaining, doing its job. Two facts make that the only reading:

- the loads fill each lane's slice **one lane per cycle** - a fill port is eight granules for *one*
  lane - so a lane's data arrives later the higher its index, which is the direction of the
  stair-step (8, 44, 80, 116) and of nothing else in the design;
- the compute is dispatched as soon as its producers have *begun*, not when they have finished, so
  the lane that gets its data last spends the most cycles waiting for it - and spends them inside an
  operation that is otherwise finished.

Those are cycles the *kernel* does not pay: the compute does 256 granule-cycles of work and occupies
408, so 152 of its cycles are waiting - and that 152 is `front` 116 plus `wait` 4 plus `idle` 20 on
the slowest lane, i.e. it is exactly the counts above - while the load's 304 cycles are running. The
two overlap; serialising them - waiting for a whole producer before starting the consumer - would make
the kernel longer, not shorter. So the item "remove the remaining stall" is closed as a non-item, and the honest
statement is that the compute path now costs one cycle per element of real work with the overlap on
top.

What is left in `stream` (1 216 cycles) is therefore not the ALU: compute 408 (of which 248 is
overlapped producer wait), load occupancy 304, store occupancy 188, and 20 idle cycles per lane. The
next lever is the memory path again - but not the second load context, which §15.67 priced at 3.6%:
it is the *store drain*, 188 cycles for 128 beats where the bus allows 128, and `pipe`'s 24
drain-owned cycles are the one place a compute and a store genuinely contend for the lane's ports.

### 15.71 Every cycle of the three kernels, in four buckets

§15.70 left the store drain and the cyclic interleaving as candidates, both small. Before starting
either, this section asks the question that should come first and had never been asked in a form with
an answer: **the per-unit occupancy adds up to less than the kernel, so where is the rest?** Four
counters taken from the sequencer and the dispatch ports every cycle, and they partition the kernel
exactly - which is what makes them useful rather than suggestive:

| bucket | meaning |
| --- | --- |
| `scalar` | the queue is empty and no unit is busy: the vector machine has nothing at all |
| `dependent` | entries in the queue, none eligible: the head is waiting for an operand |
| `denied` | an entry was eligible and its unit would not take it |
| `progress` | a dispatch fired |

| kernel | cycles | scalar | dependent | denied | progress |
| --- | --- | --- | --- | --- | --- |
| stream | 1 216 | 432 (36%) | **620 (51%)** | 148 (12%) | 16 |
| dual | 1 816 | 544 (30%) | **696 (38%)** | 552 (30%) | 24 |
| pipe | 1 046 | 509 (49%) | 212 (20%) | 309 (30%) | 16 |

The sums are 1 216 of 1 216, 1 816 of 1 816, 1 046 of 1 046 - a partition, not a sample, and the
counter prints the sum so a future reader can see that it still is one.

#### 15.71.1 What each bucket says, and the two that are left

**`denied` is the memory unit, and it is the number §15.67 priced.** `stream`'s 148 is the same 148
as the "ready-load waits" counter - a load eligible while another load owns the unit. `dual`'s 552
and `pipe`'s 309 are the same thing with more memory work in flight. This bucket is exactly the
second-load-context item, and the reason it stays unbuilt is unchanged: the unit is transferring a
beat in every one of those cycles.

**`dependent` is the dependency chain, and it is the largest bucket in `stream`.** 620 cycles in
which the head entry had operands outstanding: the add waiting for its two loads, the store waiting
for the add. No dispatch change removes this - it is the kernel's critical path - and it is the bucket
that a wider instruction window, more unrolling, or deeper chaining would attack. It is also the
bucket that says the 1i-2p debate is not where the cycles are: even with two dispatches a cycle,
`dual = 0` because there is nothing *eligible* to pair.

**`scalar` is 36-49% of every kernel, and it is not a defect in the vector machine.** It is the
prologue and epilogue: pointer setup, the strip loop's scalar arithmetic, the last store's commit.
§15.54 already measured the *loop body's* scalar share at 0.41% and found 326 of `stream`'s 329 idle
cycles inside the prologue's cold instruction fetch. What this table adds is the size of the whole
thing: **every absolute number in this report's kernel sections carries a 430-510-cycle scalar
prologue**, so `stream`'s four strips of 256 elements cost 784 cycles of vector work, not 1 216.

That last point matters for how every earlier kernel comparison in this report should be read, and it
is worth stating plainly rather than discovered later: a change that leaves the prologue alone can
only move 784 of `stream`'s 1 216 cycles, and the percentages this section and §15.68-§15.70 quote
are percentages of the whole kernel. The loop-body percentages are the ones to compare against an
ideal.

#### 15.71.2 What this leaves, in order

1. **The scalar prologue is now the single largest bucket** and it is not a vector-machine problem:
   432 cycles on `stream`, 544 on `dual`, 509 on `pipe`. Whether it is instruction fetch, pointer
   arithmetic, or the kernel's own structure is a measurement nobody has made on the integrated
   machine, and it is the next one to make.
2. `dependent` next: 620 cycles of dependency wait on a kernel whose whole job is `C = A + B` means
   the strips are not overlapping, which is a queue and scheduling question (`pipe` shows the shape:
   it trades `dependent` for `denied` and comes out 170 cycles ahead).
3. `denied` last, because it is the bus and §15.67 already priced it.

### 15.72 The prologue, measured: 259 cycles before the first fetch, then 4.7 cycles a fetch

§15.71.2 put the `scalar` bucket first on the list - the largest of the four, 36-49% of every kernel -
and said that whether it is instruction fetch, pointer arithmetic or the kernel's own structure had
never been measured on the integrated machine. This section measures it. The bucket splits into two
parts that have nothing to do with each other: a **fixed 259-cycle interval** that all four programs
spend before their first read burst reaches the bus, and a **fetch-limited remainder** at about 4.7
cycles per 16-byte fetch request.

The instrumentation is testbench-only, in `verif/tb_sxrv_soc.sv`, and changes no RTL: the three
kernels are still 1 216, 1 816 and 1 046 cycles, and all four programs still pass (7, 8, 7 and the
smoke program's own checks). It is four measurements:

1. a per-PC retirement histogram, with the cycles between one retirement and the next charged to the
   instruction that finally retires, split into prologue and body by the existing `sc_pro_done_q`;
2. the scalar core's port-0 read bursts, with the cycle each one was accepted, so the fetch timeline
   can be read off the bus instead of inferred;
3. the front end's own view: is it asking (`areq_o.fetch_req`), is a fetch in flight
   (`inflight_valid_q`), is it waiting for a translation (`itlb_waiting`, `rewind`);
4. the same three, split by phase, so a probe never has to guess which regime a number came from.

#### 15.72.1 Four programs, one 259-cycle interval

| program | kernel | prologue | first `areq` | first port-0 burst | first retire | prologue fetches | prologue bursts |
| --- | --- | --- | --- | --- | --- | --- | --- |
| smoke | 567 | 368 | cycle 1, pc 0x8000_0000 | 259 | 268 | 23 | 13 |
| stream | 1 216 | 329 | cycle 1, pc 0x8000_0000 | 259 | 268 | 15 | 8 |
| dual | 1 816 | 338 | cycle 1, pc 0x8000_0000 | 259 | 268 | 17 | 9 |
| pipe | 1 046 | 409 | cycle 1, pc 0x8000_0000 | 259 | 268 | 31 | 16 |

The front end asks for its first fetch one cycle after reset release, at the right address
(0x8000_0000, the boot address), and holds the request high for the rest of the kernel - the `areq`
counter equals the kernel length exactly in all four programs (1 216 of 1 216, 1 816 of 1 816, 1 046
of 1 046, 567 of 567), so the front end is never the reason nothing is happening. Two numbers are
then the same in every program: the first burst is at cycle 259 and the first retirement at cycle
268, and the first burst's address is the boot address in all of them. **A program-independent 259
cycles passes between a front end that is asking and a bus that has not seen the question.**

Where that lands is between the front end's `areq_o` and the memory, i.e. inside the upstream core:
the request path leaves the front end, crosses the MMU's fetch port and CVA6's cache subsystem
(`cva6_hpdcache_subsystem`, `MemSubsystem = MEM_HPDCACHE_AXI`), and only then becomes an AR. The
fetch unit's own translation state is not the cause - `itlb` and `rewind` are **zero in the prologue
of all four programs**, so no fetch waited for a translation and none was thrown away untranslated -
and the port is not the cause either: `blocked` is zero, meaning the memory model never once held an
address the core offered. This section does not claim which of the two remaining blocks owns the 259
cycles. What it does claim is the shape: it is fixed, it is upstream of everything Aurora owns, and
it is 79% of `stream`'s prologue.

#### 15.72.2 What is left of the prologue is fetch, at 4.7 cycles a request

Subtracting the fixed interval from the four prologues leaves 70, 79, 109 and 150 cycles for 15, 17,
23 and 31 fetch requests: 4.7, 4.6, 4.7, 4.8 cycles per request. Four programs, one number. The
retirement table says the same thing in the shape of the individual instructions:

| pc | instruction | cycles charged | note |
| --- | --- | --- | --- |
| 0x8000_0000 | `lui t0, 0x80` | 268 | everything above, charged to the first instruction |
| 0x8000_0010 | `addiw t1, t1, -725` | 6 | second half of the first 16-byte block |
| 0x8000_0028 | `ld t2, 0(t0)` | 10 | reads back the store two instructions earlier |
| 0x8000_0040 | `addiw t1, t1, 1` | 3 | |
| 0x8000_0060 | `beqz t5, fail_vset` | 4 | |
| the other eleven | | 0-6 each | |

`stream`'s prologue is 16 retirements charged 313 cycles, of which 268 is the first instruction and
45 is the other fifteen - an average of three, against a fetch port that answers one request every ten
cycles, and the difference is that one 16-byte fetch carries four instructions. The port-0 timeline
reads 259, 269, 279, 289, (a data burst at 293), 299, 309, 319: a fetch accepted every ten cycles, one
at a time, which is the front end's own rule rather than the memory's (`stall_inflight`, "a new fetch
is issued in the cycle the data of the previous one arrives"), and `inflight` counts 58 of the
prologue's 329 cycles spent waiting for exactly that. Fifteen fetch requests produced seven
instruction bursts, so eight were served without touching the bus.

The eight bursts carry **sixteen beats in total** for the whole prologue. Sixteen beats at the model's
zero latency, on a port that never held the core off, against 326 idle cycles: whatever the prologue
costs, it is not bandwidth, and it is not the memory model. This is also the mechanism §15.54 called
"cold instruction fetch" and left there: the fetch refill is **16 bytes per burst on a 128-byte line**
(`ar_len = 1` on every one of them), so a genuinely cold line is eight serialised round trips and not
one. It does not matter for a kernel that runs for a thousand cycles, which is why it went unnoticed;
it matters for every absolute number this report quotes.

#### 15.72.3 The bucket, corrected: prologue plus tail, not prologue

§15.71.1 said "every absolute number in this report's kernel sections carries a 430-510-cycle scalar
prologue", quoting the `scalar` bucket itself (432 / 544 / 509). That sentence is wrong as written and
this section replaces it: the prologue is 329 / 338 / 409, and the rest of the bucket is the **tail**
after the last vector operation - in program order the `sd` that writes the done flag, the `fence.i`,
the trap loop, and whatever the last store still needs to commit - 103 / 206 / 100 cycles. The tail is program tail, not prologue, and the difference
matters for anyone who tries to remove it: §15.54 and §15.68-§15.70 quote whole-kernel percentages,
and the fraction of a kernel the vector machine can affect is the kernel minus 259 for every program.

| kernel | total | fixed boot | prologue remainder | vector work + body | tail |
| --- | --- | --- | --- | --- | --- |
| stream | 1 216 | 259 | 70 | 784 | 103 |
| dual | 1 816 | 259 | 79 | 1 272 | 206 |
| pipe | 1 046 | 259 | 150 | 637 | 100 |

The `dual` tail is the largest of the three and is the second done-flag store plus the same
`fence.i`; it is also the only one of the three where the epilogue holds vector entries for 208
cycles after the last retirement, which is the last store's commit grant.

#### 15.72.4 What this changes, and what it does not

- **It does not make the prologue smaller.** 259 of it is the upstream core's boot path, which no
  change to the vector machine touches, and the remaining 70 on `stream` is fifteen instructions at
  the fetch port's own rate. The item §15.71.2 ranked first is therefore closed as an attribution and
  not as a defect: there is no Aurora change in it.
- **It does bound every comparison in this report.** `stream`'s four strips cost 784 cycles and its
  prologue 329; a 10% improvement in the vector path is 10% of 784 and 6.4% of 1 216. The percentages
  in §15.68-§15.70 should be read against the fourth column of the table above, not the second.
- **It leaves one question open, deliberately.** The 259 cycles are inside CVA6's
  fetch-to-bus path. Pinning them to the MMU or to the cache subsystem needs a probe on
  `ypb_fetch_req`/`ypb_fetch_rsp` inside the core, which is a diagnostic of the upstream core rather
  than of Aurora; this section states the interval and its two candidate owners and stops there.
- **It does not change throughput work.** The next item in §15.71.2 stands: `dependent` (620 cycles in
  `stream`) is the queue and the strip overlap, and `denied` (148) is the memory unit §15.67 priced.

### 15.73 The `dependent` bucket is not an operand wait: it is the loop's `vsetvli`, held as a fence

§15.71.1 described the `dependent` bucket as "the dependency chain: the add waiting for its two
loads, the store waiting for the add". That description is wrong, and this section replaces it. The
partition counts cycles in which the queue holds entries and none is eligible; it does not say what
the *scalar core* was doing in those cycles, and the answer turns out to be that the core was not
waiting for a vector operand at all - it was stuck on the next iteration's `vsetvli`.

The probe is a histogram of the commit stage's head PC over the `dependent` and `denied` cycles: the
head of the commit stage is the instruction that has not retired, so charging every such cycle to it
names the instruction the whole machine was waiting for. Two tables of 64 PCs each, so a table cannot
silently drop the cycles that would have explained the bucket (the first version used sixteen and lost
265 of `pipe`'s).

| bucket | kernel | cycles | largest head PC | what it is | share |
| --- | --- | --- | --- | --- | --- |
| dependent | stream | 620 | 0x8000_005c | `vsetvli t5, t4, e64, m1, ta, ma` | 463 (75%) |
| dependent | stream | 620 | 0x8000_00a8 | `j 0x8000_00a8` (the trap loop) | 150 (24%) |
| dependent | dual | 696 | 0x8000_0068 | the same `vsetvli` | 521 (75%) |
| dependent | dual | 696 | 0x8000_00c0 | the trap loop | 171 (25%) |
| dependent | pipe | 212 | 0x8000_0140 | the trap loop | 209 (99%) |

Three of the five rows are the same instruction in two programs. In `stream` and `dual`, three
quarters of the bucket is the scalar core parked on the loop's `vsetvli`, and the remaining quarter is
the trap loop after the last store - which is the tail §15.72.3 separated, not a dependency. The
strip's own `vfadd` and `vse64` never appear at all: the head is on the strip's first `vle64` for four
cycles in `stream` and four in `dual`, and on nothing else. The operand waits §15.71.1 named - the add
waiting for its two loads, the store waiting for the add - are worth **zero** cycles in both kernels.

#### 15.73.1 Why a `vsetvli` parks the core

`sxrv_sequencer.sv:406` gives the answer in one line:

```systemverilog
entry_in.is_fence = (dec.op == sxrv_pkg::OP_FENCE_V) || (dec.op == sxrv_pkg::OP_VSETVL);
```

A `vsetvli` enters the VIQ marked as a fence, and the VIQ treats a fence as both ineligible - `if
(ent[i].is_fence) cand[i] = 1'b0`, line 177, because it has no unit to dispatch to - and as the
queue's barrier, so `if (cand[i] && barrier_valid && (age[i] > barrier_age)) cand[i] = 1'b0` (line
182) stops everything younger from dispatching while it waits. The fence itself completes only when it
reaches the head (line 447). One strip therefore runs as: the `vsetvli` enters, it waits for every
older vector operation to finish, it retires, and only then can the strip's two loads be dispatched.
A 197-cycle strip - two loads at a mean of 39 cycles each, 102 of compute, 48 of store - spends
about 115 of those 197 waiting for its own predecessor to drain. Four strips is 463 cycles, 38% of the
kernel, and it is the largest single item in `stream` that Aurora itself owns.

#### 15.73.2 `pipe` is the control experiment, and it was already run

`pipe` computes the same bytes with the `vsetvli` hoisted out of the loop by hand (software
pipelining, §15.55). Its `dependent` bucket is 212 cycles, of which 209 is the trap loop: the parking
is **absent**, and the kernel is 170 cycles faster for it. The measurement therefore has an
independent confirmation built into the benchmark set - the same hardware, the same arithmetic, the
barrier removed by the assembler rather than by the RTL - and it prices the RTL change that follows at
roughly what `pipe` already collects: 400 to 500 cycles on `stream` and `dual`.

#### 15.73.3 What a non-barrier `vsetvli` still has to guarantee

The change is one predicate - a `vsetvl` is not a fence - and it carries three obligations that have
to be discharged before it can be believed:

1. **Younger instructions must read the new configuration.** Today no instruction is ever pushed
   behind a pending `vsetvli` (the barrier forbids it), so the sequencer's speculative `vtype`/`vl`
   path is exercised only in the trivial case. With the barrier gone it becomes load-bearing: a load
   pushed after a pending `vsetvli` must carry the *new* `vl`, and a `vsetvli` that faults or is
   killed must leave the old one in place.
2. **Retirement stays in order.** The CSR write commits at retirement, after every older instruction
   has captured its own snapshot. That is already true (retirement is by age) and has to be shown to
   stay true.
3. **`fence.v` stays a barrier**, and a `vsetvli` must still not be dispatched to a unit: it needs
   `cand[i] = 0` for a different reason than a fence, and the completion rule at line 447 has to cover
   it or it never retires.

The next section measures the change. This section only establishes that the cycles are there, that
they belong to the sequencer's fence rule rather than to the datapath, and that a program which
already avoids the barrier runs 14% faster.

#### 15.73.4 What the `denied` table adds

| kernel | denied | largest head PC | what it is | share |
| --- | --- | --- | --- | --- |
| stream | 148 | 0x8000_005c `vsetvli` | an entry eligible while the core is parked | 71 |
| stream | 148 | 0x8000_0070 `vse64`, 0x8000_006c `vfadd` | the unit was busy | 13, 12 |
| dual | 552 | 0x8000_0068 `vsetvli` | the same overlap | 354 |
| dual | 552 | 0x8000_00c0 trap, 0x8000_0080/84 `vse64` | tail drain, second stream | 68, 27 |
| pipe | 309 | 0x8000_0140 trap | the last store's beats, program already finished | 248 |

Two things follow. The first is that `denied` and `dependent` overlap in wall time: while the core is
parked on a `vsetvli`, an entry that *is* eligible can still be refused by a busy unit, and the
partition charges the cycle to `denied` because that is checked first. The second is that `pipe`'s
`denied` is almost entirely the final drain - 248 of 309 cycles spent in `j self` while the last
store's 128 beats leave - so its 30% "denied" share is not contention and cannot be compared with
`stream`'s 12%. The comparison that is valid is the one §15.72.3 made: kernel minus 259, minus tail.

### 15.74 The barrier was not the critical path: the loop's own `beqz` is

§15.73 measured 463 cycles of `stream` with the scalar core parked on the loop's `vsetvli`, priced
the fix at 400-500 cycles, and §15.73.2 attributed `pipe`'s 14% advantage to the barrier it avoids.
This section implements the fix, measures it, and gets **zero**. The measurement is the valuable part:
the barrier was never on the critical path, and §15.73.2 was wrong about why `pipe` is faster.

#### 15.74.1 The change

Three edits, all of them the ones §15.73.3 said were required:

1. `sxrv_sequencer.sv`: `entry_in.is_fence = (dec.op == OP_FENCE_V)`, so a `vsetvl` no longer marks
   itself a fence. The comment that justified the old line - "until the vector CSR file exists" - no
   longer applies: the file splits `vl`/`vtype` into a speculative copy that advances at accept and an
   architectural copy that advances at retirement, and a `vsetvl` carries the value it commits in its
   own entry. A `vsetvl` issued under `vill` also gets its own exemption from the illegal-instruction
   check, because it is the instruction that *clears* `vill` and it is no longer covered by the fence
   exemption.
2. `sxrv_viq.sv`: a `vsetvl` stays ineligible for dispatch (`is_fence || is_vsetvl`), since it has no
   unit, and completes at the head like a fence - but it sets no barrier.
3. Nothing else. `fence.v` still sets one, and the store-at-head rule, the RAW checks and the `dma.wait`
   gate are untouched.

#### 15.74.2 The measurement: unchanged, down to the cycle

| kernel | before | after | `accepts` before | after |
| --- | --- | --- | --- | --- |
| stream | 1 216 | **1 216** | 20 | 20 |
| dual | 1 816 | **1 816** | 28 | 28 |
| pipe | 1 046 | **1 046** | 17 | 17 |

The bucket tables are identical too: `dependent` 620 with 463 on the `vsetvli` and 150 on the trap
loop, `denied` 148 with the same rows. The unit suite passes - `make check` is **1 115 checks, 0
errors**, `make sim` included - so the change is correct and free, and it buys nothing.

#### 15.74.3 Why, and the correction to §15.73.2

`accepts` is the number that explains it. Twenty acceptances on `stream` is exactly four strips of five
`vsetvl`/`vle64`/`vle64`/`vfadd`/`vse64` instructions: with the barrier gone the core still never
pushed the next strip's loads into the queue while the current strip was in flight. It could not, and
the reason is two instructions into the loop:

```
8000005c:  vsetvli t5, t4, e64, m1, ta, ma
80000060:  beqz    t5, fail_vset
```

The strip-mine's guard reads `t5`, the register the `vsetvli` writes, and CVA6 issues in order: the
branch cannot issue before the `vsetvli`, and the `vsetvli`'s result is produced by the sequencer when
the instruction *retires*, which is in order, which is after the previous strip's four vector
operations. The dependency the core waits on is a **scalar** one, from the configuration
instruction's own result to the branch that checks it, and no change to the VIQ's barrier touches it.
The barrier was a second, redundant obstacle behind the real one.

So §15.73.2's explanation of `pipe` is replaced: `pipe` is 170 cycles faster because hoisting the
`vsetvli` out of the loop removes the barrier *and* the per-iteration `beqz t5` - the scalar dependency
disappears with the instruction - not because it avoids a barrier. The barrier's own price, measured
directly, is now known to be zero.

#### 15.74.4 What the next experiment has to be, and what it risks

The fix that follows is the one this section isolates: a `vsetvli` should produce its **scalar result
at accept**, not at retirement. The value is already computed combinationally there
(`vset_vl_next`), the CSR state is already split, and CV-X-IF has separate result and commit channels,
so the branch behind it could issue immediately. What makes it a change and not a wire is the kill
path: a value written through `x_result` is speculative, a younger instruction's fault can still flush
the `vsetvli` that produced it, and the architectural register file then holds a value no instruction
committed. CVA6 tracks in-flight writes for its own instructions and not for a result the coprocessor
returned; so the experiment needs either a repair action on kill (write the old value back, which
requires the old value to be kept) or a proof that a `vsetvli` whose result has been issued cannot be
killed. Stating it here rather than trying it in passing is deliberate: it is the first change in this
report that would put a speculative value into a *scalar* architectural register, and the mechanism
that undoes it does not exist yet.

The barrier change itself is kept: it is correct, it is free, `make check` covers it, and it removes a
rule whose justification has expired. It is recorded as neutral rather than as an improvement, because
that is what was measured.

### 15.75 The memory model was the limit: latency, read depth, and what a second load context is worth

Every kernel number in this report before this section was measured against a memory model that
accepted **one read per port** and returned its first beat in the cycle after the address handshake.
The second half of that was known - it is why the prologue's fetch costs what it costs. The first half
was not: the HBLSU asks for four bursts per load and the model could only take one address at a time,
so the unit's own outstanding-burst credit (eight) could never be used and every burst paid the full
round trip in series.

This section makes both properties knobs, measures the design at 4 / 28 / 110 / 250 cycles with a read
depth of 1 / 2 / 4 / 8, and separates what the memory costs from what the machine costs. The knobs are
run-time (`+lat=` and `+osd=`) so one build covers the sweep; their defaults are the old model, and the
old numbers reproduce **exactly** - 1 216 / 1 816 / 1 046 with `+lat=0 +osd=1` - which is what makes the
comparison below trustworthy.

#### 15.75.1 The sweep

`stream`, cycles, three kernels' worth of detail in the table after it:

| latency | depth 1 | depth 2 | depth 4 | depth 8 | vs 1 216 |
| --- | --- | --- | --- | --- | --- |
| 0 | 1 216 | - | **1 126** | 1 126 | 0.93 |
| 4 | 1 372 | 1 264 | 1 194 | 1 194 | 0.98 |
| 28 | 2 332 | 1 816 | 1 602 | 1 602 | 1.32 |
| 110 | 5 612 | 3 702 | 2 996 | 2 996 | 2.46 |
| 250 | 11 212 | 6 922 | 5 376 | 5 376 | 4.42 |

| latency (depth 4) | stream | dual | pipe | load wait | denied | prologue |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | 1 126 | 1 716 | 1 002 | 0 | 136 / 452 / 281 | 329 |
| 4 | 1 194 | 1 780 | 1 094 | 8 | 152 / 484 / 295 | 357 |
| 28 | 1 602 | 2 164 | 1 646 | 200 | 248 / 676 / 407 | 525 |
| 110 | 2 996 | 3 476 | 3 532 | 856 | 576 / 1 332 / 817 | 1 099 |
| 250 | 5 376 | 5 854 | 6 752 | 1 976 | 1 136 / 2 452 / 1 517 | 2 079 |

Every cell passes its checks; the kernels stay byte-exact throughout.

#### 15.75.2 Four things the sweep says

1. **The single-read model was a limit, and it was hiding 5-9%.** At zero latency, allowing four reads
   in flight makes `stream` 1 216 -> 1 126, `dual` 1 816 -> 1 716, `pipe` 1 046 -> 1 002 with identical
   bytes: the HBLSU's four bursts per load were being served one after another by a model that could
   hold one. So the headline numbers of this report are *pessimistic by 5-9% on the load path*, and the
   correction is a property of the model, not of any RTL change since. §15.75.6 records the decision.
2. **Depth saturates at four.** Depth 4 and depth 8 are identical in **every one of the twelve cells**,
   at every latency: with eight slots available the unit still never has more than four reads
   outstanding. That is the HBLSU's real memory-level parallelism today, and it is a property of the
   unit rather than of the bus.
3. **At real latency the machine is latency-bound, not bandwidth-bound.** Per completed load at depth 4
   the unit occupies 145 cycles at 110 and 285 at 250, against a prediction of latency + beats = 142 and
   282: one latency per load plus its 32 beats, i.e. all four of its bursts overlapped. The load's
   `wait` phase - the unit holding the bus with nothing to transfer - goes from 0 at zero latency to
   1 976 cycles on `stream` at 250.
4. **The second load context is worth exactly the load's `wait` phase, and that phase is zero at zero
   latency.** At `+lat=0` the unit transfers a beat in every cycle it owns, `denied` is 136 with `wait`
   = 0, and a second context has nothing to recover - which is the finding §15.67 refused the module on,
   and it stands *there*. At 110 cycles it is 576 / 1 332 / 817 cycles of idle bus on the three kernels
   and at 250 it is 1 136 / 2 452 / 1 517: on `stream` that is 21% of the kernel, on `dual` 42%.

#### 15.75.3 What this does to the earlier refusal

The refusal of a second load context in §15.67 was correct for the machine it was measured on and wrong
as a general design statement, and this section is the correction: **the value of a second memory
context is a function of the memory latency, and the zero-latency point is the one where it is zero.**
The right form of the item is the one §15.75.2 measures - a threshold. With the numbers above the
threshold is between 4 and 28 cycles of latency: below it a second context recovers nothing, above it,
it recovers the `wait` phase, which is a fifth to two fifths of these kernels.

That does not make it the next thing to build. §15.75.2's fourth point matters more: at 110 cycles the
prologue alone is 1 099 cycles of `stream`'s 2 996, because each 16-byte fetch pays a full latency, and
no scheduling change fixes that. The next experiment is therefore the one the review asked for second:
**kernel length, 1K / 4K / 16K / 64K**, so that the fixed cost and the steady-state rate separate and
the multi-context decision is made against a rate rather than against a total.

#### 15.75.4 A caveat on the model, stated rather than buried

`+osd=` is a knob on a testbench model, not a claim about a DRAM controller. It models *how many reads
the port can hold*, and the useful thing it establishes is the sensitivity of the machine to that
number. A real controller has far more than four in flight and adds bank and refresh behaviour this
model does not have; what transfers is the shape - zero-latency hides the load path, and the load path
is where the next factor of two is at realistic latency.

#### 15.75.5 Scoreboard capacity becomes a derived constraint

The review asked for the live-set bound to be structural rather than per-cycle. It is now: the size of
each lane's readiness table is
`sxrv_pkg::GRP_LIVE_SLOTS = VIQ_DEPTH + 2 * DISP_PORTS` (20 at the current 16-deep queue), the lane
instantiates it with `NSLOT = GRP_LIVE_SLOTS` and passes `PRODUCERS_MAX = VIQ_DEPTH`, and
`sxrv_groupscore` refuses at time zero if `NSLOT` cannot hold that many producers plus the one slot a
just-finished producer occupies for a cycle:

```systemverilog
  initial if ((PRODUCERS_MAX != 0) && (SLOTS < PRODUCERS_MAX + 1))
    $fatal(1, "sxrv_groupscore: %0d slots cannot track %0d live producers plus a pending free", ...);
```

A design point that raises the queue depth now raises the table with it, and a hand-written
instantiation that under-sizes it fails at t=0 rather than losing a frontier at cycle 40 000. The
per-cycle `$fatal` on slot exhaustion stays as the backstop. The area ledger does not move - its
per-lane row is a formula, not a re-synthesis - so this section does not claim a measured area, only a
corrected constraint.

#### 15.75.6 The decision this forces

Two models, two sets of numbers, and neither is wrong: the single-read model is what every earlier
section measured, and the four-deep model is what the hardware asks for. Rather than restate a
hundred figures, the rule from here is:

* the **canonical** model is `+lat=0 +osd=4`, the zero-latency read path at the depth the HBLSU
  actually uses, and new kernel numbers are quoted against it;
* a figure measured on the single-read model keeps its value and is marked `d1` where the distinction
  matters - `stream` is 1 216 `d1` and 1 126 canonical, `dual` 1 816 `d1` and 1 716, `pipe` 1 046 `d1`
  and 1 002;
* the defaults stay at `osd=1` in the testbench, so `make soc-stream` still reproduces the `d1` column
  exactly and no earlier table in this report silently changes meaning;
* the sweep is reproducible in either direction with one build, which is the property the run-time
  knobs were added for.

The headline numbers in `README.md` are quoted with both, so a reader who compares this report against
its own predecessors can see which model each figure came from.

### 15.76 Kernel length: T(N) = 337 + 0.772 N, and the strip's own serialisation is two thirds of it

Every kernel number in this report is one length. 1 216 cycles for 1 024 elements mixes a fixed cost
with a rate, and a change that shortens the fixed part looks like a throughput improvement. This
section separates them: the same loop at 1K / 4K / 16K / 64K elements, from **one source**, four
images, built by `make soc-prog-len`, run by `make soc-len`.

The source is `verif/toolchain/soc/soc_len.S`: `soc_stream.S` with the four constants a length sweep
varies - elements per strip, strip count, and the three array bases - lifted into preprocessor macros,
so the four images differ in nothing else. Built with no `-D` it must reproduce `soc_stream.hex` byte
for byte, and `make soc-prog-len` fails if it does not; the 1K point below is therefore literally the
program every earlier kernel section measured. Bases move with the length (32 KiB arrays at 4K,
128 KiB at 16K, 512 KiB at 64K, all inside the model's 16 MiB) because the arrays have to fit, and
nothing in this machine depends on where they are: the vector side goes through no cache and no TLB.

#### 15.76.1 The result

| N | cycles | elements/cycle | per strip (256) | `dependent` | `denied` | `scalar` |
| --- | --- | --- | --- | --- | --- | --- |
| 1 024 | 1 126 | 0.909 | 281.5 | 532 | 136 | 442 |
| 4 096 | 3 498 | 1.170 | 218.6 | 2 128 | 544 | 762 |
| 16 384 | 12 982 | 1.262 | 202.8 | 8 512 | 2 176 | 2 038 |
| 65 536 | 50 916 | 1.287 | 198.9 | 34 048 | 8 704 | 7 140 |

A least-squares fit over the four points:

```
T(N) = 336.5 + 0.77179 N          (rate 1.296 elements/cycle)
```

and the residuals are the point: **+0.8, +0.3, +0.6 and +0.2 cycles** across a 64x range of N. The
machine is affine in the kernel length to under one cycle, so "fixed cost" and "steady-state rate" are
not a modelling choice here - they are what the hardware does.

At the 110-cycle memory latency of §15.75, three points (4K, 16K, 64K):

```
T(N) = 1345 + 1.629 N             (rate 0.614 elements/cycle, residuals -11, +13, -3)
```

#### 15.76.2 What the rate is made of

The 64K column is steady state, so its per-strip numbers are the ones to fix. A strip is 199 cycles:

| part | cycles per strip | share | what it is |
| --- | --- | --- | --- |
| `dependent` | 133.0 | 67% | the next strip waiting for this one (§15.74: the `vsetvli`, and the `beqz` that reads it) |
| `denied` | 34.0 | 17% | a ready load behind the load that owns the unit (§15.67) |
| `scalar` | 27.9 | 14% | the queue empty: the core between strips |
| `progress` | 4.0 | 2% | the four dispatches |

Two thirds of the steady state is the per-strip serialisation §15.74 isolated on a 4-strip kernel and
could not price beyond 463 cycles. At 256 strips it is 34 048 cycles, and it is the same mechanism: the
`vsetvli` at the head of each strip retires only after the previous strip's four operations, and the
`beqz` behind it needs that result before the next strip can issue. That is what 133 cycles a strip
buys - and the asymptote of 1.296 elements/cycle, 32% of the four lanes' 4/cycle, is what it costs.

#### 15.76.3 What this changes about every earlier comparison

- **The fixed cost is small.** 337 cycles of 50 916 is 0.7% at 64K. The 259-cycle boot interval and
  the 329-cycle prologue that §15.72 measured are real, and they matter at 1K (30% of the kernel) and
  not at all at 16K and above.
- **Short kernels overstate the cost of changes and understate the rate.** 1K runs at 0.909
  elements/cycle and 64K at 1.287: the same machine, a 42% difference, entirely length. Any future
  comparison of two RTL variants should be made at 16K or larger, or quote the fitted rate.
- **The asymptote is the number to publish.** 1.296 elements/cycle at 4 lanes is 32.4% of the lanes'
  4/cycle. The "two elements per cycle in the steady state" §15.55 quotes for the pipelined kernel is a
  different quantity - a per-strip rate inside a 1 024-element kernel, start-up excluded by hand -
  and is 1.55x this asymptote; both are true, and the fitted one is the one to compare designs with.
- **At 110 cycles of latency the rate drops to 0.614** and the start-up rises to 1 345, so the
  memory-latency effect of §15.75 does not wash out with length - it is a rate, not a fixed cost, and
  the base is right to keep it as a first-class parameter.

#### 15.76.4 Reproducing it

```
make soc-prog-len     # four images, and the 1K byte-for-byte check against soc_stream.hex
make soc-len          # four runs at the canonical model (zero latency, four-deep read path)
```

`+n=` sets the element count the testbench fills and checks, `+abase/+bbase/+cbase` the array bases the
image was built with, and every point compares every element of C against `3i`; all four pass with 7
checks each.

### 15.77 The 259 cycles are a 256-cycle I-cache gate: the review's hypothesis, located

§15.72 measured a program-independent 259 cycles between a front end that asks for its first fetch at
cycle 1 and the first read burst on the bus. The review proposed the cause - an I-cache reset
initialisation, a tag/valid array walk, the HPDcache handshake, or an MMU-to-cache ready gate - and
suggested that a number this stable "looks like a 256-entry initialisation plus a few state
transitions". This section tests the four candidates and finds the third, with the number the review
guessed.

Four probes, all read-only, all printed by both the loop and the smoke program:

| probe | stream | smoke | what it excludes |
| --- | --- | --- | --- |
| front end's `areq_o.fetch_req` | first at 1, high 1 216 of 1 216 cycles | first at 1, high 567 of 567 | the front end |
| MMU `fetch_arsp.fetch_valid` | first at **1**, 0 cycles offered-unanswered | first at 1, 0 | the MMU, and the translation |
| I-cache flush | **1 cycle** | 1 cycle | the flush |
| I-cache `core_req_ready_o` | first at **256** | first at **256** | the I-cache |
| I-cache miss request, bus AR | 259 | 259 | - |

The translation answers in the same cycle it is offered, in every cycle of both programs: the MMU is
not in this at all, and neither is the ITLB (`itlb` and `rewind` were already zero in §15.72.1). The
I-cache is flushed for exactly one cycle. What the numbers leave is one block, and the block says it
itself: the I-cache does not accept its first request until **cycle 256**, and the miss request follows
three cycles later, which is the handshake from the accept to the bus.

So the decomposition of the 259 is:

```
  256  the I-cache is not accepting requests at all           (CVA6 / HPDcache)
   +3  accept, tag lookup misses, miss request, bus handshake  (CVA6 / HPDcache)
= 259  measured                                                (§15.72)
```

**The review's hypothesis is confirmed in the only form that matters for the design: the number is 256,
it is the same in both programs, and it lives in the I-cache's readiness rather than in a per-request
cost.** What is *not* identified is which of the cache's own initialisation sequences spends the 256
cycles - it is a directory flush walk, a directory initialisation or a configuration counter, and the
distinction is CVA6-internal and does not change anything Aurora does. Naming it would need probes
inside `hpdcache`, and this section stops at the block boundary deliberately.

#### 15.77.1 What it does to the fitted start-up

§15.76 fitted the start-up at 337 cycles and called it "fixed cost". With this measurement it splits:

| part | cycles | owner |
| --- | --- | --- |
| I-cache initialisation gate | 256 | CVA6 / HPDcache |
| everything Aurora does before its first vector operation, plus the tail | 81 | Aurora and the program |

So **76% of the start-up is the core's cache, and 24% is the vector machine's own prologue**, and the
figure that matters for Aurora's start-up work is the 81, not the 337. A longer kernel does not change
either number, which is why §15.76.3 could say the fixed cost is 0.7% of a 64K kernel - and at 1K it is
30%, of which 23 points belong to the core.

The 256 also gives the SoC a target it does not currently take: the testbench releases reset and the
core spends 256 cycles before it will accept an instruction. A program cannot avoid it, a larger kernel
amortises it, and only a change inside CVA6 (or a cache configuration that initialises faster) removes
it. It is recorded here as measured and outside Aurora's remit, rather than listed as a pending
optimisation.

#### 15.77.2 Reproducing it

Both kernels print the four lines; no rebuild-specific flag is needed:

```
fetch: areq cycles=1216, first areq at 1 for pc=0000000080000000, vaddr changes=304
fetch: icache flush cycles=1, first miss request at 259, first subsystem req at 259
fetch: translation offered at 1 (1216 cycles), answered at 1, 0 cycles offered-unanswered
fetch: icache req_ready first at 256, 279 cycles with a request and no ready
```

The last number is larger than 256 because the I-cache serves one fetch at a time and refuses the next
while a miss is in flight - that is its normal backpressure, and §15.72.2 measured what it costs (4.7
cycles per fetch request).

### 15.78 The store drain, and the interleaving question re-measured before writing any RTL

Two items from the review remain open and are both cheap to close with the machine as it now stands: the
store's 188 cycles against 128 beats, and whether the element-to-lane mapping should be parameterised.
The second turns out to depend on the first being understood, and the answer to it changes the plan.

#### 15.78.1 A store is 47.00 cycles at every length; 15 of them are protocol

The 188 cycles for 128 beats in the 1K kernel is exactly `47.00` per store, and the same number comes
back at every length - 188/4, 752/16, 3 008/64, 12 032/256 - so it is a per-operation cost, not a per-kernel
one, and it does not amortise:

| part | cycles per store | what it is |
| --- | --- | --- |
| beats | 32.00 | the payload: 256 elements at 8 per 512-bit beat |
| AW | 4.00 | one address handshake per lane burst |
| B | 4.00 | one write response per lane burst |
| drain | 1.00 | VRF read grants to feed the write buffer |
| quiet | 6.00 | 1 cycle of commit-grant hold (`store_hold` = 1 per store) and 5 of setup/teardown |
| **total** | **47.00** | 68% bus utilisation inside a store |

The load, for the same payload, is **35.00** (1 head + 32 beats + 1 fill + 1 quiet): one address per
lane and no response to wait for.

The payload is the only part that moves. At a 64-element strip - 8 beats, all in lane 0 - a store is
**14.00** cycles and a load **11.00**, so the fixed part is 15 cycles of protocol and setup whatever the
store carries: 32% of a full store, 43% of an eight-beat one. That is the sense in which the overhead
does not amortise - neither in kernel length (same 47.00 at 1K and at 64K) nor in strip length (it is a
larger fraction the shorter the store).

For the same payload a store costs 1.34x a load, and the whole difference is per-burst protocol - 8
cycles of AW and B for four lane runs - plus 6 of setup. Nothing here is bandwidth: `wstall`
and `starve` are zero at every length, and the drain is 1 cycle per store because the write buffer is
deep enough.

**Correction (15.79.2-15.79.3).** The attribution below is superseded: the model's write channel gated
a new address on its single response register and could not accept one until the previous burst's last
beat had reached the array, so 3 of these 15 cycles were the testbench's and 4 more are the same
coupling seen from the other side. Measured, a store is 44 with a buffered responder, and the core is
readier than the slave throughout.

What would take the 15 cycles out is overlapping one store's AW and B with the next store's beats, which
needs a second store context. §15.67 refused exactly that on a measurement of 0.2-0.3% of a 1K kernel,
and this section puts the right number on it: **the overhead is 15 x 256 = 3 840 cycles, 7.5% of a 64K
kernel**, and the part that a second context recovers without touching the protocol (the commit-grant
hold) is 1 per store, 0.5%. So the refusal stands for the reason it was made - the wait for a grant is
negligible - but the *protocol* overhead it did not price is 7.5%, and that is a different module
(AW/B pipelining against the write buffer) from the one that was refused.

#### 15.78.2 The chaining motive for interleaving is gone; the short-vector motive is real and small

Two measurements decide it.

**Lane arrival skew was the memory model, not the mapping.** §15.70 measured a stair-step of 36 cycles
per lane (8 / 44 / 80 / 116 of `front`) and attributed it to block-interleaved fill. At the four-deep
read path of §15.75 it is **8 / 12 / 16 / 20**: the step is 4 cycles, which is exactly the beat rotation
the arbiter imposes when four lanes' bursts are served round-robin. Element- or beat-granular
interleaving does not change that rotation - each lane still waits its turn for its first beat - so the
motive the earlier sections gave for re-interleaving, "the consumer waits longer the higher its lane
index", was 82% the single-read model and the remaining 18% is not addressable by the mapping.

**What interleaving does buy is lane utilisation at short vl**, and that is dramatic where it applies:

| kernel | cycles | elements/cycle | lanes busy |
| --- | --- | --- | --- |
| 1 024 elements, 4 strips of 256 (VLMAX) | 1 126 | 0.909 | all four, 256 each |
| 1 024 elements, 16 strips of 64 | **2 260** | **0.453** | **lane 0 only** |

Same elements, same instructions, half the throughput and three lanes dark, because with
`ELEMS_PER_LANE = 64` a strip of 64 elements lives entirely in lane 0. That is the cost the review was
pointing at, and it is 2.0x.

**What it would cost to fix.** With granularity `G` elements per run, a lane's elements are
`e / (G * LANES) * G + e % G` and its memory runs are `G` elements strided by `G * LANES`:

| G | address bursts per 256-element VTCM load | beats per burst | lane utilisation at vl = 64 |
| --- | --- | --- | --- |
| 64 (block, today) | 4 | 8 | 1 of 4 lanes |
| 32 | 8 | 4 | 2 of 4 |
| 8 (beat) | 32 | 1 | 4 of 4 |
| 4 | 64 | 1 | 4 of 4 |
| 1 | 256 | 1 | 4 of 4 |

So the granularity knob trades lane utilisation against address round trips, and the trade is only
attractive when the load is not the limit. At the 110-cycle latency of §15.75, `G = 8` turns a
256-element load's four 8-beat bursts into thirty-two 1-beat bursts - eight rounds of four instead of
one - which is 8 x 110 = 880 cycles of latency for a strip whose whole vector work is 199. At zero
latency it is free, and the short-vl win is real but this machine only meets a short strip once per
strip-mine: the last strip of a 64K kernel is 1 of 256, 0.4%.

**Conclusion, and the plan.** Block interleaving is the right mapping for this machine as it is
measured: at VLMAX every lane already works and the burst length is maximal, which is what the target
workload (long, strip-mined vectors) needs. `INTERLEAVE_G` would be a large change - the HBLSU's two
address computations, the lane's fill and drain element numbering, the mask unit's packed-bit slicing
and the tail-copy index space - and its measured prize today is a 2.0x on a strip shape that is 0.4% of
the kernel, at the cost of 8x the address bursts in the shape that is 99.6%. It is **not implemented**,
and the condition that would reopen it is written down: a kernel whose strips are habitually short (a
masked or variable-length workload, where `vl` is data-dependent) or a memory latency low enough that
thirty-two single-beat bursts cost what four eight-beat bursts do. Both are measurable with the targets
this report already has, and neither is true of the benchmark set as it stands.

`make soc-len-short` reproduces the short-strip point; the image is built by `make soc-prog-len` from
the same source as the four length points.

### 15.79 The store's overhead is the memory's, not the core's: a cycle-level timeline

§15.78.1 priced a store's non-payload cycles at 15 and named "AW/B pipelined against the write buffer" as
the module that would remove them. Two things were missing to decide that: in what *order* the 47 cycles
fall, and how much of the order the memory model imposes rather than the core. Both are now measured, and
the answer changes the conclusion: **the store has no recoverable cycle inside the core.**

The testbench grew two instruments, neither of which changes behaviour. `+sttrace` records, per cycle, which
of the seven store buckets the operation is in and prints the sequence for the first four stores, so the
residual "6 quiet cycles" becomes a visible position in a sequence. `+bslots=` sets how many write responses
`sxrv_soc_mem`'s port may hold: one is the single response register every earlier number was measured
against, and it gated the whole write channel - a new address could not be accepted while a response was
outstanding. Default 1, so `+bslots` absent reproduces the old model exactly, the same convention
§15.75.6 used for `+osd`.

#### 15.79.1 The timeline: 32 beats, four addresses, four waits

One 256-element store, 1K kernel, `+osd=4`, first four stores identical:

```
+bslots=1  T = 47   .dAbbbbbbbb.RAbbbbbbbb.RAbbbbbbbb.RAbbbbbbbb.R.
+bslots=4  T = 44   .dAbbbbbbbb.Abbbbbbbb.Abbbbbbbb.Abbbbbbbb.R.
```

`A` is an accepted AW, `b` a write beat, `d` a drain grant, `R` a write response, `.` a cycle in which none of
those happened; the string is one store, one character per cycle, from the cycle it takes the memory unit to
the cycle it gives it up. Every character is one cycle of the operation owning the memory unit; the counts are exactly
the bucket totals (`aw=4, beat=32, drain=1, bres=4 or 1, quiet=6`), which is what makes the picture
trustworthy rather than illustrative.

Read off the timeline:

| cycles | what | whose |
| --- | --- | --- |
| 32 | the payload, 4 bursts of 8 beats | the operation |
| 4 | one AW per lane burst | the operation - four bursts need four addresses |
| 1 | the VRF read that fills the first beat | the drain port |
| 3 | one cycle between each burst's last beat and the next AW, three of the four | **the memory model** |
| 1 | the write response | protocol |
| 2 | one set-up cycle before the first address, one after the last response | protocol |
| 0-3 | extra write responses inside the window | **the memory model's `+bslots=1`** |

The four cycles in bold are the finding. At the last beat of a burst the core is not idle and not waiting for
anything of its own: this round removed the `W_IDLE` turn that used to sit there (`w_gnt` already knows the
next lane at that moment, since a lane's `st_aw_done` is set when its own address is accepted), and the
timeline did not move by one cycle - 1 117 either way. What holds the next address is `aw_ready`, which
`sxrv_soc_mem` lowers until the *previous* burst's last beat has been written into the array, one cycle after
it left the bus. A slave that decouples AW from W - which any interconnect with a write buffer does - would
take that address immediately and the same beats would follow. So the cycle is the model's, and the core was
already asking in the first cycle the model allowed.

#### 15.79.2 A buffered responder is worth 1.5% of a 64K kernel

With `bslots=1` the four points come back **1 126 / 3 498 / 12 982 / 50 916**, the same numbers §15.76
published, and a store is 47.00 at every one of them - so the rewritten B path is bit-compatible with the
single register it replaced when asked to be. With `bslots=4`:

| N | cycles | elements/cycle | store | load |
| --- | --- | --- | --- | --- |
| 1 024 | 1 117 | 0.916 | 44.00 | 35.00 |
| 4 096 | 3 453 | 1.186 | 44.00 | 35.00 |
| 16 384 | 12 793 | 1.280 | 44.00 | 35.00 |
| 65 536 | **50 151** | **1.306** | 44.00 | 35.00 |

The fit is **T(N) = 339.5 + 0.76007 N** with residuals of -0.8, +0.3, +0.6, -0.2 cycles, so the corrected
steady state is **1.316 elements/cycle** (32.9% of four lanes) and the start-up is 340 - the 256-cycle
I-cache gate of §15.77 plus 84 of prologue and tail. The three cycles a store loses to the single response
register cost 3 x 256 = 768 cycles at 64K against the 765 measured, which is the whole of the difference.

`+bslots=4` is the canonical write path from here; the defaults stay at 1 so every table before this section
still means what it said.

#### 15.79.3 What this corrects

§15.78.1 said "15 of them are protocol" and pointed at a core-side module. The decomposition is:

| share | cycles/store | of which addressable | by what |
| --- | --- | --- | --- |
| single response register | 3 | yes | the model, done here |
| slave write-completion lag | 4 | yes | the model decoupling AW from W |
| four addresses + one drain + three set-up | 8 | no | four bursts need four addresses |

so of the 7.5%-of-64K figure in §15.78.1, **1.5% was the testbench's** and is now gone, **2% is the
testbench's still** (the AW coupling), and the remaining ~4% is the structure of a 256-element store as four
lane bursts - which is not a defect and would not be removed by any change to the core. The store's share of
a 64K kernel is 22.5% against the load's 35.7%, and its overhead over its own payload is 12 cycles in 44.

The `W_IDLE` removal is kept, as §15.74's `vsetvl` change was kept: correct, free, and measured neutral. It
buys nothing against this model and it is what would let the core use a slave that answers `aw_ready` in the
cycle the burst's last beat leaves the bus - worth 4 cycles a store, 2% of a 64K kernel, if the model is ever
given a second address context. That is the open item this section leaves: **`sxrv_soc_mem` has one address
context and one array write per cycle, and a store measured against it cannot be better than 44.** Every
store number in this report, including §15.78.1's, is against that slave.

Verified for this section: `make check` **1 115 checks / 0 errors** (the HBLSU's 203 pass at `ST_FIFO` 2, 4 and
8 with the `W_IDLE` turn removed), `make lint` clean, `make soc-elab` elaborates, and the four length points
and the 1K MD5-equivalent array checks pass at both `+bslots` settings with `checks=7 errors=0`. The area
ledger is unchanged in kind - the change removes a state encoding, not logic - and `make area` was re-run to
confirm it still passes.

### 15.80 The FMA's latency: a parameter that did nothing, and one that does

M2's FMA row has said "II = 1 simulated, physical pipeline not implemented" since the cvfpu path was built,
and the wrapper's credit rule was written for the day the unit had a latency: *queued + in flight ≤ depth*,
with `inflight_q` counting the interval between an acceptance and its result. That day had never been
measured. This section measures it, and finds that the parameter meant to provide the latency is inert.

#### 15.80.1 `PIPE_REGS` is silently elided

The wrapper passes fpnew its implementation as a packed struct whose `PipeRegs` field is an array of arrays
(`opgrp_fmt_unsigned_t`), and it was written the obvious way:

```systemverilog
PipeRegs: '{default: PIPE_REGS},
```

Presenting one operation to two instances - one with `PIPE_REGS = 0`, one with `PIPE_REGS = 2` - and counting
cycles from acceptance to a visible result gives **1 cycle for both**. The parameter reaches nothing: a flat
`'{default: ...}` on a nested packed array is accepted and elided.

Written out per operation group, it is not elided, and the consequences are visible in the elaborate log:

```
%Error-BLKANDNBLK: deps/cva6/core/cvfpu/src/fpnew_fma_multi.sv:132:65: Unsupported: Blocked and
  non-blocking assignments to same variable:
  ...i_fpnew_fma_multi.inp_pipe_valid_q
```

so fpnew's own input registers do elaborate once the default is spelled out - and this simulator cannot
compile them. Both facts are worth having, because between them they close the question: **a latency inside
fpnew is neither provided by the flat form nor simulatable in the explicit one**, on Verilator 5.032. The
wrapper keeps the flat form (so synthesis sees `PIPE_REGS` if a flow can elaborate it) and states the
limitation where the parameter is declared.

#### 15.80.2 The latency goes where it can be simulated

`OUT_STAGES` (0-3, default 0) is a register chain between fpnew's result and the output FIFO: one register
per stage, carrying a valid bit, the result and the five status bits, cleared by `flush_i`. The credit rule
moved with it - `inflight_q` now counts from acceptance to *FIFO entry*, so the stages are inside the same
invariant and no depth of pipeline can overflow the four-entry buffer:

$$\text{fifo\_count} + \text{inflight} \le \text{FIFO\_DEPTH}$$

Measured on the same bench, one operation at a time, then a 40-cycle burst:

| configuration | accept-to-result | burst accepted/returned | worst outstanding | checks |
| --- | --- | --- | --- | --- |
| `OUT_STAGES = 0` (shipped) | **1 cycle** | 40 / 40 | 0 | 42 |
| `OUT_STAGES = 2` | **3 cycles** | 40 / 40 | **2** | 42 |

Three things follow. The latency is real and parametrised - two stages cost exactly two cycles, so a 1.6 GHz
FP64 FMA with a 2-3 cycle latency is now representable in RTL rather than in a comment. Initiation interval
is unchanged: 40 operations accepted in 40 cycles with two stages, so the pipeline buys latency without
touching throughput, which is what the 102.4 GFLOPS arithmetic at 32 lanes and 1.6 GHz assumes. And the
credit is now non-vacuous - "worst outstanding 2" is a measurement that could not have been made before,
because with no stages there is nothing in flight to count.

#### 15.80.3 Two measurement bugs this section had to fix first

Both were in the bench, not the unit, and both are recorded because they are exactly the kind of error that
makes a wrong number look like a finding.

* **Sampling after the clock edge.** The burst loop read `pl_ready && valid` at `posedge + 1`, which sees the
  cycle that just ended: it counted 40 acceptances and 41 results for a unit that had produced 40 of each.
  Sampling mid-cycle (`@(negedge clk)`) gives 40/40. This is also why an earlier version of this bench
  reported "worst outstanding = 0", which was read at the time as "fpnew honours nothing" - it was the
  sampler, not the pipeline.
* **A stale result in the burst window.** With two stages, the last vectors of the preceding test are still
  in the chain when the burst starts, and their results are not the burst's operands. Eight idle cycles
  before the burst drains them.

The verification for this section is `make sim-fpu`: FMA bench **42 checks / 0 errors**, lane **55 / 0**,
core **41 / 0**, all three against the real cvfpu. Because the shipped configuration is `OUT_STAGES = 0`, the
rest of the machine had to be shown unchanged, and is: `make check` **1 115 / 0** (the same total as section
15.79), `make lint` clean, `make area` PASS at 552 / 1 188 kGE, and the SoC kernels byte-identical at
**1 216 / 1 816 / 1 046** for `stream` / `dual` / `pipe` and **1 126** and **50 916** for the 1K and 64K length
points (1 117 / 50 151 at `+bslots=4`), each with `errors=0`.

### 15.81 The VRF in flops: the ledger's number is an SRAM number, and now there is a measured alternative

The area ledger has carried `sxrv/vrf_per_lane = 196 kGE` since Phase 1, described as "16 KB of 1R1W
storage (118) plus three extra read decoders and output muxes per bank (~26 each)". It is the largest single
row in the execution budget and it has never been measured, because the block flow cannot map it: at the
baseline geometry one lane is 128 kbit of registers behind four read ports and a bank hash, and yosys does not
finish the equivalent of 32 kbit in any reasonable time on two cores. That is why the row is a formula.

`ppa/flows/vrf_area.py` (`make ppa-vrf`) measures the same RTL at geometries that do map - eight points from
2 kbit to 16 kbit - and the design of the sweep is what makes the result usable. Storage is varied over an 8x
range while the read ports (1/2/4) and banks (2/4/8) are varied independently, and the cost of the storage
itself does not need to be fitted at all: one sky130 `dfxtp_1` is 20.0192 µm² against a NAND2's 3.7536, so a
stored bit is **5.33 GE**, and every measured array splits into "the flops" and "everything that makes them a
register file".

| geometry (per lane) | bits | banks | read ports | kGE | kGE/kbit | flops | their cost | the rest |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 4 × 8 × 64 | 2 048 | 2 | 4 | 43.6 | 21.8 | 2 568 | 13.7 | 29.9 |
| 4 × 8 × 64 | 2 048 | 4 | 1 | **28.2** | 14.1 | 2 178 | 11.6 | 16.6 |
| 4 × 8 × 64 | 2 048 | 4 | 2 | 33.2 | 16.6 | 2 308 | 12.3 | 20.9 |
| 4 × 8 × 64 | 2 048 | 4 | 4 | **43.7** | 21.8 | 2 568 | 13.7 | 30.0 |
| 8 × 8 × 64 | 4 096 | 4 | 4 | 83.6 | 20.9 | 4 616 | 24.6 | 59.0 |
| 4 × 16 × 64 | 4 096 | 4 | 4 | 82.6 | 20.7 | 4 616 | 24.6 | 58.0 |
| 8 × 16 × 64 | 8 192 | 8 | 4 | 162.9 | 20.4 | 8 712 | 46.4 | 116.5 |
| 16 × 16 × 64 | 16 384 | 8 | 4 | 325.7 | 20.4 | 16 904 | 90.1 | 235.6 |

"their cost" is the flop count at 5.33 GE and "the rest" is decoders, word muxes and the write path; the
columns are in kGE and the last two add to the fourth.

Four things fall out of it, all measured:

* **A read port costs about 4.9 kGE at 2 kbit.** 1 → 2 ports is +5.0, 2 → 4 is +10.5. The least-squares fit
  over all eight points gives **`kGE = 20.295·kbit - 0.381·banks + 4.881·ports - 15.699`** with a worst error
  of 1.9%.
* **Banks are free in area** - 43.7 with four banks against 43.6 with two - which is what banking is for: it
  changes the topology and the timing, not how much muxing a port needs.
* **Bits are almost exactly linear, and the line is flat.** 21.8 kGE/kbit at 2 kbit down to 20.4 at 16 kbit:
  the fixed overhead amortises and the marginal cost is ~20.3 kGE/kbit over an 8x range. That is 3.7x the
  5.46 kGE/kbit the flops themselves cost, so **under a third of the array is storage** and the rest is what
  makes it readable.
* **Reproducibility:** two independent geometries of the same size agree to 1% (4 096 bits as 8 registers of
  8 elements and as 4 of 16: 83.6 against 82.6 kGE), so the fit is not fitting a single-knob curve.

Extrapolated on that line:

| file | bits/lane | flop area, per lane | × 8 lanes | against |
| --- | --- | --- | --- | --- |
| 64 phys regs × 32 elem × 64 bit (shipped) | 131 072 | **2 598 kGE** | **20 784 kGE** | ledger row 196 kGE → **13.3x**; the 1 200 kGE execution ceiling is 300 kGE per lane → **8.7x** |
| 192 phys regs (the renaming experiment) | 393 216 | **7 794 kGE** | 62 352 kGE | 40x the ledger row, 26x the ceiling |

The conclusion is not that the ledger is wrong. It is that **the ledger's VRF row is only ever meaningful as
an SRAM macro**, and until now that was an assumption rather than a statement. In flops the same array is 13x
the number, per lane, before ECC, metadata or a second write port; and the 192-entry full-renaming question
that reports 14 and 15 keep returning to cannot be built in flops in an open PDK at any plausible budget -
which is a sharper answer than "192 should not be assumed optimal". It has to be answered with macros or with
a much smaller file. This report does not claim a macro density of its own: the 196 kGE row implies
1.5 kGE/kbit and nothing here measures a compiled macro to confirm it.

What the measurement does not cover, stated rather than glossed: the depth-dependent select chain (the measured
banks hold 8-16 words, a baseline bank holds 128, so the word-mux area here is a *lower* bound and the
extrapolation is mildly optimistic), timing (ABC is run against a 5 000 ps target and reports area only), and
energy. Beyond 16 kbit yosys does not complete, so the largest mapped point is 8x below the baseline file.
`ppa/results/vrf_area_sky130.csv` carries the eight points; `make ppa-vrf --from-logs` re-fits without
re-synthesising.

### 15.82 The store buffer depth: four is the knee, and the shipped default was eight

`ST_FIFO` - beats of write buffer per lane - has been parameterised and unit-tested at 2, 4 and 8 since
§15.61 fixed the depth-8 deadlock, and the SoC has always instantiated it at `BEATS`, which is 8 for a
64-element lane at 8 elements per beat. Nobody had measured the other two on the machine. This section does,
because the depth is pure area (8 192 flops per 4-beat step across four lanes) and the report has never said
whether it buys anything.

Area first, from the block flow at each depth (`make ppa-asic --block sxrv_hblsu --param ST_FIFO=n`, sky130,
5 000 ps target; `--no-merge` keeps the committed default-geometry row):

| `ST_FIFO` | flops | area | vs depth 8 |
| --- | --- | --- | --- |
| 2 | 13 151 | **145.3 kGE** | -122.3 |
| 4 | 17 255 | **185.1 kGE** | -82.5 |
| 8 | 25 455 | **267.6 kGE** | - |

Each 2-beat step is 4 104 flops = 2 beats x 4 lanes x 512 bits, area exactly as arithmetic predicts. Then time,
same recipe, one build per depth (`make soc-build SOC_DEFS=-DSXRV_CFG_ST_FIFO=n`):

| `ST_FIFO` | stream | dual | pipe | 1K length point | store / op | drain grants / store |
| --- | --- | --- | --- | --- | --- | --- |
| 2 | 1 264 | 1 912 | 1 082 | 1 153 | 56.00 | **52** |
| 4 | **1 216** | **1 816** | **1 046** | **1 117** | **44.00** | 1 |
| 8 | 1 216 | 1 816 | 1 046 | 1 117 | 44.00 | 1 |

**Four is the knee.** It is cycle-identical to eight on all four points and costs 82.5 kGE less, which is 6.9%
of the 1 200 kGE execution ceiling. Two is 40 kGE cheaper again and 3-5% slower, and the mechanism is visible
in the bucket: with two beats of buffer the drain port is granted 52 times per store instead of once, because
the buffer can no longer be filled ahead of the burst - the store becomes limited by a one-word-per-cycle
register-file read that a deeper buffer hides completely. `starve` and `wstall` stay zero at every depth, so
this is not a bus effect.

Two corrections follow.

* **The shipped configuration was over-provisioned by 2x.** The depth now defaults to 4, which is the measured
  knee; the default was 8, which no measurement had ever asked for. Verified by rebuilding at the default with
  no override: 1 216 / 1 816 / 1 046 and 50 151 at 64K, `errors=0`, i.e. identical to the depth-8 binaries every
  earlier section was measured on, so no earlier number in this report changes.
* **The knob is a package parameter, not a config define, and the generator said so.** The first attempt put
  `-DSXRV_CFG_ST_FIFO` next to `SXRV_CFG_ELEN` in `rtl/sxrv/sxrv_config.svh`, which is a *generated* file: `make
  check` failed with "generated files are out of date" and the hand-edit was backed out. The depth lives in
  `sxrv_pkg::ST_FIFO_BEATS` (a guarded `` `SXRV_ST_FIFO `` default) instead, which is where the other structural
  parameters that the generator does not model already are. Recording it because the guard working is worth
  more than the two minutes it cost.
* **The ledger's `hblsu` row measures a shallower buffer than the SoC instantiates.** The committed measured
  row is 183.7 kGE, which matches the depth-4 build (185.1) and not the depth-8 one (267.6) - the block flow
  elaborates the unit at its own module default (`BEATS`), while the SoC was running `SXRV_CFG_ST_FIFO` at 8.
  The two agree now, which is the useful outcome: the row being reported is the machine being built.

The knob stays (`-DSXRV_CFG_ST_FIFO=n`, and `make ppa-asic --param ST_FIFO=n --no-merge` for the area side), so
the depth sweep is one command per point rather than an edit. What this section does **not** say is that four is
right for a machine with a longer memory latency: at the 110-cycle point of §15.75 the store is not the limit
either, but a deeper buffer's benefit is a hidden-fill effect and should be re-measured if the write path ever
becomes the critical one.

### 15.83 A second write-address context: the store floor is 41, and the first attempt deadlocked

§15.79 left one item explicitly open: `sxrv_soc_mem` held a single write-address context and would not accept
the next AW until the previous burst's last beat had reached the array, so a store measured against it could
not be better than 44 cycles. The fix is what any interconnect with a write buffer does - hold one address
while the previous burst drains - and it is three edits in the model. The first attempt hung the machine, and
both the cause and the repair are worth recording, because the cause is the kind of thing that only shows up
two bursts later.

#### 15.83.1 The deadlock: an address accepted on the cycle its predecessor finishes

The obvious implementation is a one-deep holding register: accept into it when the active context is busy, and
move it into the active context on the burst's last write. That version hung `stream` inside the store path -
the testbench printed `st_grant idx=4 xid=4` once per cycle forever, i.e. the operation was at the head of the
order queue waiting for a completion that never came - and the mechanism is a same-cycle race:

* the burst finishes and the completion path evaluates `aw_pend` (a register, so its *old* value: clear);
* on the same cycle a new AW is accepted, and the accept path writes `aw_pend <= 1`;
* the completion path therefore takes its `aw_have <= 0` branch while the accept path leaves a held address
  behind, i.e. `aw_pend = 1` and `aw_have = 0`.

From the next cycle on the port has a stale address. When the following burst completes, the stale one is
handed over, so every subsequent burst's beats are written to its predecessor's address and one response is
never produced. The store operation waits for that response forever. The repair is to give the completion
path priority and let it take a same-cycle address straight from the bus rather than through the register, and
to state the invariant as an assertion:

```systemverilog
if (rst_ni && aw_pend && !aw_have)
  $fatal(1, "sxrv_soc_mem: a held write address with no active burst");
```

which fires on the third edit if the priority is wrong. A second, shorter episode is recorded for the same
reason: writing the ready equation as `aw_ready = !aw_have || (!aw_pend && !aw_new)` where `aw_new` itself
depends on `aw_ready` is a combinational loop, and Verilator's symptom is `Active region did not converge` at
the top-level testbench line rather than anything naming the loop. `aw_ready` reads registers only.

#### 15.83.2 Measured: a store is 41, and the 64K point is 49 386

| configuration | store / op | 1K | 4K | 16K | 64K | elements/cycle at 64K |
| --- | --- | --- | --- | --- | --- | --- |
| one context, `+bslots=1` (§15.78) | 47.00 | 1 126 | 3 498 | 12 982 | 50 916 | 1.287 |
| one context, `+bslots=4` (§15.79) | 44.00 | 1 117 | 3 453 | 12 793 | 50 151 | 1.306 |
| two contexts, `+bslots=1` | 44.00 | 1 117 | - | - | 50 151 | 1.306 |
| **two contexts, `+bslots=4`** | **41.00** | **1 108** | **3 408** | **12 604** | **49 386** | **1.327** |

The two knobs pay for the same three cycles from opposite ends - a second address context makes the single
response register stop mattering, and vice versa - which is why the third row equals the second. They are not
redundant: together they take the store from 47 to 41.

with `stream` / `dual` / `pipe` at **1 204 / 1 792 / 1 037** (from 1 216 / 1 816 / 1 046) and the short-strip
point unchanged at 2 260. The timeline shows where the three cycles came from:

```
two contexts, +bslots=4   .dAbbbbbbbb.Abbbbbbbb.Abbbbbbbb.Abbbbbbbb.R.   41 cycles
                              ^ the AW of the next burst now fires inside the previous burst's drain
```

32 beats + 4 addresses + 1 drain + 1 response + 3 quiet. The `A` that used to sit in a quiet cycle of its own
is now inside the beat stream, which is exactly what one more address context buys; the four `A`s are still
there, they are just free. The remaining three quiet cycles are set-up before the first address, one cycle
between the last beat and the response, and the tail after it - none of them a pipeline bubble.

The fit over the four points is **T(N) = 342.5 + 0.74835 N**, residuals -0.8 / +0.3 / +0.6 / -0.2, so the
steady state is now **1.336 elements/cycle** (33.4% of four lanes) and the start-up is 343. Against §15.79's
numbers the 64K point improves by 765 cycles (1.5%) and the store occupancy by 768 (3 per store x 256), which
is the whole of the difference - so the prediction in §15.79.3 ("worth 4 cycles a store, 2% of a 64K kernel")
was right in mechanism and 1 cycle optimistic: one of the four is the response, which cannot move.

`+bslots=4` with two contexts is the canonical write path from here. The defaults keep `+bslots=1`, as
before, so every table measured before this section still means what it said; and the model's own comment
carries the race, the priority rule and the assertion, because the next person to touch it will be tempted to
write the version that hangs.

### 15.84 The 256-cycle start-up is a stage-1 hazard inside the I-cache, not a cache scan

§15.77 localised the 256 cycles to the I-cache refusing the front end's first request, and deliberately stopped
at the block boundary: "which of the cache's init sequences spends the 256 is not identified". This section
identifies it, and the answer is neither of the two candidates that section guessed at.

#### 15.84.1 The flush hypothesis is refuted by measurement

The I-cache sits behind an adapter (`cva6_hpicache_if_adapter`) that turns a CVA6 flush into a
`HPDCACHE_REQ_CMO_FLUSH_INVAL_ALL` request and **refuses fetches while that request is outstanding**
(`forward_fetch = vreq & !forward_flush`). That is a fixed-length, event-driven blocker, and it was the obvious
suspect. It is not the one. Three new probes in the SoC testbench time it:

```
fetch: CVA6 icache_flush high 1 cycle(s); adapter flush_fsm busy 14; flush-refused 1 [952..952]
fetch: icache req_ready first at 256, 279 cycles with a request and no ready
```

* CVA6's `icache_flush` is a **single cycle**, inside reset, so the adapter never sees it leave `FLUSH_IDLE`;
* the adapter's flush FSM is busy for 14 cycles in the whole run, and they are at **cycle 952** - a `fence.i`
  in the program, not the start-up;
* exactly **one** cycle in the whole kernel has a fetch refused by a flush, again at 952.

So no flush runs during the first 256 cycles, and the fetch is refused by something else.

#### 15.84.2 All the admission terms are zero; `nop` is the one that blocks

`core_req_ready_o` in `hpdcache_ctrl_pe` is the conjunction

```systemverilog
core_req_ready_o = core_req_valid_i & ~scrub_req_valid_i & ~rtab_req_valid_i & ~refill_req_valid_i
                 & ~rtab_full_i & ~cmo_busy_i & ~uc_busy_i & ~err_busy_i & ~rtab_fence_i & ~nop;
```

and the terms are portless nets that no hierarchical probe can reach. The measurement was therefore taken from
inside: a `$display` in that always block, in the **build copy** of `hpdcache_ctrl_pe.sv` (a build artefact -
`make overlay` regenerates it - not a source edit), printing every term once per refused cycle. Result:

```
pe scrub=0 rtabv=0 refill=0 rtabfull=0 cmo=0 uc=0 err=0 fence=0 nop=1      (x12, one per refused cycle)
pe st1nop=1 st2nop=0 dirupdt=0 flushalloc=0 mshralloc=0 refill=0 nop=1
```

Every admission term is zero. The blocker is `nop`, and inside it the **stage-1** half: `nop = st1_nop | st2_nop`
with `st2_nop = 0` and no stage-2 work at all (no directory update, no flush allocation, no MSHR allocation, no
refill). `st1_nop` is only ever set while a *stage-1 request is being handled* - an RTAB allocation, an RTAB
conflict, or a CMO/fence decode - so at reset, with no refill, no scrub, no RTAB entry and no core request
accepted, the cache's stage 1 is nevertheless "busy" and sets the hazard bit every cycle. That is a livelock in
an upstream module, not an initialisation scan: nothing is being cleared, and the directory update path that
would do such a thing is idle throughout (`dirupdt=0`).

**So the number Aurora should be judged against is 87 cycles, not 343.** Of the fitted 343-cycle start-up, 256
is CVA6's I-cache refusing a fetch for a reason that is not a scan and not a flush, and the rest - fetch at 4.7
cycles per request, the `vsetvli`, the first vector issue - is Aurora's own.

Two things this section does **not** do, and why. It does not name the `st1_nop` sub-branch: the branches that
can set it all require `st1_req_valid_i`, which is the next probe (one `$display`, one 8-minute build) and
which this round did not spend. And it does not propose a fix in CVA6: the cache is a pinned submodule, the
overlay patches are the only sanctioned edits, and a change to `hpdcache_ctrl_pe`'s stage-1 rule is a change to
a module whose upstream maintainers own the protocol. The useful outcome here is negative and exact: the
start-up cost is not Aurora's, it is not a scan, and it is not the flush that section 15.77's follower would
have patched.

One operational note worth recording: instrumenting a build-tree file with `git show HEAD:path > path` for a
*submodule* path emptied the file instead (the path does not exist in the superproject's HEAD). It was
recovered from the submodule's own `.git` inside the build tree, and the tree is regenerable, so nothing was
lost - but the safe form is to edit with a script and never to redirect into a source file whose content you
have not just read.

### 15.85 The retired stream itself: 326 instructions, 122 values, and two defects the audit had not seen

M1.4 asked for the differential to compare *each retired instruction* rather than the final array. Every
comparison in this report until now has been the other kind: `make sim-diff` reads the array a kernel leaves in
memory and compares it against Spike's golden, which catches a wrong answer but not a wrong path - a program
that arrives at the right array through the wrong instructions passes. This section builds the other one, and it
found two things on the way that have nothing to do with the differential.

#### 15.85.1 What is compared, and where it comes from

Two records, one per side.

The testbench writes `build/ctrace.log` under `+ctrace`, one line per retired instruction, **both commit ports**
in program order:

```
<cycle> <pc> <fu> <rd> <result>
```

Spike writes, under `--log-commits`:

```
core   0: 3 0x0000000080000000 (0x000002b7) x5  0x0000000000080000
```

The `3` is the privilege mode, the parenthesised word is the instruction, and what follows is the architectural
state that instruction committed: `x5 0x...` for an x-register, `v3 0x...` for a whole vector register,
`c1_fflags 0x...` for a CSR, `mem 0x...` for an address a load or a store touched.
`scripts/check_commit_trace.py` parses both, skips Spike's ROM (five commits that jump to the payload), aligns
on the DUT's first PC and then compares, in order: every PC, and the index and value of every integer writeback
masked to 64 bits.

Two operational points, both learned by failing:

* **The ROM is not optional.** Spike executes five commits at `0x1000` before jumping to `0x8000_0000`, so a
  comparison that starts at the first line of its log compares a ROM against a program.
* **A plain run cannot be used.** All of these programs end in a self-jump, so a plain `spike --log-commits` has
  to be killed by a timeout, and the log it leaves is truncated at whatever the stdio buffer happened to flush -
  the first attempt looked like Spike stopping after `li t4, 256`. The harness runs in debug mode with
  `run <N>` and `quit`, which stops on an instruction count and exits 0.

#### 15.85.2 `vsetvli` returns a different `vl` on the two machines, and Spike has a ceiling

The obvious program to compare is `soc_stream`: 1024 elements in four strips of 256, the kernel every other
section of this report measures. It cannot be compared on values, and the reason is not a defect on either
side. Spike derives VLEN from the ISA string's `zvl` and **rejects a VLEN above 4096 bits**
(`Spike does not support VLEN > 4096`), so `--isa=rv64gcv_zvl4096b` gives VLMAX = 64 elements at SEW = 64
against Aurora's 256. `vsetvli` returns min(AVL, VLMAX), so Spike returns 2 for `soc_stream`'s requested 256 and
Aurora returns 256, and from that instruction on every scalar both machines derive - `slli t6, t5, 3`, the three
pointer advances - legitimately differs.

So the differential runs two programs:

| target | program | `vl` | compared | measured |
| --- | --- | --- | --- | --- |
| `make soc-diff` | `soc_len.S`, `-DVL=64 -DNSTRIP=16` | 64 on both | PCs and every integer writeback | **326 retires, 122 writebacks, 0 mismatches** |
| `make soc-diff-stream` | `soc_stream.S` | 256 vs 2 | PCs only | **188 retires, 0 mismatches**, 50 writebacks not compared |

`soc_len.S` built with `-DVL=64` asks for a length both machines can honor, so VLMAX is irrelevant and every
scalar agrees. That is the full differential, and it is also the honest limit of it: the program exercises 64
of Aurora's 256 elements per strip, so it covers control flow, the CSR readback of `vl` into `t5`, the pointers,
the loop bounds and the store addresses completely, and covers the full-width datapath only through
`make soc-diff-stream`'s PC stream and `sim-diff`'s arrays.

The accounting, printed by the script so the gap is visible rather than implied: of `make soc-diff`'s 326
retires, 122 carried an x-register writeback and were compared, **48** carried an FP or vector register write
(not compared), **80** a CSR write (not compared), **51** a memory access (not compared). The trace holds 43
distinct PCs - the whole program, including the end-of-program spin, which contributes its last 104 retires.

#### 15.85.3 The reference runs a different image, and the check that it does not

The SoC images never set `mstatus.FS`/`mstatus.VS`, and the ISA says an FP or vector instruction with
`mstatus.VS = 0` raises an illegal-instruction exception. Spike enforces that; its reset value is 0. So Spike
stops at the first `vsetvli` - and stops *silently*: the trap vectors to `mtvec`, which is 0, which is unmapped,
so the fetch fault re-traps and the machine sits in a loop that commits nothing at all. The symptom is a log
that ends after `li t4, 256` and a process that never exits.

The fix is a four-instruction prelude linked **in front of** the same source on the Spike side only:

```
_spike_entry:  li   t0, (3 << 13) | (3 << 9)      # FS = VS = Dirty
               csrs mstatus, t0
               j    _start
```

The prelude is linked *after* the payload, so the payload keeps its address and its bytes, and this is not
asserted but **checked**: the script compares the reference's `.text` prefix against the committed hex image the
testbench loaded, and refuses to compare anything if a byte differs. That check earned its keep immediately - it
is what caught the image's last word being zero-padded to a whole 64-bit word where the reference had the
prelude's first instruction there (`0x000000000000006f` against `0x829b62990000006f`).

The prelude clobbers `t0`, which is safe because it runs before the payload and every program in
`verif/toolchain/soc/` begins by loading `t0` - but it is a coupling, so it is written down here rather than
left in the script.

#### 15.85.4 Two defects found on the way

**The trace's first version lost 12% of the program.** It read `commit_instr_i[0]` and `commit_ack_o[0]`, which
is what the existing retire watchdog in the testbench reads and enough for what that watchdog is for. This
configuration retires **two** instructions per cycle (`NrCommitPorts: 2`), so the first trace held **165 of the
188** retires of `soc_stream` - every second instruction of each dual-commit cycle missing, and the resulting
stream still looked plausible, because a program with every other instruction removed is a program. The port
loop is now explicit and the trace is a record of the program.

**The DUT has no vector-legality check at all.** The images run `vsetvli`, `vle64.v`, `vfadd.vv` and `vse64.v`
with `mstatus.VS = 0` and retire them, which is not permitted behaviour. CVA6 knows the field
(`riscv::SSTATUS_VS = 'h00000600` is in its read and write masks) but nothing in the pipeline raises an
exception on it, and Aurora's vector instructions arrive through the CV-X-IF shim where no check reads it
either. This is an M1 correctness item, not a simulation artefact: a hart that executes vector instructions
with `mstatus.VS = 0` is a hart on which a context switch that saved and restored `mstatus` would not restore
the vector state, because software would have had no reason to save it. The fix has two halves - Aurora traps on
`VS = 0` for a vector micro-op, and the images gain the same two instructions the Spike prelude uses - and the
second half moves every quoted cycle count in §15.76-§15.84 by a handful of cycles, so it is a change to make
once, deliberately, and not in the middle of a measurement series.

#### 15.85.5 It is a check, not a formality

A differential that has never failed is a differential that has never run. Four mutations of a *passing* trace,
each one line of a file:

| mutation | result |
| --- | --- |
| one PC replaced with another program's PC | 1 mismatch, `pc`, reported with the cycle and both PCs |
| one integer result's low bit flipped | 1 mismatch, `value`, `0x80109` against `0x80009` |
| one retire's `rd` changed 5 -> 6 | 1 mismatch, `rd` |
| one retire deleted from the middle | 9 mismatches, from retire 200 on |

The `rd` case is why a writeback Spike records is not skipped when the trace's `rd` disagrees: that disagreement
is itself the divergence. A first attempt at this comparison wrote `if spike wrote x5 and dut rd == 5` and
silently *passed* the mutated trace, which is exactly the shape of check this section exists to avoid.

#### 15.85.6 What it does not cover, and the next step

Not covered by this section: vector and FP register values (48 of 326 retires), CSR writes (80 of 326), and
memory contents. The first is a property of the probe bus, which is CVA6's commit stage and not the vector
machine; comparing vector values needs a VRF shadow or a vector-writeback port, and that is a real piece of work
rather than a testbench line. The CSR gap is smaller than it looks: `vsetvli`'s result reaches the trace as
`t5`'s writeback and *is* compared, 16 times, so `vl` itself is checked even though `vl`'s CSR is not.

The next step in this series is no longer M1.4. It is M2: group-level chaining in the operand collector, which
`sim-diff` and this differential both stand behind as regressions.

### 15.86 Chaining is exact on every kernel, so the bitmap would have granted nothing

§15.63 replaced the per-register readiness table with a live set and kept the *frontier* as its
representation of what a producer has written: one counter per register in flight, advancing only when a
write lands exactly on it. §15.70 then measured what the frontier costs and found that its stalls are chaining
working, not a conflict, and that the kernel does not pay for them because they overlap the producer's own
memory time.

One question was left open and it is the one that decides whether M2's "element-group scoreboard" means
anything: the frontier is a *contiguous prefix*, so it is exact for a producer that writes in order and
conservative for one that does not. Above a hole - a masked fill, a tail copy - a consumer of a granule that
*has* been written still waits, because the prefix may not step over the gap. The alternative is one bit per
(register, granule) and it is expensive, so the audit that opened this phase asked for the measurement
before the structure: how often a refusal is for a granule that has already been written. This section is
that measurement.

#### 15.86.1 The counter can only live inside the scoreboard

"Was this refusal for a granule its producer had already written?" is a question about the option being
priced: answering it needs exactly the per-granule history the bitmap would store. So a two-counter model
lives inside `sxrv_groupscore`, per lane, under `ifndef SXRV_SYNTH` - compiled out of synthesis, so nothing
here reaches the area ledger:

| counter | meaning |
| --- | --- |
| `sim_refuse_q` | query ports refused, summed over cycles. Unmasked: the five ports ask whether or not the instruction reads them, so this is an upper bound on real waits |
| `sim_lost_q` | of those, the granule had already been written in this lifetime: what a bitmap would have granted |

`sim_lost_q` needs no request mask, which is why the number it produces is trustworthy: a refusal the
frontier was *right* about cannot be counted, whatever the port was doing, because nothing had written the
granule. `sim_wr_q` is cleared when a producer takes a register and on a kill, exactly like the frontier.

#### 15.86.2 The measurement, and the control that makes a zero credible

The SoC testbench sums both counters over the four lanes and prints them with the kernel's other numbers
(`chain: frontier_refused=... of which_already_written=...`).

| kernel | cycles | frontier refusals | **of which already written** |
| --- | --- | --- | --- |
| smoke | 567 | 591 | **0** |
| stream | 1 204 | 264 | **0** |
| dual | 1 792 | 264 | **0** |
| pipe | 1 037 | 202 | **0** |

A counter that reads zero on every workload is a counter that might be wired to nothing, so the unit
testbench holds the positive control: it drives a hole (elements 0, 1 written, 3 and 4 written, 2 not),
queries element 4 across a clock edge, and requires `sim_lost_q` to advance by one per asking port - four
ports, four counts - and then queries the hole itself and requires the counter *not* to advance while
`sim_refuse_q` does. Both hold:

```
ok   a written granule above the hole is refused
ok   and each port asking for it counts as lost readiness
ok   refusing a granule nothing wrote is not lost readiness
ok   but the refusal itself is counted
```

So the zero in the table is a property of the traffic, not of the wiring: every writer in the current design
writes in increasing order - the lane computes in order, the HBLSU's element counter only moves forward - and
nothing in these four programs skips a granule. The conservatism is real and reachable, and today nothing
reaches it.

#### 15.86.3 What the bitmap would cost, and why it is not built

One bit per (register, granule) at this configuration is 64 physical registers x 64 granules = **4 096 bits
per lane**, and §15.81 measured a flop at **5.33 GE/bit** in sky130. That is **21.8 kGE per lane, 87.3 kGE
across the four lanes** - 7.3% of the 1 200 kGE execution ceiling - for **zero** reads granted in every
workload the project has. It is not built.

The decision is recorded with its trigger rather than as a preference: it becomes worth revisiting when a
kernel that creates holes is on the critical path - a masked strip-mined loop, indexed gather, or the
completion engine's tail copy feeding a chained consumer - and the number to read first is `sim_lost_q`,
which is already wired and printed. If a masked kernel shows it in the hundreds per strip, the bitmap has
earned its area; if it stays near zero, the frontier is the right representation and the money belongs
somewhere else.

#### 15.86.4 Two mistakes in the measurement itself, recorded

Both were in the first version of this counter and both produced a plausible wrong number rather than an
error:

* **Four non-blocking increments of one counter in one always block is one increment.** The first version
  wrote `sim_lost_q <= sim_lost_q + 1` inside the per-port loop, so a cycle with all four ports refused
  counted as +1. The count is now accumulated into a blocking temporary and added once. A counter that is
  quietly wrong by a factor of the port count is worse than no counter, because it looks like data.
* **The testbench baseline was taken one edge too early.** The program's time in that test sits just past a
  *negedge*, so `@(negedge clk)` passes through the intervening posedge - which samples the previous
  question - and a baseline taken before it makes the expected delta one too large. The baseline is now taken
  at the negedge the ports are set on.

#### 15.86.5 Where this leaves M2, and what is next

With this, M2's execution-throughput list is either measured or decided: operand collection reads only the
operands the operation has (§15.69), the register file denies nothing (§15.70), the frontier's granularity is
exact for this traffic (here), the FMA's initiation interval is one cycle with a three-stage output chain
(§15.80), the VRF is sized and priced in both flops and macros (§15.81), and the interleaving question is
closed by measurement rather than by taste (§15.78).

What is left is not compute. The three kernels spend their cycles in the memory path: `stream`'s 1 204 cycles
carry 304 of load occupancy and 188 of store occupancy for 384 beats of traffic - 256 read, 128 write - so
each channel is idle most of the time (21% and 11% duty) while §15.76's fit (`T(N) = 342.5 + 0.74835 N`) puts
the steady state at 1.336 elements per cycle where the beats alone would allow 2.67. That is the M3 item, and
the next section measures what it costs when a kernel needs both memory units rather than one.

### 15.87 The first kernel that uses both memory units: a gather costs eight beats an element

Every kernel in this report until now is unit-stride from end to end, which makes every one of them a
measurement of the HBLSU alone. The HOLSU has been dispatched by nothing outside its own testbench, and the
mutual exclusion between the two units (`unit_ready` in `sxrv_backend`: `FU_HBLSU` is gated by `holsu_busy`
and `FU_HOLSU` by `hblsu_busy`, with one AXI master between them) has never cost a cycle because only one of
them was ever asked for work.

`soc_gather.S` asks both, in every strip: `C[i] = A[idx[i]] + B[i]`, with the offsets and `B` loaded
unit-stride and the gather indexed -

```
vle64.v    v3, (idx)        -> HBLSU
vle64.v    v2, (b)          -> HBLSU
vluxei64.v v1, (a), v3      -> HOLSU, offsets in the vector register
vfadd.vv   v1, v1, v2
vse64.v    v1, (c)
```

- with `A[j] = j`, `B[i] = 1.0` filled by the testbench, `idx[i] = 8 * ((7 i) mod 1024)` as a byte offset, and
`C[i] = idx[i] + 1.0` as the expected result. The index is deliberately not monotonic, is not a multiple of
the strip length, and wraps seven times over the array, so no lane permutation and no address collapse can
land on the right answer by accident.

#### 15.87.1 It is correct, and it is correct against Spike

The array comparison passes for all 1 024 elements (`all 1024 elements of C are A[idx] + B`, 0 wrong,
`checks=7 errors=0`), and the same source built at `-DVL=64` is compared **instruction by instruction**
against Spike with §15.85's machinery:

```
differential: 346 instructions compared, 126 integer writebacks, 0 not compared, 0 mismatch(es)
PASS every retired instruction matches Spike
```

That is the first end-to-end confirmation of the standard RVV indexed load on this machine: base in `rs1`,
offsets in `vs2`, through renaming, the readiness frontier, the HOLSU's own address generator and the VRF fill
port. `make soc-gather` and `make soc-diff-gather` run both.

#### 15.87.2 What it costs, and where

All numbers in this section are the testbench's default memory model (`+osd=1`, i.e. the memory accepts
one read at a time). §15.88 corrects them to the canonical `+osd=4` in a table of its own and explains why
the difference matters; the ratio and every conclusion here are unchanged.

|  | `stream` | `gather` |
| --- | --- | --- |
| elements | 1 024 | 1 024 |
| cycles | **1 204** | **4 629** |
| elements/cycle | 0.850 | **0.221** |
| read beats on the bus | 256 | **1 280** |
| write beats | 128 | 128 |
| load ops (mean latency) | 8 (39 cycles) | 12 (198 cycles) |
| compute ops (mean latency) | 4 (102 cycles) | 4 (**522 cycles**) |
| frontier refusals / already written | 264 / 0 | 14 524 / **0** |

Three numbers carry the section.

**1 024 of the 1 280 read beats are the gather.** Each gathered element is one 8-byte AXI read on a 64-byte
bus, i.e. one full beat for one eighth of a beat's data.

> **Corrected by §15.103.** The 8x is on **beat slots**, not on bytes: 1 024 beats move 8 KiB of requested data,
> and the "64 KiB of bus time" two paragraphs down is the lane-bytes convention, not a byte count any memory
> delivers. The gather needs 8 KiB and spends 64 KiB of bus
time on it. That is not a model artefact: a size-3 read occupies a bus cycle whatever the width, so a
scattered 8-byte access costs eight times the bandwidth of the data it returns, on any AXI interconnect.

**The compute's mean latency goes from 102 to 522 cycles.** The `vfadd` cannot start until the gather's
frontier has reached the element it reads, and the gather is the slower producer by 256 beats. The 14 524
frontier refusals are that wait, and §15.86's counter says again that **none** of them was for a granule
that had already been written: the frontier is exact under gather traffic too, which was worth checking
because a gather was one of the two cases predicted to break it.

**The kernel is 3.8x the unit-stride one for the same element count**, and neither channel is saturated
doing it: the read channel carries its 1 280 beats in 4 629 cycles (28% duty) and the write channel its 128
(3%). So the gather is latency-exposed, not bandwidth-saturated.

#### 15.87.3 The mutual exclusion is now reachable, and it is not the first lever

This kernel asks both units for work in every strip, so the exclusion is no longer hypothetical. It is also
not where the time is, and that is decidable from the beat count rather than by building an arbiter:

* the gather's 1 024 beats are fixed by its transaction shape, and a second master cannot reduce them;
* the only work the HBLSU could overlap with them is its own 256 beats, which is **at most 5.5%** of the
  kernel's 4 629 cycles;
* the two units cannot interleave *faster* than one beat per cycle between them, because they share one
  master - a second master would need a second port, which is a memory-system change and not an arbiter.

So dual-LSU concurrency is a 5% item on this workload, and the same 5% could be had by the HBLSU's own
prefetching. What the measurement says is worth doing first is the shape of the gather itself: 8-byte
transactions that spend a 64-byte beat are the 8x, and either a narrower bus for scattered access or a
locality-aware index pattern is worth more than any amount of scheduling. The review's ordering (line
coalescer before more outstanding credits) is right in general and wrong for *this* index pattern, where
consecutive elements are 56 bytes apart and never share a beat: a coalescer would merge nothing here. Both
statements are now measured rather than expected.

Two things this section does not do. It does not build the arbiter, for the reason above. And it does not
sweep the HOLSU's outstanding credits on this kernel - §15.75's latency sweep measured the HBLSU's, and the
HOLSU has four credits per lane - which is the experiment that would separate "latency-exposed" into
"credits" and "one burst at a time" and is the natural next measurement.

### 15.88 The gather's depth is at its knee, and the memory model was hiding it

§15.87 ended with the experiment it could not do: sweep the HOLSU's outstanding-gather depth on the
gather kernel, to separate "latency-exposed" into "not enough credits" and "one transaction at a time". This
section runs it, and the first thing it found is that a parameter can be swept against a system that cannot
respond to it.

#### 15.88.1 The sweep, and the sweep that measured nothing

`sxrv_holsu` already had `OUTSTANDING` (four elements per lane, i.e. a sixteen-element credit pool at four
lanes). It is now a parameter of `sxrv_backend` as well, so the SoC can be rebuilt at another depth without
editing anything:

```
make soc-build SOC_DEFS='-DSXRV_HOLSU_OUT=8'
```

Six builds - 1, 2, 4, 8, 16, 32 - and the gather kernel's cycle count was **identical in all six, to the
cycle, at every memory latency**:

| latency | depth 1 | 2 | 4 | 8 | 16 | 32 |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | 4 629 | 4 629 | 4 629 | 4 629 | 4 629 | 4 629 |
| 28 | 32 866 | 32 866 | 32 866 | 32 866 | 32 866 | 32 866 |
| 110 | 120 196 | 120 196 | 120 196 | 120 196 | 120 196 | 120 196 |

A 32x change in the credit pool with no effect on anything is not a result about the unit; it is a result
about the bench. The testbench's memory model has a *read depth* (`+osd=`, default **1**), so at the default
it accepts one read transaction at a time and the unit cannot have a second element in flight whatever its
credits say. Every number in §15.87 and in this section's first table was taken at that default; §15.76's
length sweep and §15.83's store work passed `+osd=4` explicitly, which is why their numbers are lower for
the same program. §15.80's `PipeRegs` was the same mistake in a different shape: a parameter that looks
swept and is inert because something else in the path is the limit.

#### 15.88.2 The same sweep with a memory that can hold more than one read

`+osd=8` gives the model eight read contexts, and now the depth does something:

| `+lat=110`, 1 024 gathered elements | depth 1 | 2 | 4 | 8 | 16 | 32 |
| --- | --- | --- | --- | --- | --- | --- |
| `+osd=4` | 31 422 | - | 31 422 | 31 422 | 31 422 | 31 422 |
| `+osd=8` | **31 422** | - | **17 102** | 17 102 | 17 102 | 17 102 |
| `+osd=16` | **31 422** | **17 102** | 17 102 | 17 102 | - | - |

Three readings, and the third is the one worth keeping:

* with the model four deep, nothing helps - the *model* is the four-deep thing, and the unit's sixteen
  credits are irrelevant to it;
* with the model eight deep, **depth 1 costs 1.84x depth 4** (31 422 against 17 102) and depth 2 already
  reaches the floor;
* **the knee is at two, and the shipped four is past it.** Depth 8, 16 and 32 buy nothing over 4 in any
  configuration measured here.

So the shipped depth is not under-provisioned, and the review's H1 item ("32-128 credits per lane to hide
memory latency") is answered: at 110 cycles of latency and four elements per lane, the unit is already at
the knee, because sixteen elements in flight is more than enough to cover 110 cycles when one address per
cycle is the real service rate. What would move the floor is not depth but *addresses per cycle* - one AR
channel, 1 024 gathered elements, one beat each.

At `+lat=0` the depth is irrelevant at any model depth (3 846 cycles for every value at `+osd=4` and 8),
which is the same statement from the other side: a zero-latency gather is bound by the address channel, not
by credits.

#### 15.88.3 The correction to §15.87's numbers

Same two programs, canonical memory model (`+osd=4`, the one §15.76's length sweep and §15.83's store work
used), `+lat=0`:

| | `stream` | `gather` | ratio |
| --- | --- | --- | --- |
| `+osd=1` (the default, §15.87's table) | 1 204 | 4 629 | 3.84x |
| `+osd=4` (canonical) | **1 117** | **3 846** | **3.44x** |
| `+osd=8` | 1 117 | 3 846 | 3.44x |

The ratio moves from 3.84 to 3.44 and no conclusion moves: the gather still spends 1 024 of its 1 280 read
beats on 8 KiB of data, still costs 8x over-fetch, and the exclusion is still bounded at 5.5%. What the
table does say is that **every quoted kernel number in this report now has to carry its memory
configuration**, and the testbench already prints that line whenever it is not the default - so a number
quoted without one was taken at `+osd=1`, `+lat=0`, `+bslots=1`.

#### 15.88.4 What this leaves for the gather

The depth is at its knee, the transaction shape is the 8x, and the address channel is the service rate. In
that order, the levers the measurements now support are: fewer transactions for the same data (a narrower
bus for scattered access, or an index pattern with locality and a coalescer to exploit it - neither of
which this index pattern rewards), more addresses per cycle (the review's H3, more than one AR channel), and
only then depth. That is a different order from the one the review proposed, and it comes from a table
rather than from an argument.

### 15.89 Per strip, not per program: 38% and 82% of two different floors

Every kernel number in this report is total cycles from reset release to the last element in memory, and that
is the wrong number for the question the milestones ask. §15.76 fitted `T(N) = 337 + 0.772 N` to four lengths
and §15.83 revised it to `342.5 + 0.74835 N`, both reading as 1.336 elements per cycle of steady state; §15.87
then read 4 629 cycles for 1 024 gathered elements as "latency-exposed". Both readings mix three different
things - a startup, a per-strip rate, and a closing drain - and the testbench has printed the means to separate
them since §15.54: a strip's store completes once per strip, so consecutive store completions bound one strip
each.

One detail of that print is worth stating because it changes how its lines read: the first store completion
only initialises the marker (the print is guarded on `st_strip != 0`), so the line labelled "strip 1" reports
the interval between the *first and second* store completions, not the time from reset. The deltas are correct
intervals; the cumulative cycle numbers on the same line are what identify which strip they belong to.

#### 15.89.1 The intervals, and how far each kernel is from its own beat floor

`+osd=4 +lat=0`, 1 024 elements each (4 strips of 256 for `stream`, `pipe` and `gather`; 8 strips of 128 for
`dual`):

| kernel | strip intervals (cycles) | closing window | a strip | **elements/cycle** | beats/strip (r / w) | read-channel floor | at the floor |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `stream` | 169, 169, 169 | 118 | 169 | **1.514** | 64 / 32 | 64 cyc = 4.00 | 38% |
| `dual` | 47, 241, 47, 241, 47 | 208 | 144 | **0.889** | 64 / 64 | 64 = 2.00 | 44% |
| `pipe` | 119, 119, 50 | 105 | *unsettled* | 2.15 or 3.03 | 64 / 32 | 64 = 4.00 | 54-76% |
| `gather` | 392, 392, 392 | 1 945 | 392 | **0.653** | 320 / 32 | 320 = 0.80 | 82% |

The floor is the read channel's: a strip needs `read_beats` of them and the channel accepts one per cycle, and
read and write are separate channels, so a strip's 64 reads and 32 writes overlap.

#### 15.89.2 What the intervals establish, and one thing they do not

**`stream` is a rate: 169 cycles per strip, and it is the same at every length.** `soc_len` builds the same
source at 1K, 4K, 16K and 64K, and the first interval is 169 cycles in all four - a 64x change in program
length moves it not at all. That is what makes it a property of the strip rather than of the program, and it
is what the per-program average is not.

**The gather is at 82% of its own floor**, and its floor is low (0.80 elements/cycle) because 320 beats carry
256 elements. Being near it means being near the transaction count, not near the machine. This retracts
§15.87's "latency-exposed, not bandwidth-saturated": at 82% of its beat floor the gather is beat-bound, and its
8x over-fetch is the whole of its cost. §15.88 reached the same conclusion from the other direction, by
sweeping depth and finding no lever; this reaches it by bounding the rate.

**`stream` and `gather` are the two controlled points and they are same-length, same-slots, different traffic:
38% and 82%.** The same element count with 5x the read beats takes 2.3x as many cycles per strip, which is
almost exactly the beat ratio (320/64 = 5x beats against 2.3x cycles) - the gather's extra beats are *partly*
hidden by the fact that its 8x over-fetch is spread over a longer strip, which is why it looks *more*
efficient against its own floor while being much slower in absolute terms.

**`pipe`'s cadence is not settled in four strips, and this section does not claim it.** *(Settled by §15.91: an
eight-strip image gives seven intervals and a slope of 119.75 cycles a strip, i.e. 2.14 elements per cycle -
the lower of the two readings below, and the 3.03 one is retracted as a pass-boundary artefact.)* Its intervals are 119,
119 and 50 cycles; the program is fully unrolled (`soc_pipe.S` has no loop and no `-DNSTRIP`), so four strips
is all there is and the pipeline is still filling at the end of the run. Read as pairs the rate is 512
elements per 169 cycles (3.03 elements/cycle, 76% of the floor); read as the mean of the two equal intervals
it is 2.15 (54%). The epilogue window of 105 cycles after a 50-cycle interval says the last strip is not the
steady state either. **Deciding it needs an eight-strip unrolled image** - a register-rotated extension of the
same source, not a new idea - and until then the honest statement is that `pipe` is between 2.15 and 3.03 and
that the software pipeline is worth at least 1.4x over `stream`'s 1.514.

**`dual` alternates 47 and 241**, a period of 288 cycles for two 128-element strips, i.e. 0.889 elements per
cycle. The alternation is the two output streams: one store completes 47 cycles after the previous, the next
pair takes 241, because two stores per strip means the second is admitted only after the first retires.

#### 15.89.3 The closing window, which is the largest unattributed number in the report

The last column of the table above is a window the bench opens at the final store and closes when the run
ends - with the scalar program already parked at its self-jump and, in every case, **zero idle cycles**, i.e.
the vector machine is busy throughout:

| kernel | closing window | share of the run |
| --- | --- | --- |
| `stream` | 118 | 11% |
| `pipe` | 105 | 11% |
| `dual` | 208 | 12% |
| `gather` | **1 945** | **51%** |
| `len` at 64K | **6 565** | **13%** |

The gather's is half its run, which is the whole of why §15.87 read it as latency-bound: the average included
a window in which the gather has finished its useful work. And the 64K one explains the length fit: `660 +
256 x 169 = 43 924` against a measured 50 151 leaves **6 227 cycles**, which the bench attributes to the same
kind of window. That is why §15.76's slope is 0.748 cycles per element (191.5 per strip) while the strip is
169 - the slope fits the strip *plus* roughly 22 cycles per strip of closing window, which grows with strip
count and is invisible in any single short run. The four-point fit is not wrong; it measures the time to
*finish a program*, which is not the machine's throughput.

**What it is, is not established, and it is left open.** Candidates: the store-commit handshake (a vector
store is admitted to commit through CVA6's commit stage, and ~22 cycles per strip is the right order for a
grant plus a drain), the `fence.i` that ends these programs (it flushes the write-back D-cache in this
configuration), and the DONE-store writeback the bench polls.

> **Superseded by §15.90.** The window is the `fence.i`, its column in the table above is measured to the end of
> the simulation rather than to the cycle the bench closes, and the "zero idle cycles, vector machine busy
> throughout" sentence below is wrong: 6 565 of the 64K row is the bench's own comparison with the DUT idle.
> §15.90 also removes 0.0997 cycles per element of the same bench time from the length fit, which turns the
> fitted 1.316 into 1.514 elements per cycle. Naming it needs one probe on the handshake
§15.79 instrumented for the store. It is recorded rather than guessed because every other number here is a
per-strip rate and this one is per program: a measurement with the wrong window misleads twice.

#### 15.89.4 A metric that was written, disagreed with the log, and was removed

A `steady:` line was added to the testbench to compute these rates from an array of marker cycles. It was
removed again before this section was written: its output disagreed with the marker lines the bench already
prints (`stream`'s mean came out 169 where the markers say `(1 117 - 830) / 2 = 143`), so its arithmetic was
wrong somewhere not yet found. All numbers above come from the marker lines themselves, which predate this
section and print their own deltas. A metric that cannot be reconciled with the log it is derived from does
not ship, and the discrepancy is recorded here rather than debugged at the cost of the measurements it was
meant to summarise.

### 15.90 The closing window is a `fence.i`, and one tenth of the fitted slope is the bench

§15.89.3 left the closing window open and named three candidates. Two of them are now excluded and the third
is confirmed, with a number: the window is the `fence.i` that ends each of these programs, waiting for the
write-back D-cache to acknowledge a flush. The core is held in the controller's fence state for the whole
interval, so no instruction retires in it, and the vector machine is empty. `stream`, `dual`, `pipe` and every
length of `soc_len` pay 19 cycles for it; `gather` pays 2 067, and that is 54% of the gather's run. The
difference is exactly 2 048 cycles - the D-cache's line count at 32 KiB and 128-bit lines - and it is *not*
attributable to data movement, because the flush writes back the same two lines in every kernel measured.

#### 15.90.1 Two probes, one of which needed no rebuild

The retire trace the differential already writes (`+ctrace`) answers the question's first half on its own:
after the `fence.i` retires at cycle 2 341 the next retirement is the program's self-jump at 4 422, so the
window contains **zero retires**. It is a stall, not issued work, which already rules out the store-commit
handshake as the thing being timed: a commit grant stalls one instruction, and this stalls the pipeline.

Naming the stall's owner needed two signals, both of which the testbench can see from the hierarchy it already
reaches: `i_core.i_cva6_pipeline.dcache_flush_o` (the controller holds it high until the cache acknowledges,
`controller.sv`: `if (flush_dcache_ack_i && fence_active_q) …`) and
`i_core.gen_cache_subsystem.i_cache_subsystem.dcache_flush_ack_o`. Sampling them every 100 cycles under `+hole`
gives the whole shape: `dcflush` rises at 2 342, stays high with the acknowledge low while the I-cache offers
nothing (`icreq=icrdy=0`) and the VIQ empties at about 3 000, and the acknowledge arrives at 4 408 - one cycle
after which the self-jump retires and the bench closes its window.

A second, permanent line reports the same thing without a plusarg, and also counts the traffic the core's own
port carries while the flush is outstanding, because that is what separates a directory walk from a write-back
of held data:

```
flush: dcache 2067 cycles [1559..3625] ack=3625, core port during it ar=0 aw=2 w=4
```

#### 15.90.2 Every kernel's flush: same traffic, two durations

`+osd=4`, 1 024 elements each; "tail" is run end minus the cycle the acknowledge arrives, i.e. the bench's own
back-door comparison of the result arrays, during which the DUT is idle:

| kernel | run cycles | flush cycles | flush window | tail | read / write bursts during flush |
| --- | --- | --- | --- | --- | --- |
| `stream` | 1 123 | **19** | [883..901] | 222 | 0 / 2 |
| `dual` | 1 698 | **19** | [1 255..1 273] | 425 | 0 / 2 |
| `pipe` | 1 003 | **19** | [481..499] | 504 | 0 / 2 |
| `gather` | 3 857 | **2 067** | [1 570..3 636] | 221 | 0 / 2 |

*(The cycle numbers in this table are re-measured after §15.92 put the two-instruction `mstatus` write in
every kernel's prologue; that section lists the deltas, which are all in the per-program constant.)*

The write-back is identical in all four: two write bursts (the sentinel line and the DONE line), four beats
total, and no reads. So the gather's extra 2 048 cycles move no data. §15.89.3's remaining candidates are
settled by construction: the DONE-store write-back is the first of those two bursts and it happens inside the
19-cycle case as well, and the store-commit handshake cannot produce a retire-free interval.

#### 15.90.3 The 2 048 cycles are bounded but not attributed

Five experiments, each a rebuild of one kernel image (seconds) rather than of the RTL:

| variant of `soc_gather` | flush cycles |
| --- | --- |
| `+osd=1` / `2` / `4` / `8` | 2 067 at all four |
| indexed load replaced by a unit-stride load | 2 067 |
| index and gather-base addresses moved to other 4 KiB pages | 2 067 |
| 4 096-iteration scalar delay before the DONE store, so the vector machine is long drained | 2 067 |
| a second `fence.i` immediately after the first | 3 (the second one) |

So the extra cost is not memory depth, not the indexed access, not the addresses, not outstanding vector
traffic, and it does not repeat once the first flush has run: it is a property of the *first* flush in that
image. 2 048 being the line count is the shape of a full directory walk, but the trace cannot separate "walk
the directory" from "wait 2 048 cycles for something", and nothing inside the window is Aurora RTL - it is
CVA6's adapter and HPDcache's flush path. It is recorded as measured and unattributed rather than explained.
What it is *not* is vector work, and that is all the throughput numbers need.

#### 15.90.4 Correction to §15.89.3: the window was measured to the wrong cycle

§15.89.3 reported a "closing window" of 118 / 105 / 208 / 1 945 / 6 565 cycles and said that in every case the
window ran with **zero idle cycles, i.e. the vector machine busy throughout**. Both statements come from the
same two mistakes and both are wrong.

**The arithmetic.** The window was computed as `cycles - st_mark_cyc` at the end of the run, which is the
interval from the last store completion to the *end of the simulation*, not to the cycle the bench closes its
window. For `len` at 64K the bench closes at 43 495 - *before* the last strip's store completion at 43 586 -
so the true closing window there is negative and the 6 565 cycles are the bench comparing 3 x 65 536 elements
through the back door with the DUT idle. The same measurement printed "0 idle" for that run because
`sc_total_cyc` and `sc_empty_cyc` stop counting once `sc_done_q` is set; nothing was busy, the counter was
simply not running any more.

**The conclusion that followed.** Since the vector machine is idle during the tail and held in the fence
during the flush, "the vector machine is busy throughout" does not hold for any of the five rows. For the
gather at `+osd=1` the epilogue line prints 1 479 idle cycles of 1 684 - the opposite of what §15.89.3 says it
printed.

#### 15.90.5 What the fit was absorbing: 0.0997 cycles per element of bench time

The tail is not a constant. Across the four lengths of the same source it is 221, 529, 1 757 and 6 656 cycles:

| N | total cycles | tail | total minus tail |
| --- | --- | --- | --- |
| 1 024 | 1 123 | 222 | 901 |
| 4 096 | 3 459 | 530 | 2 929 |
| 16 384 | 12 799 | 1 758 | 11 041 |
| 65 536 | 50 157 | 6 674 | 43 483 |

The tail fits `119.83 + 0.10001 N`: the bench's per-element comparison costs **0.1000 cycles per element**, which
is 13% of the fitted slope §15.76 (0.772) and §15.83 (0.748) published. Refitting the same four points after
subtracting it:

```
T_measured = 345.46 + 0.76007 N    -> 1.316 elements/cycle   (what the report said)
T_minus_bench = 225.63 + 0.66006 N -> 1.515 elements/cycle   (the machine)
```

and 0.66006 cycles per element is 169.0 cycles per 256-element strip - the interval §15.89.1 read from the
store-completion markers, 169, to four digits. (Re-measured after §15.92: the slope is identical to the digit
and only the intercept moved by the prologue's six cycles.) **The two independent measurements now agree**, which is the
useful part: the marker rate was right, the fit was right about its own points, and the difference between
them was the harness. §15.89.3's "roughly 22 cycles per strip of closing window" is this tail: 0.0997 x 256 =
25.5, against the 22 the fit implied.

So the number to quote for `stream` at `+osd=4` is **1.514 elements per cycle**, and every earlier
elements-per-cycle figure that came from dividing elements by the *run's* cycles is 12% pessimistic by
construction.

#### 15.90.6 What changed in the harness, and what did not

Added: the `flush:` summary line (always printed, 19 cycles of output), and `+hole` sampling (off by default).
Not changed: the kernel images. Their end-of-program `fence.i` buys exactly one thing - the `note: the done
flag is still in the data cache` line becomes a silent success - and the array comparison, which is the actual
evidence, does not need it. Removing it would delete the gather's 2 067 cycles from the run time, and it is
left in place on purpose: the differential (`soc-diff-gather`) compares the retired stream against Spike, and
a barrier at the end of a program is worth having in that stream. The cost is now printed separately on every
run, so no future section can count it as vector time by accident.

### 15.91 `pipe`'s cadence is 119.75 cycles a strip: 2.14 elements/cycle, and the 3.03 reading was a boundary

§15.89.2 left `pipe` between 2.15 and 3.03 elements per cycle because four unrolled strips give three
store-completion intervals and the last of them has nothing behind it: 119, 119, 50 cycles. Read as the mean of
the two equal intervals that is 2.15; read as "512 elements per 169 cycles", pairing the last strip with a
steady one, it is 3.03. The image that settles it is the same program with its four strips repeated - seven
intervals instead of three - and it settles the lower number.

#### 15.91.1 The image, and why repeating is legitimate

`soc_pipe.S` is hand-unrolled with one base register per strip per array (`s0`-`s11`), so eight *distinct*
strips would need 24 scalar registers. The second pass (`-DREPEAT2`, `make soc-prog-pipe8`) reuses the same
twelve base registers and therefore the same addresses: it computes the same 1 024 elements a second time and
writes them over the first pass's results. That keeps the arrays, the fill and the array comparison unchanged,
so the existing `pipe` kernel branch in the testbench checks the whole image with no new code - and it adds a
write-after-write against data the first pass may still be draining, which is now covered: 7 checks, 0 errors.

The vector registers are new (`v13`-`v24`), the `vsetvli` is not repeated, and there is no scalar instruction
inside the second pass's body. The run is `make soc-pipe8` (`+osd=4`).

#### 15.91.2 The intervals

| image | store-completion intervals (cycles) | run cycles | flush |
| --- | --- | --- | --- |
| 4 strips | 119, 119, 50 | 1 003 | 19 |
| 8 strips | 119, 119, 50, **191**, 119, 119, 50 | 1 482 | 19 |

The pattern is periodic and it says what the 50 was: a strip whose *successor's loads are already in flight*
completes its store 119 cycles after the previous store, and the **last strip of a pass**, which has no
successor scheduled, completes in 50. So the two numbers are not two candidate rates; they are the chained
strip and the unchained one. The 191 is the pass boundary - the second pass's first store has to wait for its
two loads to be issued and its add to run, with the 12 scalar `li` instructions of the pipelining preamble
still in the stream.

#### 15.91.3 The fit, and what it retracts

Two points on the same image, `+osd=4`, 256 elements per strip:

```
T(4 strips) = 1 003
T(8 strips) = 1 482   ->  slope 119.75 cycles/strip, intercept 524 cycles
```

256 / 119.75 = **2.138 elements per cycle**, against a 64-beat read-channel floor of 4.00 per cycle: **53% of
the floor**, and 169.0 / 119.75 = **1.41x `stream`'s rate**. At the bench's default `+osd=1` the same two
points are 1 048 and 1 572, slope 131, 1.954 elements per cycle - 8% slower, which is the same order as the
8% the same change of memory model moves `stream` by (1 215 against 1 123), so the deeper read channel is not
specifically helping the pipelined kernel.

So §15.89.2's upper reading is retracted: **3.03 was a boundary artefact of averaging the last strip of a
four-strip pass into the steady state.** The honest figure for `pipe` is 2.14, and the software pipeline is
worth 1.41x `stream`, not "at least 1.4x and possibly 2x".

The 119.75 is also the first cadence in this report that is *not* dominated by the read channel's beat floor:
64 of the 119.75 cycles are the successor's two loads on a single-beat-per-cycle channel, and the remaining 56
are the FMA and the store drain behind it. A strip whose beats were halved would not go twice as fast - which
is the first evidence in the report that `pipe` at least is moving from bandwidth to execution.

### 15.92 `mstatus.VS` and `mstatus.FS`: the images were illegal, and now both sides are one image

§15.85 recorded a compliance gap on the DUT's side and the differential worked around it: the ISA raises an
illegal-instruction exception on an FP or vector instruction while `mstatus.FS` or `mstatus.VS` is Off, Spike
enforces that, and nothing in CVA6's pipeline nor in the CV-X-IF shim does. Both fields reset to Off, and the
SoC images in `verif/toolchain/soc/` never wrote them - so every program this report measures was executing
instructions that a compliant machine would refuse. The reference side was patched with a four-instruction
prelude in front of the payload (`li t0, (3 << 13) | (3 << 9); csrs mstatus, t0; j _start`), which is exactly
the kind of divergence a differential must not have: the two machines were not running the same program.

#### 15.92.1 The fix, and what it does not fix

Every kernel's `_start` now begins with the write a bare-metal program has to do itself:

```
    li      t0, (3 << 13) | (3 << 9)     # FS = Dirty, VS = Dirty
    csrs    mstatus, t0
```

Dirty for both is legal, needs no further maintenance for the life of these programs, and is what the prelude
used. With it in the payload the prelude is gone: `check_commit_trace.py` links the payload source with
`-e _start`, and the image test it used to do as a prefix now demands **equality of the whole `.text`** - which
it gets, byte for byte, on all three differentials. They pass with more instructions compared than before,
because the two prologue instructions are now in both streams:

| target | before | after |
| --- | --- | --- |
| `make soc-diff` (`soc_len_vl64`) | 326 retires, 122 writebacks | **329 retires, 124 writebacks** |
| `make soc-diff-stream` (`soc_stream`, PCs only) | 188 PCs | **193 PCs** |
| `make soc-diff-gather` (`soc_gather_vl64`) | 346 retires, 126 writebacks | **349 retires, 128 writebacks** |

The gap itself stays open and is worth stating plainly: **the DUT does not check `FS`/`VS`.** A program that
omits the write still runs to completion here and traps on Spike. Fixing that is a legality check on the
CV-X-IF path in CVA6's `id_stage` (VS) and on the FP path's CSR read (FS), i.e. an overlay patch, not a
testbench change; it is not in this section and it is the reason the images now set the fields themselves
rather than rely on being caught.

#### 15.92.2 What it moved: the per-program constant, and nothing else

Two instructions in the prologue moved every *absolute* cycle count in §15.76-§15.91 by a few cycles, and no
*rate* at all. Re-measured at `+osd=4`:

| kernel | before | after | delta | strip cadence |
| --- | --- | --- | --- | --- |
| `stream` | 1 117 | 1 123 | +6 | 169, 169, 169 (unchanged) |
| `dual` | 1 692 | 1 698 | +6 | 47/241 x3 (unchanged) |
| `pipe` | 992 | 1 003 | +11 | 119, 119, 50 (unchanged) |
| `pipe8` | 1 471 | 1 482 | +11 | 119, 119, 50, 191, 119, 119, 50 (unchanged) |
| `gather` | 3 846 | 3 857 | +11 | 392, 392, 392 (unchanged) |
| `soc_len` 1K / 4K / 16K / 64K | 1 117 / 3 453 / 12 793 / 50 151 | 1 123 / 3 459 / 12 799 / 50 157 | +6 each | 169 each (unchanged) |

The +6/+11 split is not the instruction count - the same two instructions are in every source - and is most
likely where the eight extra bytes land relative to the fetch lines of a `256`-cycle-cold I-cache (§15.84). It
is recorded rather than explained, and it does not matter: it is a per-program constant, which is what the
intercept of every fit in this report is made of.

The four-point length fit re-derived after the change is `T = 345.46 + 0.76007 N` measured and `T = 225.63 +
0.66006 N` with the bench's own comparison removed - **0.66006 cycles per element, i.e. 1.515 elements per
cycle**, against the marker interval's 169.0 cycles per strip (0.66016) to four digits. Both slopes are
identical to §15.90.5's to the last digit; only the intercept moved. §15.90.2's, §15.90.5's and §15.91's tables
have been re-measured in place and say so; the older absolute counts in §15.76-§15.89 are left as they were
measured, and this section is the correction to read them with.

#### 15.92.3 What a reader should do with the old numbers

Anything in this report before §15.92 that quotes a *total* cycle count for one of these five kernels is
6-11 cycles low against the current images, and anything that quotes a per-strip or per-element rate is still
right. That includes the differential counts (326/122 → 329/124 above), the length-fit slopes, the gather's
"8x over-fetch", and every `elements/cycle` column. No conclusion in §15.76-§15.91 changes, because none of
them was drawn from a constant.

### 15.93 The gather's line locality: a coalescer would cut 320 beats to 192, and 10% of the bytes are useful

§15.87 established that the gather pays a 64-byte read beat for an 8-byte element and concluded that the 8x
over-fetch "is the whole of its cost". The second half of that is right and the first half is not the whole
story: the index has *line* locality even though it has no element locality, and the amount of it can be
counted without touching the RTL. The testbench now does that on every `+kernel=gather` run, from the index
alone, before the kernel starts.

#### 15.93.1 The measurement

`idx[i] = (7i) mod 1024` as a byte offset into `A`, four strips of 256 elements:

```
gather: 1024 elements touch 128 distinct 64-byte lines of A, at most 8 elements each
gather: elements per line: 1:0 2:0 3:0 4:0 5:0 6:0 7:0 8:128 9+:0
gather: strip 0: 256 elements over 128 lines: 192 beats coalesced, 320 today
gather: useful 8192 bytes of 81920 transferred (10.00%), coalesced 24576
```

Every one of `A`'s 128 lines is touched exactly eight times over the program, and each strip of 256 elements
touches **all 128 of them, twice each**. So a coalescer that merged the elements of a line would spend one beat
per line instead of one per element:

| per strip | read beats | bytes moved | useful fraction |
| --- | --- | --- | --- |
| today (one beat per element) | 256 + 64 = **320** | 20 480 | 10% |
| one beat per line | 128 + 64 = **192** | 12 288 | 17% |

The 64 in both rows is the strip's two unit-stride loads (`idx` and `B`, 32 beats each). 320 / 192 = **1.67x
fewer read beats**, and over the whole program 81 920 bytes become 24 576.

> **Corrected by §15.103.** "bytes moved" here is `beats x 64`, the lane-bytes convention, and "useful fraction"
> is the data channel's lane utilisation. It is not DRAM efficiency, which this bench cannot measure.

This corrects the working assumption recorded with §15.87's plan - that this index has "no locality, so a
coalescer would gain nothing here". It has no *element* locality (no two consecutive indices are adjacent, so a
burst-per-element unit cannot help) but the array is 8 KiB and a strip reads all of it, which is exactly the
case a line buffer is for.

#### 15.93.2 What it would be worth, and why it is measured rather than built

The gather is at 82% of its beat floor (§15.89.1), 392 cycles a strip for 256 elements, so a coalescer that
achieved the floor would take 392 x 192/320 = **235 cycles a strip, 0.653 -> 1.09 elements per cycle**. That is
the ceiling and it assumes the merged beats are as easy to schedule as the current ones, which they are not:
they are 1.67x fewer but each one now has *two* destinations.

The interface change that costs is on the write side, not the address side. Today the HOLSU's response path
knows statically that beat *b* of element *e*'s burst belongs to element *e* - one lane, one slot. A coalesced
beat carries eight consecutive elements of `A` and the two that were asked for sit at arbitrary offsets in it,
so the write path needs (a) a byte-rotate of the beat against the requested offsets, (b) a per-element
destination vector instead of a single lane/slot, and (c) a merge policy for lines that arrive out of order
relative to the strip's element order. That is a change to `sxrv_holsu`'s completion path and to the VRF write
port's address generation - the same path §15.90 found the mask unit will also need - and it is not something
to begin from a beat-count bound alone.

So the number is recorded and the RTL is not written in this section. What changed is that the case for the
coalescer is now quantitative and this index is the demonstration: 1.67x on beats, 3.3x on bytes, with the
whole of the cost in the scatter-back path rather than in the request path.

One option that is *not* worth doing on this model, and it is worth saying because it is the obvious one:
narrowing the read to eight bytes (`AxSIZE = 3`). It changes the bytes on the wire and not the number of
requests, and this bench's memory model charges one beat per request whatever its size - so it would measure
zero here. On a real DDR the request count is what costs, which is why the coalescer is the lever and the
beat size is not.

### 15.94 The vector path is physically addressed: `satp` is not consulted and the L2 TLB is a unit-test module

The M0.1 list's last item is the memory-management path, and the review that set it said the core's memory path
"is still mostly a physical-address pass-through". That is not an impression to argue about; it has a witness
now, and this section records the witness, the inventory behind it, and the interfaces a fix has to add.

#### 15.94.1 The inventory

| piece | state |
| --- | --- |
| `rtl/sxrv/sxrv_l2tlb.sv` | 249 lines, three request ports (scalar core, HBLSU head/tail, HOLSU), one outstanding page fill with miss-merging onto it, PTW request/response, `flush_i`, hit/miss/fill counters. **Instantiated in exactly one place: `verif/tb_sxrv_periph.sv`.** Not in `sxrv_core`, not in `sxrv_backend`, not in the SoC. |
| translation in the LSUs | none. `sxrv_hblsu` takes the operation's base address and puts it on `ARADDR`/`AWADDR`; `sxrv_holsu` adds the index register's element. Neither module has a translation, permission or `PMA`/`PMP` port - `grep -c tlb` is 0 in both. |
| entry contents | tag and PPN. No ASID, no R/W/X/U bits, no global bit. `flush_i` drops the whole array. |
| `satp`, `priv` | not an input to anything in `rtl/sxrv/`. The vector machine cannot tell whether the core is translating. |
| vector `flush_i` domain | **already unified in shape.** Faults and kills drop everything in flight (`ar_stop`, `st_drop`, the kill latch, the HOLSU's own translation drop), and the HOLSU's comment at `sfence` says an `sfence` on `sxrv_l2tlb` "means the same thing". So the flush side of the unification is done: one domain, one granularity. The translation and permission side is not. |

#### 15.94.2 The witness

`make soc-satp` builds the `stream` program with `#ifdef SET_SATP`, so its prologue writes `satp = MODE 8 (Sv39),
PPN 0x80000, ASID 0` - a page table that does not exist - and then runs the same four-strip loop. A machine
that honours `satp` page-faults at the first access. What happens instead:

```
satp: Sv39 855 cycles from 285 (satp=8000000000080000), vector ar bursts issued under it 32
kernel=stream cycles=1140 accepts=20 dispatches=16 dual=0 faults=0
port: r_beats=256 w_beats=128 ...
checks=7 errors=0
```

**855 cycles of Sv39, 32 vector read bursts, 256 read beats and 128 write beats issued under it, 0 faults, and
the array comparison passes.** The vector path did not just tolerate the mode; it ignored it, and produced the
right answer for the physical addresses it used. That is worse than faulting: a machine that refuses vector
memory while `satp.MODE != Bare` is incomplete but legal, and one that silently uses the virtual address as a
physical one can write another process's memory.

The image is the regression this work will be judged by: **the day the translation port exists, `make soc-satp`
must fault instead of passing**, and that flip is the test.

> **Corrected by §15.100: the witness was run in M-mode, where a physical access is legal.** Writing `satp` does
> not require translation; with `MPRV = 0` and effective privilege M, every access is physical on a compliant
> machine too. So this run demonstrates that the vector path does not *consult* `satp` (which the source confirms
> independently - nothing in `rtl/sxrv/` reads it) but it is not, by itself, an architectural violation, and the
> sentence above about "an MMU that lies" overstates it. The test that would be a violation is an S-mode one.

#### 15.94.3 How much translation the vector path would actually ask for

The demand is small and this is the useful part of the inventory, because it says the design problem is
permissions and fault semantics, not TLB bandwidth:

* the measured stream issues **32 read bursts for the whole program**, 8 a strip for 64 beats, because the
  HBLSU splits a load into beat-runs and presents a burst's head and tail addresses as two lookups rather than
  one per element;
* a strip is 2 KiB of `A`, 2 KiB of `B`, 2 KiB of `C` - at 4 KiB pages at most two pages per array, so at most
  8 pages a strip and every one of them a hit after the first strip;
* the gather is the worst case in the report and it is 8 KiB of `A` (2 pages) plus `idx` and `B`: the same 8
  pages a strip, 256 lookups if the HOLSU translated per element, 2 if it translates per page.

An L2 TLB of `TLB_ENTRIES` entries with one outstanding fill is already far more than these kernels need. What
it does not have is what an operating system needs.

#### 15.94.4 The interfaces a fix adds, and what this section does not do

Four gaps, in the order they block each other:

1. **`satp`/`priv` out of CVA6.** `csr_regfile` already produces `satp_ppn_o`, `satp_asid_o` and `flush_tlb_o`
   at the pipeline level; exporting them from the `cva6` module is a fifth overlay patch, the same mechanism as
   `0001`-`0004`. Nothing in `deps/cva6` changes.
2. **A translation port on each LSU** with the L2 TLB's own handshake (`req_valid`/`req_ready`/`rsp_valid`/
   `rsp_ack`/`ppn`/`fault`), HBLSU on port 1 with its head/tail pair and HOLSU on port 2. The rule the HBLSU
   already carries at a 4 KiB boundary - the address arithmetic is checked across one at `base = 0xEF00`, and a
   beat never straddles a page - becomes the page rule: a burst may span a page only if both ends translate to
   consecutive physical pages.
3. **Protection metadata in the entries** - ASID, R/W/X/U, global - and a `PMA`/`PMP` window check in front of
   the translation. Today an entry is a tag and a PPN, so a hit cannot fail, and a vector store cannot be
   refused.
4. **Fault restart for a memory operation.** The vector machine has a precise recovery for a VFU fault
   (§15.60-§15.65); a memory fault needs the same transaction plus the guarantee that nothing reached memory,
   which the store gate's commit rule already provides: a store is announced only after the commit grant, so a
   fault before it is a fault with no side effect. The load side needs the outstanding-request drain the kill
   path already does.

**None of that RTL is in this section**, and the reason is the first item: the `satp`/`flush_tlb` export is a
change to the interface between the two cores, and it has to be made together with the PTW-sharing decision -
one walker for the whole core, which changes CVA6's MMU port list, or a private one for the vector unit, which
duplicates a page-table walker. That is a design decision worth taking on its own, and the witness above is the
argument for taking it: the current behaviour is not "no MMU", it is "an MMU that lies".

### 15.95 The dependent chain is 6% slower than the independent one, and the difference is a VRF bank conflict

Every kernel in this report until now overlaps independent work on purpose, which is why §15.86 found zero
refused element reads: none of them ever asks for an element early. This section adds the two images that ask,
and the control that makes the answer mean something.

#### 15.95.1 The pair

`soc_chain.S` (`make soc-chain`), four strips of 256 elements, each strip

```
v1 = A    v2 = B
v1 = v1 + v2   x8        # each reads what the previous writes
C  = v1
```

`soc_indep.S` (`make soc-indep`) is the same program with the same eight adds, the same two loads and the same
store, except that the eight adds write eight different registers (`v3`-`v10`) and none reads another's
destination. **Identical datapath work, identical traffic, one dependency.** The results differ and are both
checked: `C = (1 + 2K) i = 17i` for the chain, `C = A + B = 3i` for the twin, on the same three arrays.

#### 15.95.2 The measurement

`+osd=4`, strip-completion intervals:

| kernel | intervals | mean | run | lane `wait` | lane `bank` | lane `front` |
| --- | --- | --- | --- | --- | --- | --- |
| `chain` | 737, 673, 737 | **716** | 3 323 | 221 | **192** | 8-20 |
| `indep` | 673, 673, 673 | **673** | 3 131 | 32 | **0** | 8-20 |

The datapath floor is 8 adds x 64 elements per lane = **512 cycles a strip**. So the twin runs at 76% of the
floor and the chain at 71%, and **the dependency costs 6.4% of the strip**: 43 cycles over eight adds, 5.4 a
dependent add.

That is the first measured answer to the chaining question the review put at the top of the project. It is not
"chaining is missing": if each add waited for the whole producer, the chain would cost eight times the
producer-completion latency and the interval would be several times 673. The operations *are* overlapping
element-wise.

#### 15.95.3 Where the 6% goes: the register file, not the dependency logic

The per-lane counters say it directly. The chain's extra 192 cycles per lane are **`bank`** - VRF bank denial -
and the twin has none. Overlapping two operations by elements means both are reading the register file in the
same cycle, one for the consumer's operand and one for the producer's next element, and that is a port
contention the independent kernel never creates:

| per lane, four strips | `retire` | `wait` | `bank` | `front` | `idle` |
| --- | --- | --- | --- | --- | --- |
| `chain` | 2 048 | 221 | **192** | 8-20 | 140 |
| `indep` | 2 048 | 32 | **0** | 8-20 | 140 |

`retire` is 2 048 in both, which is the arithmetic - 8 operations x 256 elements - so the datapath is doing the
same work and the difference is where it stands still. `front` is 8-20 cycles a lane in *both*: the readiness
frontier is not what limits either kernel, which is the same conclusion §15.86 reached from the other side.

Two consequences:

**The next lever for chaining is the VRF's bank hash, not the frontier logic.** A 6% loss that shows up entirely
as bank denial under two simultaneous readers is the same mechanism §15.79 attacked for one reader; a hash that
keeps two read streams apart is a smaller and better-targeted change than anything in the sequencer.

**And the remaining 24% is per-operation overhead, not dependency.** Even the independent twin is 161 cycles a
strip above its 512-cycle floor, 20 cycles an operation, with 32 of those 161 showing as `wait` - the operand
collector preparing a two-operand operation and the FMA's own initiation, which is the M2 item the review called
"the operand collector reads three operands when the instruction needs two".

> **Corrected by §15.96.** The 512-cycle floor ignores the strip's fixed 97 cycles (two loads, one store, the
> loop), so the headroom is 64 cycles - **10.5%, not 24%** - and a sixteen-add image shows the marginal cost per
> operation is 72 cycles against a 64-cycle floor while the mean latency is 72.5: nothing overlaps, which is
> op-seriality in the lane rather than the operand collector's operand count.

#### 15.95.4 What this section does not do

It does not change the VRF bank hash and it does not touch the operand collector. Both are now measured targets
with a bound: a bank hash that removed the chain's 192 cycles would take the chain from 716 to 673 a strip
(6%), and an operand collector that removed the twin's 161 would take both to 512 (24%). The second is four
times the first and is the one the review asked for.

### 15.96 The lane is op-serial: two points give `97 + 72K`, and that corrects §15.95's 24%

§15.95 measured a strip of eight independent adds at 673 cycles and set it against a 512-cycle "floor" - 8
operations x 64 elements per lane - and read the difference as per-operation overhead worth 24%. That was the
wrong floor: a strip also contains two loads, a store and the loop's scalar work, and none of that is per
operation. One more image separates the two.

`soc_indep16.S` (`make soc-indep16`) is `soc_indep.S` with sixteen independent adds a strip instead of eight:
the same two loads, the same one store, twice the arithmetic. Both images check `C = A + B = 3i`.

| image | adds a strip | strip interval | run | compute ops | mean dispatch-to-completion |
| --- | --- | --- | --- | --- | --- |
| `indep` | 8 | **673** | 3 131 | 32 | 73.00 |
| `indep16` | 16 | **1 249** | 5 435 | 64 | 72.50 |

Two points, same program:

```
T(strip) = 97 + 72 K      (673 at K = 8, 1 249 at K = 16)
```

So a strip's fixed part is **97 cycles** (two loads of 64 beats, one store of 32, and the loop) and each
operation costs **72 cycles** marginally, against a 64-cycle datapath floor: 12.5% over. The mean
dispatch-to-completion latency is 72.5, *equal to the marginal cost*. That equality is the finding: **an
operation occupies its lane for its whole latency and the next one does not start inside it.** A lane that
overlapped two operations would show a marginal cost near 64 with a latency of 72 - the latency is what the
completion counts, and it is what gates the next dispatch.

#### 15.96.1 Correction to §15.95: the headroom is 10.5%, not 24%

§15.95.3 and §15.95.4 compared 673 against `8 x 64 = 512` and called the remaining 161 cycles per-operation
overhead, 24% of the strip. With the fixed 97 separated out, the achievable floor for eight adds is
`97 + 8 x 64 = 609`, and the gap is **64 cycles, 10.5%**, which is the 8 per operation and nothing else. The
24% figure was a per-strip cost charged to per-operation work, and the sentence in §15.95.3 that attributed the
gap to "the operand collector preparing a two-operand operation" is wrong: the operand collector's share is at
most the part of the 8 that is not the FMA's own pipeline depth, and the mechanism that turns 8 into a full
serial cost is that nothing overlaps.

What survives from §15.95 is the VRF half, which was measured on a paired control and does not depend on the
floor: the dependent chain's extra 192 cycles per lane are bank denial and the independent twin has none.

#### 15.96.2 The two levers, in the order the numbers put them

| lever | worth | where |
| --- | --- | --- |
| op-level pipelining in the lane (start op k+1's operand read during op k's tail) | **10.5%** on both add kernels, more on shorter strips | `sxrv_lane`'s single-in-flight state |
| a VRF bank hash that keeps two read streams apart | **6.4%** on the dependent chain, 0 on the independent twin | `sxrv_vrf`'s bank selection |
| the operand collector reading one operand fewer | at most a few cycles of the 8, unmeasured | `sxrv_lane`'s collector |

The first is the one to do next, and it is a smaller change than it sounds: it needs the lane to hold two
operation contexts - the executing one and one being prepared - which is the same queue the review's FMA table
asks for at four to eight entries, and it is the difference between this lane and an FMA with an initiation
interval of one.

> **Corrected by §15.97.** The "tail" in that sentence does not exist: the VFU's simulation counters show
> `drain = 0` on every kernel, so an operation has nothing after its last element to overlap. The 7 cycles are at
> the operation's *head* - the first element waits for operands that are only fetched once the operation is
> accepted - so the queue has to be filled from the previous operation's walk, not its tail. The bound is
> unchanged (71 -> 64 a walk, 673 -> 609 a strip).

Neither is implemented in this section. Both have a bench: `make soc-indep` for the first (673 -> 609),
`make soc-chain` for the second (716 -> 673).

### 15.97 The 8 cycles are at the head of an operation, not its tail

§15.96 left two candidate explanations for the 8 cycles an operation costs above its 64-cycle datapath: a
*drain* (the last elements' FP results arriving after the walk) or a *head* (the first element waiting for its
operands). The answer decides where the pipeline goes, and the VFU can count it: an operation is "walking" while
a lane still has elements to issue and "draining" once every lane is done and the completion has not fired yet.
Two simulation-only counters in `sxrv_vfu` (`ifndef SXRV_SYNTH`, printed as `vfu:` on every run) do that.

#### 15.97.1 The measurement

| kernel | ops | walk cycles | drain cycles | walk/op | drain/op | lane `bank` |
| --- | --- | --- | --- | --- | --- | --- |
| `indep` (8 adds) | 32 | 2 272 | **0** | **71.00** | 0.00 | 0 |
| `indep16` (16 adds) | 64 | 4 512 | **0** | **70.50** | 0.00 | 0 |
| `chain` (8 adds, dependent) | 32 | 2 464 | **0** | **77.00** | 0.00 | 192 |

**Drain is zero in every kernel.** An operation does not sit waiting for results after its last element; the
lane's completion is exactly the last writeback, and there is no tail to overlap. The hypothesis I put in the
previous section - that the next operation could start its operand reads during the current one's *tail* - is
refuted by the hardware: there is no tail.

So the 8 cycles are inside the walk: 64 elements take 71 cycles, i.e. an element every 1.11 cycles, with the
last element issued and written in the same cycle the walk ends. The 7 surplus cycles are at the *head* of each
operation - the first element's operands are not available when the walk starts, because the register file read
for element 0 begins when the operation is accepted, and nothing fills that latency.

The chain's 77.00 against the twin's 71.00 is the same 6 cycles a lane that §15.96 measured as bank denial
(192 cycles over 32 operations), now visible per operation rather than as a total.

#### 15.97.2 What this changes about the lever

The lever is not "start the next operation during the current one's drain"; it is **fill the current
operation's head with the previous operation's work** - i.e. an operand queue that begins fetching operation
k+1's first elements while operation k is still walking, and a lane that can issue k+1's element 0 in the cycle
k's last element writes. That is the review's four-to-eight-entry operand queue, and it is worth 7 of the 72
cycles a marginal operation costs (9.7% of the marginal, 10.5% of the strip at K = 8, as §15.96 computed).

The bank hash is the second-order item and it is now separable: 6 of the chain's 77 against 0 of the twin's 71.

#### 15.97.3 What is not done, and why this section stops here

No RTL is pipelined in this section. The change the measurement calls for is an operand queue plus a lane that
can start an operation with its first operands already fetched, and that is a rewrite of `sxrv_lane`'s front end
(1 016 lines, one operation context by construction) whose failure mode is a silent data hazard rather than a
compile error. Doing it with a 9.7% bound and no per-element trace of where the head cycles go would be
guessing with the project's most delicate module. The counters that produced this section are permanent, so the
next attempt can be judged per operation instead of per run: `walk/op` must fall from 71 to 64 without `retire`
moving, and `make soc-indep` must go from 673 to 609 a strip.

> **Corrected by §15.98.** The "head" here is 1.25 cycles, not 7: the lane's own head counter shows the first
> element waits one cycle for its read. The 7 are 180 cycles of operand-missing (`wait_rd`) scattered through the
> walk, 5.6 an operation, and `blocked = 0` says the launch gate never refuses. So the queue has to be a
> **read-ahead pipeline** in the operand path - issue element *i+d*'s read while element *i* launches - rather
> than a prefetch of the first operands.

### 15.98 The 7 cycles are operand-read latency scattered through the walk, not a startup

§15.97 put the 7 surplus cycles of a 64-element walk at the operation's "head". Two lane counters now split an
operation's whole life instead of only its head (`head:` and `walk:` lines, printed on every run, both inside
`ifndef SXRV_SYNTH`): the head counts cycles from `start_i` to the first element launched, and every busy cycle
thereafter is classified as an element launched (`go`), operands present but not launched (`blocked`), or an
operand still missing (`wait_rd`).

#### 15.98.1 The measurement

| kernel | ops | elements launched (`go`) | head | `wait_rd` | `blocked` | walk cycles |
| --- | --- | --- | --- | --- | --- | --- |
| `indep` | 32 | 2 048 | **1.25** | **180** (5.6/op) | **0** | 2 272 |
| `indep16` | 64 | 4 096 | 1.12 | 340 (5.3/op) | **0** | 4 512 |
| `chain` | 32 | 2 048 | 1.34 | 372 (11.6/op) | **0** | 2 464 |

`go` is exactly the arithmetic - 2 048 elements for 32 operations of 64 - so every element that runs, runs in
one cycle. Three things follow, and the first is a correction:

**The head is 1.25 cycles, not 7.** The startup hypothesis of §15.97 is wrong: the first element waits one cycle
for its register-file read and no more. The head can be at most 3 cycles (`max 3`) and averages 1.25.

**`blocked` is exactly zero in all three kernels.** The launch gate never refuses an element whose operands are
present: the FP input is never the limit, which also means the "FP in-flight" limit the review worried about is
not binding at one element per cycle.

**The 7 cycles are 180 cycles of `wait_rd` spread through the walk** - 5.6 an operation - plus the 1.25-cycle
head and ~1.4 cycles of start/done bookkeeping the classifier does not count. So an operation stalls about six
times for about one cycle each, wherever the read for the next element has not returned yet. That is a
read-ahead depth problem, not a startup problem: the lane issues the read for element *i+1* too late to have it
in the cycle element *i* retires.

The chain doubles it (372 against 180) which is consistent with §15.96's bank figures from the other direction: a
denied bank read is an operand that arrives late, and this classifier sees it as `wait_rd`.

#### 15.98.2 What the queue has to be

So the operand queue the review asks for is a **read-ahead pipeline in the lane's operand path**, not a startup
prefetch and not a queue at the VFU boundary: issue the read for element *i+d* in the cycle element *i* is
launched, with *d* deep enough to cover the register-file latency. `blocked = 0` says nothing else is needed at
the launch end.

Its bound is unchanged and now attributed: 5.6 cycles an operation on the independent kernel (7.9% of a
71-cycle walk, 8.3% of the 72-cycle marginal cost) and 11.6 on the chain (15%).

> **Half-corrected by §15.99.** Splitting those cycles by whether a request was outstanding shows 172 of the
> 180 on the independent kernel had **nothing asked at all** and only 8 were a late read, so a deeper read-ahead
> recovers 8 there; on the chain 200 are genuine late reads, so it is the right lever for the chain and the wrong
> one for the twin.

#### 15.98.3 What was learned from getting the counters wrong

The first version of these counters was written inside the head's `else` branch and reported `go = 0` and
`wait_rd = 40` - the head total, not the walk's. It was caught because `go = 0` is impossible when 2 048
elements launched: a counter that cannot disagree with itself is worth less than one that can, and the fix was to
classify every busy cycle in its own block rather than reuse the head's gate. Both versions are recorded here
because the wrong one is what a plausible-looking instrumentation looks like.

### 15.99 The missing operands are mostly *not asked for*: 172 of 180 have no request outstanding

§15.98 concluded that the walk's 5.6 lost cycles an operation were operand-read latency and prescribed a deeper
read-ahead. One more classifier splits the operand-missing cycles by whether a request was outstanding at all:
`wait_rd` (a read is in flight, its data late) and `noreq` (nothing asked this cycle). They have different owners,
and on the independent kernel the answer is not the one §15.98 predicted.

| kernel | `go` | `wait_rd` | `noreq` | `blocked` |
| --- | --- | --- | --- | --- |
| `indep` | 2 048 | **8** | **172** | 0 |
| `chain` | 2 048 | **200** | **172** | 0 |

**On `indep`, 172 of the 180 missing-operand cycles have no register-file request outstanding at all, and only 8
are a late read.** So a deeper read-ahead pipeline would recover 8 cycles out of 180 on this kernel: the
prescription in §15.98.2 is wrong for the independent case. Something in the *request generation* leaves a cycle
empty roughly 5.4 times an operation while an operand it needs is missing.

**On `chain`, the split is the other way round**: 200 cycles of genuine late reads against the same 172 of
`noreq`.

> **Corrected by §15.101.** The probe §15.99.1 asked for was built and answers *neither* candidate: no port is ever
> offered data it did not ask for (`stray = 0` in all six kernels), and the 172 cycles are the operation's **first
> request** (32, one an operation) and its **result tail** (140, the results it still owes when its walk ends). So
> the sentence below - "something in the *request generation* leaves a cycle empty" - is wrong about the owner:
> there is no hole in the request path, and the read-ahead queue's lever is `wait_rd`, which on `indep` is 8 cycles.
 Its extra 192 cycles over the twin (measured as bank denial in §15.96) are exactly this - a denied read
is a read whose data is late - so for the chain the read-ahead depth *is* the lever, and for `indep` it is not.

The `noreq` count is the same 172 in both kernels, which is itself informative: it is independent of the
dependencies and of the bank behaviour, so it is a property of the collector's request schedule rather than of
the traffic.

#### 15.99.1 What the code says, and what it does not settle

`req_raw` is a combinational expression with two arms: the completion cycle asks for all ports (`issue_next`),
and every other cycle asks only for the operands that are neither held nor arriving:

```
req_raw = issue_next ? {OP_PORTS{1'b1}}
                     : ({OP_PORTS{collect_q}} & ~opv_q & ~rd_valid_vfu[OP_PORTS-1:0]);
```

Two mechanisms can leave it zero while an operand is missing, and this measurement cannot tell them apart:

* the `~rd_valid_vfu` term masks a request for a port whose data is valid *this* cycle, while the capture term,
  `opv_now = opv_q | (rd_valid_vfu & req_q)`, only accepts data for a port requested *last* cycle. A port whose
  data arrives without having been requested last cycle is neither captured nor re-requested - a one-cycle hole
  that this counter would see as `noreq`;
* `collect_q` is high for the whole walk (it is only cleared at the last element), so the other arm - a
  collector that is not collecting - is excluded by the code and does not need a probe.

So the next probe is a single bit: was `rd_valid_vfu[p]` high while `req_q[p]` was low, on a `noreq` cycle. If it
was, the capture predicate and the request predicate disagree about who owns a datum, and the fix is one line of
the collector rather than a pipeline; if it was not, the hole is somewhere in `opv_q`'s update instead.

#### 15.99.2 What is now known about the 10.5%

The 64 cycles an eight-add strip loses above `97 + 8 x 64` decompose, for the independent kernel, into 172
`noreq` cycles (~2.7% of the strip), 8 late reads, 40 head cycles and ~44 cycles of start/done bookkeeping over
four strips. None of those is fixed by the operand queue §15.96 proposed, and three of them are smaller than the
measurement noise of a single run. That is worth saying plainly: the operand queue the review asks for is
justified by the *chain* (200 cycles of late reads, 15%), not by the independent kernel, whose loss is a
one-cycle hole in its collector that a probe has not yet confirmed.

> **Corrected by §15.101.** There is no one-cycle hole: the mask and the capture agree by construction, and the
> probe reports zero in every kernel. The conclusion that survives is the *conclusion*, and it survives for a
> reason this section did not have: `indep` has almost no `wait_rd` (8 cycles), while the chain has 200.

### 15.100 The `satp` witness was run in M-mode, where a physical access is legal

§15.94.2 drew a strong conclusion from `make soc-satp` - "an MMU that lies" - and that conclusion does not follow
from the experiment. The privileged specification makes the effective privilege, not the value of `satp`, decide
whether an access is translated: a machine-mode access with `mstatus.MPRV = 0` is a physical access **even with
`satp.MODE = Sv39`**. The SoC images never leave machine mode - they are a bare-metal program with no trap into S
or U and no `mret` to get there, and the differential's Spike log confirms it, since every retire record in it
carries privilege `3` (the field `check_commit_trace.py` documents as "the privilege mode").

So the run measured is *architecturally permitted*. What it actually establishes is narrower and still worth
having:

* nothing in `rtl/sxrv/` reads `satp`, `priv` or `MPRV` - the vector LSUs have no translation port at all, which
  is a statement about the hardware that the source settles without a simulation;
* with `satp.MODE = Sv39` the vector path issued 32 read bursts and 128 write beats and none of the core's state
  noticed, which shows the *absence* of a translation interface rather than a *violation* of one;
* and it cannot be used as the regression for the fix, because a compliant machine would run that program to
  completion as well.

#### 15.100.1 The matrix the experiment has to become

Whether a vector access should be translated depends on five things, and the single `+prog=soc_stream_satp`
image varies one of them. The test that would be a violation needs S or U mode, and the matrix to build is:

| privilege and configuration | expected |
| --- | --- |
| M-mode, Sv39, `MPRV = 0` | physical access - **what the current image measures** |
| S-mode, Bare | physical access |
| S-mode, Sv39, valid page table | translated correctly |
| S-mode, Sv39, invalid PTE | page fault |
| S-mode, Sv39, read-only PTE | store page fault |
| U-mode, access to a supervisor page | page fault |
| M-mode, `MPRV = 1`, `MPP = S` | translated with S permissions |
| `PMP` deny | access fault |

Getting to S-mode from a bare-metal image is a handful of instructions (`csrw mepc`, set `MPP = 01`, `mret`,
plus a trap vector that records `mcause`), so the images can carry it. The MMU work item should be planned against
this table and not against the M-mode run.

#### 15.100.2 One design consequence, from the same mistake

§15.94.4's second gap said the LSUs need a translation port; that stands. What does **not** stand is the
corollary I wrote under it - "refuse vector memory while `satp.MODE != Bare`" - because a machine-mode program
with `satp` set is a legal physical access, exactly as the run above is. A vector path that refused it would be
wrong in the other direction. The decision has to be made on the **effective privilege and `MPRV`**, which means
the LSUs need `priv`, `MPRV` and `MPP` from the core before they need a page table, and that is cheaper than the
PTW question §15.94.4 deferred.

### 15.101 The cycles with nothing asked are an operation's first request and its tail

§15.99 left two candidate mechanisms for the `noreq` cycles and named a one-bit probe to decide between them: was
`rd_valid_vfu[p]` high while `req_q[p]` was low, on a cycle with no request outstanding. The probe is now built -
three counters in `sxrv_lane.sv`, all inside `ifndef SXRV_SYNTH` - and the answer is **neither**: the bit is zero in
every kernel, and the 172 cycles turn out to be the operation's own start and its own tail.

The probe asked one more question than §15.99 did: *where in the operation* the cycle falls. A busy cycle with no
request outstanding can only be one of four things, and the counters now separate all four:

| class | predicate | what it means |
| --- | --- | --- |
| `nocoll` | `!collect_q` | the walk is over, the operation is waiting to be declared done |
| `partial_opv` | `collect_q`, some operands captured, `req_q = 0` | a captured operand was dropped |
| `acc_gated` | `collect_q`, nothing captured, `req = 0` | only the accumulator was missing and the element did not need it |
| `other` | `collect_q`, nothing captured, `req != 0` | this is the cycle the request is issued |

#### 15.101.1 The measurement

| kernel | `go` | `wait_rd` | `noreq` | of which `other` | of which `nocoll` | `partial` / `acc` |
| --- | --- | --- | --- | --- | --- | --- |
| `stream` | 256 | 8 | 32 | 4 | 28 | 0 / 0 |
| `dual` | 512 | 8 | 52 | 8 | 44 | 0 / 0 |
| `pipe` | 256 | 30 | 29 | 6 | 23 | 0 / 0 |
| `indep` | 2 048 | 8 | 172 | **32** | **140** | 0 / 0 |
| `chain` | 2 048 | 200 | 172 | **32** | **140** | 0 / 0 |
| `gather` | 256 | 768 | 20 | 4 | 16 | 0 / 0 |

`other` is one per operation in five of the six kernels, and the operations counted by the lane are 4, 8, 4, 32, 32
and 4. That is the first element's read: it cannot be issued earlier, because the lane does not know it has an
operation until `start_i`, and `start_i` clears `req_q`. `pipe`'s six against four completed operations is the one
number not explained here, and its own accounting points at why - `accepts = 17` against `dispatches = 16` says one
operation was dispatched twice, and a killed operation's first request is counted too.

So of the 172 cycles §15.99 attributed to the request schedule, **32 are the operation's first request and 140 are
not in the request path at all**. `stray = 0`, `partial_opv = 0` and `acc_gated = 0` in every kernel: no operand was
ever offered to a port that had not asked for it, no captured operand was dropped, and no element was ever left
waiting on a gated accumulator.

#### 15.101.2 Why the `~rd_valid_vfu` mask cannot be a hole

The first mechanism §15.99.1 proposed was that `req_raw`'s `~rd_valid_vfu` term suppresses a request for a port
whose data is valid in the same cycle, while the capture `opv_q <= opv_q | (rd_valid_vfu & req_q)` only accepts data
for a port that was requested in *the previous* cycle. The source settles that: `req_q` is not an independent
register, it is `req` delayed by one cycle, and `req` is only asserted for a port that is not captured and not
valid - so a port's data can only be valid in a cycle in which that port was requested in the previous cycle,
except when `req_q` was cleared. `req_q` is cleared in exactly two places, `start_i` and `flush_i`, and both also
clear `collect_q`, so there is no element to capture for. The mask and the capture agree by construction, and the
counter that would have disagreed reports zero 2 048 times.

#### 15.101.3 The 140 are results the operation still owes

All 140 `nocoll` cycles are cycles with a non-empty result queue (`hold = 0`, `other = 0` in every kernel), and the
queue's depth at the moment the last element completes predicts them exactly:

| kernel | result-queue cycles | results owed at the last element | deepest | write port denied | head not ready |
| --- | --- | --- | --- | --- | --- |
| `stream` | 28 | **28** | 7 | 0 | 0 |
| `dual` | 44 | **44** | 7 | 0 | 0 |
| `pipe` | 23 | 20 | 7 | 3 | 0 |
| `indep` | 140 | **140** | 7 | 0 | 0 |
| `chain` | 140 | 134 | 7 | 0 | 6 |
| `gather` | 16 | 4 | 1 | 0 | 12 |

Where the write port never refuses and the queue's head is always ready - `stream`, `dual`, `indep` - the identity is
exact: **the post-walk cycles are the results still owed, one per cycle.** The deepest queue is 7, which is the
result pipeline's occupancy, not the queue's capacity, and `deny = 0` says the VRF write port is not the limit. This
is latency, and it is paid once per operation.

The three kernels that deviate say why the identity is not universal: `pipe` and `chain` have a few `deny` and
`late` cycles (an accumulator operand arriving late, in the chain's case the 192 cycles of bank denial §15.96
measured), and `gather` has `late = 12` and a deepest queue of 1, because its results come from memory one at a
time and the walk is not the constraint.

#### 15.101.4 The operation budget, now closed

With those terms named, an operation's cost has no residual left. For `indep`, 2 272 VFU cycles over 32 operations:

| component | cycles an operation | share |
| --- | --- | --- |
| granules at one a cycle | 64.00 | 90.1% |
| first element's read | 1.00 | 1.4% |
| result pipeline tail | 4.375 | 6.2% |
| late read | 0.25 | 0.4% |
| accept and release bookkeeping | 1.375 | 1.9% |
| **total** | **71.00** | |

The chain's 77.00 closes the same way - 64.00 + 1.00 + 4.375 + 6.25 (its late reads) + 1.375 - so the difference
between the two kernels is entirely `wait_rd`, which is what §15.99 said and what §15.96 could only infer from bank
denial.

#### 15.101.5 What this does to the two hardware proposals

**The operand read-ahead queue, as scoped, is worth 8 cycles out of 2 272 on `indep`** (0.36%, one late read every
four operations), because its lever is `wait_rd` and `indep` barely has any. It stays justified for the chain,
where `wait_rd` is 200 cycles - 8.1% of that kernel - and where §15.99's 172 are now known not to include a hole.

**The larger recoverable term is the result pipeline tail**: 4.375 cycles an operation, 6.2% of `indep`, 5.4% of
`dual`, 7.4% of `stream` - and it cannot be removed by any amount of read-ahead, because the lane cannot declare
itself done until its last result has been written. It is removed by letting the next operation's walk start while
this one's results drain, which is the same mechanism §15.96 named when it called the lane *op-serial* from
`T = 97 + 72K`. A second operation context in the lane, entered as soon as the walk ends, is therefore the highest
value item the lane has - and it is a control change, not a wider datapath.

The review's instruction was to fix the request-scheduling hole before building the queue. There is no hole: the
request path is correct as written, the probe proves it, and the two cycles classes that a queue would have been
blamed for are the operation's start and its tail. Recorded as a correction to §15.99 and not as a new defect.

That last sentence is the correction §15.99 needs, and it is recorded there rather than repeated here.

### 15.102 The matrix row §15.100.1 asked for: supervisor mode, Sv39, an unmapped array

§15.100 withdrew the `soc-satp` witness because it ran in machine mode, where a physical access
is legal. The row that can be a witness is S-mode with an invalid PTE, and `make soc-smode` now
builds it: one image (`-DSMODE` on `soc_stream.S`) that enters supervisor mode, sets Sv39
against a page table that maps the program's own text page and its flag page and **nothing
else**, then uses the arrays.

| page | physical | mapped | holds |
| --- | --- | --- | --- |
| 0 | `0x8000_0000` | yes, V R W X A D | text, including both trap handlers |
| 1 | `0x8000_1000` | yes, V R W X A D | `DONE`, `FAIL`, the fault record |
| 2 | `0x8000_2000` | **no** | array A |
| 4 | `0x8000_4000` | **no** | array B |
| 6 | `0x8000_6000` | **no** | array C |
| 9 | `0x8000_9000` | **no** | the scalar sentinel's word, moved into page 1 instead |

The experiment has two halves, and neither is worth anything without the other. First two
*scalar* accesses are aimed at pages 2 and 6 and must fault - a load page fault, then a store
page fault - and the program records the causes it saw. Then the unchanged strip-mined loop runs
`vle64`/`vle64`/`vfadd`/`vse64` on the same unmapped pages. The first half is the control: it
says translation is live for the core, so a machine that cannot translate at all cannot pass
this image by ignoring the table. The second half is the witness.

| quantity | value |
| --- | --- |
| traps the program recorded | **2, causes 13 then 15** (`SSTAT = 0x0f0d02`) |
| elements of C compared | 1 024, all equal to 3i |
| whole run | 14 096 cycles, of which 4 112 the page-table flush and 5 357 the table's zeroing |
| vector work | 4 operations, 312 walk cycles (78 each), 256 read beats and 128 write beats |

So the two halves now disagree in exactly the way §15.94 said they would and could not show: the
core takes a page fault on an unmapped page and the vector path reads and writes the same page
anyway. The row "S-mode, Sv39, invalid PTE -> page fault" of §15.100.1 is measured for the
scalar core and violated by the vector path, in the mode where the specification requires the
translation.

#### 15.102.1 Three things the image had to get right, and what getting each one wrong looked like

The first three runs of this image failed, and each failure is a lesson about the machine rather
than about the program. They are recorded because a report that only shows the fourth run would
suggest the route was obvious.

**The A and D bits.** The leaves were written `V | R | W | X` = `0x0F`. This core does not
update `A` and `D` in hardware; it raises a page fault when `A` is clear and a store page fault
when `D` is clear. So the first fetch after `satp` faulted with cause 12, which is delegated to
supervisor mode, whose handler's own fetch faulted too - an unbreakable loop. From outside it
looked exactly like a frontend hang: `fetch: issues = 15 690`, `itlb` miss cycles 121 052,
`rewind = 11 005`, `csrw satp` never retiring, no trap recorded anywhere. Setting `A` and `D`
(`0xCF`) fixed it. The general lesson: **a trap whose handler is itself unreachable is
indistinguishable from a hang**, so a diagnostic that only counts retires cannot tell "trapped"
from "stuck".

**Delegation.** A page fault taken in S-mode is handled in M-mode unless `medeleg` has the bit,
and `medeleg` resets to zero. The first version delegated only causes 13 and 15 and wrote
`stvec`; the instruction page fault of the previous paragraph was therefore taken through
`mtvec`, which was still reset to zero. The image now delegates 1, 5, 7, 12, 13 and 15, and
points `mtvec` at a handler that records `mcause` in the failure word and stops rather than
resuming into an exception the image did not plan for. Note that the fault *count* would have
been identical either way - only the CSR file and the handler address differ - so an image that
checks only the count is not checking the path.

**The write-back cache and the walker.** The table entries are written by scalar stores, and the
hardware page-table walker reads memory, not the D-cache. `fence rw, rw` does not make them
visible; in this configuration `fence.i` flushes the D-cache and waits for the acknowledgement
(§15.90). The instruction after it stalled **4 112 cycles** while 12 KiB of dirty table lines
went out, which is the measured cost of making a page table visible in this SoC, and it is a
cost a real operating system pays on every `sfence.vma` after a PTE update.

Everything above is software, so none of it changes the RTL. What it changes is the status of
the finding: §15.94.4's "the vector LSUs have no translation port" is now a measured
architectural violation in the required privilege mode, not an inference from the source, and
§15.100.2's ordering of the work - `priv`, `MPRV` and `MPP` before a page table - is unchanged.

#### 15.102.2 What is still not a witness

Five rows of §15.100.1 remain unbuilt, and each needs its own image: U-mode access to a
supervisor page, `MPRV = 1` with `MPP = S`, a PMP denial, a *valid* mapping (the positive
control that the vector path can also produce right answers through a translation that exists),
and a read-only PTE store. Until the positive control exists, the strongest statement this
section supports is "the vector path ignores a page table that the core honours", which is the
whole of the current defect and none of the fix.

### 15.103 Three different "over-fetch" numbers, and which of them this repository measures

The review of §15.87 and §15.93 makes a fair point that deserves its own section rather than an edit: the report
says "over-fetch" about three quantities that differ by a factor of eight, and only one of them is measured here.

| # | quantity | what it is | what bounds it |
| --- | --- | --- | --- |
| 1 | requested useful bytes | `AxSIZE` x transfers: what the master asked for | address generation, element width |
| 2 | beat slots occupied | transactions x beats, a beat taking one data-channel cycle whatever its width | bus width, transaction count |
| 3 | DRAM physical bytes | what the controller reads, at the part's minimum burst | the DRAM part, the controller's scheduling |

For the gather of §15.87, per 1 024 elements at one 8-byte element per transaction:

| # | gather | unit-stride twin | ratio | measured here? |
| --- | --- | --- | --- | --- |
| 1 | 8 KiB | 8 KiB | 1.00x | derivable from `r_beats` and the burst shape |
| 2 | **1 024 beat slots** | 128 | **8.00x** | **yes** - the bench's `r_beats` counter |
| 3 | at least 32 KiB, possibly 64 KiB | at least 8 KiB | 4x to 8x | **no** - there is no DRAM model |

#### 15.103.1 What the earlier sections should have said

§15.87.2 wrote "the gather needs 8 KiB and spends 64 KiB of bus time on it". The first half is quantity 1 and the
second is quantity 2 expressed in a byte unit, which asserts a byte count no memory delivers. The correct
statement is that the gather occupies **1 024 beat slots to move 8 KiB of requested data** - 8.00x on quantity 2,
a property of the protocol (a narrow transfer takes a beat whatever its size) and not of any particular memory.
The 8x survives; the "64 KiB" does not.

§15.93's table has a column headed "bytes moved" whose entries are `beats x 64 B` (20 480 and 12 288 a strip) and
a "useful fraction" of 10% and 17%. Those are quantity 2 in byte units and the *lane utilisation* of the data
channel. That is a legitimate quantity - it is what the wires carry - but it is not efficiency at the DRAM, where
quantity 3 would be between 1.67x and 3.33x depending on the minimum burst. The coalescer's case is therefore
**1.67x fewer beat slots and 3.33x fewer lane-bytes**, and the DRAM factor is not claimed.

§15.93.3 argued that narrowing the read to `AxSIZE = 3` "would measure zero here". That is right for quantity 2
and describes a change that does not exist for quantity 3, because the gather's size is already 3. Narrowing
changes quantity 1 only for a master that requested more than it needed, which this one does not.

#### 15.103.2 The rule for the rest of the report

* `r_beats` and `w_beats` are beat slots. They are measured, and they are the only bus quantity this bench models:
  `sxrv_soc_mem` charges one cycle per beat on a 512-bit channel and ignores `AxSIZE`.
* A byte figure is the lane-bytes convention, `beats x 64`, and the sentence that uses it says so.
* Any DRAM or HBM claim needs a model with a minimum burst, a bank policy and a refresh cost. This repository has
  none, so §15.87's conclusion stands restated: the gather is beat-limited and latency-exposed, a coalescer's
  bound is 1.67x on beat slots, and what that is worth on a real DRAM is an open measurement rather than a factor
  this report can print.

> **Corrected by §15.103.** §15.87.2's "spends 64 KiB of bus time" is 1 024 beat slots for 8 KiB of requested
> data. §15.93's "bytes moved" is the lane-bytes convention and its "useful fraction" is lane utilisation, not
> DRAM efficiency; "1.67x on beats, 3.3x on bytes" is one gain stated twice, the second being the first times the
> bus width. §15.93.3 argued against a narrowing that the gather already has.

### 15.104 The latency sweep reopens the second load context, and bounds it at four latencies

The review's §4.1 says the earlier "a second load context is not worth it" conclusion holds only
for the low-latency model, and asks for it to become a design item triggered by a latency sweep
rather than a decision. `make soc-lat` now runs that sweep (stream, dual and pipe at 0, 28, 110
and 250 cycles of read latency, four outstanding reads), and the machine reports the one number
that decides the question: **cycles a load that is ready spends behind another load**, against
the cycles it spends behind a store.

| kernel | lat 0 | 28 | 110 | 250 | slope |
| --- | --- | --- | --- | --- | --- |
| `stream` cycles | 1 123 | 1 599 | 2 993 | 5 373 | 17.0 a latency |
| `dual` cycles | 1 698 | 2 146 | 3 577 | 6 097 | 17.6 |
| `pipe` cycles | 1 003 | 1 675 | 3 643 | 7 003 | 24.0 |
| `stream` load `wait` | 0 | 200 | 856 | 1 976 | **8.00** |
| `dual` load `wait` | 0 | 200 | 856 | 1 976 | **8.00** |
| `pipe` load `wait` | 0 | 200 | 856 | 1 976 | **8.00** |
| `stream` ready waits (behind a load / store) | 136 / 0 | 248 / 0 | 576 / 0 | 1 136 / 0 | **4.0** |
| `dual` ready waits | 132 / 0 | 216 / 0 | 462 / 0 | 882 / 0 | **3.0** |
| `pipe` ready waits | 174 / 88 | 314 / 88 | 724 / 88 | 1 424 / 88 | **5.0** |

Three things follow, and all three are exact rather than fitted.

**The load path exposes exactly one latency per operation.** The load operation's own wait is 8.00 cycles per
cycle of latency in all three kernels, and every program has 8 loads: 8 x 250 = 2 000 against 1 976 measured, the
24-cycle difference being the head that the previous load's beats already cover. So each load's start-up is fully
exposed, once, and nothing in the load unit overlaps two of them.

**The ready-load figure is an integer number of latencies plus a constant.** `stream` 4.0, `dual` 3.0, `pipe` 5.0
latencies, with bases 136, 132 and 174. On `stream` 136 + 4 x 250 = 1 136; on `pipe` 174 + 5 x 250 = 1 424 behind
a load plus the flat 88 behind a store, which is the 1 512 measured. The identity holds at every point of the
sweep, and it is a second load context's whole addressable budget - larger than the kernel-level slope suggests
because the bus is nearly idle while it happens (256 read beats over 5 373 cycles is 4.8% duty at lat 250).

**Where a store park would have mattered, and how little.** A load waits behind a store for **0 cycles on `stream`
and `dual` at every latency** and for a flat **88 on `pipe`**, independent of latency, because it is the store's 22
beats and not its response time. That closes §15.64's debate with a number: the structure I built, measured and
withdrew was chasing 88 cycles in the one kernel where it appears, while the structure the review proposed instead
is worth five latencies.

#### 15.104.1 The decision this makes, and its ceiling

The item is triggered. On `stream` a second load context can convert at most `4 x lat` cycles -
**18.6% of the run at 250 cycles, 14.7% at 110, 8.3% at 28** - and the same 4-latency budget is
16.4% / 12.3% / 6.6% on `dual`. That is an upper bound and it assumes the two loads' beats
interleave on one master, which the 4.8% read duty at lat 250 says is available.

The ceiling is stated as a ceiling on purpose. The `ready-load waits` counter counts a load that
*could* be admitted while another is in flight; a second context does not make the second load's
data arrive sooner, it makes its *request* leave sooner, and the strip still needs both loads'
64 beats before the `vfadd`. So the achievable fraction is the overlap of the two start-ups, not
the whole of the wait, and the number to hold the implementation to is that the `behind a load`
figure falls towards its base (136 / 132 / 174) while `wait` stays at 8 latencies.

Nothing was changed in the RTL in this section: what changed is that the design item now has a
trigger, a measured budget and a counter to check it against, which is what the review asked for
and what §15.79 lacked when it concluded the opposite from a single low-latency point.

### 15.105 The translation contract: one cache, one walker, two consumers, CVA6 as the authority

§15.102 made the defect a measurement. Closing it is not a matter of adding a port to the LSUs:
the reason the current tree has no translation on the vector path is that nothing owns it. This
section fixes the ownership before any RTL is written, because the review's §5.3 is right that a
second, parallel translation path would be worse than none - `sxrv_l2tlb` exists, is
instantiated only in a unit testbench, and carries a tag and a PPN with no ASID, no permissions,
no page size and no fault kind, which is enough to translate an address and not enough to
*authorise* an access.

**Ownership.** One cache (`sxrv_l2tlb`, extended), one walker, two consumers, and the scalar
core as the authority on what the current access means:

| role | who | why |
| --- | --- | --- |
| authority | CVA6: `priv`, `mstatus.MPRV`/`MPP`/`SUM`/`MXR`, `satp`, `sfence.vma` | these are already implemented once, in the scalar core, and a second copy would drift |
| cache | `sxrv_l2tlb`, extended | it exists; a hit is one cycle and a miss is one walker request |
| walker | one, `sxrv_ptw`, shared by both consumers | page-table formats must not be implemented twice |
| consumers | HBLSU (unit-stride, per page), HOLSU (indexed, per element, own request queue) | the review's split: unit-stride translates per page and splits bursts, indexed gets a queue |

`MPRV` is why the authority cannot be a constant: with `MPRV = 1` and `MPP = S`, a
*machine-mode* program's data access is translated with supervisor permissions, and §15.100.1
lists that row. So the LSUs need `priv`, `MPRV` and `MPP` **before** they need a page table,
exactly as §15.100.2 said.

#### 15.105.1 The lookup port, and what it has to carry

The current port is `(vaddr, is_2m) -> (ppn, fault)`. Six things are missing, and each one is a
case in the permission table below:

| field | width | direction | why a translation needs it |
| --- | --- | --- | --- |
| `vpn` instead of `vaddr` | 52 | in | the cache answers pages; the offset never participates |
| `asid` | `ASID_W` | in | two processes' pages coexist in the cache; without it a hit is a wrong answer |
| `priv` | 2 | in | U, S and M have different rights; the caller passes the *effective* privilege after `MPRV` |
| `is_store` | 1 | in | `W` is checked and `D` is required |
| `sum`, `mxr` | 2 | in | the two bits that make `R`/`W`/`X` non-local |
| `size` | 2 | out | a 2 MiB or 1 GiB page changes where the burst must split |
| `perm`, `u`, `g`, `a`, `d` | 8 | out | what the check reads, and what `sfence` matches on |
| `fault_cause` | 3 | out | 13 (load) or 15 (store) page fault, and the access-fault codes PMP will need |

The width of the port does not change: three lookups a cycle, as today, so the HOLSU's queue and
the HBLSU's prefetch of the next page can both ask in the cycle they need to.

#### 15.105.2 The check, stated once

The permission check is RISC-V's, and it belongs in the cache so that both consumers cannot
disagree about it:

| effective privilege | fetch (X) | load (R, or X if `MXR`) | store (W) |
| --- | --- | --- | --- |
| M, `MPRV = 0` | no translation | no translation | no translation |
| M, `MPRV = 1`, `MPP = S` | as S | as S | as S |
| S | `X` and not `U` | (`R` or (`MXR` and `X`)) and (not `U` or `SUM`) | `W` and not `U` |
| U | `X` and `U` | (`R` or (`MXR` and `X`)) and `U` | `W` and `U` |

plus `A` clear faults on any access and `D` clear faults on a store. That last rule is not the
only legal choice - the architecture permits setting `A`/`D` in hardware - and it is chosen
because **it is what the scalar core does**: §15.102.1 records that this CVA6 raises a page
fault instead of setting `A`, and the image had to pre-set both bits. A vector path that updated
`A`/`D` in hardware would (a) be more permissive than the core it shares a page table with, and
(b) need a PTE write-back path, which is a second writer to memory with its own coherence and
fault story. The consistent choice is the cheap one.

#### 15.105.3 Faults arrive at the first element, which decides the microarchitecture

RVV's fault semantics are element-precise: a faulting load leaves the destination elements below
`vstart` written and the offending element not, and `vstart` names the element to resume at. A
unit that translated per beat would discover the fault after it had already written earlier
beats of the same burst - which is legal only if the whole burst is in one page (it is: 64 bytes
cannot straddle 4 KiB) and only if the *check* is page-granular (it is not: `PMP` and
`S`-versus-`U` can differ inside a page only for `PMP`, and PMP entries are at least
4-byte-granular in practice).

So the HBLSU's rule is: **translate the page before issuing anything for it, and split the burst
at the page boundary.** That is a prefetch of the next page while the current one fills, not a
check per beat. It is also why `size` has to come out of the cache: a 2 MiB page never splits,
and pretending otherwise costs a comparison per burst.

#### 15.105.4 The staging, and the regression each stage has to turn green

| stage | what it changes | the check that must change state |
| --- | --- | --- |
| A | `sxrv_l2tlb` gains ASID, permissions, `size`, `A`/`D`, `fault_cause` and a selective `sfence`; its bench gains the permission table above | new directed checks in `tb_sxrv_periph`: each row of §15.105.2, plus `sfence` by ASID and by address |
| B | the HBLSU translates per page, splits at the boundary, and raises 13/15 into the sequencer's existing fault path | `make soc-smode` must **start failing** - that is the correct new behaviour, and the pass becomes the bug |
| C | overlay patch 0005 exports `priv`, `MPRV`, `MPP`, `MXR`, `SUM`, `ASID` and the `sfence` pulse; the walker fills the cache | `soc-smode` passes again, and the M/S/U by Bare/Sv39 matrix of §15.100.1 becomes runnable |
| D | the HOLSU gets its own translation request queue, one lookup per gather element page | the gather kernel's `tlb_miss_cycles` becomes visible, and the coalescer bound of §15.103 is re-measured |

Stage C is the one that needs CVA6 to change, and it is the reason the review's instruction to
*share* matters: the alternative is a second implementation of `satp`, `MPRV`, `ASID`, `SUM`,
`MXR` and `sfence.vma` inside Aurora, which would then have to agree with the core's forever. A
5th overlay patch that exports seven signals and one pulse is smaller than that, and it fails
loudly when CVA6 changes rather than silently.

#### 15.105.5 What this section does not do

It writes no RTL. Stage A is the next commit and it is deliberately confined to a module whose
only other user is its own testbench, so that the first translation change cannot break the SoC
run. B changes the vector path's architectural behaviour and is the point at which `make
soc-smode` flips from pass to fail: the failure is the deliverable, and it should be recorded as
one rather than treated as a regression.

### 15.106 Stage A: the cache that authorises, not just translates

§15.105 said the first piece is confined to a module whose only other user is its own bench, so
that a translation change cannot break the SoC run. `sxrv_l2tlb` now carries an entry that a
*decision* can be made from, and a bench that makes every decision the permission table lists.

| what the entry gained | why it cannot be computed on the way out |
| --- | --- |
| `asid` (9 bits) plus `g` | two processes' identical virtual addresses are two translations; a hit that ignores ASID is a wrong answer, and the merge path has to match on ASID too or one process's fill answers the other's miss |
| `perm` (R/W/X), `u`, `a`, `d` | the check is per *access*, not per page: a page can be readable and not writable, so it cannot be folded into the fill |
| `size` (4 KiB / 2 MiB / 1 GiB) | the caller splits a burst where the page ends, and cannot know where that is from a PPN |
| `fault_cause` (13 / 15) | the load/store distinction is a property of the access that faulted, so a single `fault` bit loses information the core needs for `mcause` |

The lookup port gained the five things a check needs (`asid`, effective `priv`, `is_store`,
`sum`, `mxr`) and lost `is_2m`: the caller no longer tells the cache how big the page is,
because it does not know until it is told. The walker port gained `asid` for the same reason a
fill must be tagged with it.

#### 15.106.1 The choice that was not obvious: 2024 spec, Svade, no hypervisor

The review fixed the spec version at 2024 and hypervisor out of scope, which settles three
things that were otherwise judgement calls:

* **Svade, not Svadu.** The cache faults when `A` is clear and when `D` is clear on a store; it
does not set them.
20240411 makes Svade mandatory unless Svadu is implemented, and §15.102.1 measured that the
shared scalar core behaves the same way, so a vector path that updated `A`/`D` in hardware would
be more permissive than its own core and would need a second PTE writer to memory.
* **No `Svvptc`.** A PTE made valid is not observed without an `SFENCE.VMA`, which is what the
current software
model already assumes.
* **No VMID, no G stage.** `RVH: 0` in the config, so the ASID is 9 bits and there is no second
translation stage;
the entry has one fewer dimension and the check is one pass.

#### 15.106.2 Two bugs the new bench found in the new RTL, and one in the bench

All three are worth recording because each one would have produced *plausible* results in a SoC
run.

**A set index cannot serve a megapage.** The cache indexed its sets with `vaddr[12 +: IDX_W]`,
and a 2 MiB leaf fills one entry for 512 such indices. The bench's megapage check (`L31`) asks
for an address 1 MiB into the page and got a *miss* - a silent 512-fold rewalk, not a wrong
answer. The fix is structural: the array is now fully associative, which is also what CVA6's own
TLB is, and replicating a large entry into every set it covers costs the same comparator count.
`WAYS` now means "entries compared per lookup" rather than a partition. The cost is real and is
a PPA item rather than a footnote: 64 entries x (52-bit tag + 9-bit ASID) is not a 1.6 GHz
comparator tree, and the generator parameter is the lever.

**An M-mode request would have been translated.** The cache takes the *effective* privilege
after `MPRV`/`MPP`, so `priv = M` means "the caller should have bypassed me". The first version
computed a permission check anyway, which for `priv = M` would have fallen into the S-mode arm
and allowed an S page. It now returns cause 13/15 for such a request and counts it in
`perf_m_req_o`: the request is a caller bug, and a counter is the only honest way to report a
path that must not happen. `L33` checks the counter.

**The bench withdrew requests before the accept edge.** The first version of the lookup task
raised `req_valid`, waited one cycle and dropped it. While the port was idle that is a correct
handshake by luck; when the port still held an unacknowledged response, the request was dropped
and the *next* check read the previous one's answer. Four checks passed for the wrong reason
before the megapage one exposed the pattern. The task now holds `req_valid` until `req_ready`
and deasserts after the accept edge. This is the same class of error as §15.98.3's `go = 0`
counter: a stimulus that cannot disagree with itself.

#### 15.106.3 What the bench now checks, and what is still missing

Thirty-three lookups (`L1`-`L33`, 55 checks in `tb_sxrv_periph`, up from 43) cover: the hit and
miss paths, PTW priority and merging, every row of §15.105.2 (A clear, D clear, read-only store,
execute-only load with and without `MXR`, S-access to a U page with and without `SUM`, U-access
to an S page), ASID separation on both the hit and the merge paths, `SFENCE.VMA` by ASID
(leaving global entries and other address spaces alone), by address, and with all ASIDs,
megapage coverage in both directions, and the M-mode counter.

Missing, and named rather than implied: a fill whose *walk* faults (the model always answers
with a valid PTE, so the `ptw_rsp_fault_i` arm is unexercised); `A`/`D` set in hardware
(§15.106.1 says they are not, so there is nothing to test); and the HOLSU's queue, which is
stage D. Stage B is next: the HBLSU translates per page, splits its burst at the boundary, and
raises 13/15 into the sequencer's existing fault path - at which point `make soc-smode` goes
from passing to failing, which is the point.

### 15.107 Stage B, first half: a burst may not leave its 4 KiB page

§15.31.3 listed "a single burst crossing a page boundary" as an open item and never closed it,
and §15.105 needs it before translation is possible: a translated burst cannot straddle a page,
because the two halves are different physical pages. The HBLSU's runs were whatever the mask
scan returned, and a lane window is `ELEMS x 8` = 256 bytes starting at `base + l x 256`, so a
window can straddle a boundary - base `0x4E80` puts lane 1 at `0x4F80..0x507F`, four beats that
leave the page after two. **AXI4 forbids that**, so the unit was protocol-illegal on any base
whose lane windows do not align to a page, on every such operation since it was written.

The fix is one clamp. `run_nb[l]` is limited to the beats left in the page:

    run_off   = (base_q[11:0] + l * LANE_BYTES + r.first * BUS_BYTES) % 4096
    page_left = (4096 - run_off) / BUS_BYTES
    beats     = min(r.len, page_left)

It is a limit and not a merge: `ld_scan` advances only past the beats that were issued, so the
remainder is re-scanned and goes out as its own burst against the next page, which is exactly
the split. No state was added, and the existing AR payload lock already covers the second burst.

#### 15.107.1 The bench encoded the same bug it was supposed to catch

Two of the HBLSU bench's own models asserted the illegal shape:

* `axi_ar_bad` required `arlen == vl_lane_beats(vl, lane) - 1`, i.e. **one burst per lane, of
the lane's full beat
count** - which is the crossing burst;
* `vl_op_bursts(vl)` counted one burst per lane with beats, and the traffic budget check
compared against it.

Both now take the base: the monitor keeps a per-lane cursor (`ar_left`, `ar_next`) and requires
each burst to start at the cursor and carry `min(beats left, beats to page end)`;
`vl_op_bursts_at(base, vl)` computes the split-aware budget. With the fix the RTL and the model
agree exactly:

| quantity | value |
| --- | --- |
| base | `0x4E80` (lane 1 straddles `0x5000`) |
| AR bursts | **5** - four lanes, one of them split |
| R beats | 16 (128 elements, 8 bytes each) |
| bursts equal to one-burst-per-lane | no; one lane takes two |
| AR or AW burst leaving a page | **0** across every test in the bench |

New checks: six per latency configuration (completion, AR legality, AW legality, byte-exact
data, one fill per element, and the split count), 18 in all; `make sim` is **1 174 checks / 0
errors**.

#### 15.107.2 Two halves of stage B that this is not

**The store path still crosses.** `axi_awlen_o = op_beats[w_lane] - 1` issues a lane's whole
window as one burst, so a store from base `0x4C00` (lane 0 at `0x4C00..0x4CFF`, lane 1 at
`0x4D00`...) is legal, but one whose window straddles - base `0x4E80` again - is not. Splitting
it needs a per-lane write cursor in a write FSM that currently carries a single `w_lane` and a
fixed beat count, which is a change of shape rather than a clamp. The `aw_xpage` monitor is in
place so the day the test is written the number is there; no test drives a straddling store yet,
and this section does not claim otherwise.

**Translation is not in yet.** This is the split, which translation needs; the PPN substitution,
the per-page lookup and the 13/15 into the fault path are the other half, and they need
`priv`/`MPRV`/`ASID` from stage C before the SoC can drive them at all.

> **Corrected by §15.107.** §15.105.4 said stage B makes `make soc-smode` fail. That is wrong by
one stage: the
> split changes no architectural behaviour, so `soc-smode` is unaffected by this commit, and the
flip happens when
> the translation half lands *with* stage C's authority signals - because a vector LSU with no
`priv`, `ASID` or
> `satp` cannot decide whether to translate in the first place. The table's row for B should
read "translate the
> page, split the burst, raise 13/15" with the flip moved to C.

### 15.108 Stage B, second half: the store splits too, and pays one B per address phase

§15.107.2 named the store path as still crossing a page and said the fix was "a change of shape
rather than a
clamp", because the write engine carried one `w_lane` and a fixed `op_beats[w_lane]` for the
whole lane window. The
shape change is small once the chunk is named: a per-lane *cursor* over the beats its address
phases have covered
(`st_aw_beats`), a chunk length recomputed from that cursor and clipped to the page, and then
the existing
`W_AW → W_DATA → W_AW` loop does the split for free.

    w_chunk_c = min(op_beats - st_aw_beats, beats to page end at base + lane*LANE_BYTES + st_aw_beats*64)
    AWADDR    = base + lane*LANE_BYTES + st_aw_beats*64
    AWLEN     = w_chunk_c - 1
    WLAST     = (w_beat == w_chunk_q - 1)

The arbiter offers a lane again while `st_aw_beats < op_beats`, which is the old `!st_aw_done`
condition generalised;
`st_aw_done` is now set only when the last chunk is issued, so `st_lane_done` still means what
it said.

#### 15.108.1 One B per address phase, which a flag could not express

`st_b_done[l]` was a single bit, so a lane that issued two address phases would have declared
itself done on the
first response and let the second arrive after the operation retired. It is now `st_b_pend[l]`,
a counter: +1 at
each `aw_fire`, -1 at each `b_fire`, and `axi_bready_o` is the OR of the counters. That is the
same class of error
as §15.1's `count` overwrite and §15.70's fifo accounting - a one-bit flag standing in for a
number - and it would
have been invisible until a split store's *second* response landed late.

Three internal assertions had to learn the chunk, and each one is a check that was previously
true by construction:

| assertion | old condition | why it had to change |
| --- | --- | --- |
| AW payload | `arlen == op_beats - 1` | the burst is now the chunk, not the window |
| AW address | `addr == base + lane * LANE_BYTES` | the second chunk starts mid-window |
| W beat / WLAST | the lane's last address phase had been issued | the lane is not done addressing when its first WLAST goes out |

#### 15.108.2 The bench had the same one-burst assumption on the write side

`axi_aw_bad` required `awlen == vl_lane_beats - 1` and `exp_b_resps` counted one response per
lane, so the write
monitor now mirrors the read one: a per-lane `aw_left`/`aw_next` cursor, `vl_op_bursts_at` for
the address-phase
budget and for the B budget. The directed test stores to the same straddling base with a full
mask:

| quantity | value |
| --- | --- |
| base | `0x8000_4E80` (lane 1 straddles `0x8000_5000`) |
| AW bursts | **5** - four lanes, one split |
| W beats | 16 |
| B responses | **5**, one per address phase rather than one per lane |
| AW burst leaving a page | **0** |
| data | every element byte-exact, tail untouched |

`make sim` is **1 210 checks / 0 errors** and `make check` 1 233 / 0. Both address channels now have a page-crossing
counter that no test can
silently pass, which is the property that matters: the number that would have caught the
original bug three hundred
sections ago is a monitor, not a test.

#### 15.108.3 What stage B still owes

The PPN substitution and the 13/15 into the sequencer's fault path. Neither can be observed
until stage C gives the
path an authority - `priv`, `MPRV`/`MPP`, `ASID` and the `satp` validity - and this is the
fourth section in a row
that has had to say so, which is itself the argument for doing C before B's last piece rather
than after.

### 15.109 Stage C, first half: the core exports its own privilege state

§15.108 ended by saying the same sentence for the fourth section running - that the PPN
substitution cannot be observed until the core exports an authority - so this section stops
deferring it. Overlay patch **0005** carries ten signals out of `cva6` and adds no logic:

| port | source inside the core | why the vector path needs it |
| --- | --- | --- |
| `sxrv_priv_o` | `priv_lvl` | the level the hart is *in*; only diagnostics and the trap path use it |
| `sxrv_data_priv_o` | `ld_st_priv_lvl_csr_ex` | the level a **data** access is checked against, i.e. after `MPRV` selects `MPP` |
| `sxrv_translate_o` | `en_ld_st_translation_csr_ex` | one bit: "this data access is translated", not "satp is on" |
| `sxrv_satp_ppn_o` | `satp_ppn_csr_ex` | the root of the walk |
| `sxrv_asid_o` | `asid_csr_ex` | two processes' identical VPNs are two translations |
| `sxrv_sum_o`, `sxrv_mxr_o` | `sum_csr_ex`, `mxr_csr_ex` | the two bits that make `R`/`W`/`X` non-local |
| `sxrv_mprv_o`, `sxrv_mpp_o` | `mprv`, `mstatus_q.mpp` | exported for the differential; not invertible from the folded pair |
| `sxrv_sfence_o` | `sfence_vma_commit_controller` | the pulse that must invalidate the vector cache |

The patch touches three files - `csr_regfile.sv` for the two `mstatus` bits that are not already
an output, `cva6_pipeline.sv` for the port list, `cva6.sv` for the boundary - and every added
line is inside `` `ifdef SXRV_CVXIF ``, so a build without the define is upstream verbatim. It
is not a second implementation of anything: each assign reads a net that already exists.

#### 15.109.1 The decision inside the patch: `data_priv`, not `priv`

The one place where a plausible implementation is wrong is which privilege level to export, and
it is wrong in a way no test in this repository would see, because every test but `soc-smode`
runs in machine mode. RISC-V says that with `MPRV = 1` a data access is performed with the
privilege in `MPP`; that is exactly the configuration a kernel uses to touch user memory
(§15.100.1, the row the reviewer asked to be made runnable). A vector LSU handed `priv_lvl`
would be told M and would translate nothing, so `vle64` under `MPRV`/`MPP=S` would read a
*physical* address that the program believes is virtual. So both are exported, `sxrv_priv_o` for
the trap path and `sxrv_data_priv_o` for the check, and the names are chosen so that the wrong
choice is visible at the point of use.

`translate` needed no extra gate for machine mode, and that is worth recording because it is the
mirror image of the same mistake: `csr_regfile` already derives
`en_translation_o = satp.MODE == MODE_SV && priv_lvl != M`, and the `MPRV` arm adds
`mprv && MPP != M && satp` in the same expression. So one bit means "translated" and a consumer
that re-derives it from `satp.MODE != Bare` would refuse legal M-mode vector accesses - which is
precisely what the reviewer's §5.2 warned about in the other direction.

#### 15.109.2 What the port list now proves, measured

The bench grew a passive monitor (`authority:` lines, five directed checks) that states two
invariants in every cycle of every image and records what each image does to the signals. Both
invariants are wiring statements, not data checks, so they cannot pass by accident:

1. `data_priv == (MPRV ? MPP : priv)` - the value a permission check rides on;
2. translation is never on for an access whose effective privilege is M.

| image | privilege | `translate_cycles` | `sfence` | `satp.PPN` seen at the port | checks |
| --- | --- | --- | --- | --- | --- |
| `soc-stream` (M, Bare) | M throughout | 0 | 0 | `0` | 11 / 0 |
| `soc-satp` (M, writes Sv39 satp at cycle 285) | M throughout | **0** | 0 | `0x80000` | 11 / 0 |
| `soc-smode` (M → S, satp written in S at 13024) | M→S at 12997 | **1 071** | 1 | `0x8000c` | 13 / 0 |

The middle row is the one worth reading twice. §15.102 wrote Sv39 into `satp` from machine mode
and observed that the vector loop still ran, and could only report that the *vector* path
ignored it - the scalar half of the witness was an argument about privilege levels in prose.
Now the same image shows the core's own `satp.PPN` reaching the port as `0x80000` while
`translate` stays 0 for every cycle, which is not "translation is missing", it is
"translation is correctly off for an M-mode data access". The two rows together also show the
third thing §15.102 could not: `sfence.vma` in the S-mode image reaches the boundary as a pulse
(once), so a vector cache can be invalidated by the program rather than by nothing.

The wiring is checked statically as well: `make soc-target` now **restores `core/` and re-applies
all five patches in name order** instead of the previous "already applied?" test. Both `0004` and
`0005` write `cva6.sv`'s port list, so a tree where `0005` had been applied by hand made
`git apply --reverse --check` fail for `0004` and print an error that looked exactly like a real
one. A spurious error next to a real one is worse than no check: the loop now hard-fails on the
first patch that does not apply, and prints `applied` for each.

#### 15.109.3 What this half of stage C does not do

It exports and observes; it does not translate. Three things are still owed, in this order:

1. `sxrv_ptw`, the single Sv39 walker, so that a miss in the extended `sxrv_l2tlb` can be
   answered. Until it exists the cache can only be filled by a testbench, which is why stage A
   is bench-only.
2. The PPN substitution in `sxrv_hblsu` plus 13/15 into the sequencer's fault path (stage B's
   last piece). This is the step that makes `make soc-smode` **fail** - and the failure is the
   deliverable, because the smode image's vector loop uses unmapped addresses and a vector path
   that translates must page-fault there. The current pass at 13 checks / 0 errors is the bug
   stage C is defined to remove.
3. Stage D: the HOLSU's own request queue, one page lookup per gather element.

`make lint` 0 warnings, `make anchors` 6/6, `make gen-check` clean, `make soc-smode` 13 checks /
0 errors, and the two M-mode images 11 / 0 each.

### 15.110 Stage C, second half: the walker, and the four things its own bench found

`sxrv_ptw` is the single Sv39 walker §15.105 ordered: the cache answers a lookup, this module
fills it on a miss, and neither vector LSU walks a table itself. It decides nothing about the
access - the permission check stays in `sxrv_l2tlb` because it is per *access* and not per page -
and it does not set `A` or `D`, because this core implements Svade (§15.106.1) and a walker that
set them would be more permissive than the scalar core it shares the table with, and would need
a PTE write-back path.

| property | value |
| --- | --- |
| formats | Sv39 only; a request presented while `satp.MODE != 8` is counted and refused, not walked |
| levels | three, 9 bits of VPN each, 4 KiB granule |
| per-PTE timing | four cycles: drive the address, hold it, interpret it, then descend or answer |
| outstanding | one walk, one PTE read |
| outputs | PPN, `R`/`W`/`X`, `U`, `G`, `A`, `D`, page size, and a structural fault |
| faults | `V = 0` at any level, `W` without `R`, a misaligned superpage, a bus error on the read, a trunk PTE at the last level |

The last row is worth naming because it is the one an implementation forgets: a *pointer* PTE at
level 0 is neither a leaf nor a next table. The first version of this module returned a PPN from
such an entry - `walk_bad` also required `!is_pointer`, so every branch was false and the state
machine fell through to "answer" with whatever PPN the register held. A truncated page table is
a malformed table, not a page.

#### 15.110.1 What the bench asked, and what it caught

`verif/tb_sxrv_ptw.sv` is 34 checks against the specification rather than against this state
machine: the PTE address at each level, the sub-page bits a superpage inherits from the virtual
address, the entries that must fault, and the two ways a walk can be abandoned. It has run
11 walks, 23 PTE reads, 5 faults, 1 refusal and 1 flush.

| found | where | what the failure looked like |
| --- | --- | --- |
| a trunk PTE at level 0 answered instead of faulting | RTL, `walk_bad` | "translated" with a PPN the table never named |
| `flush` did not cancel a walk in `S_WAIT` | RTL, state decode | the request was abandoned only in `S_DECIDE`/`S_RESP`, so a flush during the memory wait was ignored and the walk continued after it |
| the refusal counter counted cycles, not requests | RTL | a caller holding valid for three cycles was counted as three refused walks |
| a 2 MiB leaf built with an unaligned PPN | bench | the *builder* was wrong: `0x12340` has non-zero low PPN bits, so the table described a malformed megapage and the walker was right to fault |
| a ready-sampling loop that deadlocked against its own walk | bench | ready sampled after the accepting edge is zero by definition - the walker is busy with the walk the bench just started - so the first version waited 400 cycles for an answer to a request it had already made |
| `last_addr` written from two processes | bench | the monitor captured the right word and the check read zero: an initial-block assignment beside an `always_ff` on the same variable is a second driver, and it silently won |

The last two are bench defects and are recorded as such, because the difference between "the RTL
is wrong" and "the bench cannot see the RTL" is the whole value of the exercise, and both looked
identical from the pass/fail line.

#### 15.110.2 What is still owed before the walker can be seen from a program

The walker exists and is checked, and nothing outside its bench uses it yet. Three connections
remain, in the order §15.109.3 gave them:

1. `sxrv_l2tlb` + `sxrv_ptw` into the backend, with the authority of patch 0005 driving
   `satp_ppn_i`, `mode_sv39_i`, the requested `ASID` and the `sfence` input. The lookup port
   already carries every field the check needs; this is wiring, not design.
2. The PPN substitution in `sxrv_hblsu` - the address it puts on the bus is `{ppn, offset}` and
   not the virtual address - plus 13/15 into the sequencer's fault path. That is the step that
   makes `make soc-smode` **fail**, and the failure is the deliverable.
3. Stage D: the HOLSU's own request queue.

`make sim-ptw` is 34 checks / 0 errors; the walker is in `PER`, so `make lint` type-checks it
with the rest of the translation group. `make check` is **1 267 checks / 0 errors** - 1 233
before this bench, and the difference is exactly the walker's 34 - with `make anchors` 6/6 and
`5 patch(es) verified; deps/cva6 untouched`.

The area ledger moved with it, and the direction is worth recording rather than hiding: the
integration budget reads **552 kGE** (511 before §15.106's `sxrv_l2tlb` and this walker) and the
execution budget **1 188 kGE** (1 182 before), against a 1 200 kGE execution ceiling. Both numbers
are still the ledger's estimate and not a synthesis of either module; what is new is that two
translation blocks are now inside the count instead of outside it.

### 15.111 Where this leaves M1

Two of the three pieces stage C needs are in: the authority is exported and measured (§15.109),
and the walker exists and is checked against the specification (§15.110). The third is the
connection - `sxrv_l2tlb` and `sxrv_ptw` between the vector LSUs and the bus, the PPN
substitution in `sxrv_hblsu`, and 13/15 into the sequencer's fault path - and it is the only one
of the three that changes what a *program* sees.

The order matters, and it is the order the report has now set four times: connecting the cache
without the PPN substitution would translate nothing and change nothing; connecting the
substitution without the fault path would page-fault into an `illegal`; and doing either before
`make soc-smode` is understood would make its pass/fail transition ambiguous. That transition is
the acceptance test for the whole of stage C: the image's vector loop uses pages the S-mode page
table does not map, so a vector path that translates must fault, and today it produces the
correct 1 024-element array instead.

### 15.112 The translator both LSUs share: two pages, not one per burst

§15.111 named `sxrv_hblsu` as the place the PPN substitution goes, and that is still true of the
*addresses*. But the part that decides which pages an operation touches is identical for both
LSUs, and it is smaller than it looks: a unit-stride operation covers `LANES*LANE_BYTES` bytes
plus at most one element - 1 KiB at eight lanes, 256 B at four - so however long the vector is it
touches **at most two 4 KiB pages**, and two lookups answer the whole operation.

`sxrv_xlate` is that, and nothing else:

| property | value |
| --- | --- |
| span | parameterised (`SPAN`, bytes minus one); the "two pages" argument holds while it is under a page |
| lookups | at most two, and usually one: a 2 MiB or 1 GiB leaf answers for both ends and the second is skipped |
| mapping | `(tag, mask, base)` per slot, `mask` from the leaf's own size; hit is `(addr & ~mask) == tag`, address is `base \| (addr & mask)` |
| faults | cause 13 or 15 chosen by `is_store`, `tval` = the address whose page was looked up |
| abort | `flush_i` in any state abandons the translation and produces no answer |

The `mask` is the whole point of the module. A translator that concatenates the PPN with
`addr[11:0]` is correct for 4 KiB and wrong for every megapage in the system, silently, because
the value still looks like a plausible address: for a 2 MiB leaf the virtual bits `[20:12]` are
part of the physical page offset. The bench's first version of that expectation was written wrong
(`0x2C00_0050` where the answer is `0x2C10_0050`) and the RTL was right, which is the second time
this report has recorded a superpage expectation being the thing that was broken (§15.110.1 was
the first, with an unaligned PPN).

#### 15.112.1 What the bench asked, and two things it changed in the module

30 checks: one page, a span straddling a page boundary, a 2 MiB leaf, a 1 GiB leaf, a first-page
fault, a second-page fault, and a flush mid-translation. Run: 11 lookups, 30 checks, 0 errors.

| found | what it was |
| --- | --- |
| a fault on the first page reported the *far end* as `tval` | the state machine went on to the second lookup after a failing answer, so the address reported was one the operation would never have reached. A fault now ends the translation where it happened |
| the span constant was off by one in three places in the bench | `1023` means "1 024 bytes", so a base 512 bytes before the page end does *not* straddle; two of the "straddle" checks and one "second-page fault" check were testing a single-page operation and passing or failing for the wrong reason |

`make sim-xl` is 30 checks / 0 errors and `make check` is now **1 297 checks / 0 errors** - 1 267
before this bench, and the difference is exactly its 30.

`tval` is the address whose page was translated, not the element inside it: a page-granular
translator cannot name the element without a second pass, and naming the page's own base would be
an address the program never issued. That is a deliberate limitation and it is what RVV's `vstart`
restart will need to be built on, not something it can skip.

#### 15.112.2 What is left of the PPN substitution

The module exists, is checked, and is in `PER` so `make lint` type-checks it; nothing instantiates
it yet. Three steps remain, and they are the ones §15.111 listed:

1. `sxrv_hblsu` drives `start_i` at accept, gates its run scan on `busy_o`/`done_o`, takes its
   two AXI addresses from `paddr_o`, and turns `fault_o` into `done_o.fault` with `tval`. Its
   address expression is already a function of `base_q`, the lane index and the run's first beat,
   which is exactly the `addr_i` this module expects.
2. The backend instantiates `sxrv_l2tlb` + `sxrv_ptw` + `sxrv_xlate` and drives `base_i` from the
   operation, with patch 0005's authority (`sxrv_translate_o`, `sxrv_data_priv_o`,
   `sxrv_satp_ppn_o`, `sxrv_asid_o`, `sxrv_sum_o`, `sxrv_mxr_o`, `sxrv_sfence_o`) wired into the
   cache and the walker. That is the step that makes `make soc-smode` fail.
3. The sequencer turns `done_o.fault` into cause 13/15 - it knows whether the operation is a load
   or a store, which is where the cause belongs - and the SoC run becomes the acceptance test.

### 15.113 The review's P0s against the two modules from §15.110 and §15.112

Two of the review's findings landed on modules this report wrote one and two sections ago, and
both were real. This section closes them, records the decision that changes the next milestone,
and states plainly which of the remaining findings are not fixed.

#### 15.113.1 The plan changes: dual operation context, not an operand collector redesign

Accepted. The redesign of the operand collector is withdrawn and replaced by **two operation
contexts over one execution datapath**: no second FMA, no extra lane, only the removal of the
rule that the next operation's operand walk waits for the previous operation's last writebacks.
The implementation constraint that comes with it is the one that makes it survivable under a
multi-cycle FPU: every result-queue entry carries **its own** destination physical register,
operation id, element index and epoch, and the lane consults none of those from "the current
context". That is a strictly better plan than what it replaces, for a reason worth writing down:
the operand-collector redesign bought issue slots, which the lane already has, while the context
pair buys *overlap with the memory and FPU latency this machine actually spends its cycles on*.

The budget from §15.104 stands and is the reason this is worth the hardware: at the measured
8.00 cycles of load wait per cycle of latency, a second context is bounded at 4 x latency, which
is 0% at 0 cycles, 7.0% at 28, 14.7% at 110 and 18.6% at 250.

#### 15.113.2 §5.1, `sxrv_xlate`'s fixed `SPAN`: a bug with a schedule

The module had `parameter logic [63:0] SPAN = 1023` and computed `last_q <= base_i + SPAN`. Every
row of the review's table follows from that one line being wrong:

| case | with a fixed span | now |
| --- | --- | --- |
| `vl = 0` | translates bytes that are not accessed, so a fault on a page the instruction never touches | `has_access_i = 0` → done with **no lookup and no fault** |
| short `vl` | range past the end of the access | `last_i` is the operation's own last address |
| mask all zero | same as `vl = 0` | same |
| masked-off second page | faults on a page no active element reaches | the mask decides `last_i`, so the page is not requested |
| `LMUL > 1`, `VLEN = 16384` | 2 KiB per register and 16 KiB at LMUL 8, against 1 KiB assumed | **not covered** - see below |

The interface is now `base_i`, `last_i`, `has_access_i`, and a range longer than one page is
*counted* (`span_err_o`) rather than half-translated: two slots cannot cover 16 KiB, and the
honest thing is to make the mistake visible at the source as well as at the address. That last
point is the limitation to state rather than hide: `sxrv_xlate` is a **lane-window translator**,
not a whole-instruction translation engine. The HBLSU must present one lane's window (at most
`LANE_BYTES` plus an element, 2 KiB at VLEN 16384 and eight lanes) and call it per lane; a caller
that presents an LMUL-8 vector gets `span_err_o` incremented and a hole in the middle that
`mapped_o` refuses to hide. A real RVV translation engine needs a page-demand stream, which is
stage D's job, not this module's.

#### 15.113.3 §5.2, the walker's flush: the bench found the same-cycle case I did not

The review called it a static risk. It was a live hole on the first run. `flush_i` used to send
the walker straight to `S_IDLE`, and a PTE read that the memory had already accepted would then
be interpreted as the *next* walk's first level - a translation of the address space the flush
abandoned.

The fix is `S_KILL_DR`: an accepted read must return before the walker is idle, `req_ready_o`
stays low meanwhile, and the data is discarded.

The review also asked about "flush and request handshake in the same cycle", and that is exactly
where the first version of the fix failed: it tested `mem_out_q`, the register, which is still
clear at the edge where the handshake happens, so the walker went to `S_IDLE` with a read in
flight and left the flag set. The arm now tests `mem_out_q || mem_accept`, and the bench checks
all four properties: the drain is visible, no new walk is accepted during it, no response is
produced, and the walk after it translates to its own leaf. Walker bench 34 → 36 checks.

#### 15.113.4 What this section does *not* fix

Named so the next section cannot claim them:

| finding | state | why it is not in this commit |
| --- | --- | --- |
| §5.3 canonical VA, reserved PTE bits, `Svnapot`/`Svpbmt`, non-leaf reserved fields, `G` propagation, PPN width | **open** | the canonical check belongs *before* the TLB lookup, so it is a change to `sxrv_l2tlb`'s port and its bench, not to the walker alone |
| §5.4 page fault vs access fault (5/7 against 13/15) | **open** | it needs a fault *class* carried PTW → TLB → `xlate` → LSU → retirement; `sxrv_xlate` still derives 13/15 from `is_store_q`, which is now the only place it can be got wrong |
| §5.5 fault metadata (`element_index`, `operation_id`, `epoch`) and `vstart` restart | **open** | it needs the sequencer's operation id and epoch, which do not exist until the dual-context work lands |
| §6 AXI tests (random AW/W/B backpressure, B in the same cycle as a new AW, flush with bursts outstanding, unaligned base) | **open** | bench work in `tb_sxrv_hblsu`, independent of the above |
| §7 fully associative TLB cost | **open, and a real question** | 64 entries x 3 ports is up to 192 parallel tag comparisons; the DSE table (8 / 16 / 32 / 64, set-associative plus superpage CAM, per-LSU L0) is the right next experiment, and a long-vector workload that touches a handful of pages per operation is exactly the case where 64 entries is *not* obviously needed |

`make sim-ptw` 36 checks / 0 errors, `make sim-xl` 34 checks / 0 errors, `make check`
**1 303 checks / 0 errors** (1 297 before: two more in the walker's bench and four in the
translator's).

### 15.114 §5.3: the canonical check belongs before the lookup, and it was not

The review's §5.3 is the sharpest of the remaining findings, because the failure mode is not a
wrong fault - it is a *hit*. Sv39 requires bits 63:39 of a virtual address to repeat bit 38. An
implementation that only masks the low 39 bits (which is what a tag comparison does) will let a
non-canonical address alias onto a canonical one, and if that canonical page is in the cache the
access succeeds against a page the program never named.

So the check is in two places, on purpose:

| where | what it protects |
| --- | --- |
| `sxrv_l2tlb`, at request acceptance **before** the array is consulted | a cached translation must not answer a non-canonical address. This is the one that matters |
| `sxrv_ptw`, at request acceptance **before** the first PTE read | a caller that bypasses the cache, and no bus transaction for an address that cannot exist |

Both refuse with cause 13 or 15, chosen by whether the access is a store, and neither fills
anything: a faulting lookup must not teach the cache a translation. That last property is its own
bench check (L36), because it is the difference between a fault and a slow leak.

The walker's copy is not redundant with the cache's, and the reason is the second half of the
review's sentence: "canonical 检查应当在 TLB hit 和 miss 之前". A miss is exactly the path where the
walker runs, so a check only in the cache would leave the walk itself unprotected against the
address it is about to use.

#### 15.114.1 The reserved bits, and why "not implemented" means "fault"

The same section of the review lists what else the walker must refuse. All of it is now in one
`pte_bad` expression, which is the only place a PTE is judged:

| field | rule | why it cannot be ignored |
| --- | --- | --- |
| `N` (bit 63) | must be 0, Svnapot not implemented | ignoring it maps 4 KiB where the program asked for a contiguous 64 KiB run |
| PBMT (bits 62:61) | must be 0, Svpbmt not implemented | a cache-attribute request the process may be relying on |
| bits 60:54 | must be 0, reserved | a future extension's encodings are reserved *now* |
| `U`/`A`/`D` on a non-leaf | must be 0 | only a leaf defines them; a table that sets them is not a page table |
| `G` on a non-leaf | **propagates**, not refused | a kernel's global direct map marks the *upper* entries, not every leaf |

`G` is the interesting row because it is the one case where the correct answer is to carry a bit
down rather than to fault: a non-leaf PTE with `G` set makes every page below it global, so the
walker accumulates it on the way down and ORs it into the answer. Reading only the leaf's own bit
would leave those pages non-global, and then an ASID-specific `sfence.vma` would evict a mapping
that must survive it - the same failure the cache's bench (L25) already tests from the other side.

#### 15.114.2 Measured

| bench | before | now |
| --- | --- | --- |
| `tb_sxrv_ptw` | 36 | **43** - N, PBMT, non-leaf `U`, non-canonical (fault, no PTE read, `tval`), `G` propagation |
| `tb_sxrv_periph` (L34-L36) | 55 | **58** - non-canonical faults instead of hitting, cause 15 for a store, and nothing is filled |

The walker also grew `rsp_vaddr_o`, the address the walk was for: for a fault that is the faulting
virtual address, which is the `tval` the sequencer's fault channel needs and which the walker
previously kept to itself.

`make check` is **1 313 checks / 0 errors** - 1 303 before, and the difference is the seven new
walker checks and the three in the cache's bench.

Two of the new walker checks failed on their first run for reasons worth recording. The
non-canonical test initially asserted "counted as a fault" against a cumulative counter, which
would have passed for the wrong reason; it is now a delta *and* a "no PTE was read" - and that
second half failed, which is how the walker's check was found to be running after the first PTE
read rather than before it. The fix is not cosmetic: it removes one memory round trip from every
faulting address.

**Still open from §15.113.4:** the fault *class* (§5.4 - a page-walk access fault is 5/7, not
13/15, and it needs to travel PTW → TLB → `xlate` → LSU → retirement), the fault metadata and
`vstart` (§5.5), the AXI backpressure tests (§6), and the fully associative TLB cost question
(§7).

### 15.115 §5.4: a page fault and an access fault are different answers

The review's §5.4 is right, and the mistake it names was in three modules rather than one. Two
things stop an access and they are **not** interchangeable in `mcause`:

| class | cause (load / store) | what happened |
| --- | --- | --- |
| page fault | 13 / 15 | the mapping says no: `V` clear, `W` without `R`, a misaligned superpage, reserved bits, a permission failure, or Svade `A`/`D` |
| access fault | 5 / 7 | the machinery could not read the mapping: a PTE read the bus errored, a page-walk PMP/PMA violation |

The distinction is *where it is decided*, not where it is used: only the walker sees a PTE read
error, and only the LSU knows whether the access is a store. It therefore has to travel, and the
type for it is now in the package rather than a bit in one module:

| module | before | now |
| --- | --- | --- |
| `sxrv_pkg` | nothing | `sxrv_fclass_t` (`NONE` / `PAGE` / `ACCESS`) and `sxrv_fault_cause(cls, is_store)` → 0/13/15 or 0/5/7 |
| `sxrv_ptw` | `rsp_fault_o` | `+ rsp_fclass_o`: a bus error on a PTE read is `ACCESS`, everything else it refuses is `PAGE` |
| `sxrv_l2tlb` | `ptw_rsp_fault_i` → `is_store ? 15 : 13` | `ptw_rsp_fclass_i` → `sxrv_fault_cause(...)`, so `rsp_cause_o` can now be 5 or 7 as well as 13 or 15 |
| `sxrv_xlate` | `rsp_fault_i`, and `fault_cause_o = is_store_q ? 15 : 13` | `rsp_cause_i` (4 bits) forwarded verbatim: the last hop before retirement no longer re-derives anything |

The `xlate` row is the one the review singled out, and the reason is worth stating: re-deriving the
cause from `is_store` there is not a small duplication, it is a *lossy* one. By the time the fault
reaches the translator the class exists only in the cache's answer, so a translator that rebuilds
it from the operation kind will turn every walk access fault into a page fault - and nothing
downstream can tell.

#### 15.115.1 The defect the new tests found: a faulting walk filled the cache

The store half of the page-versus-access test (L39) failed on the first run, and for a reason that
had nothing to do with the class: the TLB filled its entry **before** checking whether the walk had
succeeded. A faulting walk therefore answered its waiting ports with the right fault and, in the
same cycle, learned an entry for the page - with the permission bits of a PTE that either does not
exist or could not be read, and the canonical `A`/`D` bits the model happened to drive. The next
access to that page *hit*, so the second access succeeded where the first had faulted.

That is a security-relevant bug and it was invisible until two lookups to the same page were
compared with different outcomes. The fill is now gated on `!ptw_rsp_fault_i`; the ports waiting on
the page are still owed their fault, so the answer is unchanged and only the learning stops.

#### 15.115.2 Measured

| bench | before | now |
| --- | --- | --- |
| `tb_sxrv_ptw` | 43 | **46** - the class on a PTE-read error (`ACCESS`), on a bad PTE and on a non-canonical address (`PAGE`) |
| `tb_sxrv_periph` | 58 | **61** - L37 page fault → 13, L38 access fault → 5, L39 the same as a store → 7 |
| `tb_sxrv_xlate` | 34 | **35** - an incoming cause of 5 arrives as 5, not 13 |

The bench also had to learn the lesson the walker's bench learned in §15.110.1, in the same shape:
the forced walk fault was first written as an assignment to `tlb_ptw_fault` from the stimulus, which
is a second driver on a register the model owns, and it was silently overwritten on the next clock
edge - all three checks failed together. It is now a flag the model *reads* (`ptw_fault_force`), and
the failure mode is written down here so the third copy of this mistake is the one that gets avoided.

`make check` is **1 320 checks / 0 errors** - 1 313 before, and the difference is three in the
walker's bench, three in the cache's and one in the translator's.

**Still open:** §5.5 fault metadata (`operation_id`, `epoch`), §6 AXI backpressure tests, §7 fully
associative TLB cost.

> **Corrected by §15.117:** `vstart` and the element index are no longer open; the memory unit
> produces both.

### 15.116 §5.5, first piece: the fault channel says *what* faulted

§5.5 asks for four fields in the fault metadata: `cause`, the faulting virtual address,
`element_index`, and the operation id and epoch. The last three need the operation identity that
the dual-context work introduces (§15.113.1), so this section takes the one that does not, and
takes it end to end because a cause that stops at a module boundary is not a cause.

`done_t` gained `logic [3:0] cause`, and every hop that already carried `tval` now carries it too:

| module | what it does with it |
| --- | --- |
| unit (`sxrv_fu_null`, and later the LSUs) | sets it: an unimplemented operation is 2 (illegal), a translate fault will be 13/15, a walk or bus error 5/7 |
| `sxrv_viq` | stores it per entry beside `result_tval`, so it survives the queue |
| `sxrv_sequencer` | `fault_cause_o`: `fault_imm` → 2, else the unit's cause, and 13 only if a unit faulted without saying why |
| `sxrv_core`, `sxrv_cvxif_shim` | pass it out, next to the `fault_valid`/`fault_id`/`fault_tval` it belongs with |

The sequencer's rule is worth stating because it is a policy and not a wire: `fault_imm` (an
operation refused before dispatch - `vill`, an unimplemented encoding) is **2 (illegal
instruction)**, not a page fault. The previous code had no field at all, so every fault looked
alike; the honest default when a unit reports `fault` with `cause = 0` is 13, because that is the
only fault a unit can raise without knowing why.

#### 15.116.1 Two things this exposed, both of the same kind

Adding a field to `done_t` broke two things that no test had been asked about, and both were
found by tooling rather than by reasoning:

- **`make lint` refused the tree**: `sxrv_memctx` builds a `done_t` field by field, so the new
  four bits were undriven (`park_done[88:85]`). A struct with a partial driver is exactly what
  `-Werror` is for, and the fix is one line (`park_done.cause = 4'd0`) - but the lesson is that
  adding a field to a struct that is constructed by hand is a tree-wide edit, not a local one.
- **The sequencer bench measured a one-bit cause**: the declaration I added never landed because
  the anchor text had different whitespace, so Verilator created an *implicit 1-bit wire* for
  `fault_cause` and the check read bit 0 of a value that is 2. The test failed with "cause is
  wrong" while the RTL was right. This is the third time in five sections that a bench-side
  declaration lost silently (§15.110.1 two drivers, §15.115.2 a second driven register, here an
  implicit net); the pattern is that a *new* signal in a bench has no compile-time existence check
  unless it is declared and used at the same width.

#### 15.116.2 Measured

`tb_sxrv_sequencer` 167 → **168** checks: T16 now asserts that the `vill` fault reports cause 2
rather than merely that it faults. `tb_sxrv_shim` connects the new port so the passthrough is
compiled and driven rather than left open.

**Still owed from §5.5:** `element_index` (which is the `vstart` value a restart needs), and
`operation_id`/`epoch`, which have no source until the dual-context work lands. The CVA6 overlay
port for the cause (`sxrv_fault_cause_o`, patch 0004's territory) is the next mechanical step and
is deliberately not in this commit: it changes the SoC build, and the cause reaches the boundary
already.

> **Corrected by §15.117:** `element_index`/`vstart` is no longer owed - the memory unit is the
> source it was missing, and it now reports where a restart resumes. `operation_id`/`epoch` are still
> owed, and the CVA6 overlay port for the cause is still the next mechanical step.

### 15.117 The load/store unit translates, and a fault says which element to restart at

The translation chain had three parts and no user. `sxrv_ptw` walks Sv39 (§15.110), `sxrv_l2tlb`
checks and caches (§15.114, §15.115), `sxrv_xlate` decides which pages an operation touches
(§15.113) - and nothing in the core instantiated any of them. The result was a memory unit that
could not be given a virtual address and a fault channel that could not say where a restart should
resume. This section connects the first and finishes the second.

#### 15.117.1 One bit of state, and a fault decided at the burst rather than at the accept

The unit asks `sxrv_xlate` for the mapping of its range when it accepts an operation and presents
physical addresses from `paddr_o`, so neither datapath knows translation exists: the read and write
adders compute the virtual address they always computed, and one multiplexer replaces the page
number. The state that gates the datapaths is `xl_map_q`, "the translator's slots describe *this*
operation", and the datapaths start when both it and the mask phase are done - whichever finishes
last does the start, so an operation cannot be started twice.

The decision this section had to get right is *when* an unmapped page is a fault. It is not at the
accept. A unit-stride operation covers at most `LANES * LANE_BYTES` bytes, which is 2 KiB at the
simulation geometry and less than a page, so it touches at most two pages - but touching is not
accessing. A mask can clear every element in the second page, `vl` can end before it, and RVV says an
element that is masked off or past `vl` must not raise the fault its address would raise. Refusing
the operation at accept would therefore fault vectors that are perfectly legal, and the review's
section 4.3 is the statement of that rule.

So both pages are translated, a failure on the *far* page is only recorded, and the fault is taken
at the one point where the unit knows an access is real: the cycle a burst is about to be offered.
The check is one comparison per burst, `!xl_mapped` at the address the arbiter chose, and it is in
the issue path rather than in a state. A mask that clears the far page produces no burst in it and
therefore no fault, which is the case the bench now checks and the case a beat-granular fast path
gets wrong by default.

What the fault then reports is three things, and they are three because a restart needs all three:

| field | source | why it is not derived elsewhere |
| --- | --- | --- |
| `cause` | the cache's own class, or 13/15 from the operation's direction if the answer was a plain "no mapping" | only the cache knows whether a leaf was missing (13/15) or unreadable (5/7) |
| `tval` | the address the burst would have used, or the address the walk faulted on | it is the faulting virtual address, not the range's end |
| `vstart` | the `(lane, beat)` of the refused burst, folded by the block-interleave arithmetic | a restart at element 0 would re-execute and, for a store, rewrite what already landed |

`vstart` is the third field §5.5 asked for, and it is the one that had no source before this: with
block interleaving lane `l` owns elements `[l*ELEMS, (l+1)*ELEMS)` at SEW 64 and
`[l*2*ELEMS, ...)` at SEW 32, so the element index of a burst is
`l*ELEMS + beat*EPB` or `l*2*ELEMS + beat*2*EPB`, and the unit computes exactly that. The bench
checks it twice over: once against the value it expects, and once as the independent relation
`vstart == (tval - base) / 8`, which holds because element `i` of a unit-stride vector lives at
`base + 8i`.

`operation_id` and `epoch` from §5.5 are still absent, and for the reason §15.116 gave: there is no
per-operation identity to carry until the two-context work introduces one. `vstart` is now a
`done_t` field beside `cause` and `tval`, carried by `sxrv_viq` per entry and published by
`sxrv_sequencer` as `fault_vstart_o`.

#### 15.117.2 Two defects the connection found, and one interface that was unusable

**The lookup port could not be used by a cache.** `sxrv_xlate`'s lookup carried the address and the
ASID. A real cache cannot answer from those: whether a write-less leaf is a permission failure
depends on whether the access is a store, and so does the cause it reports - 13 for a load, 15 for a
store. The port now carries `lk_is_store_o`, taken from the operation's own direction. This is not a
bench convenience: the L2 cache's request port already has `req_is_store_i`, and there was nothing
to connect to it. Finding it here, while making the bench's miss behaviour honest, is the argument
for writing the model of an interface before writing the integration.

**A fault cleared the operation but not the write FSM's state.** `st_unmapped` was
`(w_state == W_AW) && xl_map_on && !xl_mapped`. Nothing clears `w_state` when an operation faults -
it leaves `W_AW` on an `aw_fire` and on nothing else - so after one faulted store the unit kept
asking the translator about a store that no longer existed, and faulted the *next* operation with a
store's address. The symptom was a load that faulted at `0x4080` while its own base was `0x3F80`:
a load does not compute `0x4080` at all. The guard is `st_active_q`, which is not redundant with the
state because the state outlives the operation; the write FSM also gained a `!st_active_q` escape to
`W_IDLE`, so a future path that clears an operation mid-address cannot wedge it either.

A third, smaller one: the unit's own width mismatch reported a fault with `cause = 0`, which the
sequencer turns into 13. A width that disagrees with `vtype` is an illegal instruction (2), and now
says so.

#### 15.117.3 The bench, and the fourth instance of the same mistake

The bench gains a four-entry page table and a responder one cycle behind the request, so the unit's
wait is reachable, and it gains 31 checks. The 295 that came before run with `xlat_en_i` low: with
translation off the unit does not ask, does not substitute, and behaves exactly as it did, which is
what keeps those checks statements about the same RTL rather than about a previous version. The bus
checker was changed to keep its expectations in *virtual* space and map them through the same table,
so every burst of every earlier test is now also a statement that the substitution is the identity
when translation is off, and the right page when it is on.

The new checks, by what they would catch:

| check | what a failure would mean |
| --- | --- |
| a store through a mapping lands on the physical page, and the virtual page is still poison | the unit translated its addresses or did not |
| a load through a mapping reads the physical page | the read path was not connected |
| every AR/AW of a translated operation carries the physical address | the substitution reached one channel only |
| an unmapped first page faults at accept, cause 15, tval = base, `vstart = 0`, zero traffic | a refused operation touched memory anyway |
| a walk access fault keeps cause 7 (store) and 5 (load) | the cause was re-derived at the last hop |
| a load reaching an unmapped second page faults at `0x4000` with `vstart = 16`, one page-clipped burst issued | the fast path crossed the page it had no mapping for |
| a mask that clears the second page does not fault, one burst, two beats | the fault was decided from the range rather than from the access |
| a 2 MiB leaf answers a spanning operation in **one** lookup, and its `[20:12]` bits come from the virtual address | the second lookup or the mask formula was wrong |
| `vl = 0` with nothing mapped translates nothing and faults nothing | a zero-length operation asked a question it had no need for |

#### 15.117.4 The fifth instance, and the check that catches it

`xl_cause_q` got a reset in the main FSM's reset block as well as in the small process that owns it,
and `make drivers` refused the tree: *"`xl_cause_q` is assigned with <= in 2 always_ff blocks"*. That
is the same defect the review's section 3.1 found in the mask engine, in its cheapest possible form
(both assignments wrote the same value, so nothing would have broken in simulation), which is
exactly why the check is worth having: a register with two owners is invisible until the day the two
owners disagree.

The counter that makes "one lookup instead of two" checkable was itself the fourth instance of a
mistake this report has recorded three times already (§15.110.1 two drivers, §15.115.2 a second
driven register, §15.116.1 an implicit 1-bit net): `xlk_n` was assigned by the test *and* by a clock
process, so the test's reset was silently overwritten and the check failed while the RTL was right.
It is now reset by the accept and by nothing else. The pattern is stable enough to name: a *new*
signal in this bench has no compile-time existence check, so it is declared, driven by one process
only, and read at the width it was declared.

Measured: `tb_sxrv_hblsu` 305 → **341 checks, 0 errors**, at memory latencies 4, 28 and 110 and at
all three store-buffer depths the `make check` target builds (4, 2 and 8).

`make check` passes end to end: exit 0, no `FAIL` line, every bench reporting 0 errors. The eighteen
benches report **2 306 checks in total**, which is the sum of their own totals and counts the
store-buffer unit three times because the target builds it at three depths.

That number is not the one §15.115 quoted (**1 320**), and the difference is not a regression: the
earlier figure was the sum of a *narrower* list, and I cannot reproduce its convention from this
tree - the same arithmetic over the previous tree gives 2 198. From here the rule is the sum of every
`checks=` line the targets print, stated with the definition, because a total whose convention lives
only in a previous paragraph is a number that cannot be checked.

#### 15.117.5 What this does not do

The translator is instantiated in the HBLSU and **not yet connected to a cache**: `sxrv_backend`
drives `xlat_en_i` low and leaves the lookup port tied off, with a comment naming the step. That
step is the next one, and it is the one that makes `make soc-smode` *fail* - a translated vector
access against a page table the kernel set up - which is the deliverable and not a regression. The
HOLSU's translation queue is after it, and the two together are what make the memory path usable
outside M-mode.

The translator's placement is deliberate and worth recording: it lives *inside* the LSU because the
range is the LSU's own, and the same choice is wrong for the cache. Two translators means two
questions, which is fine because they are asked about different ranges; two caches would be two
answers to the same question, which is not.

### 15.118 The fault channel leaves the SoC, and a latent ordering assumption gives way

§15.116 put the cause on `done_t` and §15.117 put `vstart` beside it; both stopped at
`sxrv_core`'s ports. Patch 0004 is what makes the vector side observable from outside CVA6 at all,
so this is where they belong, next to the `sxrv_fault_tval_o` they describe:

```
sxrv_fault_valid_o, sxrv_fault_id_o, sxrv_fault_tval_o,
sxrv_fault_cause_o, sxrv_fault_vstart_o
```

A fault a handler cannot classify (`mcause`) or resume (`vstart`) is not a fault it can act on, and
both are known at the unit that raised it and nowhere else - which is the same argument §15.116 made
for the cause alone. The patch is edited by hand, so the hunk headers were re-derived rather than
guessed: two lines in the port list and two in the instantiation move the three hunk headers by
+2, +4 and +4 respectively, and `make overlay` is the check that the arithmetic is right.

**The SoC did not build, and not because of this.** `make soc-build` stops in
`sxrv_mx_block.sv` with `PKGNODECL`: `SOC_SRCS` is `$(wildcard rtl/sxrv/*.sv)` with exactly one file
pulled out to the front, and `sxrv_mx_pkg.sv` is not it. The wildcard sorts by name, `mx_block` comes
before `mx_pkg`, and Verilator refuses a package used before it is declared - so the moment the matrix
unit reached `sxrv_backend` the whole SoC stopped. Nothing about that is specific to the MXU: a
package in a wildcard list is an ordering assumption, and the fix is to name both packages in
`SOC_PKG` rather than to trust `sort`.

Two things worth recording. It was found here and not by the check suite, because `make check` has no
`soc-build` target - the SoC needs the CVA6 tree materialised, which the sim benches deliberately do
not. And the failure is exactly the class of defect this report keeps finding in benches, in the
build system instead: a file whose position in a list is load-bearing, and nothing that says so.

**Measured.** `make overlay` verifies all five patches; `make soc-build` builds in 346 s from 288
modules; the smoke kernel runs to completion at 578 cycles with `faults=0` and the authority line
reporting `priv=- translate_cycles=0`, which is the M-mode picture the next step changes.

### 15.119 §6: the write channels get the backpressure the read channel had

The review's section 6 asks for four cases the read side already had: random AW/W/B backpressure, a
B in the same cycle as a new AW, a flush with bursts outstanding, and a base that is not bus-aligned.
Three of the four are now tested, and the fourth is a refusal rather than a feature.

The knobs mirror the read side's: a free-running mask on AWREADY and WREADY, and for B - the channel
the *slave* drives - the mask has to withhold BVALID from the master and BREADY from the slave with
the same predicate. The first version did not, and it deadlocked a store: the master saw a BVALID it
answered while the model still held the response, so the unit credited a response the slave had not
delivered, `st_b_pend` reached zero, and the store waited for a cancellation that could not come. The
symptom was a 20 000-cycle accept timeout in a *different* test 30 lines later, which is the shape
most of this report's bench defects have had.

The B stall also had to be self-timed. A free-running mask can miss a response entirely: with four
responses in a store, "B really waited" passed at latencies 4 and 110 and failed at 28, because none
of the four arrived during a masked cycle. Counting the cycles a response has waited *while BVALID is
high* makes every response wait, and it has to count from the response's first cycle - BREADY is
already high when a response arrives, so a timer that starts the cycle after would hold a response
that had already been taken.

**What could not be reached.** The coincidence the review names - a B accepted in the same cycle as a
new AW - does not occur in this unit, with any stimulus tried: the write channel keeps one address
phase in flight per lane and does not announce the next lane's until the current lane's WLAST, so
while bursts are outstanding an AW is offered for one or two cycles per lane, and a B arrives
`LATENCY` cycles after a WLAST. Stalling AWREADY for one cycle in three still does not align them, so
the bench counts the coincidence and prints it rather than asserting it, and what it asserts instead
is the property that matters: every response the slave held was collected exactly once
(`st_b_pend == 0` after the store, which is the unit's own accounting and not the bench's). The
counter is there for the day the unit lets two address phases overlap.

**The flush case.** A kill three cycles into a store, with bursts already on the bus. A store that has
announced an address must finish its beats - withdrawing them leaves the slave waiting for a beat
nobody will send - so the test asserts the store completes, the unit returns to idle, and every
element it wrote is the source pattern and every element it did not is still poison. That last part
is the point: a killed store is allowed to write *some* of its elements, and the test does not require
which.

**The unaligned base.** Not tested, because it is refused: the unit requires a 64-byte-aligned burst
address, which is stricter than RVV's element alignment, and the strict path that would relax it is
the second engine §15.31.3 records. A test for a documented refusal would assert the refusal, and the
refusal is already a `$fatal` plus a paragraph of comment.

Measured: `tb_sxrv_hblsu` 341 → **368 checks, 0 errors** at both store-buffer depths, with the AW
channel waiting up to 333 cycles per store at memory latency 110 and the W channel up to 446.
`make check` exits 0 with no `FAIL` line; the twenty benches of this run report **2 659 checks**
between them by the sum-of-every-total rule §15.117.3 defines (2 306 before, and the difference is
the store-buffer unit's three runs of 27 new checks each).
