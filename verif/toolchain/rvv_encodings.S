# Copyright 2025 Aurora / SX-RV contributors
# SPDX-License-Identifier: SHL-2.0
#
# The decode table in verif/tb_sxrv_sequencer.sv (task decode_toolchain) holds the encodings
# of these instructions. This file is the source of truth for them: `make tc-encodings`
# assembles it with clang's RISC-V assembler and fails if a word in the table no longer matches
# what the toolchain emits. Order matters - the table is in this order.
#
#   clang --target=riscv64-unknown-elf -march=rv64gcv -mabi=lp64d -c -o /tmp/e.o this-file
#
# clang 19 requires the explicit ta/ma policy; the two-field `vsetvli t0, a0, e64, m1` form is
# rejected, which is why every configuration instruction here spells out both.

vsetvli   t0, a0, e64, m1, ta, ma
vsetivli  t0, 4, e64, m1, ta, ma
vsetvl    t0, a0, a1
vle64.v   v1, (a1)
vle64.v   v1, (a1), v0.t
vle32.v   v2, (a1)
vadd.vv   v2, v1, v1
vadd.vx   v2, v1, a0
vadd.vi   v2, v1, 5
vsub.vx   v2, v1, a0
vrsub.vx  v2, v1, a0
vrsub.vi  v2, v1, 5
vsll.vi   v2, v1, 5
vsrl.vi   v2, v1, 5
vsra.vx   v2, v1, a0
vmin.vv   v2, v1, v3
vminu.vv  v2, v1, v3
vmax.vv   v2, v1, v3
vmaxu.vv  v2, v1, v3
vmv.v.v   v2, v1
vmv.v.x   v2, a0
vmv.v.i   v2, 5
vand.vx   v2, v1, a0
vmseq.vv  v2, v1, v3
vmsne.vv  v2, v1, v3
vmslt.vv  v2, v1, v3
vmsltu.vv v2, v1, v3
vmsle.vv  v2, v1, v3
vmsleu.vv v2, v1, v3
vmslt.vx  v2, v1, a0
vmsltu.vx v2, v1, a0
vmsle.vx  v2, v1, a0
vmsleu.vx v2, v1, a0
vmseq.vi  v2, v1, 5
vmsne.vi  v2, v1, 5
vmsle.vi  v2, v1, 5
vmsleu.vi v2, v1, 5
vfmacc.vv v2, v1, v3
vredsum.vs v6, v1, v0
vse64.v   v2, (a2)
vluxei64.v v4, (a3), v1
vsuxei64.v v4, (a3), v1
vlse64.v  v5, (a1), a4
vssrl.vv   v2, v1, v3
vssrl.vx   v2, v1, a0
vssrl.vi   v2, v1, 5
vssra.vv   v2, v1, v3
vssra.vx   v2, v1, a0
vssra.vi   v2, v1, 5
vaaddu.vx  v2, v1, a0
vaadd.vv   v2, v1, v3
vasubu.vx  v2, v1, a0
vasub.vv   v2, v1, v3
vsmul.vv   v2, v1, v3
vsmul.vx   v2, v1, a0
vsaddu.vi  v2, v1, 5
vsadd.vx   v2, v1, a0
vssubu.vv  v2, v1, v3
vssub.vx   v2, v1, a0
vmul.vx    v2, v1, a0
vmulhu.vv  v2, v1, v3
vmulh.vx   v2, v1, a0
vmulhsu.vv v2, v1, v3
vmacc.vx   v2, a0, v1
vnmsac.vv  v2, v1, v3
vmadd.vx   v2, a0, v1
vnmsub.vv  v2, v1, v3
vnclip.wi  v4, v2, 5
vnclipu.wi v4, v2, 5
vnsrl.wi   v4, v2, 5
vnsra.wi   v4, v2, 5
vnclip.wv  v4, v2, v5
vnclip.wx  v4, v2, a0
vnclipu.wv v4, v2, v5
vnsrl.wv   v4, v2, v5
vnsrl.wx   v4, v2, a0
vnsra.wv   v4, v2, v5
vnsra.wx   v4, v2, a0
vnclip.wi  v4, v3, 1
vdivu.vv   v2, v1, v3
vdivu.vx   v2, v1, a0
vdiv.vv    v2, v1, v3
vdiv.vx    v2, v1, a0
vremu.vv   v2, v1, v3
vremu.vx   v2, v1, a0
vrem.vv    v2, v1, v3
vrem.vx    v2, v1, a0

# cross-lane reductions and permutations (I5c)
vredand.vs v6, v1, v0
vredmax.vs v6, v1, v0
vfredosum.vs v6, v1, v0
vrgather.vv v2, v1, v3
vrgather.vx v2, v1, a0
vrgather.vi v2, v1, 5
vrgatherei16.vv v2, v1, v3
vslideup.vx v2, v1, a0
vslideup.vi v2, v1, 5
vslidedown.vx v2, v1, a0
vslidedown.vi v2, v1, 5
vslide1up.vx v2, v1, a0
vslide1down.vx v2, v1, a0
vcompress.vm v2, v1, v0
viota.m v2, v1
vid.v v2
