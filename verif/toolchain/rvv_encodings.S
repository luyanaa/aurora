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
vfmacc.vv v2, v1, v3
vredsum.vs v6, v1, v0
vse64.v   v2, (a2)
vluxei64.v v4, (a3), v1
vsuxei64.v v4, (a3), v1
vlse64.v  v5, (a1), a4
