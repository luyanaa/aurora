// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// cvfpu (FPnew) source list for the SX-RV FP64/FP32 lane FMA.
//
// Scope: exactly the ETH Zurich cvfpu files that fpnew_top needs to elaborate
// with the locked configuration of rtl/sxrv/sxrv_fp_fma.sv, i.e. the ADDMUL
// operation group with a single MERGED FP64/FP32 unit:
//
//   * no DIVSQRT   -> fpnew_divsqrt_multi / fpnew_divsqrt_th_32 /
//                     fpnew_divsqrt_th_64_multi / vendor/openc910/* / fpu_div_sqrt_mvp
//                     are NOT listed and NOT needed (the whole group is DISABLED,
//                     so Verilator prunes the generate branch),
//   * no NONCOMP   -> fpnew_noncomp.sv is not needed (no SGNJ/MINMAX/CMP/CLASSIFY),
//   * no CONV      -> fpnew_cast_multi.sv is not needed (no F2F/F2I/I2F/CPK),
//   * no PARALLEL  -> fpnew_opgroup_fmt_slice.sv + fpnew_fma.sv are not needed,
//                     the merged slice instantiates fpnew_fma_multi.sv instead.
//
// fpnew_classifier.sv *is* needed: fpnew_fma_multi uses it to classify the three
// operands (NaN / inf / zero / subnormal), it is not an optional feature.
//
// Paths are relative to the repository root and use the deps/cva6 prefix, which
// is the declared dependency (deps/cva6 is the openhwfoundation/cva6 submodule
// and core/cvfpu is its nested submodule).  core/cvfpu is a submodule of a
// submodule, so a plain `git submodule update --init` at the top level leaves it
// empty: run `make deps-fpu` once, which is
//   git -C deps/cva6 submodule update --init --recursive core/cvfpu
// `make sim-fpu` checks for fpnew_top.sv first and refuses to run rather than
// silently testing the behavioural macro-cell under the FPU build flag.
//
// Usage (from the repository root):
//
//   verilator --lint-only -Wall -Wno-UNUSEDPARAM -Wno-UNUSEDSIGNAL \
//             -Wno-DECLFILENAME -Wno-TIMESCALEMOD -Wno-SYNCASYNCNET \
//             -Ideps/cva6/core/cvfpu/src/common_cells/include \
//             -f rtl/sxrv/cvfpu_filelist.f --top-module sxrv_fp_fma
//
// The +incdir/-I for common_cells/include is required and is deliberately NOT
// part of this file (it is a file list, not a command line): the upstream
// sources do `include "common_cells/registers.svh", and Verilator resolves
// includes against the CWD / its -I paths only, never against the directory of
// the including file.  Without that -I, Verilator stops with
//
//   %Error: Cannot find include file: 'common_cells/registers.svh'
//
// Common cells needed by the remaining logic:
//   cf_math_pkg -> lzc (used by fpnew_fma_multi and by vendor/cvw/fma/fmalza.sv)
//   rr_arb_tree -> output arbitration inside fpnew_opgroup_block and fpnew_top

// --- cvfpu sources (ETH Zurich, Solderpad SHL-0.51) ------------------------
deps/cva6/core/cvfpu/src/fpnew_pkg.sv
deps/cva6/core/cvfpu/src/fpnew_classifier.sv
deps/cva6/core/cvfpu/src/fpnew_rounding.sv
deps/cva6/core/cvfpu/src/fpnew_fma_multi.sv
deps/cva6/core/cvfpu/vendor/cvw/fma/fmalza.sv
deps/cva6/core/cvfpu/src/fpnew_opgroup_multifmt_slice.sv
deps/cva6/core/cvfpu/src/fpnew_opgroup_block.sv
deps/cva6/core/cvfpu/src/fpnew_top.sv

// --- common_cells (pulp-platform, Solderpad SHL-0.51) ---------------------
deps/cva6/core/cvfpu/src/common_cells/src/cf_math_pkg.sv
deps/cva6/core/cvfpu/src/common_cells/src/lzc.sv
deps/cva6/core/cvfpu/src/common_cells/src/rr_arb_tree.sv

// --- SX-RV wrapper -------------------------------------------------------
// sxrv_pkg first: the wrapper's behavioural reference module borrows the package's binary32 <->
// binary64 conversions, and a package has to be declared before the file that names it. A command
// line that also lists sxrv_pkg (the lane and core targets do, through EXEC/CORE) is harmless:
// Verilator ignores a file it has already read, and the first occurrence is what counts.
rtl/sxrv/sxrv_pkg.sv
rtl/sxrv/sxrv_fp_fma.sv
