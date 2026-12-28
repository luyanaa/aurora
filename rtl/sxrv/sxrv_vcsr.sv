// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Vector configuration state: vtype, vl, vstart and vlenb.
//
// This is the part of the vector CSR file that changes behaviour. It is deliberately not a
// general CSR block - no trap CSRs, no counters, no machine-mode plumbing - because the only
// state a vector instruction here reads is how many elements it may touch and in what shape.
//
// ===========================================================================
// Two copies of the same state, and why
// ===========================================================================
// vtype and vl are updated by a configuration instruction when it is *accepted*, not when it
// retires, because the instruction stream is ordered at accept: the next instruction to enter
// the queue is the next one in program order, and it must see the new vl. Waiting for
// retirement would make every vector instruction read the vl of the instruction before the
// vsetvl - which is the classic reason a vector loop runs the wrong number of elements.
//
// But acceptance is speculative, and a kill can undo it. So the file keeps two copies:
//
//   spec   advanced at accept, this is what a newly accepted instruction reads
//   arch   written at retirement, this is the architectural state a trap or a kill restores
//
// At a kill, spec <= arch. This is the same recovery point the rename file uses, and it is
// the same argument: with in-order retirement one checkpoint is enough. The retirable value
// travels with the instruction (the VIQ entry carries the vtype and vl the instruction
// computed), so committing is exact even when several vsetvls are in flight - committing the
// newest speculative value would be wrong, and it is the mistake this port layout prevents.
//
// ===========================================================================
// vstart and vlenb
// ===========================================================================
// vlenb is a constant: VLEN / 8 bytes. vstart is the precise-restart pointer, and this
// implementation has no restart yet - every vector operation runs to completion or faults the
// whole instruction - so it reads zero and is not writable. Both are exported because
// software and the CVA6 overlay read them, and a value that is wrong is worse than a value
// that is constant and documented.
//
// The reset value. vtype resets to SEW = 64, LMUL = 1 and vl to vlmax, which is *not* what
// the ISA specifies (software is required to configure the machine before using it). It is a
// Phase 1 convenience so that a hand-written kernel can start with a vector instruction, and
// it is stated here rather than discovered later: any program that relies on the reset value
// is relying on something the ISA does not promise.

`ifndef SXRV_VCSR_SV
`define SXRV_VCSR_SV

module sxrv_vcsr #(
    parameter int unsigned VL_ELEMS  = sxrv_pkg::VL_ELEMS,
    parameter int unsigned VLEN_BITS = sxrv_pkg::VLEN_BITS
) (
    input  logic        clk_i,
    input  logic        rst_ni,
    // Kill: drop the speculative configuration and restore the committed one.
    input  logic        flush_i,
    // Accept of a configuration instruction: the values it computed.
    input  logic        set_valid_i,
    input  logic [63:0] set_vtype_i,
    input  logic [63:0] set_vl_i,
    // Retirement of one: the value it committed (carried by the queue entry, not by spec).
    input  logic        commit_valid_i,
    input  logic [63:0] commit_vtype_i,
    input  logic [63:0] commit_vl_i,
    // Views
    output logic [63:0] vtype_spec_o,
    output logic [63:0] vl_spec_o,
    output logic [63:0] vtype_arch_o,
    output logic [63:0] vl_arch_o,
    // Read-only state
    output logic [63:0] vstart_o,
    output logic [63:0] vlenb_o
);

  localparam logic [63:0] VTYPE_RESET = 64'h0000_0000_0000_0018;   // vsew = 64, vlmul = 1
  // VLMAX of the configuration currently held, which is not a constant: the same register holds
  // VLEN/64 elements at SEW 64 and twice as many at SEW 32. The width asked about is the
  // implemented one, so that a configuration the resolver does not accept - vill, or a narrow
  // width - reports the width the machine actually has rather than one it does not.
  function automatic logic [63:0] vlmax_of(input logic [63:0] vtype);
    return 64'(VLEN_BITS) / 64'(sxrv_pkg::sxrv_vtype_sew_impl(vtype));
  endfunction

  logic [63:0] vtype_spec, vl_spec;
  logic [63:0] vtype_arch, vl_arch;

  assign vtype_spec_o = vtype_spec;
  assign vl_spec_o    = vl_spec;
  assign vtype_arch_o = vtype_arch;
  assign vl_arch_o    = vl_arch;
  // vlmax of the architectural configuration: the vector CSRs are read by software that has
  // already configured vtype, so this is the number `vl` is allowed to reach.
  /* verilator lint_off UNUSEDSIGNAL */
  logic [63:0] vlmax_spec, vlmax_arch;
  /* verilator lint_on UNUSEDSIGNAL */
  assign vlmax_spec   = vlmax_of(vtype_spec);
  assign vlmax_arch   = vlmax_of(vtype_arch);

  assign vstart_o     = 64'h0;
  assign vlenb_o      = 64'(VLEN_BITS / 8);

  always_ff @(posedge clk_i or negedge rst_ni) begin
    if (!rst_ni) begin
      vtype_spec <= VTYPE_RESET;
      vl_spec    <= 64'(VL_ELEMS);
      vtype_arch <= VTYPE_RESET;
      vl_arch    <= 64'(VL_ELEMS);
    end else if (flush_i) begin
      // A kill discards whatever the speculative side had advanced to. The architectural
      // side is untouched: it only ever moves at retirement.
      vtype_spec <= vtype_arch;
      vl_spec    <= vl_arch;
    end else begin
      if (set_valid_i) begin
        vtype_spec <= set_vtype_i;
        vl_spec    <= set_vl_i;
      end
      if (commit_valid_i) begin
        vtype_arch <= commit_vtype_i;
        vl_arch    <= commit_vl_i;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Assertions (simulation only)
  // ---------------------------------------------------------------------------
  // synopsys translate_off
  always_ff @(posedge clk_i) begin
    if (rst_ni && !flush_i) begin
      // The two invariants a configuration file has to keep, and the ones a later "commit
      // spec instead of the entry" refactor would break.
      assert (vtype_spec[62:9] == 54'd0)
        else $error("sxrv_vcsr: vtype above bit 8 is not zero (%h)", vtype_spec);
      // RVV: when vill is set the remaining XLEN-1 bits of vtype are zero, and vl is zero.
      assert (!vtype_spec[63] ||
              ((vtype_spec[62:0] == 63'd0) && (vl_spec == 64'd0)))
        else $error("sxrv_vcsr: vill with non-zero vtype low bits (%h) or vl (%0d)",
                    vtype_spec, vl_spec);
      assert (vl_spec <= vlmax_spec)
        else $error("sxrv_vcsr: vl %0d above vlmax %0d", vl_spec, vlmax_spec);
      if (commit_valid_i)
        assert (commit_vl_i <= vlmax_of(commit_vtype_i))
          else $error("sxrv_vcsr: committing vl %0d above vlmax", commit_vl_i);
      if (set_valid_i)
        assert (set_vtype_i == sxrv_pkg::sxrv_vtype_resolve(set_vtype_i))
          else $error("sxrv_vcsr: accepted a vtype the resolver would change (%h)", set_vtype_i);
    end
  end
  // synopsys translate_on

endmodule

`endif
