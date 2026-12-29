// Copyright 2025 Aurora / SX-RV contributors
// SPDX-License-Identifier: SHL-2.0
//
// Narrowing integer / fixed-point leaf.
//
// One 128-bit source block is narrowed to one 64-bit destination granule.  The
// input is the pair of consecutive 64-bit source granules from the EMUL=2 source
// register group (low register granule first), and the output is one destination
// granule at SEW = 8, 16 or 32.  SEW=64 is not supported because the source EEW
// would be 128 bits, above ELEN=64.
//
// Operations:
//   0 vnsrl  : low SEW bits of unsigned 2*SEW value >> shift
//   1 vnsra  : low SEW bits of signed   2*SEW value >>> shift
//   2 vnclipu: roundoff_unsigned(2*SEW value, shift) then unsigned saturation to SEW
//   3 vnclip : roundoff_signed(2*SEW value, shift) then signed saturation to SEW
//
// The shift amount is taken from the low lg2(2*SEW) bits of the corresponding
// SEW-wide slot of shift_i.  vxrm controls the rounding increment for the clip
// operations; sat_o is one bit per output slot.

`ifndef SXRV_INT_NARROW_SV
`define SXRV_INT_NARROW_SV

module sxrv_int_narrow_w #(
    parameter int unsigned W = 32
) (
    input  logic [127:0] src_i,
    input  logic [63:0]  shift_i,
    input  logic [1:0]   op_i,
    input  logic [1:0]   vxrm_i,
    output logic [63:0]  result_o,
    output logic [7:0]   sat_o
);

  localparam int unsigned EPG = 64 / W;
  localparam int unsigned SW  = 2 * W;
  localparam int unsigned SHW = $clog2(SW);

  localparam logic [1:0] OP_NSRL   = 2'd0;
  localparam logic [1:0] OP_NSRA   = 2'd1;
  localparam logic [1:0] OP_NCLIPU = 2'd2;
  localparam logic [1:0] OP_NCLIP  = 2'd3;

  localparam logic [W-1:0] UMASK = {W{1'b1}};
  localparam logic signed [W:0] SMAX = {2'b00, {(W-1){1'b1}}};
  localparam logic signed [W:0] SMIN = {2'b11, {(W-1){1'b0}}};
  localparam logic [SW:0] UMAX_X = {{(SW+1-W){1'b0}}, UMASK};
  localparam logic signed [SW:0] SMAX_X =
      $signed({{(SW-W){1'b0}}, SMAX});
  localparam logic signed [SW:0] SMIN_X =
      $signed({{(SW-W){1'b1}}, SMIN});

  function automatic logic fxinc(input logic g, input logic st,
                                 input logic lsb, input logic [1:0] rm);
    case (rm)
      2'b00:   fxinc = g;
      2'b01:   fxinc = g && (st || lsb);
      2'b10:   fxinc = 1'b0;
      default: fxinc = !lsb && (g || st);
    endcase
  endfunction

  always_comb begin
    result_o = '0;
    sat_o    = '0;
    for (int unsigned k = 0; k < EPG; k++) begin
      automatic logic [SW-1:0] v;
      automatic logic [SW-1:0] shifted_u;
      automatic logic [SHW-1:0] sh;
      automatic logic [W-1:0] raw_sh;
      automatic logic g, st, lsb, inc;
      automatic logic [SW:0] u_sum;
      automatic logic signed [SW:0] v_ext, s_shift;
      automatic logic [W-1:0] r;
      automatic logic sat;

      v = src_i[k*SW +: SW];
      raw_sh = shift_i[k*W +: W];
      sh = raw_sh[SHW-1:0];

      // Guard/sticky/lsb of the unshifted 2*SEW value, with sh=0 producing no
      // discarded bits and therefore no rounding increment.
      g = 1'b0;
      st = 1'b0;
      lsb = v[0];
      if (sh != '0) begin
        g = v[sh - 1'b1];
        lsb = v[sh];
        if (sh > 1)
          st = |(v & ({SW{1'b1}} >> (SW - int'(sh) + 1)));
      end
      inc = (sh == '0) ? 1'b0 : fxinc(g, st, lsb, vxrm_i);

      r = '0;
      sat = 1'b0;

      shifted_u = v >> sh;
      v_ext = $signed({v[SW-1], v});
      s_shift = v_ext >>> sh;

      case (op_i)
        OP_NSRL: begin
          r = shifted_u[W-1:0];
        end
        OP_NSRA: begin
          r = s_shift[W-1:0];
        end
        OP_NCLIPU: begin
          u_sum = {1'b0, shifted_u} + {{SW{1'b0}}, inc};
          if (u_sum > UMAX_X) begin
            r = UMASK;
            sat = 1'b1;
          end else begin
            r = u_sum[W-1:0];
          end
        end
        default: begin // OP_NCLIP
          s_shift = s_shift + $signed({{SW{1'b0}}, inc});
          if (s_shift > SMAX_X) begin
            r = SMAX[W-1:0];
            sat = 1'b1;
          end else if (s_shift < SMIN_X) begin
            r = SMIN[W-1:0];
            sat = 1'b1;
          end else begin
            r = s_shift[W-1:0];
          end
        end
      endcase

      result_o[k*W +: W] = r;
      sat_o[k] = sat;
    end
  end

  /* verilator lint_off UNUSEDSIGNAL */
  logic unused_src;
  assign unused_src = ^src_i;
  /* verilator lint_on UNUSEDSIGNAL */

endmodule

module sxrv_int_narrow #(
    parameter int unsigned MAX_EPG = 8
) (
    input  logic [127:0] src_i,
    input  logic [63:0]  shift_i,
    input  logic [2:0]   elem_bits_i,
    input  logic [1:0]   op_i,
    input  logic [1:0]   vxrm_i,
    output logic [63:0]  result_o,
    output logic [MAX_EPG-1:0] sat_o
);

  logic [63:0] r8, r16, r32;
  logic [7:0]  s8, s16, s32;

  sxrv_int_narrow_w #(.W(8)) u_w8 (
      .src_i(src_i), .shift_i(shift_i), .op_i(op_i), .vxrm_i(vxrm_i),
      .result_o(r8), .sat_o(s8)
  );
  sxrv_int_narrow_w #(.W(16)) u_w16 (
      .src_i(src_i), .shift_i(shift_i), .op_i(op_i), .vxrm_i(vxrm_i),
      .result_o(r16), .sat_o(s16)
  );
  sxrv_int_narrow_w #(.W(32)) u_w32 (
      .src_i(src_i), .shift_i(shift_i), .op_i(op_i), .vxrm_i(vxrm_i),
      .result_o(r32), .sat_o(s32)
  );

  always_comb begin
    result_o = 64'd0;
    sat_o    = '0;
    case (elem_bits_i)
      3'b000: begin result_o = r8;  sat_o[7:0] = s8;  end
      3'b001: begin result_o = r16; sat_o[3:0] = s16[3:0]; end
      3'b010: begin result_o = r32; sat_o[1:0] = s32[1:0]; end
      default: begin result_o = 64'd0; sat_o = '0; end
    endcase
  end

endmodule

`endif
