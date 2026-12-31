`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Hand-instantiated delay cells for the TDC, FDLY and ring oscillator.
 *
 * Synthesis / lint / gate-level: instantiate IHP sg13cmos5l cells directly so
 * that Yosys cannot restructure them (the matching nets/instances are also
 * listed in RSZ_DONT_TOUCH_RX so OpenROAD does not resize or buffer them).
 *
 * RTL simulation (define VERNIER_BEHAV): behavioural transport delays.
 *   +vn_dnl        randomise each tap delay to 70..130 % of nominal
 *                  (Icarus' default $urandom sequence; delays round to 1 ps)
 */

`default_nettype none

`ifdef VERNIER_BEHAV
`ifndef VN_TAP_PS
`define VN_TAP_PS 82
`endif
`ifndef VN_DLY_PS
`define VN_DLY_PS 390
`endif
`endif

module vn_buf (
    input  wire a,
    output wire y
);
  // Keep the cell as its own module in Verilator: inlining 384 chained cells
  // overflows Verilator's stack (internal fault) during lint.
  /* verilator no_inline_module */
`ifdef VERNIER_BEHAV
  reg  r;
  real d;
  integer rnd;
  initial begin
    r = 1'b0;
    d = `VN_TAP_PS / 1000.0;
    if ($test$plusargs("vn_dnl")) begin
      rnd = $urandom % 601;
      d = d * (0.7 + rnd / 1000.0);
    end
  end
  always @(a) r <= #(d) a;
  assign y = r;
`else
  (* keep *) sg13cmos5l_buf_1 u_cell (
      .A(a),
      .X(y)
  );
`endif
endmodule

module vn_dly (
    input  wire a,
    output wire y
);
  // Keep the cell as its own module in Verilator: inlining 384 chained cells
  // overflows Verilator's stack (internal fault) during lint.
  /* verilator no_inline_module */
`ifdef VERNIER_BEHAV
  reg  r;
  real d;
  initial begin
    r = 1'b0;
    d = `VN_DLY_PS / 1000.0;
  end
  always @(a) r <= #(d) a;
  assign y = r;
`else
  (* keep *) sg13cmos5l_dlygate4sd3_1 u_cell (
      .A(a),
      .X(y)
  );
`endif
endmodule

// Closes the ring oscillator loop (intentional combinational loop).
/* verilator lint_off UNOPTFLAT */
module vn_nand2 (
    input  wire a,
    input  wire b,
    output wire y
);
`ifdef VERNIER_BEHAV
  assign #0.05 y = ~(a & b);
`else
  (* keep *) sg13cmos5l_nand2_1 u_cell (
      .A(a),
      .B(b),
      .Y(y)
  );
`endif
endmodule
/* verilator lint_on UNOPTFLAT */
