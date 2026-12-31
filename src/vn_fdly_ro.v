`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * FDLY fine-delay output line (docs/spec.md §7) and ring oscillator (§8).
 * Net/instance prefixes fdly_* and ro_* are dont-touch in the PnR config.
 */

`default_nettype none

module vn_fdly #(
    parameter NTAPS = 384
) (
    input  wire       a,
    input  wire [8:0] tap,
    output wire       y
);
  wire [NTAPS-1:0] fdly_c;
  assign fdly_c[0] = a;
  genvar gi;
  generate
    for (gi = 1; gi < NTAPS; gi = gi + 1) begin : g_line
      vn_buf fdly_b (
          .a(fdly_c[gi-1]),
          .y(fdly_c[gi])
      );
    end
  endgenerate
  localparam [8:0] LAST = NTAPS - 1;
  wire [8:0] sel = (tap > LAST) ? LAST : tap;
  assign y = fdly_c[sel];
endmodule

// The ring oscillator is an intentional combinational loop.
/* verilator lint_off UNOPTFLAT */
module vn_ro #(
    parameter NSTG = 96
) (
    input  wire en,
    output wire y
);
  wire [NSTG-1:0] ro_d;
  wire ro_n;
  vn_nand2 ro_nand (
      .a(en),
      .b(ro_d[NSTG-1]),
      .y(ro_n)
  );
  vn_dly ro_s0 (
      .a(ro_n),
      .y(ro_d[0])
  );
  genvar gi;
  generate
    for (gi = 1; gi < NSTG; gi = gi + 1) begin : g_stg
      vn_dly ro_s (
          .a(ro_d[gi-1]),
          .y(ro_d[gi])
      );
    end
  endgenerate
  assign y = ro_d[NSTG-1];
endmodule
/* verilator lint_on UNOPTFLAT */
