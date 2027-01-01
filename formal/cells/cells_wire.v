/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal models of the hand-instantiated IHP cells (src/vn_cells.v without
 * VERNIER_BEHAV instantiates these). Used by the top-level jobs.
 *
 * - buf_1 / dlygate: zero-delay wires. TDC and FDLY delay lines become plain
 *   wires (every TDC tap equals the gated source).
 * - nand2 (only used to close the ring oscillator loop): the output is a free
 *   input every cycle. This breaks the intentional combinational loop and
 *   models the ring oscillator as an arbitrary asynchronous signal.
 */

`default_nettype none

module sg13cmos5l_buf_1 (
    input  wire A,
    output wire X
);
  assign X = A;
endmodule

module sg13cmos5l_dlygate4sd3_1 (
    input  wire A,
    output wire X
);
  assign X = A;
endmodule

module sg13cmos5l_nand2_1 (
    input  wire A,
    input  wire B,
    output wire Y
);
  assign Y = $anyseq;
  wire _unused = &{A, B, 1'b0};
endmodule
