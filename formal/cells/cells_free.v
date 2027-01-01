/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal models of the hand-instantiated IHP cells for the TDC job: every
 * delay-line buffer output is a free input every cycle, so the stage-1 flops
 * sample an arbitrary 384-bit vector (any edge position, bubbles, glitches).
 * This over-approximates every physical delay line.
 */

`default_nettype none

module sg13cmos5l_buf_1 (
    input  wire A,
    output wire X
);
  assign X = $anyseq;
  wire _unused = &{A, 1'b0};
endmodule

module sg13cmos5l_dlygate4sd3_1 (
    input  wire A,
    output wire X
);
  assign X = $anyseq;
  wire _unused = &{A, 1'b0};
endmodule

module sg13cmos5l_nand2_1 (
    input  wire A,
    input  wire B,
    output wire Y
);
  assign Y = $anyseq;
  wire _unused = &{A, B, 1'b0};
endmodule
