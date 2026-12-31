// Zero-delay functional models of the IHP cells that src/ instantiates by
// hand, for scripts/xinit.sh only (Verilator cannot use the UDP-based PDK
// models). Behaviour follows the liberty functions:
//   buf: X = A, dlygate: X = A, nand2: Y = !(A & B) (25 ns, see below), inv: Y = !A.
// A cell used by the netlist but missing here makes Verilator fail with
// "Cannot find module", so nothing is silently left unmodelled.
`default_nettype none
`timescale 1ns / 1ps
/* verilator lint_off UNOPTFLAT */
module sg13cmos5l_buf_1 (input wire A, output wire X);
  /* verilator no_inline_module */
  assign X = A;
endmodule
module sg13cmos5l_dlygate4sd1_1 (input wire A, output wire X);
  /* verilator no_inline_module */
  assign X = A;
endmodule
module sg13cmos5l_dlygate4sd2_1 (input wire A, output wire X);
  /* verilator no_inline_module */
  assign X = A;
endmodule
module sg13cmos5l_dlygate4sd3_1 (input wire A, output wire X);
  /* verilator no_inline_module */
  assign X = A;
endmodule
// The only hand-instantiated nand2 closes the ring oscillator loop
// (src/vn_cells.v vn_nand2). With zero delay an enabled ring never settles
// (Verilator: DIDNOTCONVERGE), so this model has a transport delay equal to
// the planned minimum RO half period (25 ns, docs/plan.md 2). Needs --timing.
module sg13cmos5l_nand2_1 (input wire A, input wire B, output wire Y);
  /* verilator no_inline_module */
  assign #25 Y = ~(A & B);
endmodule
module sg13cmos5l_inv_1 (input wire A, output wire Y);
  /* verilator no_inline_module */
  assign Y = ~A;
endmodule
/* verilator lint_on UNOPTFLAT */
