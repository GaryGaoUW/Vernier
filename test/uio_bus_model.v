`default_nettype none
`timescale 1ns / 1ps

/* Board-level model of the 8 bidirectional uio pins (testbench only).

   Each pin is a wire with a pull-up. Drivers:
     - DUT:            uio_oe=1 drives uio_out (push-pull), uio_oe=0 releases.
     - ext push-pull:  ext_drive_en=1 and ext_drive_val is 0/1 drives that value.
                       ext_drive_val = Z (or X) means released (4-state sims).
     - ext open-drain: ext_pull_low=1 pulls the pin low (I2C targets, buttons).

   Resolution per pin (0 wins over 1, like an open-drain bus with a pull-up):
     bus = 0  if any driver drives/pulls 0
     bus = 1  otherwise (a driver drives 1, or nobody drives: pull-up)
   X on a DUT control signal propagates to the bus unless another driver forces 0.

   contention[i] = 1 while two drivers fight (one drives 1, another drives 0).
   contention_seen[i] is sticky; it is cleared while `clear_seen` is high.

   The same module is used by test/tb.v and test/harness/models_tb.v so the
   bus models are self-tested against exactly the resolution the DUT sees.
*/
module uio_bus_model #(
    parameter integer W = 8
) (
    input  wire [W-1:0] dut_oe,
    input  wire [W-1:0] dut_out,
    input  wire [W-1:0] ext_drive_en,
    input  wire [W-1:0] ext_drive_val,
    input  wire [W-1:0] ext_pull_low,
    input  wire         clear_seen,
    output wire [W-1:0] bus,
    output wire [W-1:0] contention,
    output wire [W-1:0] contention_seen
);

  genvar i;
  generate
    for (i = 0; i < W; i = i + 1) begin : g_pin
      // 4-state check: a Z/X external value is "not driving". Under 2-state
      // simulators (Verilator) these comparisons are always true, so there
      // ext_drive_en alone decides.
      wire ext_drv  = ext_drive_en[i] & ((ext_drive_val[i] === 1'b0) | (ext_drive_val[i] === 1'b1));
      wire ext_low  = ext_pull_low[i] | (ext_drv & ~ext_drive_val[i]);
      wire ext_high = ext_drv & ext_drive_val[i];
      wire dut_low  = dut_oe[i] & ~dut_out[i];
      wire dut_high = dut_oe[i] & dut_out[i];

      assign bus[i] = ~(dut_low | ext_low);
      assign contention[i] = (dut_high & ext_low) | (ext_high & (dut_low | ext_pull_low[i]));

      reg seen = 1'b0;
      always @(contention[i] or clear_seen) begin
        if (clear_seen === 1'b1) seen = 1'b0;
        else if (contention[i] === 1'b1) seen = 1'b1;
      end
      assign contention_seen[i] = seen;
    end
  endgenerate

endmodule
