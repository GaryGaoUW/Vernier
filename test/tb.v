`default_nettype none
`timescale 1ns / 1ps

/* This testbench just instantiates the module and makes some convenient wires
   that can be driven / tested by the cocotb test.py.

   uio pins: the DUT does not see `uio_in` directly. All 8 uio pins go through
   uio_bus_model (test/uio_bus_model.v), a pull-up bus with these drivers:
     - the DUT (uio_oe / uio_out),
     - `uio_in`        : external push-pull value; Z = released (Icarus).
                         Template-style tests can keep writing dut.uio_in.
     - `uio_in_oe`     : external push-pull enable per pin (needed for
                         2-state simulators, where Z cannot be stored).
     - `ext_pull_low`  : external open-drain pull-down per pin (I2C etc.).
   `uio_bus` is the resolved pin value; it feeds the DUT's uio_in port.
   `uio_contention` flags a pin where one driver drives 1 and another drives 0;
   `uio_contention_seen` is its sticky version, cleared by pulsing
   `uio_contention_clear`. Python helpers: test/models/pins.py (UioBus).

   Gate level: the IHP (ttihp) GL netlist has no power ports (unlike sky130,
   where the TT template adds VPWR/VGND under `ifdef GL_TEST`), so the instance
   is identical for RTL, GATES=yes and GATES=local.
*/
module tb ();

  // Dump the signals to a FST file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end

  // Wire up the inputs and outputs:
  reg clk;
  reg rst_n;
  reg ena;
  reg [7:0] ui_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // External side of the uio pins
  reg [7:0] uio_in = 8'bzzzz_zzzz;
`ifdef VERILATOR
  reg [7:0] uio_in_oe = 8'h00;  // 2-state: no Z, so external drive is off by default
`else
  reg [7:0] uio_in_oe = 8'hff;  // 4-state: uio_in = Z already means released
`endif
  reg [7:0] ext_pull_low = 8'h00;
  reg uio_contention_clear = 1'b0;
  wire [7:0] uio_bus;
  wire [7:0] uio_contention;
  wire [7:0] uio_contention_seen;

  uio_bus_model #(
      .W(8)
  ) uio_res (
      .dut_oe         (uio_oe),
      .dut_out        (uio_out),
      .ext_drive_en   (uio_in_oe),
      .ext_drive_val  (uio_in),
      .ext_pull_low   (ext_pull_low),
      .clear_seen     (uio_contention_clear),
      .bus            (uio_bus),
      .contention     (uio_contention),
      .contention_seen(uio_contention_seen)
  );

  tt_um_garygaouw_vernier user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_bus),  // IOs: Input path (resolved pin value)
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

endmodule
