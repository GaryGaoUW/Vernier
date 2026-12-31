`default_nettype none
`timescale 1ns / 1ps

/* Toplevel for the bus-model self-tests (test/test_models.py). No Vernier RTL.
   Signal names match test/tb.v (ui_in, uo_out, uio_*, ext_pull_low, uio_bus,
   uio_contention*) so the models run against the same uio_bus_model.

   "DUT" side (driven from Python, like a bit-bang controller):
     uo_out[0]   = uart_tx_stub output
     uo_out[1]   = ui_in[0] (loopback, for UartSource -> UartSink)
     uo_out[7:2] = bb_uo[7:2]
     uio_out/oe  = bb_uio_out / bb_uio_oe
   uart_rx_stub receives ui_in[0]. */
module models_tb ();
  initial begin
    $dumpfile("models_tb.fst");
    $dumpvars(0, models_tb);
  end

  reg clk = 1'b0;
  reg [7:0] ui_in = 8'h00;
  reg [7:0] bb_uo = 8'h00;
  reg [7:0] bb_uio_out = 8'h00;
  reg [7:0] bb_uio_oe = 8'h00;
  wire [7:0] uo_out;
  wire [7:0] uio_out = bb_uio_out;
  wire [7:0] uio_oe = bb_uio_oe;

  // same external-side signals as test/tb.v
  reg [7:0] uio_in = 8'bzzzz_zzzz;
  reg [7:0] uio_in_oe = 8'hff;
  reg [7:0] ext_pull_low = 8'h00;
  reg uio_contention_clear = 1'b0;
  wire [7:0] uio_bus;
  wire [7:0] uio_contention;
  wire [7:0] uio_contention_seen;

  uio_bus_model #(.W(8)) uio_res (
      .dut_oe(uio_oe), .dut_out(uio_out), .ext_drive_en(uio_in_oe), .ext_drive_val(uio_in),
      .ext_pull_low(ext_pull_low), .clear_seen(uio_contention_clear), .bus(uio_bus),
      .contention(uio_contention), .contention_seen(uio_contention_seen)
  );

  // UART config shared by the stubs
  reg [3:0]  cfg_nbits = 4'd8;
  reg [1:0]  cfg_parity = 2'd0;
  reg        cfg_stop2 = 1'b0;
  reg [15:0] cfg_div = 16'd100;
  reg [15:0] cfg_rx_div = 16'd100;
  reg        tx_start = 1'b0;
  reg [7:0]  tx_data = 8'h00;
  reg        tx_bad_parity = 1'b0;
  reg        tx_bad_stop = 1'b0;
  wire       tx, tx_busy;
  wire [7:0] rx_data;
  wire [15:0] rx_count, rx_parity_errs, rx_frame_errs;

  uart_tx_stub u_tx (
      .clk(clk), .start(tx_start), .data(tx_data), .nbits(cfg_nbits), .parity(cfg_parity),
      .stop2(cfg_stop2), .div(cfg_div), .bad_parity(tx_bad_parity), .bad_stop(tx_bad_stop),
      .tx(tx), .busy(tx_busy)
  );
  uart_rx_stub u_rx (
      .clk(clk), .rx(ui_in[0]), .nbits(cfg_nbits), .parity(cfg_parity), .stop2(cfg_stop2),
      .div(cfg_rx_div), .data(rx_data), .count(rx_count), .parity_errs(rx_parity_errs),
      .frame_errs(rx_frame_errs)
  );

  assign uo_out = {bb_uo[7:2], ui_in[0], tx};
endmodule
