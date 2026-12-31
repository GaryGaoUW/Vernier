`default_nettype none
`timescale 1ns / 1ps

/* Reference UART transmitter / receiver, used ONLY to self-test the Python
   UART models (test/models/uart.py). Written independently of the models:
   one bit = `div` clock cycles; LSB first; parity 0 none / 1 even / 2 odd. */

module uart_tx_stub (
    input  wire        clk,
    input  wire        start,      // pulse: send `data`
    input  wire [7:0]  data,
    input  wire [3:0]  nbits,      // 5..8
    input  wire [1:0]  parity,
    input  wire        stop2,
    input  wire [15:0] div,
    input  wire        bad_parity, // invert the parity bit
    input  wire        bad_stop,   // send 0 as first stop bit
    output reg         tx = 1'b1,
    output reg         busy = 1'b0
);
  reg [15:0] cnt = 0;
  reg [3:0]  idx = 0;      // frame bit index: 0 start, 1..n data, then parity, stops
  reg [3:0]  last = 0;
  reg [7:0]  sh = 0;
  reg        par = 0;
  function automatic bit_at(input [3:0] i);
    reg [3:0] n;
    begin
      n = nbits;
      if (i == 0) bit_at = 1'b0;
      else if (i <= n) bit_at = sh[i-1];
      else if (parity != 0 && i == n + 1) bit_at = par ^ bad_parity;
      else if (i == n + 1 + (parity != 0)) bit_at = bad_stop ? 1'b0 : 1'b1;
      else bit_at = 1'b1;
    end
  endfunction
  always @(posedge clk) begin
    if (!busy) begin
      if (start) begin
        busy <= 1'b1;
        sh   <= data;
        par  <= (^(data & ((8'd1 << nbits) - 8'd1))) ^ (parity == 2);
        last <= nbits + (parity != 0) + (stop2 ? 2 : 1);
        idx  <= 0;
        cnt  <= 0;
        tx   <= 1'b0;
      end
    end else if (cnt == div - 1) begin
      cnt <= 0;
      if (idx == last) begin
        busy <= 1'b0;
        tx   <= 1'b1;
      end else begin
        idx <= idx + 1;
        tx  <= bit_at(idx + 1);
      end
    end else begin
      cnt <= cnt + 1;
    end
  end
endmodule

module uart_rx_stub (
    input  wire        clk,
    input  wire        rx,
    input  wire [3:0]  nbits,
    input  wire [1:0]  parity,
    input  wire        stop2,
    input  wire [15:0] div,
    output reg  [7:0]  data = 0,
    output reg  [15:0] count = 0,     // frames received
    output reg  [15:0] parity_errs = 0,
    output reg  [15:0] frame_errs = 0
);
  reg [1:0]  sync = 2'b11;
  reg        busy = 0;
  reg [15:0] cnt = 0;
  reg [3:0]  idx = 0;
  reg [7:0]  sh = 0;
  reg        perr = 0, ferr = 0;
  wire       r = sync[1];
  wire [3:0] n_par = nbits + 1;                    // parity bit index
  wire [3:0] first_stop = nbits + 1 + (parity != 0);
  wire [3:0] last_stop = first_stop + stop2;
  always @(posedge clk) begin
    sync <= {sync[0], rx};
    if (!busy) begin
      if (!r) begin          // start edge: sample the middle of each bit
        busy <= 1;
        cnt  <= div / 2;
        idx  <= 0;
        sh   <= 0;
        perr <= 0;
        ferr <= 0;
      end
    end else if (cnt == 0) begin
      cnt <= div - 1;
      if (idx == 0) begin
        if (r) busy <= 0;    // glitch
      end else if (idx <= nbits) begin
        sh[idx-1] <= r;
      end else if (parity != 0 && idx == n_par) begin
        perr <= r != ((^sh) ^ (parity == 2));
      end else begin
        if (!r) ferr <= 1;
      end
      if (idx == last_stop) begin
        busy <= 0;
        data <= sh;
        count <= count + 1;
        parity_errs <= parity_errs + ((parity != 0 && perr) ? 1 : 0);
        frame_errs <= frame_errs + ((ferr || !r) ? 1 : 0);
      end
      idx <= idx + 1;
    end else begin
      cnt <= cnt - 1;
    end
  end
endmodule
