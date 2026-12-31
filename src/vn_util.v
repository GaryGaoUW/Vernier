`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Small shared building blocks.
 */

`default_nettype none

// Asynchronous assert, synchronous de-assert reset. Its output drives async
// resets downstream, which Verilator flags as SYNCASYNCNET (intended).
/* verilator lint_off SYNCASYNCNET */
module vn_rst_sync (
    input  wire clk,
    input  wire rst_n_in,
    output wire rst_n_out
);
  reg [1:0] r;
  always @(posedge clk or negedge rst_n_in) begin
    if (!rst_n_in) r <= 2'b00;
    else r <= {r[0], 1'b1};
  end
  assign rst_n_out = r[1];
endmodule
/* verilator lint_on SYNCASYNCNET */

// N-bit two-flop synchroniser.
module vn_sync #(
    parameter W = 1
) (
    input  wire         clk,
    input  wire         rst_n,
    input  wire [W-1:0] d,
    output wire [W-1:0] q
);
  reg [W-1:0] s0, s1;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      s0 <= {W{1'b0}};
      s1 <= {W{1'b0}};
    end else begin
      s0 <= d;
      s1 <= s0;
    end
  end
  assign q = s1;
endmodule

// Synchronous FIFO, 16-bit wide, DEPTH entries (power of two).
module vn_fifo #(
    parameter DEPTH = 4,
    parameter AW    = 2
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clr,
    input  wire        push,
    input  wire [15:0] wdata,
    input  wire        pop,
    output wire [15:0] rdata,
    output wire        empty,
    output wire        full
);
  reg [15:0] mem[0:DEPTH-1];
  reg [AW:0] wp, rp;
  wire do_push = push && !full;
  wire do_pop = pop && !empty;
  integer i;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wp <= 0;
      rp <= 0;
      for (i = 0; i < DEPTH; i = i + 1) mem[i] <= 16'h0000;
    end else if (clr) begin
      wp <= 0;
      rp <= 0;
    end else begin
      if (do_push) begin
        mem[wp[AW-1:0]] <= wdata;
        wp <= wp + 1'b1;
      end
      if (do_pop) rp <= rp + 1'b1;
    end
  end

  assign rdata = mem[rp[AW-1:0]];
  assign empty = (wp == rp);
  assign full  = (wp[AW-1:0] == rp[AW-1:0]) && (wp[AW] != rp[AW]);
endmodule
