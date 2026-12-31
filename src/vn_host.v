`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Host port: SPI target, mode 0, MSB first, oversampled in the clk domain
 * (docs/spec.md §2). f_SCK <= f_clk / 10.
 */

`default_nettype none

module vn_host #(
    parameter PCW = 6
) (
    input  wire           clk,
    input  wire           rst_n,
    input  wire           sck_in,
    input  wire           mosi_in,
    input  wire           csn_in,
    output wire           miso,
    // IMEM
    output reg            imem_we,
    output reg  [PCW-1:0] imem_waddr,
    output reg  [   19:0] imem_wdata,
    output wire [PCW-1:0] imem_raddr,
    input  wire [   19:0] imem_rdata,
    // registers
    output reg            reg_we,
    output reg  [    7:0] reg_waddr,
    output reg  [   15:0] reg_wdata,
    output wire [    7:0] reg_raddr,
    input  wire [   15:0] reg_rdata,
    // FIFOs (lane selected by fifo_lane)
    output wire [    1:0] fifo_lane,
    output reg            txf_push,
    output reg  [   15:0] txf_wdata,
    input  wire [   15:0] rxf_rdata,
    input  wire           rxf_empty,
    output reg            rxf_pop,
    output reg            rxf_unf,
    // TDC snapshot
    output wire           snap_ch,
    output wire [    5:0] snap_idx,
    input  wire [    7:0] snap_byte
);

  localparam CMD_WIMEM = 8'h01, CMD_RIMEM = 8'h02, CMD_WREG = 8'h03, CMD_RREG = 8'h04;
  localparam CMD_TXF = 8'h05, CMD_RXF = 8'h06, CMD_SNAP = 8'h07;

  wire sck, mosi, csn;
  vn_sync #(
      .W(3)
  ) u_sync (
      .clk  (clk),
      .rst_n(rst_n),
      .d    ({sck_in, mosi_in, csn_in}),
      .q    ({sck, mosi, csn})
  );

  reg sck_d;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) sck_d <= 1'b0;
    else sck_d <= sck;
  end
  wire active = !csn;
  wire rise = active && sck && !sck_d;
  wire fall = active && !sck && sck_d;

  // FSM extraction is disabled on the small counters below: Yosys' fsm_extract
  // hits an internal assertion (consteval.h, cell->hasPort(ID::Y)) on rwb, and
  // re-encoding 2-bit counters gains nothing.
  reg [2:0] bitcnt;
  reg [6:0] rx_sr;
  (* fsm_encoding = "none" *)
  reg [1:0] phase;  // 0 = CMD, 1 = ARG, 2 = data
  reg [7:0] cmd;
  reg [7:0] ptr;  // write pointer (IMEM / REG) or lane / channel
  reg [7:0] rptr;  // read pointer
  (* fsm_encoding = "none" *)
  reg [1:0] wb;  // write byte index within word
  (* fsm_encoding = "none" *)
  reg [1:0] rwb;  // read byte index within word
  reg [11:0] wacc;
  reg [15:0] rlatch;
  reg [7:0] tx_next, tx_sr;
  reg prep;  // prepare tx_next this cycle
  reg pop_req, pop_empty;  // RXF pop pending for the byte in tx_next
  reg pop_arm;  // that byte is now on MISO; pop when the host clocks its first bit

  wire [7:0] rx_byte = {rx_sr, mosi};
  wire byte_done = rise && (bitcnt == 3'd7);

  assign miso = active && tx_sr[7];
  assign imem_raddr = rptr[PCW-1:0];
  assign reg_raddr = rptr;
  assign fifo_lane = ptr[1:0];
  assign snap_ch = ptr[0];
  assign snap_idx = rptr[5:0];

  wire is_read = (cmd == CMD_RIMEM) || (cmd == CMD_RREG) || (cmd == CMD_RXF) || (cmd == CMD_SNAP);

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bitcnt     <= 3'd0;
      rx_sr      <= 7'd0;
      phase      <= 2'd0;
      cmd        <= 8'd0;
      ptr        <= 8'd0;
      rptr       <= 8'd0;
      wb         <= 2'd0;
      rwb        <= 2'd0;
      wacc       <= 12'd0;
      rlatch     <= 16'd0;
      tx_next    <= 8'd0;
      tx_sr      <= 8'd0;
      prep       <= 1'b0;
      pop_req    <= 1'b0;
      pop_empty  <= 1'b0;
      pop_arm    <= 1'b0;
      imem_we    <= 1'b0;
      imem_waddr <= {PCW{1'b0}};
      imem_wdata <= 20'd0;
      reg_we     <= 1'b0;
      reg_waddr  <= 8'd0;
      reg_wdata  <= 16'd0;
      txf_push   <= 1'b0;
      txf_wdata  <= 16'd0;
      rxf_pop    <= 1'b0;
      rxf_unf    <= 1'b0;
    end else begin
      imem_we  <= 1'b0;
      reg_we   <= 1'b0;
      txf_push <= 1'b0;
      rxf_pop  <= 1'b0;
      rxf_unf  <= 1'b0;
      prep     <= 1'b0;

      if (!active) begin
        bitcnt  <= 3'd0;
        phase   <= 2'd0;
        cmd     <= 8'd0;
        tx_sr   <= 8'd0;
        tx_next <= 8'd0;
        wb      <= 2'd0;
        rwb     <= 2'd0;
        pop_req <= 1'b0;
        pop_arm <= 1'b0;
      end else begin
        // ---------------- receive ----------------
        if (rise) begin
          bitcnt <= bitcnt + 3'd1;
          rx_sr  <= rx_byte[6:0];
          // The host has sampled the first bit of an RXF word: commit the pop.
          // (Popping at the load edge would lose a word, because every
          // transaction ends with one more SCK falling edge.)
          if (bitcnt == 3'd0 && pop_arm) begin
            pop_arm <= 1'b0;
            if (pop_empty) rxf_unf <= 1'b1;
            else rxf_pop <= 1'b1;
          end
        end
        if (byte_done) begin
          case (phase)
            2'd0: begin
              cmd   <= rx_byte;
              phase <= 2'd1;
            end
            2'd1: begin
              ptr   <= rx_byte;
              rptr  <= (cmd == CMD_SNAP) ? 8'd0 : rx_byte;
              wb    <= 2'd0;
              rwb   <= 2'd0;
              phase <= 2'd2;
              prep  <= is_read;
            end
            default: begin
              prep <= is_read;
              case (cmd)
                CMD_WIMEM: begin
                  if (wb == 2'd2) begin
                    imem_we    <= 1'b1;
                    imem_waddr <= ptr[PCW-1:0];
                    imem_wdata <= {wacc[11:0], rx_byte};
                    ptr        <= (ptr[PCW-1:0] == {PCW{1'b1}}) ? 8'd0 : ptr + 8'd1;
                    wb         <= 2'd0;
                  end else begin
                    wacc <= {wacc[3:0], rx_byte};
                    wb   <= wb + 2'd1;
                  end
                end
                CMD_WREG: begin
                  if (wb == 2'd1) begin
                    reg_we    <= 1'b1;
                    reg_waddr <= ptr;
                    reg_wdata <= {wacc[7:0], rx_byte};
                    ptr       <= ptr + 8'd1;
                    wb        <= 2'd0;
                  end else begin
                    wacc <= {wacc[3:0], rx_byte};
                    wb   <= 2'd1;
                  end
                end
                CMD_TXF: begin
                  if (wb == 2'd1) begin
                    txf_push  <= 1'b1;
                    txf_wdata <= {wacc[7:0], rx_byte};
                    wb        <= 2'd0;
                  end else begin
                    wacc <= {wacc[3:0], rx_byte};
                    wb   <= 2'd1;
                  end
                end
                default: ;
              endcase
            end
          endcase
        end

        // ---------------- prepare next transmit byte ----------------
        if (prep) begin
          case (cmd)
            CMD_RIMEM: begin
              if (rwb == 2'd0) begin
                rlatch  <= imem_rdata[15:0];
                tx_next <= {4'd0, imem_rdata[19:16]};
                rwb     <= 2'd1;
              end else if (rwb == 2'd1) begin
                tx_next <= rlatch[15:8];
                rwb     <= 2'd2;
              end else begin
                tx_next <= rlatch[7:0];
                rwb     <= 2'd0;
                rptr    <= (rptr[PCW-1:0] == {PCW{1'b1}}) ? 8'd0 : rptr + 8'd1;
              end
            end
            CMD_RREG: begin
              if (rwb == 2'd0) begin
                rlatch  <= reg_rdata;
                tx_next <= reg_rdata[15:8];
                rwb     <= 2'd1;
              end else begin
                tx_next <= rlatch[7:0];
                rwb     <= 2'd0;
                rptr    <= rptr + 8'd1;
              end
            end
            CMD_RXF: begin
              if (rwb == 2'd0) begin
                rlatch    <= rxf_empty ? 16'h0000 : rxf_rdata;
                tx_next   <= rxf_empty ? 8'h00 : rxf_rdata[15:8];
                pop_req   <= 1'b1;
                pop_empty <= rxf_empty;
                rwb       <= 2'd1;
              end else begin
                tx_next <= rlatch[7:0];
                rwb     <= 2'd0;
              end
            end
            CMD_SNAP: begin
              tx_next <= (rptr < 8'd48) ? snap_byte : 8'h00;
              rptr    <= (rptr < 8'd48) ? rptr + 8'd1 : rptr;
            end
            default: tx_next <= 8'h00;
          endcase
        end

        // ---------------- transmit ----------------
        if (fall) begin
          if (bitcnt == 3'd0) begin
            tx_sr   <= tx_next;
            pop_arm <= pop_req;
            pop_req <= 1'b0;
          end else begin
            tx_sr <= {tx_sr[6:0], 1'b0};
          end
        end
      end
    end
  end

endmodule
