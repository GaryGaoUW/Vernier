`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Vernier: reprogrammable protocol emulator with a sub-cycle time-domain engine.
 * Top level: host port, global registers, IMEM, lanes, pin mux, TDC, FDLY, RO.
 * See docs/spec.md.
 */

`default_nettype none

module tt_um_garygaouw_vernier (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  localparam PCW = 5;  // IMEM_DEPTH = 32 (spec v1.5)
  localparam DEPTH = 1 << PCW;
  localparam NL = 4;
  localparam NTAPS = 384;

  // ---------------------------------------------------------------------------
  // Reset
  // ---------------------------------------------------------------------------
  wire rstn;
  vn_rst_sync u_rst (
      .clk      (clk),
      .rst_n_in (rst_n),
      .rst_n_out(rstn)
  );

  // ---------------------------------------------------------------------------
  // Host port
  // ---------------------------------------------------------------------------
  wire           imem_we;
  wire [PCW-1:0] imem_waddr;
  wire [   19:0] imem_wdata;
  wire           reg_we, reg_we_ctrl;
  wire [7:0] reg_waddr, reg_raddr;
  wire [15:0] reg_wdata;
  reg  [15:0] reg_rdata;
  wire [ 1:0] fifo_lane;
  wire txf_push, rxf_pop, rxf_unf;
  wire [15:0] txf_wdata;
  reg  [15:0] rxf_rdata_h;
  reg         rxf_empty_h;
  wire        snap_ch;
  wire [ 5:0] snap_idx;
  reg  [ 7:0] snap_byte;
  wire        miso;

  vn_host #(
      .PCW(PCW)
  ) u_host (
      .clk       (clk),
      .rst_n     (rstn),
      .sck_in    (ui_in[7]),
      .mosi_in   (ui_in[6]),
      .csn_in    (ui_in[5]),
      .miso      (miso),
      .imem_we   (imem_we),
      .imem_waddr(imem_waddr),
      .imem_wdata(imem_wdata),
      .reg_we    (reg_we),
      .reg_we_ctrl(reg_we_ctrl),
      .reg_waddr (reg_waddr),
      .reg_wdata (reg_wdata),
      .reg_raddr (reg_raddr),
      .reg_rdata (reg_rdata),
      .fifo_lane (fifo_lane),
      .txf_push  (txf_push),
      .txf_wdata (txf_wdata),
      .rxf_rdata (rxf_rdata_h),
      .rxf_empty (rxf_empty_h),
      .rxf_pop   (rxf_pop),
      .rxf_unf   (rxf_unf),
      .snap_ch   (snap_ch),
      .snap_idx  (snap_idx),
      .snap_byte (snap_byte)
  );

  wire wr_glb = reg_we && (reg_waddr[7:4] == 4'h0);
  // CTRL pulses (RESTART/FCLR/TB_RST/DIV_RST) reach every lane: use the host's
  // registered CTRL-write strobe instead of decoding the address here.
  wire wr_ctrl = reg_we_ctrl;

  // ---------------------------------------------------------------------------
  // Global registers
  // ---------------------------------------------------------------------------
  reg [NL-1:0] ctrl_en;
  reg [3:0] fl_txovf, fl_rxunf, fl_halt;
  reg [1:0] fl_tdcovr;
  reg [15:0] owner_lo, owner_hi;
  reg [7:0] evt;
  reg [15:0] tb;
  reg [8:0] fdly_tap;
  reg fdly_en, ro_en;

  wire [NL-1:0] restart = wr_ctrl ? reg_wdata[7:4] : 4'h0;
  wire [NL-1:0] fclr = wr_ctrl ? reg_wdata[11:8] : 4'h0;
  wire tb_rst = wr_ctrl && reg_wdata[12];
  wire div_rst = wr_ctrl && reg_wdata[13];

  // ---------------------------------------------------------------------------
  // Pin input synchroniser (lanes only)
  // ---------------------------------------------------------------------------
  wire [15:0] pins_sync;
  vn_sync #(
      .W(16)
  ) u_pin_sync (
      .clk  (clk),
      .rst_n(rstn),
      .d    ({uio_in, ui_in}),
      .q    (pins_sync)
  );

  // ---------------------------------------------------------------------------
  // IMEM
  // ---------------------------------------------------------------------------
  reg [19:0] imem[0:DEPTH-1];
  integer i;
  always @(posedge clk or negedge rstn) begin
    if (!rstn) begin
      for (i = 0; i < DEPTH; i = i + 1) imem[i] <= 20'd0;
    end else if (imem_we) begin
      imem[imem_waddr] <= imem_wdata;
    end
  end

  // ---------------------------------------------------------------------------
  // TDC wires
  // ---------------------------------------------------------------------------
  wire [1:0] tdc_valid;
  wire [15:0] tdc_coarse[0:1];
  wire [15:0] tdc_fine[0:1];
  wire [1:0] tdc_pop;
  wire [1:0] tdc_ev, tdc_gl, tdc_ovr;
  wire [15:0] tdc_lastc[0:1];
  wire [15:0] tdc_lastf[0:1];
  wire [NTAPS-1:0] tdc_snap[0:1];

  // ---------------------------------------------------------------------------
  // Lanes
  // ---------------------------------------------------------------------------
  wire [PCW-1:0] l_pc[0:NL-1];
  wire [15:0] l_rdata[0:NL-1];
  wire [7:0] l_evt_set[0:NL-1];
  wire [7:0] l_evt_clr[0:NL-1];
  wire [1:0] l_tdc_pop[0:NL-1];
  wire [NL-1:0] l_fdly_we;
  wire [8:0] l_fdly_val[0:NL-1];
  wire [15:0] l_pin_out[0:NL-1];
  wire [15:0] l_pin_dir[0:NL-1];
  wire [NL-1:0] l_halt, l_txf_full, l_txf_empty, l_rxf_full, l_rxf_empty;
  wire [15:0] l_rxf_rdata[0:NL-1];

  genvar gl;
  generate
    for (gl = 0; gl < NL; gl = gl + 1) begin : g_lane
      vn_lane #(
          .PCW(PCW)
      ) u_lane (
          .clk        (clk),
          .rst_n      (rstn),
          .en         (ctrl_en[gl]),
          .restart    (restart[gl]),
          .div_rst    (div_rst),
          .fclr       (fclr[gl]),
          .cfg_we     (reg_we && (reg_waddr[7:4] == gl + 1)),
          .cfg_waddr  (reg_waddr[3:0]),
          .cfg_wdata  (reg_wdata),
          .cfg_raddr  (reg_raddr[3:0]),
          .cfg_rdata  (l_rdata[gl]),
          .imem_addr  (l_pc[gl]),
          .imem_data  (imem[l_pc[gl]]),
          .pins_in    (pins_sync),
          .tb         (tb),
          .evt        (evt),
          .evt_set    (l_evt_set[gl]),
          .evt_clr    (l_evt_clr[gl]),
          .tdc_valid  (tdc_valid),
          .tdc_coarse0(tdc_coarse[0]),
          .tdc_coarse1(tdc_coarse[1]),
          .tdc_fine0  (tdc_fine[0]),
          .tdc_fine1  (tdc_fine[1]),
          .tdc_pop    (l_tdc_pop[gl]),
          .fdly_we    (l_fdly_we[gl]),
          .fdly_val   (l_fdly_val[gl]),
          .pin_out    (l_pin_out[gl]),
          .pin_dir    (l_pin_dir[gl]),
          .halt_evt   (l_halt[gl]),
          .txf_push   (txf_push && (fifo_lane == gl)),
          .txf_wdata  (txf_wdata),
          .txf_full   (l_txf_full[gl]),
          .txf_empty  (l_txf_empty[gl]),
          .rxf_pop    (rxf_pop && (fifo_lane == gl)),
          .rxf_rdata  (l_rxf_rdata[gl]),
          .rxf_full   (l_rxf_full[gl]),
          .rxf_empty  (l_rxf_empty[gl])
      );
    end
  endgenerate

  always @(*) begin
    rxf_rdata_h = l_rxf_rdata[fifo_lane];
    rxf_empty_h = l_rxf_empty[fifo_lane];
  end

  // ---------------------------------------------------------------------------
  // Global register updates
  // ---------------------------------------------------------------------------
  wire [7:0] evt_set_all = l_evt_set[0] | l_evt_set[1] | l_evt_set[2] | l_evt_set[3];
  wire [7:0] evt_clr_all = l_evt_clr[0] | l_evt_clr[1] | l_evt_clr[2] | l_evt_clr[3];
  wire [3:0] txovf_ev = (txf_push ? (4'b0001 << fifo_lane) : 4'b0000) & l_txf_full;
  wire [3:0] rxunf_ev = rxf_unf ? (4'b0001 << fifo_lane) : 4'b0000;

  reg [8:0] fdly_lane_val;
  reg fdly_lane_we;
  integer li;
  always @(*) begin
    fdly_lane_we  = 1'b0;
    fdly_lane_val = 9'd0;
    for (li = NL - 1; li >= 0; li = li - 1) begin
      if (l_fdly_we[li]) begin
        fdly_lane_we  = 1'b1;
        fdly_lane_val = l_fdly_val[li];
      end
    end
  end

  always @(posedge clk or negedge rstn) begin
    if (!rstn) begin
      ctrl_en   <= {NL{1'b0}};
      fl_txovf  <= 4'h0;
      fl_rxunf  <= 4'h0;
      fl_halt   <= 4'h0;
      fl_tdcovr <= 2'b00;
      owner_lo  <= 16'h0000;
      owner_hi  <= 16'h0000;
      evt       <= 8'h00;
      tb        <= 16'h0000;
      fdly_tap  <= 9'd0;
      fdly_en   <= 1'b0;
      ro_en     <= 1'b0;
    end else begin
      tb <= tb_rst ? 16'h0000 : tb + 16'h0001;

      if (wr_glb && reg_waddr[3:0] == 4'h6) evt <= reg_wdata[7:0];
      else evt <= (evt & ~evt_clr_all) | evt_set_all;

      if (wr_glb && reg_waddr[3:0] == 4'h8) begin
        fdly_tap <= reg_wdata[8:0];
        fdly_en  <= reg_wdata[15];
      end else if (fdly_lane_we) begin
        fdly_tap <= fdly_lane_val;
      end

      if (wr_glb && reg_waddr[3:0] == 4'h3) begin
        fl_txovf  <= (fl_txovf & ~reg_wdata[3:0]) | txovf_ev;
        fl_rxunf  <= (fl_rxunf & ~reg_wdata[7:4]) | rxunf_ev;
        fl_halt   <= (fl_halt & ~reg_wdata[11:8]) | l_halt;
        fl_tdcovr <= (fl_tdcovr & ~reg_wdata[13:12]) | tdc_ovr;
      end else begin
        fl_txovf  <= fl_txovf | txovf_ev;
        fl_rxunf  <= fl_rxunf | rxunf_ev;
        fl_halt   <= fl_halt | l_halt;
        fl_tdcovr <= fl_tdcovr | tdc_ovr;
      end

      if (wr_ctrl) ctrl_en <= reg_wdata[NL-1:0];
      if (wr_glb && reg_waddr[3:0] == 4'h4) owner_lo <= reg_wdata;
      if (wr_glb && reg_waddr[3:0] == 4'h5) owner_hi <= reg_wdata;
      if (wr_glb && reg_waddr[3:0] == 4'h9) ro_en <= reg_wdata[0];
    end
  end

  // ---------------------------------------------------------------------------
  // TDC channels
  // ---------------------------------------------------------------------------
  reg  [10:0] tctrl  [0:1];
  reg  [ 8:0] twin   [0:1];
  reg  [15:0] evcnt  [0:1];
  reg  [15:0] glcnt  [0:1];
  reg  [ 1:0] ten_q;
  reg         clk2;
  wire        ro_out;

  always @(posedge clk or negedge rstn) begin
    if (!rstn) clk2 <= 1'b0;
    else clk2 <= ~clk2;
  end

  vn_ro u_ro (
      .en(ro_en),
      .y (ro_out)
  );

  genvar gc;
  generate
    for (gc = 0; gc < 2; gc = gc + 1) begin : g_tdc
      wire [3:0] src = tctrl[gc][3:0];
      reg        s;
      always @(*) begin
        case (src)
          4'd0, 4'd1, 4'd2, 4'd3, 4'd4: s = ui_in[src[2:0]];
          4'd5: s = clk2;
          4'd6: s = ro_out;
          4'd7: s = 1'b0;
          default: s = uio_in[src[2:0]];
        endcase
      end
      wire [1:0] own = tctrl[gc][6:5];
      assign tdc_pop[gc] = l_tdc_pop[own][gc];

      vn_tdc #(
          .NTAPS(NTAPS),
          .NGRP (NTAPS / 32)
      ) u_tdc (
          .clk        (clk),
          .rst_n      (rstn),
          .sig        (s && tctrl[gc][4]),
          .en         (tctrl[gc][4]),
          .freeze     (tctrl[gc][7]),
          .window     (twin[gc]),
          .rise_en    (tctrl[gc][8]),
          .fall_en    (tctrl[gc][9]),
          .glitch_en  (tctrl[gc][10]),
          .tb         (tb),
          .pop        (tdc_pop[gc]),
          .valid      (tdc_valid[gc]),
          .coarse     (tdc_coarse[gc]),
          .fine_word  (tdc_fine[gc]),
          .ev_strobe  (tdc_ev[gc]),
          .ev_glitch  (tdc_gl[gc]),
          .ovr_strobe (tdc_ovr[gc]),
          .last_coarse(tdc_lastc[gc]),
          .last_fine  (tdc_lastf[gc]),
          .snapshot   (tdc_snap[gc])
      );

      wire wr_t = reg_we && (reg_waddr[7:4] == 4'h5) && (reg_waddr[3] == gc);
      always @(posedge clk or negedge rstn) begin
        if (!rstn) begin
          tctrl[gc] <= 11'b111_0000_0000;
          twin[gc]  <= 9'd383;
          evcnt[gc] <= 16'd0;
          glcnt[gc] <= 16'd0;
          ten_q[gc] <= 1'b0;
        end else begin
          ten_q[gc] <= tctrl[gc][4];
          if (wr_t && reg_waddr[2:0] == 3'd0) tctrl[gc] <= reg_wdata[10:0];
          if (wr_t && reg_waddr[2:0] == 3'd1) twin[gc] <= reg_wdata[8:0];
          if (tctrl[gc][4] && !ten_q[gc]) begin
            evcnt[gc] <= 16'd0;
            glcnt[gc] <= 16'd0;
          end else begin
            if (tdc_ev[gc]) evcnt[gc] <= evcnt[gc] + 16'd1;
            if (tdc_gl[gc]) glcnt[gc] <= glcnt[gc] + 16'd1;
          end
        end
      end
    end
  endgenerate

  always @(*) begin
    snap_byte = snap_ch ? tdc_snap[1][{snap_idx, 3'b000}+:8] : tdc_snap[0][{snap_idx, 3'b000}+:8];
  end

  // ---------------------------------------------------------------------------
  // Register read mux
  // ---------------------------------------------------------------------------
  always @(*) begin
    reg_rdata = 16'h0000;
    case (reg_raddr[7:4])
      4'h0: begin
        case (reg_raddr[3:0])
          4'h0: reg_rdata = 16'h5601;
          4'h1: reg_rdata = {12'd0, ctrl_en};
          4'h2: reg_rdata = {l_txf_full, l_txf_empty, l_rxf_full, ~l_rxf_empty};
          4'h3: reg_rdata = {2'b00, fl_tdcovr, fl_halt, fl_rxunf, fl_txovf};
          4'h4: reg_rdata = owner_lo;
          4'h5: reg_rdata = owner_hi;
          4'h6: reg_rdata = {8'd0, evt};
          4'h7: reg_rdata = tb;
          4'h8: reg_rdata = {fdly_en, 6'd0, fdly_tap};
          4'h9: reg_rdata = {15'd0, ro_en};
          default: reg_rdata = 16'h0000;
        endcase
      end
      4'h1, 4'h2, 4'h3, 4'h4: reg_rdata = l_rdata[reg_raddr[5:4]-2'd1];
      4'h5: begin
        case (reg_raddr[2:0])
          3'd0: reg_rdata = {5'd0, tctrl[reg_raddr[3]]};
          3'd1: reg_rdata = {7'd0, twin[reg_raddr[3]]};
          3'd2: reg_rdata = evcnt[reg_raddr[3]];
          3'd3: reg_rdata = glcnt[reg_raddr[3]];
          3'd4: reg_rdata = tdc_lastc[reg_raddr[3]];
          3'd5: reg_rdata = tdc_lastf[reg_raddr[3]];
          default: reg_rdata = 16'h0000;
        endcase
      end
      default: reg_rdata = 16'h0000;
    endcase
  end

  // ---------------------------------------------------------------------------
  // Pin output mux
  // ---------------------------------------------------------------------------
  wire [31:0] owner = {owner_hi, owner_lo};
  reg  [15:0] p_out, p_dir;
  integer p;
  always @(*) begin
    for (p = 0; p < 16; p = p + 1) begin
      p_out[p] = l_pin_out[owner[2*p+:2]][p];
      p_dir[p] = l_pin_dir[owner[2*p+:2]][p];
    end
  end

  wire p6_out;
  vn_fdly #(
      .NTAPS(NTAPS)
  ) u_fdly (
      .a  (p_out[6] && fdly_en),
      .tap(fdly_tap),
      .y  (p6_out)
  );

  assign uo_out  = {miso, fdly_en ? p6_out : p_out[6], p_out[5:0]};
  assign uio_out = p_out[15:8];
  assign uio_oe  = p_dir[15:8];

  wire _unused = &{ena, p_out[7], p_dir[7:0], l_pc[0][0], 1'b0};

endmodule
