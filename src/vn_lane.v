`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * One Vernier execution lane (docs/spec.md §4, §5).
 */

`default_nettype none

module vn_lane #(
    parameter PCW = 5
) (
    input  wire           clk,
    input  wire           rst_n,
    // control pulses (applied at the same clock edge as the host register write)
    input  wire           en,
    input  wire           restart,
    input  wire           div_rst,
    input  wire           fclr,
    // configuration register port (offsets 0x0..0xF)
    input  wire           cfg_we,
    input  wire [    3:0] cfg_waddr,
    input  wire [   15:0] cfg_wdata,
    input  wire [    3:0] cfg_raddr,
    output reg  [   15:0] cfg_rdata,
    // instruction memory read port (address = next PC; see the prefetch register)
    output wire [PCW-1:0] imem_addr,
    input  wire [   19:0] imem_data,
    // shared resources
    input  wire [   15:0] pins_in,
    input  wire [   15:0] tb,
    input  wire [    7:0] evt,
    output reg  [    7:0] evt_set,
    output reg  [    7:0] evt_clr,
    input  wire [    1:0] tdc_valid,
    input  wire [   15:0] tdc_coarse0,
    input  wire [   15:0] tdc_coarse1,
    input  wire [   15:0] tdc_fine0,
    input  wire [   15:0] tdc_fine1,
    output reg  [    1:0] tdc_pop,
    output reg            fdly_we,
    output reg  [    8:0] fdly_val,
    output reg  [   15:0] pin_out,
    output reg  [   15:0] pin_dir,
    output reg            halt_evt,
    // host FIFO side
    input  wire           txf_push,
    input  wire [   15:0] txf_wdata,
    output wire           txf_full,
    output wire           txf_empty,
    input  wire           rxf_pop,
    output wire [   15:0] rxf_rdata,
    output wire           rxf_full,
    output wire           rxf_empty
);

  // ---------------------------------------------------------------------------
  // Configuration registers
  // ---------------------------------------------------------------------------
  reg [15:0] clkdiv_int;
  reg [ 7:0] clkdiv_frac;
  reg [15:0] execctrl;
  reg [15:0] shiftctrl;
  reg [15:0] pinctrl0;
  reg [10:0] pinctrl1;
  reg [PCW-1:0] start_pc;
  reg [ 3:0] instr_hi;

  // WRAP fields are 6 bits wide in the register; only the low PCW bits are used.
  wire [PCW-1:0] wrap_top = execctrl[PCW-1:0];
  wire [PCW-1:0] wrap_bottom = execctrl[6+PCW-1:6];
  wire [3:0] jmp_pin = execctrl[15:12];
  wire autopush = shiftctrl[0];
  wire autopull = shiftctrl[1];
  wire in_shr = shiftctrl[2];
  wire out_shr = shiftctrl[3];
  wire side_en = shiftctrl[14];
  wire side_pindir = shiftctrl[15];
  wire [3:0] out_base = pinctrl0[3:0];
  wire [3:0] set_base = pinctrl0[12:9];
  wire [3:0] in_base = pinctrl1[3:0];
  wire [3:0] side_base = pinctrl1[7:4];

  function [4:0] thr16;  // 0 or >16 -> 16
    input [4:0] v;
    thr16 = (v == 5'd0 || v > 5'd16) ? 5'd16 : v;
  endfunction
  function [4:0] cnt16;  // >16 -> 16, 0 stays 0
    input [4:0] v;
    cnt16 = (v > 5'd16) ? 5'd16 : v;
  endfunction
  function [2:0] cnt5;
    input [2:0] v;
    cnt5 = (v > 3'd5) ? 3'd5 : v;
  endfunction
  function [15:0] maskn;  // n ones, n in 0..16
    input [4:0] n;
    maskn = (n >= 5'd16) ? 16'hFFFF : ((16'h0001 << n) - 16'h0001);
  endfunction
  function [15:0] rotl;
    input [15:0] v;
    input [3:0] s;
    rotl = (v << s) | (v >> (5'd16 - {1'b0, s}));
  endfunction
  function [15:0] rotr;
    input [15:0] v;
    input [3:0] s;
    rotr = (v >> s) | (v << (5'd16 - {1'b0, s}));
  endfunction
  function [15:0] bitrev;
    input [15:0] v;
    integer k;
    for (k = 0; k < 16; k = k + 1) bitrev[k] = v[15-k];
  endfunction

  wire [4:0] push_thr = thr16(shiftctrl[8:4]);
  wire [4:0] pull_thr = thr16(shiftctrl[13:9]);
  wire [4:0] out_count = cnt16(pinctrl0[8:4]);
  wire [2:0] set_count = cnt5(pinctrl0[15:13]);
  wire [2:0] side_count = cnt5(pinctrl1[10:8]);

  // ---------------------------------------------------------------------------
  // Architectural state
  // ---------------------------------------------------------------------------
  reg [PCW-1:0] pc;
  reg [15:0] x, y, isr, osr;
  reg [4:0] isr_cnt, osr_cnt;
  reg [4:0] delay;
  reg [24:0] div_acc;
  reg halted, stalled, ewait;
  reg forced_pend;

  // Prefetch: `ir` always holds IMEM[pc]. It is loaded every cycle from the
  // address the PC takes at the next edge (pc_d), so the IMEM read mux and the
  // execute logic sit in different clock cycles. Architecturally invisible,
  // except that a host IMEM write reaches a lane one cycle later (spec §12).
  reg  [   19:0] ir;
  wire [PCW-1:0] pc_d;
  assign imem_addr = pc_d;

  // ---------------------------------------------------------------------------
  // FIFOs
  // ---------------------------------------------------------------------------
  reg         lane_tx_pop;
  reg         lane_rx_push;
  reg  [15:0] lane_rx_data;
  wire [15:0] tx_data;

  vn_fifo u_txf (
      .clk  (clk),
      .rst_n(rst_n),
      .clr  (fclr),
      .push (txf_push),
      .wdata(txf_wdata),
      .pop  (lane_tx_pop),
      .rdata(tx_data),
      .empty(txf_empty),
      .full (txf_full)
  );

  vn_fifo u_rxf (
      .clk  (clk),
      .rst_n(rst_n),
      .clr  (fclr),
      .push (lane_rx_push),
      .wdata(lane_rx_data),
      .pop  (rxf_pop),
      .rdata(rxf_rdata),
      .empty(rxf_empty),
      .full (rxf_full)
  );

  // ---------------------------------------------------------------------------
  // Clock divider (§4.2)
  // ---------------------------------------------------------------------------
  wire [24:0] div_val = {(clkdiv_int == 16'd0) ? 17'h10000 : {1'b0, clkdiv_int}, clkdiv_frac};
  wire [24:0] acc_p = div_acc + 25'd256;
  // The 25-bit compare is computed one cycle ahead from the next accumulator
  // and the next divider value (div_cmp == (acc_p >= div_val) at all times), so
  // the tick that gates the whole execute logic comes straight from a flop.
  reg div_cmp;
  wire div_tick = en && div_cmp;
  wire [24:0] acc_d = (div_rst || restart) ? 25'd0 : en ? (div_tick ? acc_p - div_val : acc_p) : div_acc;
  wire [15:0] cint_d = (cfg_we && cfg_waddr == 4'h0) ? cfg_wdata : clkdiv_int;
  wire [7:0] cfrac_d = (cfg_we && cfg_waddr == 4'h1) ? cfg_wdata[7:0] : clkdiv_frac;
  wire [24:0] div_d = {(cint_d == 16'd0) ? 17'h10000 : {1'b0, cint_d}, cfrac_d};
  wire cmp_d = (acc_d + 25'd256) >= div_d;

  // ---------------------------------------------------------------------------
  // Execute (combinational)
  // ---------------------------------------------------------------------------
  // A RESTART pulse overrides any execution in the same cycle. RESTART comes
  // from the host register-write decode, so it is applied only at the end of
  // the execute cone (side effects, pin writes, next PC, state update) instead
  // of gating `exec`: same behaviour, but the host decode no longer has to
  // travel through the whole execute logic in one cycle.
  wire exec_forced = forced_pend;
  wire exec_norm = !forced_pend && div_tick && !halted && (delay == 5'd0);
  wire dec_delay = !forced_pend && div_tick && !halted && (delay != 5'd0);
  wire exec = exec_forced || exec_norm;
  // A forced instruction is loaded straight into `ir` (see below), so the
  // execute logic always decodes `ir` and no select mux sits at its head.
  wire [19:0] w = ir;

  wire [3:0] op = w[19:16];
  wire [4:0] sdf = w[15:11];
  wire [2:0] f3 = w[10:8];  // cond / src / dst / fn
  wire [4:0] f5 = w[4:0];  // bit count / imm / src (MOV)
  wire [4:0] nb = thr16(f5);  // bit count 1..16

  wire [15:0] in_pins = rotr(pins_in, in_base);
  wire [3:0] in_idx = in_base + ir[3:0];  // WAIT pin index (ir = w, see below)

  // side-set / delay split (§4.5)
  wire [4:0] side_bits = sdf >> (3'd5 - side_count);
  wire [4:0] dly_field = sdf & ((5'h01 << (3'd5 - side_count)) - 5'h01);
  wire side_has_en = side_en && (side_count != 3'd0);
  wire side_valid = side_has_en ? side_bits[side_count-1] : (side_count != 3'd0);
  wire [2:0] side_n = side_has_en ? side_count - 3'd1 : side_count;
  wire [15:0] side_data = {11'd0, side_bits} & maskn({2'b00, side_n});
  wire [15:0] side_mask = rotl(maskn({2'b00, side_n}), side_base);
  wire [15:0] side_val = rotl(side_data, side_base) & side_mask;

  // results
  reg legal, stall, commit_pc, wr_pc;
  reg [PCW-1:0] new_pc;
  reg [15:0] n_x, n_y, n_isr, n_osr;
  reg [4:0] n_isr_cnt, n_osr_cnt;
  reg n_ewait;
  reg [15:0] po_mask, po_val, pd_mask, pd_val;
  reg cond;
  reg [15:0] src_v, d, mv;
  reg [15:0] osr_src;
  reg [4:0] osr_cnt_src;
  reg [4:0] ocnt;
  reg [15:0] tdiff;
  reg [15:0] grp_mask;
  // One shared pin-group writer (OUT / MOV / SET all go through it).
  reg [3:0] gw_base;
  reg [4:0] gw_cnt;
  reg [15:0] gw_data;
  reg gw_out, gw_dir;

  always @(*) begin
    legal = 1'b1;
    stall = 1'b0;
    wr_pc = 1'b0;
    new_pc = pc;
    n_x = x;
    n_y = y;
    n_isr = isr;
    n_osr = osr;
    n_isr_cnt = isr_cnt;
    n_osr_cnt = osr_cnt;
    n_ewait = ewait;
    po_mask = 16'h0000;
    po_val = 16'h0000;
    pd_mask = 16'h0000;
    pd_val = 16'h0000;
    evt_set = 8'h00;
    evt_clr = 8'h00;
    tdc_pop = 2'b00;
    fdly_we = 1'b0;
    fdly_val = 9'd0;
    lane_tx_pop = 1'b0;
    lane_rx_push = 1'b0;
    lane_rx_data = isr;
    cond = 1'b0;
    src_v = 16'h0000;
    d = 16'h0000;
    mv = 16'h0000;
    osr_src = osr;
    osr_cnt_src = osr_cnt;
    ocnt = 5'd0;
    tdiff = 16'd0;
    grp_mask = 16'h0000;
    gw_base = 4'd0;
    gw_cnt = 5'd0;
    gw_data = 16'h0000;
    gw_out = 1'b0;
    gw_dir = 1'b0;
    commit_pc = 1'b0;

    case (op)
      // ---------------- JMP ----------------
      4'd0: begin
        case (f3)
          3'd0: cond = 1'b1;
          3'd1: cond = (x == 16'd0);
          3'd2: begin
            cond = (x != 16'd0);
            n_x  = x - 16'd1;
          end
          3'd3: cond = (y == 16'd0);
          3'd4: begin
            cond = (y != 16'd0);
            n_y  = y - 16'd1;
          end
          3'd5: cond = (x != y);
          3'd6: cond = pins_in[jmp_pin];
          default: cond = (osr_cnt < pull_thr);
        endcase
        if (cond) begin
          wr_pc  = 1'b1;
          new_pc = w[PCW-1:0];
        end
      end
      // ---------------- WAIT ----------------
      4'd1: begin
        case (w[9:7])
          3'd0: cond = (pins_in[w[3:0]] == w[10]);
          // in_pins[idx] == pins_in[(IN_BASE + idx) mod 16]: index the pins
          // directly (the index comes from ir and a config register, early) so
          // the late pin value passes one 16:1 mux instead of a rotate + mux
          3'd1: cond = (pins_in[in_idx] == w[10]);
          3'd2: begin
            cond = (evt[w[2:0]] == w[10]);
            if (cond && w[10]) evt_clr[w[2:0]] = 1'b1;
          end
          3'd3: cond = (tdc_valid[w[0]] == w[10]);
          3'd4: begin
            tdiff = tb - x;
            cond  = (tdiff < 16'h8000);
          end
          default: legal = 1'b0;
        endcase
        stall = !cond;
      end
      // ---------------- IN ----------------
      4'd2: begin
        case (f3)
          3'd0: src_v = in_pins;
          3'd1: src_v = x;
          3'd2: src_v = y;
          3'd3: src_v = 16'h0000;
          3'd4: src_v = tb;
          3'd6: src_v = isr;
          3'd7: src_v = osr;
          default: legal = 1'b0;
        endcase
        d = src_v & maskn(nb);
        if (!in_shr) begin
          n_isr = (isr << nb) | d;
        end else begin
          n_isr = (nb == 5'd16) ? d : ((isr >> nb) | (d << (5'd16 - nb)));
        end
        n_isr_cnt = ({1'b0, isr_cnt} + {1'b0, nb} > 6'd16) ? 5'd16 : isr_cnt + nb;
        if (autopush && n_isr_cnt >= push_thr) begin
          if (rxf_full) stall = 1'b1;
          else begin
            lane_rx_push = 1'b1;
            lane_rx_data = n_isr;
            n_isr = 16'h0000;
            n_isr_cnt = 5'd0;
          end
        end
      end
      // ---------------- OUT ----------------
      4'd3: begin
        if (autopull && osr_cnt >= pull_thr) begin
          if (txf_empty) stall = 1'b1;
          else begin
            lane_tx_pop = 1'b1;
            osr_src = tx_data;
            osr_cnt_src = 5'd0;
          end
        end
        if (out_shr) begin
          d = osr_src & maskn(nb);
          n_osr = osr_src >> nb;
        end else begin
          d = osr_src >> (5'd16 - nb);
          n_osr = osr_src << nb;
        end
        n_osr_cnt = ({1'b0, osr_cnt_src} + {1'b0, nb} > 6'd16) ? 5'd16 : osr_cnt_src + nb;
        ocnt = (nb < out_count) ? nb : out_count;
        gw_base = out_base;
        gw_cnt = ocnt;
        gw_data = d;
        case (f3)
          3'd0: gw_out = 1'b1;
          3'd1: n_x = d;
          3'd2: n_y = d;
          3'd3: ;
          3'd4: gw_dir = 1'b1;
          3'd5: begin
            wr_pc  = 1'b1;
            new_pc = d[PCW-1:0];
          end
          3'd6: begin
            n_isr = d;
            n_isr_cnt = nb;
          end
          default: begin
            fdly_we  = 1'b1;
            fdly_val = d[8:0];
          end
        endcase
      end
      // ---------------- PUSH / PULL ----------------
      4'd4: begin
        if (!w[10]) begin  // PUSH
          if (!(w[9] && isr_cnt < push_thr)) begin
            if (rxf_full) begin
              if (w[8]) stall = 1'b1;
              else begin
                n_isr = 16'h0000;
                n_isr_cnt = 5'd0;
              end
            end else begin
              lane_rx_push = 1'b1;
              lane_rx_data = isr;
              n_isr = 16'h0000;
              n_isr_cnt = 5'd0;
            end
          end
        end else begin  // PULL
          if (!(w[9] && osr_cnt < pull_thr)) begin
            if (txf_empty) begin
              if (w[8]) stall = 1'b1;
              else begin
                n_osr = x;
                n_osr_cnt = 5'd0;
              end
            end else begin
              lane_tx_pop = 1'b1;
              n_osr = tx_data;
              n_osr_cnt = 5'd0;
            end
          end
        end
      end
      // ---------------- MOV ----------------
      4'd5: begin
        case (f5)
          5'd0: src_v = in_pins;
          5'd1: src_v = x;
          5'd2: src_v = y;
          5'd3: src_v = 16'h0000;
          5'd4: src_v = {14'd0, !rxf_full, !txf_empty};
          5'd5: src_v = isr;
          5'd6: src_v = osr;
          5'd7: src_v = tb;
          5'd8: src_v = tdc_coarse0;
          5'd9: begin
            src_v = tdc_fine0;
            tdc_pop[0] = 1'b1;
          end
          5'd10: src_v = tdc_coarse1;
          5'd11: begin
            src_v = tdc_fine1;
            tdc_pop[1] = 1'b1;
          end
          5'd12: src_v = {8'd0, evt};
          default: legal = 1'b0;
        endcase
        case (w[7:6])
          2'd0: mv = src_v;
          2'd1: mv = ~src_v;
          2'd2: mv = bitrev(src_v);
          default: legal = 1'b0;
        endcase
        gw_base = out_base;
        gw_cnt = out_count;
        gw_data = mv;
        case (f3)
          3'd0: gw_out = 1'b1;
          3'd1: n_x = mv;
          3'd2: n_y = mv;
          3'd3: begin
            fdly_we  = 1'b1;
            fdly_val = mv[8:0];
          end
          3'd4: begin
            wr_pc  = 1'b1;
            new_pc = mv[PCW-1:0];
          end
          3'd5: begin
            n_isr = mv;
            n_isr_cnt = 5'd0;
          end
          3'd6: begin
            n_osr = mv;
            n_osr_cnt = 5'd0;
          end
          default: legal = 1'b0;
        endcase
      end
      // ---------------- EVT ----------------
      4'd6: begin
        if (w[10]) begin
          evt_clr[w[2:0]] = 1'b1;
        end else if (!w[9]) begin
          evt_set[w[2:0]] = 1'b1;
        end else if (exec_norm && ewait) begin
          // second phase: wait for the flag to be cleared
          if (evt[w[2:0]]) stall = 1'b1;
          else n_ewait = 1'b0;
        end else begin
          // first phase: set once, then wait
          evt_set[w[2:0]] = 1'b1;
          n_ewait = 1'b1;
          stall = 1'b1;
        end
      end
      // ---------------- SET ----------------
      4'd7: begin
        gw_base = set_base;
        gw_cnt = {2'b00, set_count};
        gw_data = {11'd0, f5};
        case (f3)
          3'd0: gw_out = 1'b1;
          3'd1: n_x = {11'd0, f5};
          3'd2: n_y = {11'd0, f5};
          3'd4: gw_dir = 1'b1;
          default: legal = 1'b0;
        endcase
      end
      // ---------------- ALU ----------------
      4'd8: begin
        case (f3)
          3'd0: n_x = x + y;
          3'd1: n_x = x - y;
          3'd2: n_x = x + {11'd0, f5};
          3'd3: n_x = x - {11'd0, f5};
          3'd4: n_y = y + {11'd0, f5};
          3'd5: n_y = y - {11'd0, f5};
          default: legal = 1'b0;
        endcase
      end
      default: legal = 1'b0;
    endcase

    grp_mask = rotl(maskn(gw_cnt), gw_base);
    if (gw_out) begin
      po_mask = grp_mask;
      po_val  = rotl(gw_data, gw_base) & grp_mask;
    end
    if (gw_dir) begin
      pd_mask = grp_mask;
      pd_val  = rotl(gw_data, gw_base) & grp_mask;
    end

    // Side effects that must not happen on a stall / illegal / no-exec.
    if (!exec || !legal || stall || restart) begin
      lane_tx_pop  = 1'b0;
      lane_rx_push = 1'b0;
      tdc_pop      = 2'b00;
      fdly_we      = 1'b0;
      evt_clr      = 8'h00;
    end
    // The first phase of EVT-set-wait sets the flag although it stalls,
    // but only for normal (non-forced) execution.
    if (!exec || !legal || restart ||
        (stall && !(exec_norm && op == 4'd6 && w[9] && !w[10] && !ewait)))
      evt_set = 8'h00;
    commit_pc = exec && legal && !stall;
  end

  // ---------------------------------------------------------------------------
  // Sequential
  // ---------------------------------------------------------------------------
  wire commit = exec && legal && !stall && !restart;
  assign pc_d = restart ? start_pc :
                (exec && legal && commit && wr_pc) ? new_pc :
                (exec && legal && commit && exec_norm) ? ((pc == wrap_top) ? wrap_bottom : pc + 1'b1) :
                pc;
  wire side_apply = exec && legal && side_valid && !(exec_forced && stall) && !restart;
  wire [15:0] po_instr = commit ? ((pin_out & ~po_mask) | po_val) : pin_out;
  wire [15:0] pd_instr = commit ? ((pin_dir & ~pd_mask) | pd_val) : pin_dir;
  wire side_to_out = side_apply && !side_pindir;
  wire side_to_dir = side_apply && side_pindir;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      clkdiv_int  <= 16'd1;
      clkdiv_frac <= 8'd0;
      execctrl    <= {4'd0, 6'd0, 6'd31};
      shiftctrl   <= 16'd0;
      pinctrl0    <= 16'd0;
      pinctrl1    <= 11'd0;
      start_pc    <= {PCW{1'b0}};
      instr_hi    <= 4'd0;
    end else if (cfg_we) begin
      case (cfg_waddr)
        4'h0: clkdiv_int <= cfg_wdata;
        4'h1: clkdiv_frac <= cfg_wdata[7:0];
        4'h2: execctrl <= cfg_wdata;
        4'h3: shiftctrl <= cfg_wdata;
        4'h4: pinctrl0 <= cfg_wdata;
        4'h5: pinctrl1 <= cfg_wdata[10:0];
        4'h6: start_pc <= cfg_wdata[PCW-1:0];
        4'h8: instr_hi <= cfg_wdata[3:0];
        default: ;
      endcase
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      forced_pend <= 1'b0;
    end else begin
      forced_pend <= cfg_we && (cfg_waddr == 4'h9);
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc       <= {PCW{1'b0}};
      ir       <= 20'd0;
      x        <= 16'd0;
      y        <= 16'd0;
      isr      <= 16'd0;
      osr      <= 16'd0;
      isr_cnt  <= 5'd0;
      osr_cnt  <= 5'd16;
      delay    <= 5'd0;
      div_acc  <= 25'd0;
      div_cmp  <= 1'b1;  // acc 0 + 256 >= DIV 1.0
      halted   <= 1'b0;
      stalled  <= 1'b0;
      ewait    <= 1'b0;
      pin_out  <= 16'd0;
      pin_dir  <= 16'd0;
      halt_evt <= 1'b0;
    end else begin
      halt_evt <= 1'b0;
      pc       <= pc_d;
      ir       <= (cfg_we && cfg_waddr == 4'h9) ? {instr_hi, cfg_wdata} : imem_data;

      // divider
      div_acc <= acc_d;
      div_cmp <= cmp_d;

      // pins (side-set wins over the instruction)
      pin_out <= side_to_out ? ((po_instr & ~side_mask) | side_val) : po_instr;
      pin_dir <= side_to_dir ? ((pd_instr & ~side_mask) | side_val) : pd_instr;

      if (restart) begin
        isr     <= 16'd0;
        isr_cnt <= 5'd0;
        osr     <= 16'd0;
        osr_cnt <= 5'd16;
        delay   <= 5'd0;
        halted  <= 1'b0;
        stalled <= 1'b0;
        ewait   <= 1'b0;
      end else if (exec && !legal) begin
        halted   <= 1'b1;
        halt_evt <= 1'b1;  // spec 5.8: every illegal instruction sets FLAGS.HALT
      end else if (exec) begin
        if (exec_norm) stalled <= stall;
        // spec 12: the EVT set-wait hidden bit is cleared by completion, RESTART
        // or a PC write (normal or forced instruction)
        if (commit && wr_pc) ewait <= 1'b0;
        else if (exec_norm) ewait <= n_ewait;
        if (commit) begin
          x       <= n_x;
          y       <= n_y;
          isr     <= n_isr;
          osr     <= n_osr;
          isr_cnt <= n_isr_cnt;
          osr_cnt <= n_osr_cnt;
          if (exec_norm) delay <= dly_field;
        end
      end else if (dec_delay) begin
        delay <= delay - 5'd1;
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Register read
  // ---------------------------------------------------------------------------
  always @(*) begin
    case (cfg_raddr)
      4'h0: cfg_rdata = clkdiv_int;
      4'h1: cfg_rdata = {8'd0, clkdiv_frac};
      4'h2: cfg_rdata = execctrl;
      4'h3: cfg_rdata = shiftctrl;
      4'h4: cfg_rdata = pinctrl0;
      4'h5: cfg_rdata = {5'd0, pinctrl1};
      4'h6: cfg_rdata = {{(16 - PCW) {1'b0}}, start_pc};
      4'h7: cfg_rdata = {6'd0, halted, stalled, {(8 - PCW) {1'b0}}, pc};
      4'h8: cfg_rdata = {12'd0, instr_hi};
      4'hA: cfg_rdata = x;
      4'hB: cfg_rdata = y;
      default: cfg_rdata = 16'h0000;
    endcase
  end

  wire _unused = &{1'b0, commit_pc, tdc_coarse0[0], w[5], 1'b0};

endmodule
