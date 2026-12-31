`timescale 1ns / 1ps
/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * One TDC channel (docs/spec.md §6): tapped delay line sampled by clk.
 *
 * Pipeline (clock edges):
 *   E0  stage-1 flops capture the delay line          (TB register becomes T)
 *   E1  stage-2 flops (metastability)
 *   E2  per-group priority encode registered
 *   E3  event registered into the pending register     -> coarse = TB_before_E3 - 2 = T
 */

`default_nettype none

module vn_tdc #(
    parameter NTAPS = 384,
    parameter NGRP  = 12     // NTAPS / 32
) (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               sig,         // already selected & gated source
    input  wire               en,          // channel enable (sig is 0 while low)
    input  wire               freeze,
    input  wire [        8:0] window,
    input  wire               rise_en,
    input  wire               fall_en,
    input  wire               glitch_en,
    input  wire [       15:0] tb,
    input  wire               pop,
    output reg                valid,
    output reg  [       15:0] coarse,
    output wire [       15:0] fine_word,
    output reg                ev_strobe,   // any event detected (incl. dropped)
    output reg                ev_glitch,
    output reg                ovr_strobe,
    output reg  [       15:0] last_coarse,
    output reg  [       15:0] last_fine,
    output wire [NTAPS-1:0] snapshot
);

  // ---------------------------------------------------------------------------
  // Delay line (hand-instantiated, dont-touch: tdc_* nets/instances)
  // ---------------------------------------------------------------------------
  wire [NTAPS-1:0] tdc_tap;
  vn_buf tdc_b0 (
      .a(sig),
      .y(tdc_tap[0])
  );
  genvar gi;
  generate
    for (gi = 1; gi < NTAPS; gi = gi + 1) begin : g_line
      vn_buf tdc_b (
          .a(tdc_tap[gi-1]),
          .y(tdc_tap[gi])
      );
    end
  endgenerate

  reg [NTAPS-1:0] tdc_s1, s2;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tdc_s1 <= {NTAPS{1'b0}};
      s2     <= {NTAPS{1'b0}};
    end else begin
      tdc_s1 <= tdc_tap;
      if (!freeze) s2 <= tdc_s1;
    end
  end
  assign snapshot = s2;

  // ---------------------------------------------------------------------------
  // Bubble filter + window
  // ---------------------------------------------------------------------------
  wire [NTAPS-1:0] m;
  assign m[0] = s2[0];
  assign m[NTAPS-1] = s2[NTAPS-1];
  generate
    for (gi = 1; gi < NTAPS - 1; gi = gi + 1) begin : g_maj
      assign m[gi] = (s2[gi-1] & s2[gi]) | (s2[gi] & s2[gi+1]) | (s2[gi-1] & s2[gi+1]);
    end
  endgenerate

  // diff[i] = 1 if tap i differs from tap 0. diff[0] = 0.
  // The window is applied once to the encoded index (k <= W) instead of per
  // tap: the first differing tap is inside [1, W] iff any differing tap is.
  wire [NTAPS-1:0] diff;
  assign diff[0] = 1'b0;
  generate
    for (gi = 1; gi < NTAPS; gi = gi + 1) begin : g_diff
      assign diff[gi] = m[gi] ^ m[0];
    end
  endgenerate

  // ---------------------------------------------------------------------------
  // Stage E2: per-group first-set index (32 taps per group)
  // ---------------------------------------------------------------------------
  reg [NGRP-1:0] g_any;
  reg [4:0] g_idx[0:NGRP-1];
  reg [NGRP-1:0] g_lvl;  // m value at the group's first differing tap
  reg m0_q, m0_prev;
  reg frz_q;

  // Each always block has its own loop variable (a shared integer would be a
  // multiply-driven register for synthesis).
  integer ga, gb, gr, gk;
  reg [NGRP-1:0] c_any, c_lvl;
  reg [4:0] c_idx[0:NGRP-1];
  always @(*) begin
    for (ga = 0; ga < NGRP; ga = ga + 1) begin
      c_any[ga] = 1'b0;
      c_idx[ga] = 5'd0;
      c_lvl[ga] = 1'b0;
      for (gb = 31; gb >= 0; gb = gb - 1) begin
        if (diff[ga*32+gb]) begin
          c_any[ga] = 1'b1;
          c_idx[ga] = gb[4:0];
          c_lvl[ga] = m[ga*32+gb];
        end
      end
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      g_any   <= {NGRP{1'b0}};
      g_lvl   <= {NGRP{1'b0}};
      m0_q    <= 1'b0;
      m0_prev <= 1'b0;
      frz_q   <= 1'b0;
      for (gr = 0; gr < NGRP; gr = gr + 1) g_idx[gr] <= 5'd0;
    end else begin
      m0_q    <= m[0];
      m0_prev <= m0_q;
      frz_q   <= freeze;
      g_any   <= c_any;
      g_lvl   <= c_lvl;
      for (gr = 0; gr < NGRP; gr = gr + 1) g_idx[gr] <= c_idx[gr];
    end
  end

  // ---------------------------------------------------------------------------
  // Stage E3: final select and event
  // ---------------------------------------------------------------------------
  reg k_any;
  reg k_found;
  reg [8:0] k;
  reg k_lvl;
  reg [8:0] win_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) win_q <= 9'd383;
    else win_q <= window;
  end
  always @(*) begin
    k_any = 1'b0;
    k = 9'd0;
    k_lvl = 1'b0;
    for (gk = NGRP - 1; gk >= 0; gk = gk - 1) begin
      if (g_any[gk]) begin
        k_any = 1'b1;
        k = {gk[3:0], g_idx[gk]};
        k_lvl = g_lvl[gk];
      end
    end
    k_found = k_any && (k <= win_q);
  end

  // m0_q is m[0] of the sample now in the group registers; m0_prev the one before.
  wire edge_det = (m0_q != m0_prev);
  wire edge_ok = edge_det && (m0_q ? rise_en : fall_en);
  wire glitch_det = !edge_det && k_found && glitch_en;
  // After EN rises the gated input jumps from 0 to the signal level and the
  // line takes up to ~3 cycles (slow corner) plus the pipeline to settle:
  // suppress events for 7 cycles so enabling never reports a fake edge.
  reg [2:0] settle;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) settle <= 3'd7;
    else if (!en) settle <= 3'd7;
    else if (settle != 3'd0) settle <= settle - 3'd1;
  end
  wire ev = !frz_q && (settle == 3'd0) && (edge_ok || glitch_det);

  wire [15:0] ev_fine = {1'b1, edge_det ? m0_q : k_lvl, !edge_det, edge_det && !k_found, 3'b000,
                          k_found ? k : 9'd0};
  wire [15:0] ev_coarse = tb - 16'd2;

  reg  [15:0] fine_q;
  assign fine_word = valid ? fine_q : 16'h0000;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      valid       <= 1'b0;
      coarse      <= 16'd0;
      fine_q      <= 16'd0;
      ev_strobe   <= 1'b0;
      ev_glitch   <= 1'b0;
      ovr_strobe  <= 1'b0;
      last_coarse <= 16'd0;
      last_fine   <= 16'd0;
    end else begin
      ev_strobe  <= ev;
      ev_glitch  <= ev && glitch_det;
      ovr_strobe <= ev && valid && !pop;
      if (ev) begin
        last_coarse <= ev_coarse;
        last_fine   <= ev_fine;
      end
      if (ev && (!valid || pop)) begin
        valid  <= 1'b1;
        coarse <= ev_coarse;
        fine_q <= ev_fine;
      end else if (pop) begin
        valid <= 1'b0;
      end
    end
  end

endmodule
