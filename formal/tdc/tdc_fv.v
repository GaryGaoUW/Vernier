/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal harness: one vn_tdc channel (src/vn_tdc.v), full size (384 taps,
 * 12 groups). Delay-line buffers come from formal/cells/cells_free.v: every
 * tap is a free input every cycle, so stage-1 samples any 384-bit vector.
 * Control inputs (EN, FREEZE, WINDOW, RISE/FALL/GLITCH_EN, pop) are free.
 * TB counts up by 1 per clk (the top-level TB without TB_RST).
 *
 * Checked (docs/spec.md §6.2, §12):
 *   event     a reference written from §6.2 (bubble filter on stage 2, first
 *             differing tap k in [1, W], edge / glitch / nofine cases,
 *             RISE_EN / FALL_EN / GLITCH_EN, no events while FREEZE, none in
 *             the first 7 clk after EN rises) predicts every event and its
 *             fine word; TDCC = TB just after the stage-1 capture edge
 *   pending   1-deep register: valid falls only on a pop; while valid and not
 *             popped, a new event is dropped (TDCC/TDCF unchanged) and raises
 *             the overflow strobe; an event in the same cycle as a pop is
 *             accepted; TDCF reads 0 while not valid
 *   counters  ev_strobe / ev_glitch (EVCOUNT / GLCOUNT increments) and
 *             LAST_C / LAST_F follow every event, dropped ones included
 *   freeze    stage 2 (the host snapshot) holds while FREEZE = 1
 */

`default_nettype none

module tdc_fv (
    input wire       clk,
    input wire       rst_n,
    input wire       sig,
    input wire       en,
    input wire       freeze,
    input wire [8:0] window,
    input wire       rise_en,
    input wire       fall_en,
    input wire       glitch_en,
    input wire       pop
);
  localparam N = 384;

  reg [15:0] tb;
  wire valid, ev_strobe, ev_glitch, ovr_strobe;
  wire [15:0] coarse, fine_word, last_coarse, last_fine;
  wire [N-1:0] snapshot;

  vn_tdc #(
      .NTAPS(N),
      .NGRP (N / 32)
  ) dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .sig        (sig),
      .en         (en),
      .freeze     (freeze),
      .window     (window),
      .rise_en    (rise_en),
      .fall_en    (fall_en),
      .glitch_en  (glitch_en),
      .tb         (tb),
      .pop        (pop),
      .valid      (valid),
      .coarse     (coarse),
      .fine_word  (fine_word),
      .ev_strobe  (ev_strobe),
      .ev_glitch  (ev_glitch),
      .ovr_strobe (ovr_strobe),
      .last_coarse(last_coarse),
      .last_fine  (last_fine),
      .snapshot   (snapshot)
  );

  (* keep *) wire [2:0] m_settle;
  (* keep *) wire [15:0] m_fine_q;

`ifdef FORMAL
  reg past_valid = 1'b0;
  always @(posedge clk) past_valid <= 1'b1;
  always @(*) if (!past_valid) assume (!rst_n);
  always @(*) if (past_valid) assume (rst_n);

  always @(posedge clk) tb <= tb + 16'd1;

  // consecutive clk cycles EN has been high before this cycle (saturates)
  reg [3:0] en_run;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) en_run <= 4'd0;
    else if (!en) en_run <= 4'd0;
    else if (en_run != 4'd15) en_run <= en_run + 4'd1;
  end

  // ---------------------------------------------------------------------------
  // Reference (§6.2), evaluated on the stage-2 vector
  // ---------------------------------------------------------------------------
  wire [N-1:0] s2 = snapshot;
  reg [N-1:0] mref;
  integer i;
  always @(*) begin
    mref[0] = s2[0];
    mref[N-1] = s2[N-1];
    for (i = 1; i < N - 1; i = i + 1)
      mref[i] = (s2[i-1] + s2[i] + s2[i+1]) >= 2'd2;  // majority of three
  end

  // the event stage works on the previous cycle's stage-2 vector
  reg [N-1:0] mp;  // m one cycle ago
  reg m0_pp;  // m[0] two cycles ago
  reg [8:0] wp;  // window one cycle ago
  reg frz_p;  // freeze one cycle ago
  reg [15:0] tb_p1, tb_p2;  // TB 1 / 2 cycles ago (tb_p2: just after the stage-1 capture of mp)
  always @(posedge clk) begin
    mp <= mref;
    m0_pp <= mp[0];
    wp <= window;
    frz_p <= freeze;
    tb_p1 <= tb;
    tb_p2 <= tb_p1;
  end

  reg k_found;
  reg [8:0] k_ref;
  integer j;
  always @(*) begin
    k_found = 1'b0;
    k_ref = 9'd0;
    for (j = N - 1; j >= 1; j = j - 1) begin
      if (mp[j] != mp[0] && j <= wp) begin
        k_found = 1'b1;
        k_ref = j;
      end
    end
  end
  wire edge_r = (mp[0] != m0_pp);
  wire r_edge_ev = edge_r && (mp[0] ? rise_en : fall_en);
  wire r_glitch_ev = !edge_r && k_found && glitch_en;
  wire r_ev = !frz_p && (en_run >= 4'd7) && (r_edge_ev || r_glitch_ev);
  wire r_pol = edge_r ? mp[0] : mp[k_ref];
  wire [15:0] r_word = {1'b1, r_pol, !edge_r, edge_r && !k_found, 3'b000, k_found ? k_ref : 9'd0};

  // ---------------------------------------------------------------------------
  // Properties (checked once the 3-stage history above is valid)
  // ---------------------------------------------------------------------------
  reg [2:0] age = 3'd0;
  always @(posedge clk) if (age != 3'd7) age <= age + 3'd1;
  wire hist_ok = (age >= 3'd5);

  always @(*) begin
    if (past_valid && rst_n) begin
      if (!valid) assert (fine_word == 16'h0000);
      else assert (fine_word == m_fine_q && fine_word[15]);
      assert (m_settle == ((en_run >= 4'd7) ? 3'd0 : 3'd7 - en_run[2:0]));
    end
  end

  always @(posedge clk) begin
    if (past_valid && $past(rst_n)) begin
      if (hist_ok) begin
        assert (ev_strobe == $past(r_ev));
        assert (ev_glitch == $past(r_ev && r_glitch_ev));
        if (ev_strobe) begin
          assert (last_fine == $past(r_word));
          assert (last_coarse == $past(tb_p2));
        end
      end
      // no event while FREEZE (one clk of latency: the event stage sees the
      // previous cycle's FREEZE) and none within 7 clk of EN rising
      if ($past(freeze, 2)) assert (!ev_strobe);
      if (ev_strobe) assert ($past(en_run) >= 4'd7);
      if ($past(freeze)) assert (snapshot == $past(snapshot));
      // pending register
      if ($past(valid) && !valid) assert ($past(pop));
      if ($past(valid && !pop)) begin
        assert (valid && coarse == $past(coarse) && fine_word == $past(fine_word));
      end
      if ($past(pop) && !ev_strobe) assert (!valid);
      assert (ovr_strobe == (ev_strobe && $past(valid && !pop)));
      if (ev_strobe && $past(!valid || pop)) begin
        assert (valid && coarse == last_coarse && fine_word == last_fine);
      end
      if (!ev_strobe) assert (last_coarse == $past(last_coarse) && last_fine == $past(last_fine));
      if (!ev_strobe && !$past(valid)) assert (!valid);
    end
  end

  // Non-vacuity
  always @(posedge clk) begin
    if (past_valid && rst_n && hist_ok) begin
      cover (ev_strobe && !last_fine[13] && last_fine[14] && last_fine[8:0] == 9'd200);  // rising edge
      cover (ev_strobe && !last_fine[13] && !last_fine[14] && last_fine[12]);  // falling, nofine
      cover (ev_strobe && last_fine[13] && last_fine[8:0] == 9'd383);  // glitch
      cover (ovr_strobe);
      cover (ev_strobe && $past(valid && pop) && valid);  // accepted with a pop
    end
  end
`endif

endmodule
