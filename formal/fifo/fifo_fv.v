/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal harness: vn_fifo (src/vn_util.v) with the lane parameters
 * (DEPTH 4, 16-bit words). All inputs are free.
 *
 * Checks (docs/spec.md §3.2 FSTAT, §4.1, §12 FIFOs):
 *   - occupancy (wp - rp) is always 0..4 and equals an independent counter
 *   - empty / full agree with the occupancy
 *   - push when full changes neither the pointers nor the stored words
 *   - pop when empty changes nothing (no read pointer move)
 *   - clr empties the FIFO
 *   - order: a tracked word (pushed at a free-chosen cycle, free value) is at
 *     the head after exactly the words that were in front of it have been
 *     popped, and rdata equals it then ("magic value" technique)
 *
 * m_* wires are connected to DUT internals by `connect -set` in fifo.sby.
 */

`default_nettype none

module fifo_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        clr,
    input wire        push,
    input wire [15:0] wdata,
    input wire        pop,
    input wire        track_req
);

  wire [15:0] rdata;
  wire empty, full;

  vn_fifo #(
      .DEPTH(4),
      .AW   (2)
  ) dut (
      .clk  (clk),
      .rst_n(rst_n),
      .clr  (clr),
      .push (push),
      .wdata(wdata),
      .pop  (pop),
      .rdata(rdata),
      .empty(empty),
      .full (full)
  );

  (* keep *) wire [2:0] m_wp, m_rp;
  (* keep *) wire [15:0] m_mem0, m_mem1, m_mem2, m_mem3;

`ifdef FORMAL
  reg past_valid = 1'b0;
  always @(posedge clk) past_valid <= 1'b1;
  always @(*) if (!past_valid) assume (!rst_n);
  always @(*) if (past_valid) assume (rst_n);

  // Independent occupancy model.
  reg [2:0] occ;
  wire acc_push = push && (occ != 3'd4);
  wire acc_pop = pop && (occ != 3'd0);
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) occ <= 3'd0;
    else if (clr) occ <= 3'd0;
    else occ <= occ + {2'b00, acc_push} - {2'b00, acc_pop};
  end

  wire [2:0] count = m_wp - m_rp;
  reg [15:0] mem_at;
  always @(*) begin
    case (m_rp[1:0] + ahead[1:0])
      2'd0: mem_at = m_mem0;
      2'd1: mem_at = m_mem1;
      2'd2: mem_at = m_mem2;
      default: mem_at = m_mem3;
    endcase
  end

  // Tracked word.
  reg tracking;
  reg [15:0] tval;
  reg [2:0] ahead;  // words in front of the tracked one
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tracking <= 1'b0;
      tval     <= 16'd0;
      ahead    <= 3'd0;
    end else if (clr) begin
      tracking <= 1'b0;
    end else if (!tracking) begin
      if (track_req && acc_push) begin
        tracking <= 1'b1;
        tval     <= wdata;
        ahead    <= occ - {2'b00, acc_pop};
      end
    end else if (acc_pop) begin
      if (ahead == 3'd0) tracking <= 1'b0;
      else ahead <= ahead - 3'd1;
    end
  end

  always @(*) begin
    if (past_valid && rst_n) begin
      assert (count <= 3'd4);
      assert (count == occ);
      assert (empty == (occ == 3'd0));
      assert (full == (occ == 3'd4));
      if (tracking) begin
        assert (ahead < occ);
        assert (mem_at == tval);
        if (ahead == 3'd0) assert (rdata == tval);
      end
    end
  end

  always @(posedge clk) begin
    if (past_valid && $past(rst_n) && rst_n) begin
      if ($past(clr)) assert (empty);
      if ($past(push && full && !clr)) begin
        assert (m_wp == $past(m_wp));
        assert (m_mem0 == $past(m_mem0) && m_mem1 == $past(m_mem1));
        assert (m_mem2 == $past(m_mem2) && m_mem3 == $past(m_mem3));
      end
      if ($past(pop && empty && !clr)) assert (m_rp == $past(m_rp));
      if ($past(pop && empty && !push && !clr)) begin
        assert (m_wp == $past(m_wp));
        assert (rdata == $past(rdata));
      end
      if ($past(!push && !pop && !clr)) assert (rdata == $past(rdata) && empty == $past(empty));
    end
  end

  // Non-vacuity.
  always @(posedge clk) begin
    if (past_valid && rst_n) begin
      cover (full);
      cover (past_valid && $past(push && full));
      cover (past_valid && $past(pop && empty));
      cover (tracking && ahead == 3'd3 && full);
      cover (past_valid && $past(tracking && ahead == 3'd0 && acc_pop && acc_push));
      cover (past_valid && $past(tracking && ahead == 3'd0 && acc_pop) && m_wp[2] != m_rp[2]);
    end
  end
`endif

endmodule
