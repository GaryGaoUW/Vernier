/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal harness: vn_host (src/vn_host.v), SPI target host port (docs/spec.md §2).
 *
 * SCK / MOSI / CS_N are free inputs constrained to legal SPI mode 0 traffic:
 *   - SCK holds each level for at least H clk (H = 3, i.e. f_SCK <= f_clk / 6,
 *     which contains the spec's f_SCK <= f_clk / 10)
 *   - MOSI changes only while SCK is low (mode 0: sampled on the rising edge)
 *   - CS_N falls only while SCK is low; CS_N may rise at any time (abort)
 * reg_rdata / rxf_rdata / rxf_empty / snap_byte are free inputs.
 *
 * An independent reference decoder (h_*) sees the pins through its own 2-FF
 * synchroniser (the clk-domain view the spec prescribes), decodes CMD, ARG and
 * data words and predicts every strobe. Checked:
 *   - imem_we / reg_we / txf_push happen exactly one clk after the SCK rising
 *     edge that completes a word of WRITE_IMEM / WRITE_REG / TXF_WRITE, never
 *     otherwise, with the spec address (auto-increment, IMEM mod 32, REG mod
 *     256, TXF lane = ARG[1:0]) and data. CS_N rising mid-word therefore
 *     discards the partial word; unknown commands (incl. 0x02) write nothing.
 *   - reg_we_ctrl == reg_we for address 0x01 only.
 *   - MISO is 0 while CS_N is high (synchronised), during the CMD and ARG
 *     bytes, and for every non-read or unknown command.
 *   - READ_REG / RXF_READ / TDC_SNAPSHOT: the read address / lane / channel /
 *     byte index is the spec one when the word is fetched, and the bit on MISO
 *     at every SCK rising edge is the fetched data, MSB first, big-endian.
 *     Snapshot bytes after the 48th read 0.
 *   - RXF_READ pops (or flags underflow if the FIFO was empty at fetch, §12)
 *     exactly at the first SCK rising edge of each word, never otherwise.
 * Helper invariants tie the reference decoder to the DUT state so that the
 * k-induction closes; they are checked like every other assertion.
 */

`default_nettype none

module host_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        sck_in,
    input wire        mosi_in,
    input wire        csn_in,
    input wire [15:0] reg_rdata,
    input wire [15:0] rxf_rdata,
    input wire        rxf_empty,
    input wire [ 7:0] snap_byte
);
  // Minimum SCK half-period in clk. The spec requires f_SCK <= f_clk / 10
  // (H >= 5); proving with H = 3 (f_SCK <= f_clk / 6) covers more traffic.
  // H = 2 still passes every clk-domain check but not the pin-level MISO one.
`ifdef HOST_H
  localparam H = `HOST_H;
`else
  localparam H = 3;
`endif

  wire        miso;
  wire        imem_we;
  wire [ 4:0] imem_waddr;
  wire [19:0] imem_wdata;
  wire        reg_we, reg_we_ctrl;
  wire [ 7:0] reg_waddr;
  wire [15:0] reg_wdata;
  wire [ 7:0] reg_raddr;
  wire [ 1:0] fifo_lane;
  wire        txf_push;
  wire [15:0] txf_wdata;
  wire        rxf_pop, rxf_unf;
  wire        snap_ch;
  wire [ 5:0] snap_idx;

  vn_host #(
      .PCW(5)
  ) dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .sck_in     (sck_in),
      .mosi_in    (mosi_in),
      .csn_in     (csn_in),
      .miso       (miso),
      .imem_we    (imem_we),
      .imem_waddr (imem_waddr),
      .imem_wdata (imem_wdata),
      .reg_we     (reg_we),
      .reg_we_ctrl(reg_we_ctrl),
      .reg_waddr  (reg_waddr),
      .reg_wdata  (reg_wdata),
      .reg_raddr  (reg_raddr),
      .reg_rdata  (reg_rdata),
      .fifo_lane  (fifo_lane),
      .txf_push   (txf_push),
      .txf_wdata  (txf_wdata),
      .rxf_rdata  (rxf_rdata),
      .rxf_empty  (rxf_empty),
      .rxf_pop    (rxf_pop),
      .rxf_unf    (rxf_unf),
      .snap_ch    (snap_ch),
      .snap_idx   (snap_idx),
      .snap_byte  (snap_byte)
  );

  // DUT internals (connect -set in host.sby), used by helper invariants only.
  (* keep *) wire [2:0] m_s0, m_s1;
  (* keep *) wire m_sck_d;
  (* keep *) wire [2:0] m_bitcnt;
  (* keep *) wire [6:0] m_rx_sr;
  (* keep *) wire [1:0] m_phase, m_wb, m_rwb;
  (* keep *) wire [7:0] m_cmd, m_ptr, m_rptr, m_rlatch, m_tx_next, m_tx_sr;
  (* keep *) wire [11:0] m_wacc;
  (* keep *) wire m_prep, m_pop_req, m_pop_empty, m_pop_arm;

  localparam [7:0] C_WIMEM = 8'h01, C_WREG = 8'h03, C_RREG = 8'h04;
  localparam [7:0] C_TXF = 8'h05, C_RXF = 8'h06, C_SNAP = 8'h07;

`ifdef FORMAL
  reg past_valid = 1'b0;
  always @(posedge clk) past_valid <= 1'b1;
  reg [1:0] pv = 2'd0;  // clk cycles since the start, saturates at 3
  always @(posedge clk) if (pv != 2'd3) pv <= pv + 2'd1;
  wire past_valid3 = (pv == 2'd3);
  always @(*) if (!past_valid) assume (!rst_n);
  always @(*) if (past_valid) assume (rst_n);

  // ---------------------------------------------------------------------------
  // Pin assumptions (SPI mode 0, SCK half-period >= H clk)
  // ---------------------------------------------------------------------------
  reg [3:0] sck_hold;  // clk cycles SCK has had its current level (saturates)
  reg sck_p, mosi_p, csn_p, h_sck_p2, h_mosi_p2;
  always @(posedge clk) begin
    sck_p  <= sck_in;
    mosi_p <= mosi_in;
    csn_p  <= csn_in;
    h_sck_p2  <= sck_p;
    h_mosi_p2 <= mosi_p;
    if (!past_valid || sck_in != sck_p) sck_hold <= 4'd1;
    else if (sck_hold != 4'd15) sck_hold <= sck_hold + 4'd1;
  end
  always @(*) begin
    if (past_valid) begin
      if (sck_in != sck_p) assume (sck_hold >= H);
      if (mosi_in != mosi_p) assume (!sck_in && !sck_p);
      if (!csn_in && csn_p) assume (!sck_in && !sck_p);
    end
  end

`ifdef HOST_SEQ
  // Cover task only: one transaction with a fixed SCK schedule (CS_N falls at
  // clk 3, SCK low for H clk, then toggles every H clk). MOSI and the time CS_N
  // rises stay free. Keeps the deep covers cheap; the pin assumptions above
  // still apply, so every trace is legal traffic for the proof.
  reg [9:0] g_t = 10'd0;
  always @(posedge clk) g_t <= g_t + 10'd1;
  wire [9:0] g_rel = g_t - 10'd3;
  reg g_done = 1'b0;
  always @(posedge clk) if (g_t > 10'd3 && csn_in) g_done <= 1'b1;
  always @(*) begin
    if (g_t < 10'd3) assume (csn_in);
    else if (g_t == 10'd3) assume (!csn_in);
    else if (g_done) assume (csn_in);
    assume (sck_in == ((g_t >= 10'd3) && (((g_rel / H) % 2) == 1)));
  end
`endif

  // ---------------------------------------------------------------------------
  // Reference decoder (clk-domain view through its own 2-FF synchroniser)
  // ---------------------------------------------------------------------------
  reg [2:0] h_s0, h_s1;  // {sck, mosi, csn}
  reg h_sck_d;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      h_s0 <= 3'b000;
      h_s1 <= 3'b000;
      h_sck_d <= 1'b0;
    end else begin
      h_s0 <= {sck_in, mosi_in, csn_in};
      h_s1 <= h_s0;
      h_sck_d <= h_s1[2];
    end
  end
  wire h_sck = h_s1[2];
  wire h_mosi = h_s1[1];
  wire h_act = !h_s1[0];
  wire h_rise = h_act && h_sck && !h_sck_d;
  wire h_fall = h_act && !h_sck && h_sck_d;

  reg [2:0] h_bit;  // bit index within the current byte
  reg [1:0] h_byte;  // 0 CMD, 1 ARG, 2 data
  reg [7:0] h_cmd, h_arg;
  reg [1:0] h_bw;  // byte index within the current data word
  reg [7:0] h_widx;  // data word index (mod 256)
  reg [7:0] h_bidx;  // data byte index (saturates at 255), for snapshots
  reg [6:0] h_acc;  // last received bits
  reg [15:0] h_wbytes;  // completed data bytes of the current word
  reg h_dfall;  // a falling edge has happened in the data phase
  reg [15:0] h_word;  // read data being shifted out (RREG/RXF: word, SNAP: byte in [15:8])
  reg h_fempty;  // RXF: FIFO was empty when the current word was fetched
  reg h_fetch;  // this cycle fetches read data (start of a word / snapshot byte)
  reg h_prep;  // this cycle follows a completed byte of a read command

  wire [7:0] h_rxb = {h_acc, h_mosi};  // byte completed by this rising edge
  wire h_bdone = h_rise && (h_bit == 3'd7);
  wire h_data = (h_byte == 2'd2);
  wire [1:0] h_wlen = (h_cmd == C_WIMEM) ? 2'd3 : 2'd2;  // bytes per word
  wire h_wdone = h_bdone && h_data && (h_bw == h_wlen - 2'd1);
  wire h_is_read = (h_cmd == C_RREG) || (h_cmd == C_RXF) || (h_cmd == C_SNAP);
  // read fetch after ARG and after each word (RREG/RXF) or each byte (SNAP)
  wire h_fetch_n = h_bdone && h_is_read &&
                   ((h_byte == 2'd1) || (h_data && ((h_cmd == C_SNAP) || h_bw == 2'd1)));
  wire [3:0] h_pos = (h_cmd == C_SNAP) ? {1'b0, h_bit} : {h_bw[0], h_bit};

  // expected strobes, due one clk later
  wire e_imem = h_wdone && (h_cmd == C_WIMEM);
  wire e_reg = h_wdone && (h_cmd == C_WREG);
  wire e_txf = h_wdone && (h_cmd == C_TXF);
  wire e_pop = h_rise && h_data && (h_cmd == C_RXF) && (h_bw == 2'd0) && (h_bit == 3'd0);
  wire [4:0] e_iaddr = h_arg[4:0] + h_widx[4:0];
  wire [7:0] e_raddr = h_arg + h_widx;
  wire [19:0] e_idata = {h_wbytes[11:0], h_rxb};
  wire [15:0] e_rdata = {h_wbytes[7:0], h_rxb};

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      h_bit <= 3'd0;
      h_byte <= 2'd0;
      h_cmd <= 8'd0;
      h_arg <= 8'd0;
      h_bw <= 2'd0;
      h_widx <= 8'd0;
      h_bidx <= 8'd0;
      h_acc <= 7'd0;
      h_wbytes <= 16'd0;
      h_dfall <= 1'b0;
      h_word <= 16'd0;
      h_fempty <= 1'b0;
      h_fetch <= 1'b0;
      h_prep <= 1'b0;
    end else begin
      h_fetch <= h_act && h_fetch_n;
      h_prep <= h_act && h_bdone && (h_byte != 2'd0) && h_is_read;
      if (h_rise) h_acc <= h_rxb[6:0];
      if (!h_act) begin
        h_bit <= 3'd0;
        h_byte <= 2'd0;
        h_cmd <= 8'd0;
        h_bw <= 2'd0;
        h_widx <= 8'd0;
        h_bidx <= 8'd0;
        h_dfall <= 1'b0;
        h_word <= 16'd0;
        h_fempty <= 1'b0;
      end else begin
        if (h_fall && h_data) h_dfall <= 1'b1;
        if (h_rise) h_bit <= h_bit + 3'd1;
        if (h_bdone) begin
          case (h_byte)
            2'd0: begin
              h_cmd  <= h_rxb;
              h_byte <= 2'd1;
            end
            2'd1: begin
              h_arg  <= h_rxb;
              h_byte <= 2'd2;
            end
            default: begin
              h_bidx   <= (h_bidx == 8'd255) ? h_bidx : h_bidx + 8'd1;
              h_wbytes <= {h_wbytes[7:0], h_rxb};
              if (h_bw == h_wlen - 2'd1) begin
                h_bw   <= 2'd0;
                h_widx <= h_widx + 8'd1;
              end else begin
                h_bw <= h_bw + 2'd1;
              end
            end
          endcase
        end
        // fetch cycle: the DUT samples the read data in this cycle
        if (h_fetch) begin
          case (h_cmd)
            C_RREG: h_word <= reg_rdata;
            C_RXF: begin
              h_word   <= rxf_empty ? 16'h0000 : rxf_rdata;
              h_fempty <= rxf_empty;
            end
            default: h_word <= {(h_bidx < 8'd48) ? snap_byte : 8'h00, 8'h00};
          endcase
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Properties
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (past_valid && $past(rst_n)) begin
      // writes: exactly one clk after the completing SCK edge, spec address/data
      assert (imem_we == $past(e_imem));
      if (imem_we) begin
        assert (imem_waddr == $past(e_iaddr));
        assert (imem_wdata == $past(e_idata));
      end
      assert (reg_we == $past(e_reg));
      if (reg_we) begin
        assert (reg_waddr == $past(e_raddr));
        assert (reg_wdata == $past(e_rdata));
      end
      assert (reg_we_ctrl == (reg_we && reg_waddr == 8'h01));
      assert (txf_push == $past(e_txf));
      if (txf_push) begin
        assert (txf_wdata == $past(e_rdata));
        assert (fifo_lane == $past(h_arg[1:0]));
      end
      // RXF pop / underflow at the first rising edge of each word
      assert (rxf_pop == $past(e_pop && !h_fempty));
      assert (rxf_unf == $past(e_pop && h_fempty));
      if (rxf_pop || rxf_unf) assert (fifo_lane == $past(h_arg[1:0]));
    end
  end

  // MISO is 0 while the synchronised CS_N is high. At the pin level this holds
  // once CS_N has been high for 2 clk (synchroniser latency).
  reg csn_p2;
  always @(posedge clk) csn_p2 <= csn_p;

  always @(*) begin
    if (past_valid && rst_n) begin
      if (!h_act || h_byte != 2'd2 || !h_is_read || !h_dfall) assert (!miso);
      if (past_valid3 && csn_p && csn_p2) assert (!miso);
      if (h_rise && h_data && h_is_read) assert (miso == h_word[4'd15-h_pos]);
      // pin level: the bit on MISO when SCK rises at the pin (the host samples
      // here; the synchronised view sees this edge 2 clk later)
      if (past_valid3 && sck_in && !sck_p && !csn_in && h_act && h_data && h_is_read)
        assert (miso == h_word[4'd15-h_pos]);
      // read address / lane / channel / byte index when the data is fetched
      if (h_fetch && h_cmd == C_RREG) assert (reg_raddr == e_raddr);
      if (h_fetch && h_cmd == C_RXF) assert (fifo_lane == h_arg[1:0]);
      if (h_fetch && h_cmd == C_SNAP && h_bidx < 8'd48) begin
        assert (snap_ch == h_arg[0]);
        assert (snap_idx == h_bidx[5:0]);
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Helper invariants (DUT state <-> reference decoder, harness consistency)
  // ---------------------------------------------------------------------------
  wire [7:0] h_cur = (h_cmd == C_SNAP || h_bw == 2'd0) ? h_word[15:8] : h_word[7:0];
  wire [7:0] h_rsat = (h_bidx >= 8'd47) ? 8'd48 : h_bidx + 8'd1;
  always @(*) begin
    if (past_valid && rst_n) begin
      if (past_valid3) begin
        assert (h_s0 == {sck_p, mosi_p, csn_p});
        assert (h_s1 == {h_sck_p2, h_mosi_p2, csn_p2});
        if (sck_hold >= 4'd2) assert (h_s0[2] == h_s1[2]);
      end
      assert (sck_hold != 4'd0);
      assert (m_s0 == h_s0 && m_s1 == h_s1 && m_sck_d == h_sck_d);
      assert (m_bitcnt == h_bit);
      assert (m_rx_sr == h_acc);
      assert (m_phase == h_byte);
      assert (h_byte != 2'd3);
      assert (m_cmd == h_cmd);
      assert (m_prep == h_prep);
      assert (!h_fetch || h_prep);
      if (h_byte == 2'd0) assert (h_cmd == 8'd0);
      if (!h_data) begin
        assert (m_wb == 2'd0 && m_rwb == 2'd0);
        assert (!h_dfall);
        assert (h_bidx == 8'd0 && h_widx == 8'd0 && h_bw == 2'd0);
        assert (m_tx_sr == 8'd0 && m_tx_next == 8'd0);
        assert (!m_pop_req && !m_pop_arm);
      end
      if (h_prep) assert (h_byte != 2'd0);
      if (h_data) begin
        assert (h_bw < h_wlen);
        if (h_cmd == C_WIMEM || h_cmd == C_WREG || h_cmd == C_TXF) assert (m_wb == h_bw);
        else assert (m_wb == 2'd0);
        if (h_cmd == C_WIMEM) begin
          assert (m_ptr[4:0] == e_iaddr);
          if (h_bw == 2'd1) assert (m_wacc[7:0] == h_wbytes[7:0]);
          if (h_bw == 2'd2) assert (m_wacc == h_wbytes[11:0]);
        end else begin
          if (h_cmd == C_WREG) assert (m_ptr == e_raddr);
          else assert (m_ptr == h_arg);
          if ((h_cmd == C_WREG || h_cmd == C_TXF) && h_bw == 2'd1) assert (m_wacc[7:0] == h_wbytes[7:0]);
        end
        if (!h_is_read) begin
          assert (m_tx_sr == 8'd0 && m_tx_next == 8'd0 && m_rwb == 2'd0);
        end
        if (!h_dfall) assert (m_tx_sr == 8'd0);
        if (h_bit != 3'd0 || !h_sck_d) assert (h_dfall);
        if (h_is_read && h_dfall && !h_sck_d) assert (m_tx_sr == (h_cur << h_bit));
        if (h_is_read && h_sck_d && h_bit != 3'd0) assert (m_tx_sr == (h_cur << (h_bit - 3'd1)));
        if (h_cmd == C_RREG || h_cmd == C_RXF) begin
          if (h_prep) assert (m_rwb == {1'b0, h_bw[0]});
          else begin
            assert (m_rwb == {1'b0, ~h_bw[0]});
            assert (m_rlatch == h_word[7:0]);
            assert (m_tx_next == h_cur);
          end
        end
        if (h_cmd == C_RREG) begin
          if (h_prep) assert (m_rptr == e_raddr);
          else assert (m_rptr == e_raddr + {7'd0, h_bw[0]});
        end
        if (h_cmd == C_SNAP) begin
          assert (m_rwb == 2'd0);
          if (h_prep) assert (m_rptr == ((h_bidx >= 8'd48) ? 8'd48 : h_bidx));
          else begin
            assert (m_rptr == h_rsat);
            assert (m_tx_next == h_word[15:8]);
          end
        end
        if (h_cmd == C_RXF) begin
          if (!h_prep) assert (m_pop_empty == h_fempty);
          if (h_bw == 2'd0 && h_bit == 3'd0 && !h_prep && h_sck_d) assert (m_pop_req && !m_pop_arm);
          else if (h_bw == 2'd0 && h_bit == 3'd0 && !h_prep && !h_sck_d) assert (!m_pop_req && m_pop_arm);
          else assert (!m_pop_req && !m_pop_arm);
        end else begin
          assert (!m_pop_req && !m_pop_arm);
        end
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Non-vacuity
  // ---------------------------------------------------------------------------
  always @(posedge clk) begin
    if (past_valid && rst_n) begin
      cover (imem_we);
      cover (reg_we && reg_waddr == 8'h01);
      cover (txf_push && fifo_lane == 2'd2);
      cover (rxf_pop);
      cover (rxf_unf);
      cover (h_rise && h_data && h_is_read && miso);
      cover (h_fetch && h_cmd == C_SNAP && h_bidx == 8'd1);
      // partial word discarded: CS_N rises with some data bits received
      cover ($past(h_act && h_data && h_cmd == C_WREG && h_bw == 2'd1 && h_bit == 3'd5) && !h_act);
    end
  end
`endif

endmodule
