/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Firmware x RTL: programs/spi_master.vasm (SPI mode 0 controller, 8-bit
 * frames, MSB first) running on the real vn_lane.
 *
 * Loading as in uart_tx_fv.v (spec §10.2 order, image from
 * formal/gen/spi_master.vh); CLKDIV_INT is any value in SPI_KMIN..SPI_KMAX
 * (default 0..65535, 0 = 65536) and CLKDIV_FRAC any value. One TX FIFO word
 * (symbolic 16 bits, the byte to send is [15:8]) is pushed at a symbolic
 * cycle 0..7 after EN. MISO (pins_in[9], the synchronised pin) and every
 * other lane input are free; unwritten IMEM words are symbolic constants.
 *
 * Checked on the lane's pin_out (SCK = P1, MOSI = P2, CS = P3):
 *   - idle: CS high, SCK low, from the .init instruction until the frame
 *   - the frame: CS falls with SCK low; exactly 8 SCK rising edges while CS
 *     is low; MOSI changes only while SCK is low (with the falling edge at the
 *     earliest) and is stable across each rising edge, where it equals
 *     word[15 - i] for the i-th edge (MSB first); CS rises with SCK low after the 8th
 *     falling edge; afterwards idle again (no second frame)
 *   - timing in lane ticks (independent §4.2 divider model): CS low 2 ticks
 *     before the first SCK rise, SCK high 2 ticks / low 2 ticks per bit
 *   - receive: the word pushed into the RX FIFO is {8'h00, b7..b0}, where b_i
 *     is MISO in the cycle the lane raised SCK for bit i (the IN sample)
 *   - the lane never halts and its PC stays inside the program
 */

`default_nettype none

module spi_master_fv (
    input wire        clk,
    input wire        rst_n,
    input wire [15:0] pins_in,
    input wire [15:0] tb,
    input wire [ 7:0] evt,
    input wire [ 1:0] tdc_valid,
    input wire [15:0] tdc_word
);
`include "spi_master.vh"
  localparam SCK = 1, MOSI = 2, CS = 3, MISO = 9;  // spi_master.vasm .defines
`ifndef SPI_KMIN
`define SPI_KMIN 0
`endif
`ifndef SPI_KMAX
`define SPI_KMAX 65535
`endif

  (* anyconst *) reg [15:0] word;
  (* anyconst *) reg [15:0] k_sym;
  (* anyconst *) reg [7:0] frac_sym;
  (* anyconst *) reg [2:0] push_dly;
  (* anyconst *) reg [639:0] junk;
  wire [15:0] cint = k_sym;
`ifdef SPI_NOFRAC
  wire [7:0] cfrac = 8'd0;
`else
  wire [7:0] cfrac = frac_sym;
`endif
  wire [16:0] kint = (cint == 16'd0) ? 17'h10000 : {1'b0, cint};

  // loader sequence (spec §10.2)
  localparam T_HI = FW_NREGS + 1;
  localparam T_LO = FW_NREGS + 2;
  localparam T_RS = FW_NREGS + 4;
  localparam T_EN = FW_NREGS + 5;
  reg [9:0] t = 10'd0;
  always @(posedge clk) if (t != 10'h3ff) t <= t + 10'd1;

  reg cfg_we;
  reg [3:0] cfg_waddr;
  reg [15:0] cfg_wdata;
  always @(*) begin
    cfg_we = 1'b0;
    cfg_waddr = 4'h0;
    cfg_wdata = 16'h0000;
    if (t >= 10'd1 && t <= FW_NREGS) begin
      cfg_we = 1'b1;
      cfg_waddr = fw_reg_off(t - 10'd1);
      cfg_wdata = fw_reg_val(t - 10'd1);
      if (cfg_waddr == 4'h0) cfg_wdata = cint;
      if (cfg_waddr == 4'h1) cfg_wdata = {8'd0, cfrac};
    end else if (t == T_HI) begin
      cfg_we = 1'b1;
      cfg_waddr = 4'h8;
      cfg_wdata = {12'd0, FW_INIT[19:16]};
    end else if (t == T_LO) begin
      cfg_we = 1'b1;
      cfg_waddr = 4'h9;
      cfg_wdata = FW_INIT[15:0];
    end
  end
  wire restart = (t == T_RS);
  wire en = (t >= T_EN);
  wire txf_push = (t == T_EN + push_dly);

  wire [4:0] imem_addr;
  wire [19:0] imem_data = fw_used(imem_addr) ? fw_word(imem_addr) : junk[imem_addr*20+:20];
  wire [15:0] cfg_rdata;
  wire pc_in_prog = fw_used(cfg_rdata[4:0]);
  wire [15:0] pin_out, pin_dir;
  wire [7:0] evt_set, evt_clr;
  wire [1:0] tdc_pop;
  wire fdly_we, halt_evt, txf_full, txf_empty, rxf_full, rxf_empty;
  wire [8:0] fdly_val;
  wire [15:0] rxf_rdata;

  vn_lane #(
      .PCW(5)
  ) dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .en         (en),
      .restart    (restart),
      .div_rst    (1'b0),
      .fclr       (1'b0),
      .cfg_we     (cfg_we),
      .cfg_waddr  (cfg_waddr),
      .cfg_wdata  (cfg_wdata),
      .cfg_raddr  (4'h7),
      .cfg_rdata  (cfg_rdata),
      .imem_addr  (imem_addr),
      .imem_data  (imem_data),
      .pins_in    (pins_in),
      .tb         (tb),
      .evt        (evt),
      .evt_set    (evt_set),
      .evt_clr    (evt_clr),
      .tdc_valid  (tdc_valid),
      .tdc_coarse0(tdc_word),
      .tdc_coarse1(tdc_word),
      .tdc_fine0  (tdc_word),
      .tdc_fine1  (tdc_word),
      .tdc_pop    (tdc_pop),
      .fdly_we    (fdly_we),
      .fdly_val   (fdly_val),
      .pin_out    (pin_out),
      .pin_dir    (pin_dir),
      .halt_evt   (halt_evt),
      .txf_push   (txf_push),
      .txf_wdata  (word),
      .txf_full   (txf_full),
      .txf_empty  (txf_empty),
      .rxf_pop    (1'b0),        // the host never reads: the pushed word stays visible
      .rxf_rdata  (rxf_rdata),
      .rxf_full   (rxf_full),
      .rxf_empty  (rxf_empty)
  );

`ifdef FORMAL
  always @(*) assume (rst_n == (t != 10'd0));
  always @(*) assume (k_sym >= `SPI_KMIN && k_sym <= `SPI_KMAX);

  // reference lane tick (§4.2)
  wire [24:0] r_div = {kint, cfrac};
  reg [24:0] r_acc;
  wire r_tick = en && (r_acc + 25'd256 >= r_div);
  always @(posedge clk) begin
    if (restart) r_acc <= 25'd0;
    else if (en) r_acc <= r_tick ? r_acc + 25'd256 - r_div : r_acc + 25'd256;
  end

  // ---------------------------------------------------------------------------
  // Protocol monitor (pin level)
  // ---------------------------------------------------------------------------
  wire sck = pin_out[SCK], mosi = pin_out[MOSI], cs = pin_out[CS];
  reg sck_q, mosi_q, cs_q, miso_q;
  reg pushed, pre;  // pre: the lane had not run `set pins, 1` yet when the word arrived
  reg [6:0] n;  // lane ticks since the pushed word became visible
  reg [3:0] rises;  // SCK rising edges in the frame
  reg [15:0] cap;  // MISO samples, shifted in like the ISR
  reg framed, done;  // CS has fallen / has risen again
  always @(posedge clk) begin
    sck_q  <= sck;
    mosi_q <= mosi;
    cs_q   <= cs;
    miso_q <= pins_in[MISO];
    if (t == 10'd0) begin
      pushed <= 1'b0;
      pre <= 1'b0;
      n <= 7'd0;
      rises <= 4'd0;
      cap <= 16'd0;
      framed <= 1'b0;
      done <= 1'b0;
    end else begin
      if (txf_push) begin
        pushed <= 1'b1;
        pre <= (cfg_rdata[4:0] == 5'd0) && !(r_tick && !restart);
      end
      if (pushed && r_tick && n != 7'd127) n <= n + 7'd1;
      if (cs_fall) framed <= 1'b1;
      if (framed && !cs_q && cs) done <= 1'b1;
      if (framed && !done && !sck_q && sck) begin
        rises <= rises + 4'd1;
        cap <= {cap[14:0], miso_q};
      end
    end
  end
  wire [6:0] np = n - {6'd0, pre};  // ticks since the lane stalled on `pull` with the word
  wire np_ok = !(pre && n == 7'd0);  // np is defined
  // monitor state including this cycle's pin events
  wire cs_fall = t > T_LO + 1 && cs_q && !cs;
  wire framed_now = framed || cs_fall;
  wire done_now = done || (framed && !cs_q && cs);
  wire rise_now = framed && !done && !sck_q && sck;
  wire [3:0] rises_now = rises + {3'd0, rise_now};
  wire [15:0] cap_now = rise_now ? {cap[14:0], miso_q} : cap;

  always @(*) begin
    if (t > T_LO + 1) begin
      assert (!cfg_rdata[9]);
      assert (pc_in_prog);
      assert (pin_dir == 16'd0);
      if (!framed || done) assert (!sck);  // SCK idles low
      if (!framed_now) assert (cs);  // CS idles high
      if (cs != cs_q) assert (!sck && !sck_q);  // CS changes with SCK low
      // MOSI changes only while SCK is low (at the falling edge at the earliest)
      // and never together with a rising edge
      if (framed && !done && mosi != mosi_q) assert (!sck);
      if (framed && !done && !sck_q && sck) assert (mosi == mosi_q && mosi == word[4'd15-rises[2:0]] && rises < 4'd8);
      if (done) assert (rises == 4'd8 && cs);  // exactly 8 bits, then idle
      if (framed && !cs_q && cs) assert (rises == 4'd8);  // CS rises only after the 8th bit
      // receive: one RX word, {8'h00, the 8 MISO samples}
      if (!rxf_empty) assert (rxf_rdata == {8'h00, cap[7:0]} && rises == 4'd8);
      if (done) assert (!rxf_empty);
      if (pushed && np_ok && np >= 7'd38) assert (done);
    end
  end

  // ---------------------------------------------------------------------------
  // Helper invariants for k-induction: lane state as a function of np.
  // Schedule (ticks): 1 pull, 2 set pins 0 (CS low), 3 set x 7, then bit b
  // at 4+4b: out [1] (SCK low, MOSI), 6+4b: in (SCK high), 7+4b: jmp x--;
  // 36 push, 37 set pins 1 (CS high), 38+ pull stalls.
  // ---------------------------------------------------------------------------
  (* keep *) wire [4:0] m_pc, m_delay, m_osr_cnt, m_isr_cnt;
  (* keep *) wire [15:0] m_x, m_y, m_osr, m_isr;
  (* keep *) wire [24:0] m_div_acc;
  (* keep *) wire m_div_cmp, m_forced, m_halted, m_ewait;
  (* keep *) wire [19:0] m_ir;
  (* keep *) wire [15:0] m_c0, m_c2, m_c3, m_c4;
  (* keep *) wire [7:0] m_c1;
  (* keep *) wire [10:0] m_c5;
  (* keep *) wire [4:0] m_c6;
  (* keep *) wire [3:0] m_c8;
  (* keep *) wire [2:0] m_twp, m_trp, m_rwp, m_rrp;
  (* keep *) wire [15:0] m_tmem0, m_rmem0;

  // functions evaluated outside the assertion blocks (a function call inside
  // a conditional always @(*) block becomes a latch in Yosys)
  wire [19:0] ir_exp = fw_word(m_pc);
  wire [15:0] cfg2 = fw_cfg(4'h2);
  wire [15:0] cfg3 = fw_cfg(4'h3);
  wire [15:0] cfg4 = fw_cfg(4'h4);
  wire [15:0] cfg5 = fw_cfg(4'h5);
  wire [15:0] cfg6 = fw_cfg(4'h6);
  reg [4:0] e_pc, e_delay, e_osr_cnt, e_isr_cnt;
  reg [15:0] e_x, e_osr;
  reg e_sck, e_mosi, e_cs, e_framed, e_done, e_rx;
  reg [3:0] e_rises;
  reg [3:0] e_b;
  reg [1:0] e_r;
  always @(*) begin
    e_b = 4'd0;
    e_r = 2'd0;
    e_delay = 5'd0;
    e_isr_cnt = 5'd0;
    e_rx = 1'b0;
    e_framed = 1'b1;
    e_done = 1'b0;
    e_sck = 1'b0;
    e_rises = 4'd0;
    if (pre && n == 7'd0) begin  // restart state, `set pins, 1` not run yet
      e_pc = 5'd0; e_x = 16'd0; e_osr = 16'd0; e_osr_cnt = 5'd16;
      e_mosi = 1'b0; e_cs = 1'b1; e_framed = 1'b0;
    end else if (np == 7'd0) begin  // stalled on pull
      e_pc = 5'd1; e_x = 16'd0; e_osr = 16'd0; e_osr_cnt = 5'd16;
      e_mosi = 1'b0; e_cs = 1'b1; e_framed = 1'b0;
    end else if (np == 7'd1) begin  // pulled
      e_pc = 5'd2; e_x = 16'd0; e_osr = word; e_osr_cnt = 5'd0;
      e_mosi = 1'b0; e_cs = 1'b1; e_framed = 1'b0;
    end else if (np == 7'd2) begin  // CS low
      e_pc = 5'd3; e_x = 16'd0; e_osr = word; e_osr_cnt = 5'd0;
      e_mosi = 1'b0; e_cs = 1'b0;
    end else if (np == 7'd3) begin  // x = 7
      e_pc = 5'd4; e_x = 16'd7; e_osr = word; e_osr_cnt = 5'd0;
      e_mosi = 1'b0; e_cs = 1'b0;
    end else if (np <= 7'd35) begin  // bit b, phase r
      e_b = (np - 7'd4) >> 2;
      e_r = np[1:0];  // (np - 4) mod 4
      e_cs = 1'b0;
      e_mosi = word[4'd15-e_b];
      e_osr = word << (e_b + 4'd1);
      e_osr_cnt = {1'b0, e_b} + 5'd1;
      e_isr_cnt = (e_r >= 2'd2) ? {1'b0, e_b} + 5'd1 : {1'b0, e_b};
      e_sck = (e_r >= 2'd2);
      e_rises = (e_r >= 2'd2) ? e_b + 4'd1 : e_b;
      case (e_r)
        2'd0: begin e_pc = 5'd5; e_delay = 5'd1; e_x = 16'd7 - e_b; end
        2'd1: begin e_pc = 5'd5; e_x = 16'd7 - e_b; end
        2'd2: begin e_pc = 5'd6; e_x = 16'd7 - e_b; end
        default: begin e_pc = (e_b == 4'd7) ? 5'd7 : 5'd4; e_x = 16'd6 - e_b; end
      endcase
    end else if (np == 7'd36) begin  // pushed
      e_pc = 5'd0; e_x = 16'hffff; e_osr = word << 8; e_osr_cnt = 5'd8;
      e_mosi = word[8]; e_cs = 1'b0; e_rx = 1'b1; e_rises = 4'd8;
    end else begin  // CS high, stalled on pull
      e_pc = 5'd1; e_x = 16'hffff; e_osr = word << 8; e_osr_cnt = 5'd8;
      e_mosi = word[8]; e_cs = 1'b1; e_rx = 1'b1; e_rises = 4'd8; e_done = 1'b1;
    end
  end
  // ISR holds the samples taken so far (cap), cleared by the push
  wire [15:0] e_isr = e_rx ? 16'd0 : cap_now;

  localparam T_CHK = T_EN + 8;
  always @(*) begin
    if (t >= T_CHK) begin
      assert (pushed && (!pre || n != 7'd0 || cfg_rdata[4:0] == 5'd0));
      assert (m_pc == e_pc && m_delay == e_delay && m_x == e_x);
      assert (m_osr == e_osr && m_osr_cnt == e_osr_cnt);
      assert (m_isr == e_isr && m_isr_cnt == (e_rx ? 5'd0 : e_isr_cnt));
      assert (pin_out == {12'd0, e_cs, e_mosi, e_sck, 1'b0});
      assert (framed_now == e_framed && done_now == e_done && rises_now == e_rises);
      assert ((cap >> rises) == 16'd0 && (cap_now >> rises_now) == 16'd0);
      assert (m_y == 16'd0 && !m_forced && !m_halted && !m_ewait);
      assert (m_ir == ir_exp);
      assert (m_div_acc == r_acc && r_acc < r_div);
      assert (m_div_cmp == (r_acc + 25'd256 >= r_div));
      assert (m_c0 == cint && m_c1 == cfrac && m_c2 == cfg2 && m_c3 == cfg3);
      assert (m_c4 == cfg4 && m_c5 == cfg5[10:0] && m_c6 == cfg6[4:0]);
      assert (m_c8 == FW_INIT[19:16]);
      assert (m_twp == 3'd1 && m_trp == ((np == 7'd0 || (pre && n == 7'd0)) ? 3'd0 : 3'd1) && m_tmem0 == word);
      assert (m_rrp == 3'd0 && m_rwp == {2'd0, e_rx});
      if (e_rx) assert (m_rmem0 == {8'h00, cap[7:0]});
    end
  end

  // Non-vacuity (cover task, CLKDIV 1.0): a whole frame with chosen data
  always @(posedge clk) begin
    if (t > 10'd0) begin
      cover (framed && rises == 4'd4 && word[15:8] == 8'hA5);
      cover (done && word[15:8] == 8'hA5 && rxf_rdata == 16'h003C);
    end
  end
`endif

  wire _unused = &{1'b0, tb, evt, tdc_valid, evt_set, evt_clr, tdc_pop, fdly_we, fdly_val,
                   halt_evt, txf_full, txf_empty, rxf_full, cfg_rdata[15:10], 1'b0};

endmodule
