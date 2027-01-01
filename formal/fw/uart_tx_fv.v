/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Firmware x RTL: programs/uart_tx.vasm running on the real vn_lane.
 *
 * The harness loads the assembled image (formal/gen/uart_tx.vh, made by
 * formal/fw/gen_fw.py) in the spec §10.2 loader order: lane registers,
 * the .init forced instruction, RESTART, then EN. CLKDIV_INT / CLKDIV_FRAC
 * are replaced by symbolic values:
 *   CLKDIV_INT any value in UART_KMIN..UART_KMAX (default: the whole register,
 *   0..65535, where 0 means 65536), CLKDIV_FRAC any value (UART_FRAC) or 0
 * IMEM words the image does not write are symbolic constants, every other
 * lane input (pins, TB, EVT, TDC, RX FIFO pops) is free. One TX FIFO word,
 * a symbolic 16-bit value, is pushed at a symbolic cycle 0..7 after EN.
 *
 * Checked on pin_out[TX] (P0), for every such value:
 *   - the line is high from the .init instruction until the start bit
 *   - the start bit begins exactly 9 lane ticks after the push is visible
 *     (pull + 7 delay ticks, then `set x, 7 side 0`)
 *   - start bit 0, data bits word[0..7] LSB first, stop bit 1: each bit lasts
 *     exactly 8 lane ticks, where lane ticks are computed by an independent
 *     §4.2 divider model; with FRAC = 0 each bit lasts exactly 8*k clk
 *     (checked separately by clk counting)
 *   - the line stays high after the stop bit (no second word)
 *   - the lane never halts and its PC never leaves the program words
 */

`default_nettype none

module uart_tx_fv (
    input wire        clk,
    input wire        rst_n,
    input wire [15:0] pins_in,
    input wire [15:0] tb,
    input wire [ 7:0] evt,
    input wire [ 1:0] tdc_valid,
    input wire [15:0] tdc_word,
    input wire        rxf_pop
);
`include "uart_tx.vh"
  localparam TX = 0;  // uart_tx.vasm: .define TX 0
`ifndef UART_KMIN
`define UART_KMIN 0
`endif
`ifndef UART_KMAX
`define UART_KMAX 65535
`endif

  // ---------------------------------------------------------------------------
  // Symbolic parameters
  // ---------------------------------------------------------------------------
  (* anyconst *) reg [15:0] word;  // TX FIFO word (bits [7:0] are sent)
  (* anyconst *) reg [15:0] k_sym;
  (* anyconst *) reg [7:0] frac_sym;
  (* anyconst *) reg [2:0] push_dly;
  (* anyconst *) reg [639:0] junk;  // IMEM words the image does not write
  wire [15:0] cint = k_sym;
`ifdef UART_FRAC
  wire [7:0] cfrac = frac_sym;
`else
  wire [7:0] cfrac = 8'd0;
`endif
  wire [16:0] kint = (cint == 16'd0) ? 17'h10000 : {1'b0, cint};  // §3.2: 0 means 65536

  // ---------------------------------------------------------------------------
  // Loader sequence (spec §10.2)
  // ---------------------------------------------------------------------------
  localparam T_HI = FW_NREGS + 1;  // INSTR_HI write
  localparam T_LO = FW_NREGS + 2;  // INSTR_LO write (triggers the .init instruction)
  localparam T_RS = FW_NREGS + 4;  // RESTART
  localparam T_EN = FW_NREGS + 5;  // first cycle with EN = 1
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
      .cfg_raddr  (4'h7),        // PC register: {halted, stalled, pc}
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
      .rxf_pop    (rxf_pop),
      .rxf_rdata  (rxf_rdata),
      .rxf_full   (rxf_full),
      .rxf_empty  (rxf_empty)
  );

`ifdef FORMAL
  always @(*) assume (rst_n == (t != 10'd0));
  always @(*) assume (k_sym >= `UART_KMIN && k_sym <= `UART_KMAX);

  // ---------------------------------------------------------------------------
  // Reference lane tick (§4.2), independent of the DUT's divider
  // ---------------------------------------------------------------------------
  wire [24:0] r_div = {kint, cfrac};
  reg [24:0] r_acc;
  wire r_tick = en && (r_acc + 25'd256 >= r_div);
  always @(posedge clk) begin
    if (restart) r_acc <= 25'd0;
    else if (en) r_acc <= r_tick ? r_acc + 25'd256 - r_div : r_acc + 25'd256;
  end

  // ---------------------------------------------------------------------------
  // Monitor
  // ---------------------------------------------------------------------------
  // n: lane ticks since the pushed word became visible (cycles after the push
  // cycle). Tick 1 executes `pull`, tick 9 `set x, 7 side 0` (start bit).
  // The bit of frame index i (0 start, 1-8 data, 9 stop) is on the line from
  // the cycle after tick 9 + 8*i up to and including tick 9 + 8*(i+1).
  wire txp = pin_out[TX];
  reg tx_q, tick_q;
  reg pushed, started;
  reg [6:0] n;
  reg [23:0] bclk;  // clk within the current bit (FRAC = 0 check)
  reg [3:0] bidx;  // bit index by clk counting (saturates at 10)
  wire [23:0] bit_clk = {4'd0, kint, 3'b000};  // 8 * CLKDIV_INT
  wire fall_now = !started && t > T_RS && tx_q && !txp;
  always @(posedge clk) begin
    tx_q <= txp;
    tick_q <= r_tick;
    if (t == 10'd0) begin
      pushed <= 1'b0;
      started <= 1'b0;
      n <= 7'd0;
      bclk <= 24'd0;
      bidx <= 4'd0;
    end else begin
      if (txf_push) pushed <= 1'b1;
      if (pushed && r_tick && n != 7'd127) n <= n + 7'd1;
      if (fall_now) begin
        started <= 1'b1;
        bclk <= 24'd1;
        bidx <= 4'd0;
      end else if (started && bidx != 4'd10) begin
        if (bclk == bit_clk - 24'd1) begin
          bclk <= 24'd0;
          bidx <= bidx + 4'd1;
        end else begin
          bclk <= bclk + 24'd1;
        end
      end
    end
  end
  function exp_bit;  // line level for frame bit i (0 start, 1-8 data, 9+ stop/idle)
    input [3:0] i;
    exp_bit = (i == 4'd0) ? 1'b0 : (i <= 4'd8) ? word[i-4'd1] : 1'b1;
  endfunction
  wire [6:0] j = n - 7'd9;  // ticks since the start tick
  wire [3:0] tidx = (n >= 7'd89) ? 4'd10 : j[6:3];  // frame bit index by lane ticks
  wire exp_t = exp_bit(tidx);
  wire exp_c = exp_bit(bidx);

  localparam T_CHK = T_EN + 8;  // every run has pushed by now
  always @(*) begin
    if (t > T_LO + 1) begin
      assert (!cfg_rdata[9]);  // never halted
      assert (pc_in_prog);  // PC stays inside the program
      if (!started && !fall_now) assert (txp);  // idle high from the .init instruction
      if (fall_now) begin
        assert (tick_q);  // the start bit begins on a lane tick
        assert (pushed && n == 7'd9);  // exactly 9 ticks after the push
      end
      if (started) begin
        assert (n >= 7'd9);
        assert (txp == exp_t);  // start, 8 data bits LSB first, stop, idle
        if (cfrac == 8'd0) assert (txp == exp_c);  // 8*k clk per bit
      end
      if (pushed && n >= 7'd10) assert (started);
    end
  end

  // ---------------------------------------------------------------------------
  // Helper invariants for k-induction: the lane state as a function of n.
  // ---------------------------------------------------------------------------
  (* keep *) wire [4:0] m_pc, m_delay, m_osr_cnt, m_isr_cnt;
  (* keep *) wire [15:0] m_x, m_y, m_osr, m_isr;
  (* keep *) wire [24:0] m_div_acc;
  (* keep *) wire m_div_cmp, m_forced, m_halted, m_ewait;
  (* keep *) wire [19:0] m_ir;
  (* keep *) wire [15:0] m_c0, m_c2, m_c3, m_c4;
  (* keep *) wire [4:0] m_c6;
  (* keep *) wire [7:0] m_c1;
  (* keep *) wire [10:0] m_c5;
  (* keep *) wire [3:0] m_c8;
  (* keep *) wire [2:0] m_wp, m_rp;
  (* keep *) wire [15:0] m_mem0;

  // j[2:0] * CLKDIV_INT without a multiplier
  wire [23:0] k24 = {7'd0, kint};
  wire [23:0] j_clk = (j[0] ? k24 : 24'd0) + (j[1] ? k24 << 1 : 24'd0) + (j[2] ? k24 << 2 : 24'd0);
  // functions evaluated outside the assertion blocks (a function call inside
  // a conditional always @(*) block becomes a latch in Yosys)
  wire [19:0] ir_exp = fw_word(m_pc);
  wire [15:0] cfg2 = fw_cfg(4'h2);
  wire [15:0] cfg3 = fw_cfg(4'h3);
  wire [15:0] cfg4 = fw_cfg(4'h4);
  wire [15:0] cfg5 = fw_cfg(4'h5);
  wire [15:0] cfg6 = fw_cfg(4'h6);
  reg [4:0] e_pc, e_delay, e_osr_cnt;
  reg [15:0] e_x, e_osr;
  reg e_tx;
  reg [3:0] e_b;
  reg [2:0] e_r;
  always @(*) begin
    e_b = 4'd0;
    e_r = 3'd0;
    if (n == 7'd0) begin  // word in the FIFO, lane stalled on `pull`
      e_pc = 5'd0; e_delay = 5'd0; e_x = 16'd0; e_osr = 16'd0; e_osr_cnt = 5'd16; e_tx = 1'b1;
    end else if (n <= 7'd8) begin  // pull done, [7] delay
      e_pc = 5'd1; e_delay = 5'd8 - n[4:0]; e_x = 16'd0; e_osr = word; e_osr_cnt = 5'd0; e_tx = 1'b1;
    end else if (n <= 7'd16) begin  // start bit: set x, 7 [7]
      e_pc = 5'd2; e_delay = 5'd16 - n[4:0]; e_x = 16'd7; e_osr = word; e_osr_cnt = 5'd0; e_tx = 1'b0;
    end else if (n <= 7'd80) begin  // data bit b: out (r = 0), jmp x-- (r = 1), [6] delay
      e_b = (n - 7'd17) >> 3;
      e_r = (n - 7'd17) & 7'd7;
      e_osr = word >> (e_b + 4'd1);
      e_osr_cnt = {1'b0, e_b} + 5'd1;
      e_tx = word[e_b[2:0]];
      if (e_r == 3'd0) begin
        e_pc = 5'd3; e_delay = 5'd0; e_x = 16'd7 - e_b;
      end else begin
        e_pc = (e_b == 4'd7) ? 5'd0 : 5'd2; e_delay = 5'd7 - e_r; e_x = 16'd6 - e_b;
      end
    end else begin  // stop bit / idle: stalled on `pull` with side 1
      e_pc = 5'd0; e_delay = 5'd0; e_x = 16'hffff; e_osr = word >> 8; e_osr_cnt = 5'd8; e_tx = 1'b1;
    end
  end

  always @(*) begin
    if (t >= T_CHK) begin
      assert (pushed);
      assert (started == (n >= 7'd9 && !fall_now));
      assert (m_pc == e_pc && m_delay == e_delay && m_x == e_x);
      assert (m_osr == e_osr && m_osr_cnt == e_osr_cnt && txp == e_tx);
      assert (pin_out == {15'd0, e_tx} && pin_dir == 16'd0);
      assert (m_y == 16'd0 && m_isr == 16'd0 && m_isr_cnt == 5'd0);
      assert (!m_forced && !m_halted && !m_ewait);
      assert (m_ir == ir_exp);
      assert (m_div_acc == r_acc && r_acc < r_div);
      assert (m_div_cmp == (r_acc + 25'd256 >= r_div));
      assert (m_c0 == cint && m_c1 == cfrac && m_c2 == cfg2 && m_c3 == cfg3);
      assert (m_c4 == cfg4 && m_c5 == cfg5[10:0] && m_c6 == cfg6[4:0]);
      assert (m_c8 == FW_INIT[19:16]);
      assert (m_wp == 3'd1 && m_rp == ((n == 7'd0) ? 3'd0 : 3'd1) && m_mem0 == word);
      assert (bidx <= 4'd10);
      if (cfrac == 8'd0) assert (r_acc[7:0] == 8'd0 && bclk < bit_clk);
      // FRAC = 0: a tick every CLKDIV_INT clk, r_acc / 256 = clk since the last
      // tick, so clk since the start = (n - 9) * CLKDIV_INT + r_acc / 256
      if (started && cfrac == 8'd0) begin
        if (n < 7'd89) assert (bidx == j[6:3] && bclk == j_clk + {7'd0, r_acc[24:8]});
        else assert (bidx == 4'd10);
      end
      if (!started) assert (bidx == 4'd0 && bclk == 24'd0);
    end
  end

  // Non-vacuity (cover task, CLKDIV 1.0 so the traces stay short): start bit,
  // first data bits and a whole frame are reached for a chosen byte.
  always @(posedge clk) begin
    if (t > 10'd0) begin
      cover (fall_now && word[7:0] == 8'hA5);
      cover (started && n == 7'd18 && txp && word[7:0] == 8'hA5);
      cover (started && n == 7'd26 && !txp && word[7:0] == 8'hA5);
      cover (started && n == 7'd90 && txp && word[7:0] == 8'hA5);  // whole frame sent
    end
  end
`endif

  wire _unused = &{1'b0, pin_dir, evt_set, evt_clr, tdc_pop, fdly_we, fdly_val, halt_evt,
                   txf_full, txf_empty, rxf_full, rxf_empty, rxf_rdata, cfg_rdata[15:10], tick_q, 1'b0};

endmodule
