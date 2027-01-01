/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal harness: one vn_lane (src/vn_lane.v) with every input free:
 * IMEM read data (any program, even changing every cycle), pins, TB, EVT,
 * TDC words, host FIFO pushes/pops, configuration writes, EN, RESTART,
 * DIV_RST, FCLR. The only assumption is the one the top level guarantees:
 * RESTART / DIV_RST / FCLR (CTRL writes) never coincide with a lane
 * configuration write (one host register write per cycle).
 *
 * A reference decoder written from docs/spec.md §4-§5 and §12 (r_*) computes
 * legality, the stall condition, side-set and the divider tick from the
 * lane's architectural state (m_*, connected by `connect -set` in lane.sby).
 * Checked (transition properties, proven for every state satisfying the
 * invariants):
 *   divider   tick == (div_acc + 256 >= DIV); div_acc update (§4.2, RESTART/DIV_RST)
 *   prefetch  pc is the address fetched last cycle; ir is that IMEM word or
 *             the forced instruction {INSTR_HI, INSTR_LO} (§5.9, §12)
 *   illegal   (ops 9-15 and every illegal sub-encoding): halted set, no change
 *             to PC / X / Y / ISR / OSR / counters / delay / pins / EVT / FIFOs /
 *             TDC / FDLY, no side-set
 *   stall     WAIT, IN autopush full, OUT autopull empty, PUSH/PULL block,
 *             EVT set-wait: nothing changes except the side-set pins and, for
 *             the first EVT set-wait attempt, EVT[idx] set + hidden bit;
 *             PC.stalled set. A forced instruction that would stall has no
 *             effect at all (no side-set).
 *   RESTART   exactly the §4.3 state, X/Y/pins kept, and it overrides any
 *             same-cycle execution (no side effects)
 *   EN = 0    freezes the lane (no state change, no side effects); halted
 *             lanes and delay ticks likewise (delay decrements)
 *   commit    PC.stalled cleared; delay loaded; next PC rule (§4.4) for every
 *             non-PC-writing instruction and for JMP (condition per §5.1,
 *             X/Y post-decrement); EVT set/clear outputs exactly as §5.2/§5.7
 *             (WAIT evt pol=1 completion is a clear); TDC pop only by a
 *             committed MOV from TDCF0/1 and X receives the TDCF word; FIFO
 *             push/pop only by committed instructions
 * Optional checks (separate expected-fail tasks, see formal/README.md):
 *   LANE_EWAIT     §12: a forced PC write clears the EVT set-wait hidden bit
 *   LANE_HALTFLAG  §5.8: every executed illegal instruction raises FLAGS.HALT
 */

`default_nettype none

module lane_fv (
    input wire        clk,
    input wire        rst_n,
    input wire        en,
    input wire        restart,
    input wire        div_rst,
    input wire        fclr,
    input wire        cfg_we,
    input wire [ 3:0] cfg_waddr,
    input wire [15:0] cfg_wdata,
    input wire [ 3:0] cfg_raddr,
    input wire [19:0] imem_data,
    input wire [15:0] pins_in,
    input wire [15:0] tb,
    input wire [ 7:0] evt,
    input wire [ 1:0] tdc_valid,
    input wire [15:0] tdc_coarse0,
    input wire [15:0] tdc_coarse1,
    input wire [15:0] tdc_fine0,
    input wire [15:0] tdc_fine1,
    input wire        txf_push,
    input wire [15:0] txf_wdata,
    input wire        rxf_pop
);

  wire [15:0] cfg_rdata;
  wire [ 4:0] imem_addr;
  wire [7:0] evt_set, evt_clr;
  wire [1:0] tdc_pop;
  wire fdly_we;
  wire [8:0] fdly_val;
  wire [15:0] pin_out, pin_dir;
  wire halt_evt;
  wire txf_full, txf_empty, rxf_full, rxf_empty;
  wire [15:0] rxf_rdata;

  vn_lane #(
      .PCW(5)
  ) dut (
      .clk        (clk),
      .rst_n      (rst_n),
      .en         (en),
      .restart    (restart),
      .div_rst    (div_rst),
      .fclr       (fclr),
      .cfg_we     (cfg_we),
      .cfg_waddr  (cfg_waddr),
      .cfg_wdata  (cfg_wdata),
      .cfg_raddr  (cfg_raddr),
      .cfg_rdata  (cfg_rdata),
      .imem_addr  (imem_addr),
      .imem_data  (imem_data),
      .pins_in    (pins_in),
      .tb         (tb),
      .evt        (evt),
      .evt_set    (evt_set),
      .evt_clr    (evt_clr),
      .tdc_valid  (tdc_valid),
      .tdc_coarse0(tdc_coarse0),
      .tdc_coarse1(tdc_coarse1),
      .tdc_fine0  (tdc_fine0),
      .tdc_fine1  (tdc_fine1),
      .tdc_pop    (tdc_pop),
      .fdly_we    (fdly_we),
      .fdly_val   (fdly_val),
      .pin_out    (pin_out),
      .pin_dir    (pin_dir),
      .halt_evt   (halt_evt),
      .txf_push   (txf_push),
      .txf_wdata  (txf_wdata),
      .txf_full   (txf_full),
      .txf_empty  (txf_empty),
      .rxf_pop    (rxf_pop),
      .rxf_rdata  (rxf_rdata),
      .rxf_full   (rxf_full),
      .rxf_empty  (rxf_empty)
  );

  // DUT internals (connect -set in lane.sby)
  (* keep *) wire [4:0] m_pc, m_start_pc;
  (* keep *) wire [15:0] m_x, m_y, m_isr, m_osr;
  (* keep *) wire [4:0] m_isr_cnt, m_osr_cnt, m_delay;
  (* keep *) wire [24:0] m_div_acc;
  (* keep *) wire m_div_cmp, m_halted, m_stalled, m_ewait, m_forced;
  (* keep *) wire [19:0] m_ir;
  (* keep *) wire [15:0] m_cint, m_execctrl, m_shiftctrl, m_pinctrl0;
  (* keep *) wire [7:0] m_cfrac;
  (* keep *) wire [10:0] m_pinctrl1;
  (* keep *) wire [3:0] m_instr_hi;
  (* keep *) wire m_tx_pop, m_rx_push;
  (* keep *) wire [15:0] m_tx_data;

`ifdef FORMAL
  reg past_valid = 1'b0;
  always @(posedge clk) past_valid <= 1'b1;
  always @(*) if (!past_valid) assume (!rst_n);
  always @(*) if (past_valid) assume (rst_n);
  // one host register write per cycle: CTRL pulses never meet a lane cfg write
  always @(*) assume (!(cfg_we && (restart || div_rst || fclr)));

  // ---------------------------------------------------------------------------
  // Reference decoder (docs/spec.md)
  // ---------------------------------------------------------------------------
  function [4:0] r_thr;  // PUSH_THR / PULL_THR: 0 or > 16 means 16
    input [4:0] v;
    r_thr = (v == 5'd0 || v > 5'd16) ? 5'd16 : v;
  endfunction

  wire [19:0] w = m_ir;
  wire [3:0] op = w[19:16];
  wire [2:0] f3 = w[10:8];
  wire [4:0] f5 = w[4:0];
  wire [4:0] nb = r_thr(f5);  // bit count: 0 or > 16 means 16
  wire [4:0] push_thr = r_thr(m_shiftctrl[8:4]);
  wire [4:0] pull_thr = r_thr(m_shiftctrl[13:9]);
  wire autopush = m_shiftctrl[0];
  wire autopull = m_shiftctrl[1];
  wire side_en = m_shiftctrl[14];
  wire side_pindir = m_shiftctrl[15];
  wire [3:0] in_base = m_pinctrl1[3:0];
  wire [3:0] side_base = m_pinctrl1[7:4];
  wire [2:0] side_cnt = (m_pinctrl1[10:8] > 3'd5) ? 3'd5 : m_pinctrl1[10:8];
  wire [4:0] wrap_top = m_execctrl[4:0];
  wire [4:0] wrap_bottom = m_execctrl[10:6];
  wire [3:0] jmp_pin = m_execctrl[15:12];

  // §4.2 divider
  wire [24:0] r_div = {(m_cint == 16'd0) ? 17'h10000 : {1'b0, m_cint}, m_cfrac};
  wire r_tick_cmp = ({1'b0, m_div_acc} + 26'd256) >= {1'b0, r_div};
  wire r_tick = en && r_tick_cmp;

  wire r_forced = m_forced;
  wire r_exec_norm = !r_forced && r_tick && !m_halted && (m_delay == 5'd0);
  wire r_dec = !r_forced && r_tick && !m_halted && (m_delay != 5'd0);
  wire r_exec = r_forced || r_exec_norm;

  // §5 legality
  reg r_illegal;
  always @(*) begin
    case (op)
      4'd0, 4'd3, 4'd4, 4'd6: r_illegal = 1'b0;
      4'd1: r_illegal = (w[9:7] >= 3'd5);
      4'd2: r_illegal = (f3 == 3'd5);
      4'd5: r_illegal = (f5 >= 5'd13) || (w[7:6] == 2'd3) || (f3 == 3'd7);
      4'd7: r_illegal = (f3 == 3'd3) || (f3 >= 3'd5);
      4'd8: r_illegal = (f3 >= 3'd6);
      default: r_illegal = 1'b1;
    endcase
  end
  wire r_legal = !r_illegal;

  // §5.2 WAIT condition
  wire [3:0] in_idx = in_base + w[3:0];
  wire [15:0] tdiff = tb - m_x;
  reg r_wait_ok;
  always @(*) begin
    case (w[9:7])
      3'd0: r_wait_ok = (pins_in[w[3:0]] == w[10]);
      3'd1: r_wait_ok = (pins_in[in_idx] == w[10]);
      3'd2: r_wait_ok = (evt[w[2:0]] == w[10]);
      3'd3: r_wait_ok = (tdc_valid[w[0]] == w[10]);
      default: r_wait_ok = !tdiff[15];
    endcase
  end

  // stall conditions (§5.2-§5.7)
  wire [5:0] isr_sum = {1'b0, m_isr_cnt} + {1'b0, nb};
  wire [4:0] isr_new = (isr_sum > 6'd16) ? 5'd16 : isr_sum[4:0];
  wire is_evt_setwait = (op == 4'd6) && !w[10] && w[9];
  wire evt_first = is_evt_setwait && !m_ewait;  // first attempt (normal execution)
  reg r_stall;
  always @(*) begin
    case (op)
      4'd1: r_stall = !r_wait_ok;
      4'd2: r_stall = autopush && (isr_new >= push_thr) && rxf_full;
      4'd3: r_stall = autopull && (m_osr_cnt >= pull_thr) && txf_empty;
      4'd4:
      if (!w[10]) r_stall = !(w[9] && m_isr_cnt < push_thr) && rxf_full && w[8];
      else r_stall = !(w[9] && m_osr_cnt < pull_thr) && txf_empty && w[8];
      4'd6: r_stall = is_evt_setwait && (r_forced || !m_ewait || evt[w[2:0]]);
      default: r_stall = 1'b0;
    endcase
  end
  wire r_commit = r_exec && r_legal && !r_stall && !restart;

  // §4.5 side-set
  wire [4:0] sdf = w[15:11];
  wire [4:0] side_field = sdf >> (3'd5 - side_cnt);
  wire [4:0] dly_field = sdf & ((5'd1 << (3'd5 - side_cnt)) - 5'd1);
  wire side_has_en = side_en && (side_cnt != 3'd0);
  wire side_en_bit = side_field[side_cnt-3'd1];
  wire side_valid = (side_cnt != 3'd0) && (!side_has_en || side_en_bit);
  wire [2:0] side_nd = side_has_en ? side_cnt - 3'd1 : side_cnt;
  reg [15:0] side_mask, side_val;
  integer si;
  always @(*) begin
    side_mask = 16'h0000;
    side_val  = 16'h0000;
    for (si = 0; si < 5; si = si + 1) begin
      if (si < side_nd) begin
        side_mask[(side_base+si)%16] = 1'b1;
        side_val[(side_base+si)%16]  = side_field[si];
      end
    end
  end
  wire [15:0] po_side = (side_valid && !side_pindir) ? ((pin_out & ~side_mask) | side_val) : pin_out;
  wire [15:0] pd_side = (side_valid && side_pindir) ? ((pin_dir & ~side_mask) | side_val) : pin_dir;

  // §5.1 JMP condition and PC writes
  reg r_jcond;
  always @(*) begin
    case (f3)
      3'd0: r_jcond = 1'b1;
      3'd1: r_jcond = (m_x == 16'd0);
      3'd2: r_jcond = (m_x != 16'd0);
      3'd3: r_jcond = (m_y == 16'd0);
      3'd4: r_jcond = (m_y != 16'd0);
      3'd5: r_jcond = (m_x != m_y);
      3'd6: r_jcond = pins_in[jmp_pin];
      default: r_jcond = (m_osr_cnt < pull_thr);
    endcase
  end
  wire r_pc_write = ((op == 4'd0) && r_jcond) || ((op == 4'd3) && (f3 == 3'd5)) ||
                    ((op == 4'd5) && (f3 == 3'd4));
  wire [4:0] r_seq_pc = (m_pc == wrap_top) ? wrap_bottom : m_pc + 5'd1;

  // expected EVT outputs (§5.2, §5.7)
  wire wait_evt_clr = (op == 4'd1) && (w[9:7] == 3'd2) && w[10];
  wire [7:0] e_evt_clr = (r_commit && (((op == 4'd6) && w[10]) || wait_evt_clr)) ?
                         (8'd1 << w[2:0]) : 8'h00;
  wire e_set_now = (r_commit && (op == 4'd6) && !w[10] && !w[9]) ||
                   (r_exec_norm && r_legal && evt_first && !restart);
  wire [7:0] e_evt_set = e_set_now ? (8'd1 << w[2:0]) : 8'h00;
  wire [1:0] e_tdc_pop = (r_commit && op == 4'd5) ? {f5 == 5'd11, f5 == 5'd9} : 2'b00;

  wire no_fx = !m_tx_pop && !m_rx_push && (tdc_pop == 2'b00) && !fdly_we &&
               (evt_clr == 8'h00) && (evt_set == 8'h00);

  // state that no stall / freeze may change (except pins, handled separately)
  wire [84:0] arch = {m_pc, m_x, m_y, m_isr, m_osr, m_isr_cnt, m_osr_cnt, m_delay, m_halted};

  // ---------------------------------------------------------------------------
  // Properties
  // ---------------------------------------------------------------------------
  always @(*) begin
    if (past_valid && rst_n) begin
      assert (m_isr_cnt <= 5'd16 && m_osr_cnt <= 5'd16);
      assert (m_div_cmp == r_tick_cmp);
      assert (evt_clr == e_evt_clr);
      assert (evt_set == e_evt_set);
      assert (tdc_pop == e_tdc_pop);
      if (m_tx_pop || m_rx_push || fdly_we) assert (r_commit);
      if (restart) assert (no_fx);
    end
  end

  always @(posedge clk) begin
    if (past_valid && $past(rst_n)) begin
      // divider (§4.2) and prefetch (§12)
      if ($past(div_rst || restart)) assert (m_div_acc == 25'd0);
      else if ($past(!en)) assert (m_div_acc == $past(m_div_acc));
      else if ($past(r_tick_cmp)) assert (m_div_acc == $past(m_div_acc + 25'd256 - r_div));
      else assert (m_div_acc == $past(m_div_acc + 25'd256));
      assert (m_pc == $past(imem_addr));
      assert (m_forced == $past(cfg_we && cfg_waddr == 4'h9));
      if (m_forced) assert (m_ir == $past({m_instr_hi, cfg_wdata}));
      else assert (m_ir == $past(imem_data));

      // RESTART (§4.3)
      if ($past(restart)) begin
        assert (m_pc == $past(m_start_pc));
        assert (m_isr == 16'd0 && m_isr_cnt == 5'd0);
        assert (m_osr == 16'd0 && m_osr_cnt == 5'd16);
        assert (m_delay == 5'd0 && !m_halted && !m_stalled && !m_ewait);
        assert (m_x == $past(m_x) && m_y == $past(m_y));
        assert (pin_out == $past(pin_out) && pin_dir == $past(pin_dir));
      end

      // EN = 0 / halted: frozen (div_acc is checked above)
      if ($past((!en || m_halted) && !r_forced && !restart)) begin
        assert (arch == $past(arch));
        assert (m_stalled == $past(m_stalled) && m_ewait == $past(m_ewait));
        assert (pin_out == $past(pin_out) && pin_dir == $past(pin_dir));
        assert ($past(no_fx));
      end

      // delay tick: only the delay counter moves
      if ($past(r_dec && !restart)) begin
        assert (m_delay == $past(m_delay - 5'd1));
        assert ({m_pc, m_x, m_y, m_isr, m_osr, m_isr_cnt, m_osr_cnt, m_halted} ==
                $past({m_pc, m_x, m_y, m_isr, m_osr, m_isr_cnt, m_osr_cnt, m_halted}));
        assert (m_stalled == $past(m_stalled) && m_ewait == $past(m_ewait));
        assert (pin_out == $past(pin_out) && pin_dir == $past(pin_dir));
        assert ($past(no_fx));
      end

      // a forced instruction never decrements the delay counter (§5.9)
      if ($past(r_forced && !restart)) begin
        assert (m_delay == $past(m_delay));
        assert (m_stalled == $past(m_stalled));
      end

      // illegal encoding (§5.8)
      if ($past(r_exec && r_illegal && !restart)) begin
        assert (m_halted);
        assert ({m_pc, m_x, m_y, m_isr, m_osr, m_isr_cnt, m_osr_cnt, m_delay} ==
                $past({m_pc, m_x, m_y, m_isr, m_osr, m_isr_cnt, m_osr_cnt, m_delay}));
        assert (m_stalled == $past(m_stalled) && m_ewait == $past(m_ewait));
        assert (pin_out == $past(pin_out) && pin_dir == $past(pin_dir));
        assert ($past(no_fx));
        if ($past(!m_halted)) assert (halt_evt);
`ifdef LANE_HALTFLAG
        assert (halt_evt);
`endif
      end
      if (halt_evt) assert ($past(r_exec && r_illegal && !restart && !m_halted));

      // stall, normal execution (§4.3): only side-set (+ EVT set-wait phase 1)
      if ($past(r_exec_norm && r_legal && r_stall && !restart)) begin
        assert (arch == $past(arch));
        assert (m_stalled);
        assert (m_ewait == $past(m_ewait || evt_first));
        assert (pin_out == $past(po_side) && pin_dir == $past(pd_side));
        assert ($past(!m_tx_pop && !m_rx_push && tdc_pop == 2'b00 && !fdly_we && evt_clr == 8'h00));
      end

      // stall, forced instruction (§5.9, §12): discarded, no side-set
      if ($past(r_forced && r_legal && r_stall && !restart)) begin
        assert (arch == $past(arch));
        assert (m_stalled == $past(m_stalled) && m_ewait == $past(m_ewait));
        assert (pin_out == $past(pin_out) && pin_dir == $past(pin_dir));
        assert ($past(no_fx));
      end

      // commit
      if ($past(r_commit)) begin
        assert (!m_halted || $past(m_halted));
        if ($past(r_exec_norm)) begin
          assert (!m_stalled);
          assert (m_delay == $past(dly_field));
          if ($past(!r_pc_write && op != 4'd0)) assert (m_pc == $past(r_seq_pc));
        end else begin
          assert (m_stalled == $past(m_stalled));
          if ($past(!r_pc_write && op != 4'd0)) assert (m_pc == $past(m_pc));
        end
        if ($past(op == 4'd0)) begin
          if ($past(r_jcond)) assert (m_pc == $past(w[4:0]));
          else if ($past(r_exec_norm)) assert (m_pc == $past(r_seq_pc));
          else assert (m_pc == $past(m_pc));
          if ($past(f3 == 3'd2)) assert (m_x == $past(m_x - 16'd1));
          if ($past(f3 == 3'd4)) assert (m_y == $past(m_y - 16'd1));
        end
        // MOV X, TDCFc returns the TDC word (owner or not)
        if ($past(op == 4'd5 && f3 == 3'd1 && w[7:6] == 2'd0 && f5 == 5'd9))
          assert (m_x == $past(tdc_fine0));
        if ($past(op == 4'd5 && f3 == 3'd1 && w[7:6] == 2'd0 && f5 == 5'd11))
          assert (m_x == $past(tdc_fine1));
`ifdef LANE_EWAIT
        // §12: the EVT set-wait hidden bit is cleared by a PC write. Checked
        // for forced instructions (the host's way to move a lane stuck in
        // `evt set wait`); a normal PC write with the bit set needs the host
        // to rewrite the IMEM word under a stalled lane.
        if ($past(r_forced && r_pc_write)) assert (!m_ewait);
`endif
      end
    end
  end

  // ---------------------------------------------------------------------------
  // Non-vacuity (cover task, from reset)
  // ---------------------------------------------------------------------------
  wire c_norm = r_exec_norm && !restart;
  always @(posedge clk) begin
    if (past_valid && rst_n) begin
      cover (c_norm && r_commit && op == 4'd0);
      cover (c_norm && r_commit && op == 4'd1);
      cover (c_norm && r_commit && op == 4'd2);
      cover (c_norm && r_commit && op == 4'd3);
      cover (c_norm && r_commit && op == 4'd4);
      cover (c_norm && r_commit && op == 4'd5);
      cover (c_norm && r_commit && op == 4'd6);
      cover (c_norm && r_commit && op == 4'd7);
      cover (c_norm && r_commit && op == 4'd8);
      cover (c_norm && r_legal && r_stall && op == 4'd1);  // WAIT
      cover (c_norm && r_legal && r_stall && op == 4'd2);  // IN, autopush, RX full
      cover (c_norm && r_legal && r_stall && op == 4'd3);  // OUT, autopull, TX empty
      cover (c_norm && r_legal && r_stall && op == 4'd4 && !w[10]);  // PUSH block
      cover (c_norm && r_legal && r_stall && op == 4'd4 && w[10]);  // PULL block
      cover (c_norm && r_legal && r_stall && evt_first);  // EVT set-wait, phase 1
      cover (c_norm && r_legal && r_stall && is_evt_setwait && m_ewait);  // phase 2
      cover (c_norm && r_legal && r_stall && side_valid && side_mask != 16'h0000);
      cover (c_norm && r_illegal);
      cover (r_forced && r_commit && r_pc_write);
      cover (r_forced && r_legal && r_stall && !restart);
      cover (restart && r_exec_norm && r_legal && !r_stall);
      cover (r_dec && !restart);
      cover (m_tx_pop && txf_push);
      cover (r_forced && r_commit && r_pc_write && m_ewait);
    end
  end
`endif

  wire _unused = &{1'b0, cfg_rdata, fdly_val, rxf_rdata, txf_full, rxf_empty, tdc_coarse0,
                   tdc_coarse1, m_tx_data, 1'b0};

endmodule
