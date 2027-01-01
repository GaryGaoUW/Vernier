/*
 * Copyright (c) 2026 Gary Gao
 * SPDX-License-Identifier: Apache-2.0
 *
 * Formal harness: the full top level tt_um_garygaouw_vernier (src/project.v
 * with every submodule; hand-instantiated cells from formal/cells/cells_wire.v:
 * delay lines are zero-delay wires, the ring oscillator output is free).
 * All pins are free inputs. m_* wires are connected to internals in top.sby.
 *
 * TOP_COMB (task comb): checked in EVERY state (no reset assumption, initial
 * state arbitrary, rst_n held high), so reachability does not matter:
 *   pins   §1.1: for P0-P6 and P8-P15 the pin value / uio_oe equal the owner
 *          lane's pin_out / pin_dir selected by OWNER_LO/HI (so a non-owner
 *          lane cannot affect the pin); uo_out[7] is the host MISO;
 *          uo_out[6] is the owner value when FDLY.EN = 0 (bypass) and, with
 *          the zero-delay cell model, also when FDLY.EN = 1
 *   EVT    §5.7/§3.1: next EVT = host write value if the host writes EVT this
 *          cycle, else per bit: any lane set -> 1, else any lane clear -> 0,
 *          else unchanged
 *   TDC    §6.2: channel c is popped iff its OWNER lane pops it (a non-owner
 *          lane's MOV TDCFc pops nothing); TDCc overflow sets FLAGS.TDCc_OVR;
 *          a lane halt event sets FLAGS.HALT
 *   FDLY   §7: TAP write priority host > lowest-numbered lane
 * TOP_RESET (task reset): from reset (rst_n low in the first cycle, free
 *   afterwards, so it may be asserted again at any time) with CS_N held high:
 *   uo_out, uio_out and uio_oe stay 0 forever (§1.1 "After reset").
 */

`default_nettype none

module top_fv (
    input wire       clk,
    input wire       rst_n,
    input wire [7:0] ui_in,
    input wire [7:0] uio_in,
    input wire       ena
);

  wire [7:0] uo_out, uio_out, uio_oe;

  tt_um_garygaouw_vernier dut (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

  (* keep *) wire [15:0] m_po0, m_po1, m_po2, m_po3;  // lane pin_out
  (* keep *) wire [15:0] m_pd0, m_pd1, m_pd2, m_pd3;  // lane pin_dir
  (* keep *) wire [7:0] m_es0, m_es1, m_es2, m_es3;  // lane evt_set
  (* keep *) wire [7:0] m_ec0, m_ec1, m_ec2, m_ec3;  // lane evt_clr
  (* keep *) wire [1:0] m_tp0, m_tp1, m_tp2, m_tp3;  // lane tdc_pop
  (* keep *) wire [3:0] m_fw;  // lane fdly_we
  (* keep *) wire [8:0] m_fv0, m_fv1, m_fv2, m_fv3;  // lane fdly_val
  (* keep *) wire [3:0] m_halt;  // lane halt_evt
  (* keep *) wire [1:0] m_tdc_pop, m_tdc_ovr;  // TDC channel pop input / ovr_strobe
  (* keep *) wire [10:0] m_tctrl0, m_tctrl1;
  (* keep *) wire [15:0] m_owner_lo, m_owner_hi;
  (* keep *) wire [7:0] m_evt;
  (* keep *) wire [8:0] m_fdly_tap;
  (* keep *) wire m_fdly_en, m_miso;
  (* keep *) wire m_reg_we;
  (* keep *) wire [7:0] m_reg_waddr;
  (* keep *) wire [15:0] m_reg_wdata;
  (* keep *) wire [1:0] m_fl_tdcovr;
  (* keep *) wire [3:0] m_fl_halt;
  (* keep *) wire [3:0] m_ctrl_en;
  (* keep *) wire [3:0] m_forced;  // lane forced_pend
  (* keep *) wire [2:0] m_hs0, m_hs1;  // host SCK/MOSI/CS_N synchroniser
  (* keep *) wire m_imem_we, m_txf_push, m_rxf_pop, m_rxf_unf;
  (* keep *) wire [1:0] m_rst_r;  // reset synchroniser

`ifdef FORMAL
  function po_of;  // pin_out of lane l, pin p
    input [1:0] l;
    input [3:0] p;
    case (l)
      2'd0: po_of = m_po0[p];
      2'd1: po_of = m_po1[p];
      2'd2: po_of = m_po2[p];
      default: po_of = m_po3[p];
    endcase
  endfunction
  function pd_of;
    input [1:0] l;
    input [3:0] p;
    case (l)
      2'd0: pd_of = m_pd0[p];
      2'd1: pd_of = m_pd1[p];
      2'd2: pd_of = m_pd2[p];
      default: pd_of = m_pd3[p];
    endcase
  endfunction
  function [1:0] tp_of;
    input [1:0] l;
    case (l)
      2'd0: tp_of = m_tp0;
      2'd1: tp_of = m_tp1;
      2'd2: tp_of = m_tp2;
      default: tp_of = m_tp3;
    endcase
  endfunction

  wire [31:0] owner = {m_owner_hi, m_owner_lo};
  wire [1:0] own_pop0 = tp_of(m_tctrl0[6:5]);  // pops of channel 0's owner lane
  wire [1:0] own_pop1 = tp_of(m_tctrl1[6:5]);

  reg past_valid = 1'b0;
  always @(posedge clk) past_valid <= 1'b1;

`ifdef TOP_COMB
  always @(*) assume (rst_n);

  integer p;
  always @(*) begin
    for (p = 0; p < 6; p = p + 1) assert (uo_out[p] == po_of(owner[2*p+:2], p));
    assert (uo_out[6] == po_of(owner[13:12], 4'd6));
    assert (uo_out[7] == m_miso);
    for (p = 0; p < 8; p = p + 1) begin
      assert (uio_out[p] == po_of(owner[2*(p+8)+:2], p + 8));
      assert (uio_oe[p] == pd_of(owner[2*(p+8)+:2], p + 8));
    end
    assert (m_tdc_pop[0] == own_pop0[0]);
    assert (m_tdc_pop[1] == own_pop1[1]);
  end

  wire [7:0] set_all = m_es0 | m_es1 | m_es2 | m_es3;
  wire [7:0] clr_all = m_ec0 | m_ec1 | m_ec2 | m_ec3;
  wire host_evt = m_reg_we && (m_reg_waddr == 8'h06);
  wire host_fdly = m_reg_we && (m_reg_waddr == 8'h08);
  reg [7:0] e_evt;
  integer b;
  always @(*) begin
    for (b = 0; b < 8; b = b + 1) begin
      if (host_evt) e_evt[b] = m_reg_wdata[b];
      else if (set_all[b]) e_evt[b] = 1'b1;
      else if (clr_all[b]) e_evt[b] = 1'b0;
      else e_evt[b] = m_evt[b];
    end
  end
  wire [8:0] e_tap = host_fdly ? m_reg_wdata[8:0] : m_fw[0] ? m_fv0 : m_fw[1] ? m_fv1 :
                     m_fw[2] ? m_fv2 : m_fw[3] ? m_fv3 : m_fdly_tap;

  // internal reset (reset synchroniser output) released in both cycles
  wire rstn_i = m_rst_r[1];
  always @(posedge clk) begin
    if (past_valid && $past(rstn_i) && rstn_i) begin
      assert (m_evt == $past(e_evt));
      assert (m_fdly_tap == $past(e_tap));
      if ($past(m_tdc_ovr[0])) assert (m_fl_tdcovr[0]);
      if ($past(m_tdc_ovr[1])) assert (m_fl_tdcovr[1]);
      assert ((m_fl_halt & $past(m_halt)) == $past(m_halt));
    end
  end

  // Non-vacuity (arbitrary start state): same-cycle conflicts do occur.
  always @(posedge clk) begin
    if (past_valid && $past(rstn_i) && rstn_i) begin
      cover ($past(set_all[3] && clr_all[3] && !host_evt) && m_evt[3]);
      cover ($past(m_es1[2] && m_ec2[2] && host_evt && !m_reg_wdata[2]) && !m_evt[2]);
      cover ($past(m_tp2[0] && m_tctrl0[6:5] != 2'd2) && !m_tdc_pop[0]);
      cover (m_po1[3] != m_po0[3] && owner[7:6] == 2'd1 && uo_out[3] == m_po1[3]);
      cover (m_fdly_en && uo_out[6]);
      cover ($past(m_fw[1] && m_fw[2] && !host_fdly) && m_fdly_tap != $past(m_fv2));
    end
  end
`endif

`ifdef TOP_RESET
  always @(*) if (!past_valid) assume (!rst_n);
  always @(*) assume (ui_in[5]);  // CS_N high: the host never talks

  // Helper invariants: the host port stays idle, so nothing is ever written.
  wire host_idle = (m_hs0[0] && m_hs1[0]) || (m_hs0[0] && m_hs1 == 3'b000) ||
                   (m_hs0 == 3'b000 && m_hs1 == 3'b000);
  always @(*) begin
    if (past_valid) begin
      assert (uo_out == 8'h00);
      assert (uio_out == 8'h00);
      assert (uio_oe == 8'h00);
      assert (host_idle);
      assert (!m_reg_we && !m_imem_we && !m_txf_push && !m_rxf_pop && !m_rxf_unf);
      assert (m_ctrl_en == 4'h0 && m_forced == 4'h0);
      assert (!m_fdly_en);
      assert (m_po0 == 16'h0 && m_po1 == 16'h0 && m_po2 == 16'h0 && m_po3 == 16'h0);
      assert (m_pd0 == 16'h0 && m_pd1 == 16'h0 && m_pd2 == 16'h0 && m_pd3 == 16'h0);
    end
  end
  always @(posedge clk) begin
    if (past_valid) begin
      // reset released, SCK toggling while CS_N is high
      cover (m_rst_r == 2'b11 && ui_in[7] && !$past(ui_in[7]) && $past(m_rst_r == 2'b11));
    end
  end
`endif
`endif

  wire _unused = &{1'b0, m_rst_r, m_halt, m_fl_halt, m_forced, m_ctrl_en, 1'b0};

endmodule
