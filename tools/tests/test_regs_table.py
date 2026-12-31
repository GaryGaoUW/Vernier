"""Register table vs. docs/spec.md section 3 (v1.5)."""

from vernier import regs as R


def test_global_addresses():
    assert (R.ID, R.CTRL, R.FSTAT, R.FLAGS, R.OWNER_LO, R.OWNER_HI,
            R.EVT, R.TB, R.FDLY, R.RO) == tuple(range(10))


def test_lane_addresses():
    assert R.LANE0_CLKDIV_INT == 0x10
    assert R.LANE3_CLKDIV_INT == 0x40
    assert R.LANE1_INSTR_HI == 0x28
    assert R.LANE1_INSTR_LO == 0x29
    assert R.LANE2_X == 0x3A
    assert R.LANE2_Y == 0x3B
    assert R.lane_addr(3, "PC") == 0x47


def test_tdc_addresses():
    assert R.TDC0_TCTRL == 0x50 and R.TDC0_LAST_F == 0x55
    assert R.TDC1_TCTRL == 0x58 and R.TDC1_LAST_F == 0x5D


def test_reset_values():
    assert R.reg("ID").reg.reset == 0x5601
    assert R.reg("FSTAT").reg.reset == 0x0F00
    assert R.reg("LANE0_CLKDIV_INT").reg.reset == 1
    assert R.reg("LANE3_EXECCTRL").reg.reset == 31
    assert R.reg("TDC1_TCTRL").reg.reset == 0x0700
    assert R.reg("TDC0_WINDOW").reg.reset == 383
    assert R.reg("CTRL").reg.reset == 0


def test_masks():
    ctrl = R.reg("CTRL").reg
    assert ctrl.rw_mask == 0x000F
    assert ctrl.writable_mask == 0x3FFF
    assert ctrl.read_mask == 0x000F
    assert R.CTRL_RESTART_MASK == 0x00F0 and R.CTRL_DIV_RST_MASK == 0x2000
    assert R.reg("FDLY").reg.rw_mask == 0x81FF
    assert R.reg("FLAGS").reg.read_mask == 0x3FFF
    assert R.reg("LANE0_PINCTRL1").reg.rw_mask == 0x07FF
    assert R.reg("LANE0_INSTR_HI").reg.rw_mask == 0x000F
    assert R.reg("LANE0_INSTR_LO").reg.read_mask == 0
    assert R.reg("TDC0_TCTRL").reg.rw_mask == 0x07FF
    assert R.LANE_SHIFTCTRL_PULL_THR_MASK == 0x3E00
    # spec v1.5: START and PC are 5 bits; WRAP fields stay 6 bits (read back as written)
    assert R.reg("LANE0_START").reg.rw_mask == 0x001F
    assert R.reg("LANE0_PC").reg.read_mask == 0x031F
    assert R.LANE_PC_PC_MASK == 0x001F
    assert R.reg("LANE0_EXECCTRL").reg.rw_mask == 0xFFFF


def test_unmapped():
    assert 0x0A in R.UNMAPPED_ADDRS and 0x1C in R.UNMAPPED_ADDRS
    assert 0x56 in R.UNMAPPED_ADDRS and 0x60 in R.UNMAPPED_ADDRS
    assert 0x1B not in R.UNMAPPED_ADDRS
    assert len(R.REG_MAP) == 10 + 4 * 12 + 2 * 6


def test_fields_do_not_overlap():
    for mr in R.REG_MAP.values():
        seen = 0
        for f in mr.reg.fields:
            assert f.lsb + f.width <= 16, mr.name
            assert seen & f.mask == 0, (mr.name, f.name)
            seen |= f.mask
