"""Byte-exact checks of the host-port protocol (docs/spec.md section 2)."""

import asyncio

import pytest

from vernier import Device, RecordingTransport, regs as R
from vernier.device import snapshot_to_taps


def run(coro):
    return asyncio.run(coro)


def dev(responses=None):
    t = RecordingTransport(responses)
    return Device(t), t


# --------------------------------------------------------------------------
# Commands
# --------------------------------------------------------------------------
def test_command_codes():
    assert (R.CMD_WRITE_IMEM, R.CMD_WRITE_REG, R.CMD_READ_REG,
            R.CMD_TXF_WRITE, R.CMD_RXF_READ, R.CMD_TDC_SNAPSHOT) == (1, 3, 4, 5, 6, 7)


def test_read_imem_removed():
    """Spec v1.5: READ_IMEM (0x02) no longer exists."""
    assert not hasattr(R, "CMD_READ_IMEM")
    assert not hasattr(Device, "read_imem")
    cmds = {v for k, v in vars(R).items() if k.startswith("CMD_")}
    assert 0x02 not in cmds


def test_imem_depth():
    assert R.IMEM_DEPTH == 32


def test_write_imem_bytes():
    d, t = dev()
    run(d.write_imem(5, [0xABCDE, 0x00001, 0xFFFFF]))
    assert t.transactions == [bytes([0x01, 0x05,
                                     0x0A, 0xBC, 0xDE,
                                     0x00, 0x00, 0x01,
                                     0x0F, 0xFF, 0xFF])]


def test_write_imem_rejects_wide_word_and_bad_addr():
    d, _ = dev()
    with pytest.raises(ValueError):
        run(d.write_imem(0, [1 << 20]))
    with pytest.raises(ValueError):
        run(d.write_imem(32, [0]))
    with pytest.raises(ValueError):
        run(d.write_imem(0, [-1]))


def test_write_imem_top_address():
    d, t = dev()
    run(d.write_imem(31, [0x12345, 0x00007]))  # second word wraps to 0 in hardware
    assert t.transactions == [bytes([0x01, 31, 0x01, 0x23, 0x45, 0x00, 0x00, 0x07])]


def test_write_reg_bytes():
    d, t = dev()
    run(d.write_reg(0x10, [0x1234, 0x00FF, 0xA500]))
    assert t.transactions == [bytes([0x03, 0x10, 0x12, 0x34, 0x00, 0xFF, 0xA5, 0x00])]
    run(d.write_reg(R.CTRL, 0x000F))
    assert t.transactions[1] == bytes([0x03, 0x01, 0x00, 0x0F])


def test_write_reg_rejects_wide_value():
    d, _ = dev()
    with pytest.raises(ValueError):
        run(d.write_reg(0x10, [0x10000]))
    with pytest.raises(ValueError):
        run(d.write_reg(0x100, [0]))


def test_read_reg_bytes_and_parse():
    d, t = dev([bytes([0, 0, 0x56, 0x01, 0x00, 0x0F])])
    assert run(d.read_reg(0x00, 2)) == [0x5601, 0x000F]
    assert t.transactions == [bytes([0x04, 0x00, 0, 0, 0, 0])]


def test_txf_write_bytes():
    d, t = dev()
    run(d.txf_write(3, [0xBEEF, 0x0102]))
    assert t.transactions == [bytes([0x05, 0x03, 0xBE, 0xEF, 0x01, 0x02])]
    with pytest.raises(ValueError):
        run(d.txf_write(4, [0]))


def test_rxf_read_bytes_and_parse():
    d, t = dev([bytes([0, 0, 0xCA, 0xFE])])
    assert run(d.rxf_read(2, 1)) == [0xCAFE]
    assert t.transactions == [bytes([0x06, 0x02, 0, 0])]


def test_tdc_snapshot_bytes_and_bit_order():
    # byte k bit j = tap 8k+j
    payload = bytes([0b0000_0001] + [0] * 46 + [0b1000_0000])
    d, t = dev([bytes(2) + payload])
    taps = run(d.tdc_snapshot(1))
    assert t.transactions == [bytes([0x07, 0x01]) + bytes(48)]
    assert len(taps) == 384
    assert taps[0] == 1 and taps[383] == 1 and sum(taps) == 2
    assert snapshot_to_taps(bytes([0b0000_0100]) + bytes(47))[2] == 1
    with pytest.raises(ValueError):
        run(d.tdc_snapshot(2))


def test_response_bytes_for_cmd_and_arg_are_dropped():
    d, _ = dev([bytes([0xFF, 0xFF, 0x12, 0x34])])
    assert run(d.read_reg(0x07)) == [0x1234]


# --------------------------------------------------------------------------
# Loader (spec 10.2)
# --------------------------------------------------------------------------
def test_load_order_and_bytes():
    img = {
        "imem": [{"addr": 1, "word": 0x00002}, {"addr": 0, "word": 0x00001},
                 {"addr": 10, "word": 0xFFFFF}],
        "regs": [{"addr": 0x10, "value": 1}, {"addr": 0x11, "value": 0x80},
                 {"addr": 0x23, "value": 0x0003}],
        "enable_mask": 0b0101,
    }
    d, t = dev()
    run(d.load(img))
    assert t.transactions == [
        bytes([0x03, 0x01, 0x00, 0x00]),                          # CTRL.EN <- 0
        bytes([0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x02]),  # IMEM 0..1 (one run)
        bytes([0x01, 0x0A, 0x0F, 0xFF, 0xFF]),                    # IMEM 10
        bytes([0x03, 0x10, 0x00, 0x01, 0x00, 0x80]),              # regs 0x10..0x11
        bytes([0x03, 0x23, 0x00, 0x03]),                          # reg 0x23
        bytes([0x03, 0x01, 0x00, 0x50]),                          # RESTART lanes 0,2
        bytes([0x03, 0x01, 0x00, 0x05]),                          # CTRL.EN <- mask
    ]


def test_load_rejects_imem_addr_out_of_range():
    """IMEM addresses >= 32 are rejected before anything is sent."""
    from vernier import ImageError
    d, t = dev()
    with pytest.raises(ImageError, match=r"imem\[1\].addr"):
        run(d.load({"imem": [{"addr": 0, "word": 1}, {"addr": 32, "word": 2}],
                    "regs": [], "enable_mask": 0}))
    assert t.transactions == []


def test_load_preserves_register_order():
    img = {"imem": [], "regs": [{"addr": 0x12, "value": 2}, {"addr": 0x10, "value": 1}],
           "enable_mask": 0}
    d, t = dev()
    run(d.load(img))
    assert t.transactions == [
        bytes([0x03, 0x01, 0x00, 0x00]),
        bytes([0x03, 0x12, 0x00, 0x02]),
        bytes([0x03, 0x10, 0x00, 0x01]),
        bytes([0x03, 0x01, 0x00, 0x00]),
    ]
