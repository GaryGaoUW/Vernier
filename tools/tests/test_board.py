"""Demo-board bridge (tools/vernier/board/vernier_host.py) and SerialTransport,
without hardware: the SPI engine talks to a small SPI-target emulator and the
serial line protocol runs through an in-memory pipe. The same SPI engine is run
against the RTL in test/test_host_board.py.
"""

import asyncio

import pytest

from vernier import Device, SerialTransport, TransportError
from vernier.board import vernier_host as vh


class EchoTarget:
    """SPI mode 0 target: MISO sends the previously received byte (first 0xA5).
    Watches the ui_in writes of SpiBitBang and checks mode-0 rules."""

    def __init__(self):
        self.ui = 1 << vh.CSN_BIT
        self.prev = 0xA5
        self.out_bits = []
        self.in_bits = []
        self.miso = 0
        self.frames = []
        self.low_bits_seen = set()

    def write(self, v):
        old, self.ui = self.ui, v
        self.low_bits_seen.add(v & 0x1F)
        bit = lambda x, i: (x >> i) & 1  # noqa: E731
        if bit(old, vh.CSN_BIT) and not bit(v, vh.CSN_BIT):     # frame start
            assert not bit(v, vh.SCK_BIT), "SCK must idle low (CPOL=0)"
            self.in_bits = []
            self._load()
        if not bit(v, vh.CSN_BIT):
            if not bit(old, vh.SCK_BIT) and bit(v, vh.SCK_BIT):  # rise: sample MOSI
                assert bit(old, vh.MOSI_BIT) == bit(v, vh.MOSI_BIT), "MOSI changed on the rising edge"
                self.in_bits.append(bit(v, vh.MOSI_BIT))
            if bit(old, vh.SCK_BIT) and not bit(v, vh.SCK_BIT):  # fall: shift MISO
                if len(self.in_bits) % 8 == 0:
                    b = 0
                    for x in self.in_bits[-8:]:
                        b = (b << 1) | x
                    self.prev = b
                    self._load()
                else:
                    self.miso = self.out_bits.pop(0) if self.out_bits else 0
        if bit(v, vh.CSN_BIT) and not bit(old, vh.CSN_BIT):
            self.frames.append(len(self.in_bits))

    def _load(self):
        self.out_bits = [(self.prev >> i) & 1 for i in range(7, -1, -1)]
        self.miso = self.out_bits.pop(0)

    def read(self):
        return self.miso << vh.MISO_BIT


def test_spi_engine_mode0_echo():
    tgt = EchoTarget()
    spi = vh.SpiBitBang(tgt.write, tgt.read)
    spi.idle()
    rx = spi.xfer(bytes([0x12, 0x34, 0xFF, 0x00]))
    assert rx == bytes([0xA5, 0x12, 0x34, 0xFF])
    assert tgt.frames == [32]


def test_spi_engine_keeps_low_bits():
    tgt = EchoTarget()
    spi = vh.SpiBitBang(tgt.write, tgt.read)
    spi.set_low_bits(0x15)
    spi.xfer(b"\x01")
    assert tgt.low_bits_seen == {0x15}


class Pipe:
    """In-memory stand-in for the board's USB serial port."""

    def __init__(self, spi):
        self.spi = spi
        self.replies = []

    def write(self, b):
        for line in b.decode().splitlines():
            r = vh.handle(line, self.spi)
            if r is not None:
                self.replies.append((r + "\n").encode())

    def readline(self):
        return self.replies.pop(0) if self.replies else b""


def test_serial_transport_roundtrip():
    tgt = EchoTarget()
    spi = vh.SpiBitBang(tgt.write, tgt.read)
    t = SerialTransport(Pipe(spi))
    assert t.version == vh.VERSION
    rx = asyncio.run(t.xfer(bytes([0x04, 0x00, 0x00, 0x00])))
    assert rx == bytes([0xA5, 0x04, 0x00, 0x00])


def test_serial_transport_device_layer():
    """Device builds the same bytes whatever the transport is."""
    tgt = EchoTarget()
    t = SerialTransport(Pipe(vh.SpiBitBang(tgt.write, tgt.read)))
    d = Device(t)
    asyncio.run(d.write_reg(0x01, 0x000F))
    assert tgt.frames[-1] == 32


def test_serial_transport_errors():
    t = SerialTransport(Pipe(vh.SpiBitBang(EchoTarget().write, EchoTarget().read)))
    with pytest.raises(TransportError, match="no board"):
        t.clock(50e6)
    with pytest.raises(TransportError, match="unknown command"):
        t._cmd("Z")
    with pytest.raises(TransportError, match="timeout"):
        SerialTransport(type("Dead", (), {"write": lambda s, b: None, "readline": lambda s: b""})())


def test_serve_loop():
    tgt = EchoTarget()
    spi = vh.SpiBitBang(tgt.write, tgt.read)
    lines = iter(["?\n", "X 0102\n", "U 1f\n", "Q\n", "X 00\n"])
    out = []
    vh.serve(lambda: next(lines, ""), out.append, spi)
    assert out == ["VERNIER %s\n" % vh.VERSION, "OK a501\n", "OK\n", "OK\n"]


def test_cli_commands(monkeypatch, capsys):
    """tools/vernier_cli.py end to end on the in-memory board (echo target)."""
    import importlib.util
    from pathlib import Path

    root = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location("vernier_cli", root / "tools" / "vernier_cli.py")
    cli = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(cli)
    tgt = EchoTarget()
    monkeypatch.setattr(cli, "SerialTransport",
                        lambda port: SerialTransport(Pipe(vh.SpiBitBang(tgt.write, tgt.read))))
    assert cli.main(["--port", "x", "read", "0x00", "2"]) == 0
    assert "0x00: 0x" in capsys.readouterr().out
    assert cli.main(["--port", "x", "load", str(root / "programs" / "uart_tx.vasm"), "-D", "BAUD=9600"]) == 0
    assert "loaded" in capsys.readouterr().out
    n = len(tgt.frames)
    assert cli.main(["--port", "x", "txf", "0", "0x41"]) == 0
    assert tgt.frames[n:] == [32]
