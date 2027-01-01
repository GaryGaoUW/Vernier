"""Transports for the Vernier host port (docs/spec.md sections 2 and 10.3).

A transport performs one full-duplex SPI transaction (one CS_N assertion,
SPI mode 0, MSB first) and returns the bytes clocked in on MISO.
"""

from __future__ import annotations

import abc
from typing import List, Optional, Sequence, Tuple


class TransportError(RuntimeError):
    pass


class Transport(abc.ABC):
    """Abstract host-port transport."""

    @abc.abstractmethod
    async def xfer(self, tx: bytes) -> bytes:
        """Send ``tx`` in one CS_N assertion; return the same number of bytes read."""


class RecordingTransport(Transport):
    """Test double: records every transaction and replies from a queue.

    ``responses`` items are bytes objects (padded/truncated to the tx length)
    or callables ``f(tx) -> bytes``. When the queue is empty, zeros are returned.
    """

    def __init__(self, responses: Optional[Sequence] = None):
        self.transactions: List[bytes] = []
        self._responses = list(responses or [])

    def queue(self, resp) -> None:
        self._responses.append(resp)

    async def xfer(self, tx: bytes) -> bytes:
        tx = bytes(tx)
        self.transactions.append(tx)
        if self._responses:
            r = self._responses.pop(0)
            r = r(tx) if callable(r) else bytes(r)
        else:
            r = b""
        r = r[: len(tx)]
        return r + bytes(len(tx) - len(r))


# Bit positions in ui_in / uo_out (spec 2)
SCK_BIT = 7
MOSI_BIT = 6
CSN_BIT = 5
MISO_BIT = 7


class CocotbTransport(Transport):
    """Bit-banged SPI master driving the DUT pins from cocotb.

    Only ``ui_in[7]`` (SCK), ``ui_in[6]`` (MOSI) and ``ui_in[5]`` (CS_N) are
    touched, via read-modify-write of ``ui_in``; the other bits keep whatever
    tests or bus models drive. MISO (``uo_out[7]``) is sampled on the SCK rising
    edge (i.e. immediately before SCK is raised).

    Timing (all in ns):
        sck_half_period_ns  SCK high and low time. Default 100 ns = f_clk/10 at 50 MHz.
        cs_setup_ns         CS_N low -> first SCK rise (default: one half period)
        cs_hold_ns          last SCK fall -> CS_N high (default: one half period)
        cs_high_ns          CS_N high time after the transaction (default: one half period)

    ``enforce_limit`` (default True) rejects SCK faster than f_clk/10 (spec 2).
    ``strict_x`` (default True) raises if MISO is X/Z when sampled.
    """

    def __init__(
        self,
        dut,
        sck_half_period_ns: float = 100,
        clk_period_ns: float = 20,
        cs_setup_ns: Optional[float] = None,
        cs_hold_ns: Optional[float] = None,
        cs_high_ns: Optional[float] = None,
        enforce_limit: bool = True,
        strict_x: bool = True,
    ):
        self.dut = dut
        self.clk_period_ns = clk_period_ns
        self.enforce_limit = enforce_limit
        self.strict_x = strict_x
        self.set_timing(sck_half_period_ns, cs_setup_ns, cs_hold_ns, cs_high_ns)

    # ------------------------------------------------------------------
    def set_timing(self, sck_half_period_ns, cs_setup_ns=None, cs_hold_ns=None, cs_high_ns=None):
        if self.enforce_limit and 2 * sck_half_period_ns < 10 * self.clk_period_ns:
            raise TransportError(
                f"SCK period {2 * sck_half_period_ns} ns is faster than f_clk/10 "
                f"(min {10 * self.clk_period_ns} ns); pass enforce_limit=False to allow"
            )
        self.half = sck_half_period_ns
        self.cs_setup = sck_half_period_ns if cs_setup_ns is None else cs_setup_ns
        self.cs_hold = sck_half_period_ns if cs_hold_ns is None else cs_hold_ns
        self.cs_high = sck_half_period_ns if cs_high_ns is None else cs_high_ns

    # ------------------------------------------------------------------
    def _set_bits(self, **bits) -> None:
        """Read-modify-write the host bits of ui_in. bits: sck/mosi/csn -> 0/1."""
        from cocotb.types import LogicArray

        cur = self.dut.ui_in.value
        v = LogicArray(cur)  # copy; keeps X/Z on bits we do not own
        pos = {"sck": SCK_BIT, "mosi": MOSI_BIT, "csn": CSN_BIT}
        for name, b in bits.items():
            v[pos[name]] = 1 if b else 0
        self.dut.ui_in.value = v

    def _miso(self) -> int:
        bit = self.dut.uo_out.value[MISO_BIT]
        s = str(bit)
        if s not in ("0", "1"):
            if self.strict_x:
                raise TransportError(f"MISO (uo_out[7]) is {s} when sampled")
            return 0
        return int(s)

    async def idle(self) -> None:
        """Drive the idle state: CS_N high, SCK low, MOSI low."""
        self._set_bits(csn=1, sck=0, mosi=0)

    async def xfer(self, tx: bytes) -> bytes:
        bits = []
        for byte in bytes(tx):
            for i in range(7, -1, -1):
                bits.append((byte >> i) & 1)
        rx_bits = await self.xfer_bits(bits)
        out = bytearray()
        for k in range(0, len(rx_bits) - len(rx_bits) % 8, 8):
            b = 0
            for bit in rx_bits[k:k + 8]:
                b = (b << 1) | bit
            out.append(b)
        return bytes(out)

    async def xfer_bits(self, bits: Sequence[int]) -> List[int]:
        """One CS_N assertion clocking an arbitrary number of bits (for abort tests)."""
        from cocotb.triggers import Timer

        # Note: all pin changes of one instant go into a single ui_in write;
        # two read-modify-writes in the same timestep would lose the first one.
        bits = [1 if b else 0 for b in bits]
        rx: List[int] = []
        self._set_bits(csn=0, sck=0, mosi=bits[0] if bits else 0)
        await Timer(self.cs_setup, unit="ns")
        for i in range(len(bits)):
            rx.append(self._miso())  # sample at the rising edge
            self._set_bits(sck=1)
            await Timer(self.half, unit="ns")
            last = i + 1 == len(bits)
            # falling edge; MOSI changes together with it (mode 0)
            self._set_bits(sck=0, mosi=0 if last else bits[i + 1])
            await Timer(self.cs_hold if last else self.half, unit="ns")
        if not bits:
            await Timer(self.cs_hold, unit="ns")
        self._set_bits(csn=1, sck=0, mosi=0)
        await Timer(self.cs_high, unit="ns")
        return rx


class SerialTransport(Transport):
    """Host port through the TT demo board (tools/vernier/board/vernier_host.py).

    The board bit-bangs the SPI port and speaks a line protocol on its USB
    serial port. ``port`` is a device name (needs pyserial) or any object with
    ``write(bytes)`` and ``readline() -> bytes`` (tests use an in-memory pipe).
    Blocking I/O inside the coroutine; meant for scripts, not event loops that
    must stay responsive.
    """

    def __init__(self, port, baudrate: int = 115200, timeout: float = 5.0):
        if isinstance(port, str):
            import serial  # pyserial

            self.io = serial.Serial(port, baudrate=baudrate, timeout=timeout)
        else:
            self.io = port
        self.version = self._cmd("?", expect="VERNIER")

    def _cmd(self, line: str, expect: str = "OK") -> str:
        self.io.write((line + "\n").encode())
        while True:
            raw = self.io.readline()
            if not raw:
                raise TransportError(f"no reply to {line.split(' ')[0]!r} (timeout)")
            reply = raw.decode(errors="replace").strip()
            if reply.startswith("ERR"):
                raise TransportError(f"board: {reply[4:]}")
            if reply.startswith(expect):
                return reply[len(expect):].strip()
            # anything else (boot log, REPL echo) is skipped

    async def xfer(self, tx: bytes) -> bytes:
        rx = bytes.fromhex(self._cmd("X " + bytes(tx).hex()))
        if len(rx) != len(tx):
            raise TransportError(f"board returned {len(rx)} bytes for {len(tx)}")
        return rx

    # board extras ----------------------------------------------------------
    def clock(self, hz: float) -> None:
        self._cmd(f"C {int(hz)}")

    def reset(self) -> None:
        self._cmd("R")

    def set_inputs(self, value: int) -> None:
        """ui_in[4:0] (lane inputs P0-P4)."""
        self._cmd(f"U {value & 0x1F:02x}")

    def pins(self) -> Tuple[int, int]:
        """(uo_out, uio_in) as read by the board."""
        uo, uio = self._cmd("P").split()
        return int(uo, 16), int(uio, 16)
