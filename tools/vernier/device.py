"""High-level host-port access (docs/spec.md sections 2 and 10)."""

from __future__ import annotations

from typing import Iterable, List, Sequence, Tuple

from . import regs as R
from .image import Image, as_image
from .transport import Transport


def _check_range(name: str, v: int, lo: int, hi: int) -> int:
    if isinstance(v, bool) or not isinstance(v, int) or not lo <= v <= hi:
        raise ValueError(f"{name}={v!r} outside {lo}..{hi}")
    return v


def _be16(words: Iterable[int]) -> bytes:
    out = bytearray()
    for w in words:
        _check_range("word", w, 0, 0xFFFF)
        out += bytes(((w >> 8) & 0xFF, w & 0xFF))
    return bytes(out)


def _unbe16(b: bytes) -> List[int]:
    return [(b[i] << 8) | b[i + 1] for i in range(0, len(b) - 1, 2)]


def _runs(pairs: Sequence[Tuple[int, int]], wrap: int) -> List[Tuple[int, List[int]]]:
    """Group (addr, value) pairs into runs of consecutive addresses (order preserved)."""
    runs: List[Tuple[int, List[int]]] = []
    for a, v in pairs:
        if runs:
            start, vals = runs[-1]
            if (start + len(vals)) % wrap == a:
                vals.append(v)
                continue
        runs.append((a, [v]))
    return runs


class Device:
    """Vernier host-port driver. All methods are coroutines."""

    def __init__(self, transport: Transport, check_header: bool = False):
        """``check_header``: raise if MISO is not 0 during the CMD and ARG bytes
        (spec 2). Useful in simulation."""
        self.t = transport
        self.check_header = check_header
        self.last_rx = b""

    # ---- raw -----------------------------------------------------------
    async def transaction(self, cmd: int, arg: int, data: bytes = b"", nread: int = 0) -> bytes:
        """CMD, ARG, then ``data`` followed by ``nread`` zero bytes. Returns the
        bytes received after CMD/ARG."""
        _check_range("cmd", cmd, 0, 0xFF)
        _check_range("arg", arg, 0, 0xFF)
        rx = await self.t.xfer(bytes((cmd, arg)) + bytes(data) + bytes(nread))
        self.last_rx = rx
        if self.check_header and rx[:2] != bytes(2):
            raise AssertionError(
                f"MISO not 0 during CMD/ARG bytes (cmd=0x{cmd:02X}): got {rx[:2].hex()}")
        return rx[2:]

    # ---- IMEM ----------------------------------------------------------
    async def write_imem(self, addr: int, words: Sequence[int]) -> None:
        _check_range("addr", addr, 0, R.IMEM_DEPTH - 1)
        data = bytearray()
        for w in words:
            _check_range("instruction", w, 0, (1 << R.IMEM_WORD_BITS) - 1)
            data += w.to_bytes(3, "big")
        await self.transaction(R.CMD_WRITE_IMEM, addr, bytes(data))

    async def read_imem(self, addr: int, n: int) -> List[int]:
        """Returns the raw 24-bit words (bits [23:20] should read 0)."""
        _check_range("addr", addr, 0, R.IMEM_DEPTH - 1)
        rx = await self.transaction(R.CMD_READ_IMEM, addr, nread=3 * n)
        return [int.from_bytes(rx[3 * i:3 * i + 3], "big") for i in range(n)]

    # ---- registers -------------------------------------------------------
    async def write_reg(self, addr: int, values) -> None:
        if isinstance(values, int):
            values = [values]
        _check_range("addr", addr, 0, 0xFF)
        await self.transaction(R.CMD_WRITE_REG, addr, _be16(values))

    async def read_reg(self, addr: int, n: int = 1) -> List[int]:
        _check_range("addr", addr, 0, 0xFF)
        return _unbe16(await self.transaction(R.CMD_READ_REG, addr, nread=2 * n))

    async def read1(self, addr: int) -> int:
        return (await self.read_reg(addr, 1))[0]

    # ---- FIFOs -----------------------------------------------------------
    async def txf_write(self, lane: int, words) -> None:
        if isinstance(words, int):
            words = [words]
        _check_range("lane", lane, 0, R.NLANES - 1)
        await self.transaction(R.CMD_TXF_WRITE, lane, _be16(words))

    async def rxf_read(self, lane: int, n: int = 1) -> List[int]:
        _check_range("lane", lane, 0, R.NLANES - 1)
        return _unbe16(await self.transaction(R.CMD_RXF_READ, lane, nread=2 * n))

    # ---- TDC -------------------------------------------------------------
    async def tdc_snapshot_bytes(self, ch: int, nbytes: int = R.SNAPSHOT_BYTES) -> bytes:
        _check_range("ch", ch, 0, R.NTDC - 1)
        return await self.transaction(R.CMD_TDC_SNAPSHOT, ch, nread=nbytes)

    async def tdc_snapshot(self, ch: int) -> List[int]:
        """384 stage-2 tap values; element i = tap i (byte k bit j = tap 8k+j)."""
        return snapshot_to_taps(await self.tdc_snapshot_bytes(ch))

    # ---- loader ------------------------------------------------------------
    async def load(self, image) -> Image:
        """Load an image (dict, Image, JSON string or path). Spec 10.2 order:
        CTRL.EN<-0, IMEM, regs, init (forced instructions), RESTART lanes in
        enable_mask, CTRL.EN<-mask."""
        img = as_image(image)
        await self.write_reg(R.CTRL, 0)
        for start, words in _runs(sorted(img.imem), R.IMEM_DEPTH):
            await self.write_imem(start, words)
        for start, vals in _runs(img.regs, 0x100):
            await self.write_reg(start, vals)
        # Forced init instructions (e.g. idle pin levels), after the lane config.
        for lane, w in img.init:
            await self.write_reg(R.LANE_BASE + R.LANE_STRIDE * lane + 0x8, [w >> 16, w & 0xFFFF])
        # SPEC-AMBIGUITY: "RESTART lanes" -> we restart the lanes in enable_mask.
        if img.enable_mask:
            await self.write_reg(R.CTRL, img.enable_mask << R.CTRL_RESTART_SHIFT)
        await self.write_reg(R.CTRL, img.enable_mask << R.CTRL_EN_SHIFT)
        return img


def snapshot_to_taps(data: bytes) -> List[int]:
    taps = []
    for b in data[: R.SNAPSHOT_BYTES]:
        for j in range(8):
            taps.append((b >> j) & 1)
    return taps
