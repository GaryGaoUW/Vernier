"""SPI target (peripheral/device side) model, for testing an SPI controller.

Protocol (Motorola SPI convention):
  - CS is active low by default (cs_active_low=False for active high).
  - CPOL: SCLK idle level (0 or 1). The leading edge is the first edge after
    CS asserts (rising for CPOL=0, falling for CPOL=1); the trailing edge is
    the other one.
  - CPHA=0: both sides sample on the leading edge and change data on the
    trailing edge; the target puts its first MISO bit out when CS asserts.
    CPHA=1: data changes on the leading edge and is sampled on the trailing
    edge.
  - Mode = 2*CPOL + CPHA. Words are `word_bits` long (default 8), MSB first
    unless msb_first=False. Several words may be sent in one CS frame.

Checks (each appends a message to `errors`):
  - SCLK not at its idle level (CPOL) when CS asserts.
  - SCLK edge in the same time step as a CS edge (zero lead/lag time).
  - CS deasserted after a bit count that is not a multiple of word_bits.
  - MOSI setup: MOSI changed less than t_setup_ns before a sample edge, or in
    the same time step as the sample edge (always flagged; the sampled value
    is then the one before the change, like a flop with zero hold).
  - MOSI hold: MOSI changed less than t_hold_ns after a sample edge. This
    is also checked when the change coincides with the other (shift) SCK edge,
    which is where a CPHA=1 controller changes MOSI.
  - CS lead / lag (optional, t_lead_ns / t_lag_ns > 0): first SCLK edge less
    than t_lead_ns after CS assertion, or CS deasserted less than t_lag_ns
    after the last SCLK edge of the frame.
  - SCLK, MOSI (at a sample edge) or CS is X/Z while it matters.

Timing model: the monitor wakes on any change of SCLK/MOSI/CS, waits for
ReadOnly (end of the time step) and compares the settled values with the
previous ones, so simultaneous changes are seen together and classified
deterministically. MISO is updated `miso_delay_ns` after the shift edge (or
CS assertion for CPHA=0) and released `miso_delay_ns` after CS deasserts.

Data out: words queued with queue_tx(); when the queue is empty, `fill` is
sent. on_word(word) (optional) is called for every received MOSI word and may
return a list of words to append to the TX queue (command/response devices).
"""

from __future__ import annotations

import collections
import dataclasses
from typing import Callable, List, Optional

import cocotb
from cocotb.queue import Queue
from cocotb.triggers import ReadOnly, with_timeout

from .pins import SignalBit, now_ps, schedule, wait_any_change


@dataclasses.dataclass
class SpiTransaction:
    mosi: List[int]
    miso: List[int]
    bits: int
    t_start_ps: int
    t_end_ps: int


class SpiTarget:
    def __init__(self, sclk: SignalBit, cs: SignalBit, mosi: Optional[SignalBit] = None,
                 miso=None, cpol: int = 0, cpha: int = 0, msb_first: bool = True,
                 word_bits: int = 8, cs_active_low: bool = True, t_setup_ns: float = 0.0,
                 t_hold_ns: float = 0.0, miso_delay_ns: float = 5.0, fill: int = 0xFF,
                 t_lead_ns: float = 0.0, t_lag_ns: float = 0.0,
                 on_word: Optional[Callable[[int], Optional[List[int]]]] = None,
                 name: str = "spi_target"):
        if cpol not in (0, 1) or cpha not in (0, 1):
            raise ValueError("cpol/cpha must be 0 or 1")
        self.sclk, self.cs, self.mosi, self.miso = sclk, cs, mosi, miso
        self.cpol, self.cpha = cpol, cpha
        self.msb_first = msb_first
        self.word_bits = word_bits
        self.cs_active_low = cs_active_low
        self.t_setup_ps = int(t_setup_ns * 1000)
        self.t_hold_ps = int(t_hold_ns * 1000)
        self.t_lead_ps = int(t_lead_ns * 1000)
        self.t_lag_ps = int(t_lag_ns * 1000)
        self.miso_delay_ps = max(1, int(miso_delay_ns * 1000))
        self.fill = fill & ((1 << word_bits) - 1)
        self.on_word = on_word
        self.name = name
        self.errors: List[str] = []
        self.transactions: List[SpiTransaction] = []
        self._tx = collections.deque()
        self._queue: Queue = Queue()
        self._task = None

    @property
    def mode(self) -> int:
        return 2 * self.cpol + self.cpha

    def queue_tx(self, words) -> None:
        for w in ([words] if isinstance(words, int) else words):
            self._tx.append(w & ((1 << self.word_bits) - 1))

    def start(self) -> "SpiTarget":
        if self._task is None:
            if self.miso is not None:
                self.miso.release()
            self._task = cocotb.start_soon(self._run())
        return self

    def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None

    async def wait_transaction(self, timeout_ns: Optional[float] = None) -> SpiTransaction:
        if timeout_ns is None:
            return await self._queue.get()
        return await with_timeout(self._queue.get(), timeout_ns, "ns")

    # -- internals -------------------------------------------------------
    def _err(self, msg: str) -> None:
        self.errors.append(f"{now_ps() / 1000:.3f} ns: {msg}")

    def _bit_of(self, word: int, i: int) -> int:
        pos = (self.word_bits - 1 - i) if self.msb_first else i
        return (word >> pos) & 1

    def _active(self, cs: str) -> Optional[bool]:
        if cs not in ("0", "1"):
            return None
        return (cs == "0") if self.cs_active_low else (cs == "1")

    def _next_tx_bit(self) -> int:
        w_idx, b_idx = divmod(self._tx_bits, self.word_bits)
        if b_idx == 0:
            self._cur_from_queue = bool(self._tx)
            self._cur_tx = self._tx.popleft() if self._tx else self.fill
            self._miso_words.append(self._cur_tx)
        self._tx_bits += 1
        return self._bit_of(self._cur_tx, b_idx)

    def _drive_next(self) -> None:
        if self.miso is not None:
            schedule(self.miso_delay_ps, self.miso.set, self._next_tx_bit())
        else:
            self._next_tx_bit()

    def _frame_start(self, t: int) -> None:
        self._in_frame = True
        self._t_start = t
        self._rx_bits = 0
        self._rx_word = 0
        self._mosi_words: List[int] = []
        self._miso_words: List[int] = []
        self._tx_bits = 0
        self._cur_tx = self.fill
        self._cur_from_queue = False
        self._last_sample = None
        self._last_sclk_edge = None

    def _frame_end(self, t: int) -> None:
        self._in_frame = False
        if self._rx_bits % self.word_bits:
            self._err(f"CS deasserted after {self._rx_bits} bits "
                      f"(not a multiple of {self.word_bits})")
        if self.miso is not None:
            schedule(self.miso_delay_ps, self.miso.release)
        # CPHA=0 puts the first bit of the next word out on the last trailing
        # edge. If the controller ends the frame there, that word was never
        # clocked out: return it to the queue for the next frame.
        wb = self.word_bits
        if -(-self._tx_bits // wb) > -(-self._rx_bits // wb):
            self._miso_words.pop()
            if self._cur_from_queue:
                self._tx.appendleft(self._cur_tx)
        tr = SpiTransaction(self._mosi_words, self._miso_words,
                            self._rx_bits, self._t_start, t)
        self.transactions.append(tr)
        self._queue.put_nowait(tr)

    async def _run(self) -> None:
        bits = [b for b in (self.sclk, self.cs, self.mosi) if b is not None]
        await ReadOnly()
        p_sclk, p_cs = self.sclk.get(), self.cs.get()
        p_mosi = self.mosi.get() if self.mosi else "0"
        self._in_frame = False
        last_mosi_change = None
        if self._active(p_cs):
            self._err("CS already active when the model started")
            self._frame_start(now_ps())
        while True:
            await wait_any_change(bits)
            await ReadOnly()
            t = now_ps()
            sclk, cs = self.sclk.get(), self.cs.get()
            mosi = self.mosi.get() if self.mosi else "0"
            sclk_changed, cs_changed, mosi_changed = sclk != p_sclk, cs != p_cs, mosi != p_mosi
            was, act = self._active(p_cs), self._active(cs)

            if cs_changed and act is None:
                self._err(f"CS is '{cs}'")
            if cs_changed and act and not was:
                if sclk_changed:
                    self._err("SCLK edge in the same time step as CS assertion")
                if sclk != str(self.cpol):
                    self._err(f"SCLK is '{sclk}' at CS assertion, expected idle level {self.cpol} "
                              f"(mode {self.mode})")
                self._frame_start(t)
                if self.cpha == 0:
                    self._drive_next()
            elif cs_changed and was and not act:
                if sclk_changed:
                    self._err("SCLK edge in the same time step as CS deassertion")
                if self.t_lag_ps and self._last_sclk_edge is not None \
                        and t - self._last_sclk_edge < self.t_lag_ps:
                    self._err(f"CS lag: deasserted {(t - self._last_sclk_edge) / 1000:.3f} ns after "
                              f"the last SCLK edge (min {self.t_lag_ps / 1000:.3f} ns)")
                self._frame_end(t)

            in_frame = act and was  # edges count only while CS was and is active
            sample_now = False
            if sclk_changed and in_frame and sclk in ("0", "1") and p_sclk in ("0", "1"):
                lead = (sclk == "1") if self.cpol == 0 else (sclk == "0")
                sample_now = lead if self.cpha == 0 else not lead
            if mosi_changed and self._in_frame:
                # a change in the time step of a sample edge is reported below
                if self._last_sample is not None and not sample_now \
                        and t - self._last_sample < self.t_hold_ps:
                    self._err(f"MOSI hold violation: changed {(t - self._last_sample) / 1000:.3f} ns "
                              f"after sample edge (min {self.t_hold_ps / 1000:.3f} ns)")

            if sclk_changed and in_frame:
                if sclk not in ("0", "1") or p_sclk not in ("0", "1"):
                    self._err(f"SCLK is '{sclk}' while CS active")
                else:
                    if self.t_lead_ps and self._last_sclk_edge is None \
                            and t - self._t_start < self.t_lead_ps:
                        self._err(f"CS lead: first SCLK edge {(t - self._t_start) / 1000:.3f} ns "
                                  f"after CS assertion (min {self.t_lead_ps / 1000:.3f} ns)")
                    self._last_sclk_edge = t
                    rising = sclk == "1"
                    leading = rising if self.cpol == 0 else not rising
                    sample_edge = leading if self.cpha == 0 else not leading
                    if sample_edge:
                        val = mosi
                        if mosi_changed:
                            self._err("MOSI changed in the same time step as the sample edge "
                                      "(zero setup/hold); using the old value")
                            val = p_mosi
                        elif self.t_setup_ps and last_mosi_change is not None \
                                and t - last_mosi_change < self.t_setup_ps:
                            self._err(f"MOSI setup violation: {(t - last_mosi_change) / 1000:.3f} ns "
                                      f"before sample edge (min {self.t_setup_ps / 1000:.3f} ns)")
                        if self.mosi is not None and val not in ("0", "1"):
                            self._err(f"MOSI is '{val}' at sample edge")
                        self._last_sample = t
                        b = 1 if val == "1" else 0
                        i = self._rx_bits % self.word_bits
                        pos = (self.word_bits - 1 - i) if self.msb_first else i
                        self._rx_word |= b << pos
                        self._rx_bits += 1
                        if self._rx_bits % self.word_bits == 0:
                            w = self._rx_word
                            self._mosi_words.append(w)
                            self._rx_word = 0
                            if self.on_word is not None:
                                more = self.on_word(w)
                                if more:
                                    self.queue_tx(more)
                    else:
                        self._drive_next()

            if mosi_changed:
                last_mosi_change = t
            p_sclk, p_cs, p_mosi = sclk, cs, mosi
