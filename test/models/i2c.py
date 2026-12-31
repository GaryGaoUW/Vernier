"""I2C target model (register-pointer device) on two uio pins.

Written from NXP UM10204 "I2C-bus specification and user manual" (Rev. 7):
  - SCL and SDA are open-drain with pull-ups. The model reads the resolved
    pins (dut.uio_bus) and drives only by pulling low (dut.ext_pull_low via
    UioOpenDrain), so it works with test/tb.v's uio_bus_model.
  - START (S) / repeated START (Sr): SDA falls while SCL is high.
    STOP (P): SDA rises while SCL is high. All other SDA changes must happen
    while SCL is low (data valid during SCL high).
  - Bytes are 8 bits MSB first, then an acknowledge bit (receiver pulls SDA
    low = ACK; released = NACK).
  - First byte after S/Sr: 7-bit address + R/W (0 = write, 1 = read).

Device behaviour (a typical register-pointer target such as an EEPROM or sensor):
  - Address match -> ACK, otherwise NACK and ignore everything until the next
    S/Sr/P.
  - Write: first data byte sets the register pointer, following bytes are
    written to regs[ptr] with auto-increment. Every byte is ACKed unless
    nack_data_after = N (then the (N+1)-th data byte is NACKed).
  - Read: sends regs[ptr], ptr += 1 per byte, while the controller ACKs; after
    a NACK the target releases SDA and waits for P or Sr.
  - SDA is changed data_delay_ns after SCL falls (default tLOW_min / 4).
  - Clock stretching (optional): after SCL falls at the end of each ACK clock
    (stretch_on='ack') or of every clock (stretch_on='bit'), the target holds
    SCL low for stretch_ns. The controller must wait for SCL to go high.

Checks (each appends to `errors` with a time stamp), limits from I2cTiming:
  - SDA change while SCL is high inside a byte or ACK clock (not a valid
    position for S/Sr/P), and S immediately followed by P.
  - tSU;DAT: SDA change less than t_su_dat before SCL rises, or in the same
    time step as the SCL rise (then the old value is used).
  - tHD;DAT: SDA change less than t_hd_dat after SCL falls (spec minimum is 0,
    so by default only negative hold, i.e. a change before the fall, which is
    an S/P, is caught; set I2cTiming(t_hd_dat=...) for a stricter target).
  - tLOW, tHIGH, SCL period (f_SCL max), tHD;STA (S/Sr to first SCL fall),
    tSU;STA (SCL rise to Sr), tSU;STO (SCL rise to P), tBUF (P to S).
  - The bus shows a different value than the target sends (e.g. the
    controller drives SDA during a target ACK or read bit), or X/Z on a line.

Timing model: the monitor wakes on any uio_bus change, waits for ReadOnly and
compares settled SCL/SDA with the previous values, so simultaneous edges are
classified deterministically. Drive actions are scheduled with a delay >= 1 ps.
"""

from __future__ import annotations

import dataclasses
from typing import List, Optional

import cocotb
from cocotb.triggers import Event, ReadOnly, with_timeout

from .pins import SignalBit, UioBus, UioOpenDrain, now_ps, schedule


@dataclasses.dataclass(frozen=True)
class I2cTiming:
    """Minimum timing in ns (UM10204 Rev. 7, Table 10, I2C columns)."""
    name: str
    f_scl_max_khz: float
    t_hd_sta: float
    t_low: float
    t_high: float
    t_su_sta: float
    t_hd_dat: float
    t_su_dat: float
    t_su_sto: float
    t_buf: float

    @classmethod
    def standard(cls) -> "I2cTiming":
        return cls("standard-mode", 100, 4000, 4700, 4000, 4700, 0, 250, 4000, 4700)

    @classmethod
    def fast(cls) -> "I2cTiming":
        return cls("fast-mode", 400, 600, 1300, 600, 600, 0, 100, 600, 1300)

    @classmethod
    def fast_plus(cls) -> "I2cTiming":
        return cls("fast-mode plus", 1000, 260, 500, 260, 260, 0, 50, 260, 500)


@dataclasses.dataclass
class I2cTransaction:
    address: Optional[int]
    rw: Optional[int]               # 0 write, 1 read
    acked: bool                     # address ACKed by this target
    data: List[int]                 # bytes written (incl. pointer) or read
    t_start_ps: int
    t_end_ps: Optional[int] = None
    ended_by: Optional[str] = None  # 'stop' or 'sr'


class I2cTarget:
    def __init__(self, dut, scl_pin: int, sda_pin: int, address: int,
                 timing: Optional[I2cTiming] = None, stretch_ns: float = 0.0,
                 stretch_on: str = "ack", data_delay_ns: Optional[float] = None,
                 nack_data_after: Optional[int] = None, reg_size: int = 256,
                 name: str = "i2c_target"):
        if not 0 <= address < 0x80:
            raise ValueError("7-bit address expected")
        if stretch_on not in ("ack", "bit"):
            raise ValueError("stretch_on must be 'ack' or 'bit'")
        self.dut = dut
        self.bus = UioBus.get(dut)
        self.scl = SignalBit(dut.uio_bus, scl_pin, name="SCL")
        self.sda = SignalBit(dut.uio_bus, sda_pin, name="SDA")
        self.scl_drv = UioOpenDrain(dut, scl_pin)
        self.sda_drv = UioOpenDrain(dut, sda_pin)
        self.address = address
        self.timing = timing or I2cTiming.standard()
        self.stretch_ps = int(stretch_ns * 1000)
        self.stretch_on = stretch_on
        dd = self.timing.t_low / 4 if data_delay_ns is None else data_delay_ns
        self.data_delay_ps = max(1, int(dd * 1000))
        self.nack_data_after = nack_data_after
        self.regs = bytearray(reg_size)
        self.ptr = 0
        self.name = name
        self.errors: List[str] = []
        self.transactions: List[I2cTransaction] = []
        self.events: List[tuple] = []     # ('S'|'Sr'|'P', time_ps)
        self.stretches = 0
        self._stop_event = Event()
        self._task = None

    # -- public ----------------------------------------------------------
    def start(self) -> "I2cTarget":
        if self._task is None:
            self.scl_drv.release()
            self.sda_drv.release()
            self._task = cocotb.start_soon(self._run())
        return self

    def stop(self) -> None:
        if self._task is not None:
            self._task.cancel()
            self._task = None
        self.scl_drv.release()
        self.sda_drv.release()

    async def wait_stop(self, timeout_ns: Optional[float] = None) -> None:
        """Wait for the next STOP condition."""
        self._stop_event.clear()
        if timeout_ns is None:
            await self._stop_event.wait()
        else:
            await with_timeout(self._stop_event.wait(), timeout_ns, "ns")

    # -- internals -------------------------------------------------------
    def _err(self, msg: str) -> None:
        self.errors.append(f"{now_ps() / 1000:.3f} ns: {msg}")

    def _min(self, what: str, dt_ps: int, min_ns: float) -> None:
        if dt_ps < min_ns * 1000:
            self._err(f"{what} = {dt_ps / 1000:.3f} ns < {min_ns} ns ({self.timing.name})")

    def _drive_sda(self, bit: int) -> None:
        self._sda_out = bit
        schedule(self.data_delay_ps, self.sda_drv.set, bit)

    def _release_sda(self) -> None:
        self._drive_sda(1)

    def _stretch(self) -> None:
        if self.stretch_ps <= 0:
            return
        self.stretches += 1
        schedule(1, self.scl_drv.set, 0)
        schedule(self.stretch_ps, self.scl_drv.release)

    def _begin(self, t: int, kind: str) -> None:
        if self._cur is not None:
            self._cur.t_end_ps, self._cur.ended_by = t, "sr"
        self.events.append((kind, t))
        self._busy = True
        self._state = "addr"
        self._bit_idx = 0
        self._clk = 0
        self._shift = 0
        self._t_start = t
        self._start_pending = True
        self._data_bytes = 0
        self._cur = None
        self._sda_out = 1
        self._release_sda()

    def _end(self, t: int) -> None:
        self.events.append(("P", t))
        if self._cur is not None:
            self._cur.t_end_ps, self._cur.ended_by = t, "stop"
        self._cur = None
        self._busy = False
        self._state = "idle"
        self._t_stop = t
        self._release_sda()
        self._stop_event.set()

    def _commit(self, b: int) -> None:
        """Called at each SCL fall with the bit sampled at the preceding rise."""
        st = self._state
        if st in ("idle", "ignore"):
            return
        if st == "addr":
            self._shift = (self._shift << 1) | b
            self._bit_idx += 1
            if self._bit_idx == 8:
                addr, rw = self._shift >> 1, self._shift & 1
                match = addr == self.address
                self._cur = I2cTransaction(addr, rw, match, [], self._t_start)
                self.transactions.append(self._cur)
                if match:
                    self._state = "addr_ack"
                    self._drive_sda(0)
                else:
                    self._state = "ignore"
            return
        if st in ("addr_ack", "wr_ack"):
            if b != 0:
                self._err("target ACK not visible on SDA")
            self._bit_idx = 0
            self._shift = 0
            if st == "addr_ack" and self._cur.rw == 1:
                self._state = "rd_data"
                self._load_read_byte()
                self._drive_sda((self._rd_byte >> 7) & 1)
            else:
                self._state = "wr_data"
                self._release_sda()
            if self.stretch_on == "ack":
                self._stretch()
            return
        if st == "wr_nack":
            self._state = "ignore"
            self._release_sda()
            return
        if st == "wr_data":
            self._shift = (self._shift << 1) | b
            self._bit_idx += 1
            if self._bit_idx == 8:
                byte = self._shift & 0xFF
                self._cur.data.append(byte)
                if self._data_bytes == 0:
                    self.ptr = byte % len(self.regs)
                else:
                    self.regs[self.ptr] = byte
                    self.ptr = (self.ptr + 1) % len(self.regs)
                self._data_bytes += 1
                n_data = self._data_bytes - 1  # bytes after the pointer
                if self.nack_data_after is not None and n_data > self.nack_data_after:
                    self._state = "wr_nack"
                else:
                    self._state = "wr_ack"
                    self._drive_sda(0)
            return
        if st == "rd_data":
            sent = (self._rd_byte >> (7 - self._bit_idx)) & 1
            if b != sent:
                self._err(f"read bit {7 - self._bit_idx}: target sent {sent}, bus shows {b}")
            self._bit_idx += 1
            if self._bit_idx < 8:
                self._drive_sda((self._rd_byte >> (7 - self._bit_idx)) & 1)
            else:
                self._state = "rd_ack"
                self._release_sda()
            return
        if st == "rd_ack":
            self._bit_idx = 0
            if b == 0:  # controller ACK: send next byte
                self._state = "rd_data"
                self._load_read_byte()
                self._drive_sda((self._rd_byte >> 7) & 1)
                if self.stretch_on == "ack":
                    self._stretch()
            else:
                self._state = "ignore"
                self._release_sda()
            return

    def _load_read_byte(self) -> None:
        self._rd_byte = self.regs[self.ptr]
        self._cur.data.append(self._rd_byte)
        self.ptr = (self.ptr + 1) % len(self.regs)


    async def _run(self) -> None:
        tm = self.timing
        self._busy = False
        self._state = "idle"
        self._cur = None
        self._bit_idx = 0
        self._clk = 0
        self._sda_out = 1
        self._t_stop = None
        self._t_start = None
        self._start_pending = False
        t_rise = t_fall = t_last_rise = None
        t_sda = None
        sample = None
        x_reported = False
        await ReadOnly()
        p_scl, p_sda = self.scl.get(), self.sda.get()
        while True:
            await self.dut.uio_bus.value_change
            await ReadOnly()
            t = now_ps()
            scl, sda = self.scl.get(), self.sda.get()
            if scl == p_scl and sda == p_sda:
                continue
            if scl not in ("0", "1") or sda not in ("0", "1"):
                if not x_reported:
                    self._err(f"bus value SCL='{scl}' SDA='{sda}'")
                    x_reported = True
                p_scl, p_sda = scl, sda
                continue
            if p_scl not in ("0", "1") or p_sda not in ("0", "1"):
                p_scl, p_sda = scl, sda
                continue
            x_reported = False
            scl_rose = p_scl == "0" and scl == "1"
            scl_fell = p_scl == "1" and scl == "0"
            sda_changed = sda != p_sda

            if scl_rose:
                if self._busy and t_fall is not None:
                    self._min("tLOW", t - t_fall, tm.t_low)
                if self._busy and t_last_rise is not None:
                    self._min("SCL period", t - t_last_rise, 1e6 / tm.f_scl_max_khz)
                if sda_changed:
                    self._err("SDA changed in the same time step as SCL rise (tSU;DAT = 0)")
                    sample = int(p_sda)
                else:
                    if self._busy and t_sda is not None and t_fall is not None and t_sda >= t_fall:
                        self._min("tSU;DAT", t - t_sda, tm.t_su_dat)
                    sample = int(sda)
                t_rise = t_last_rise = t
            elif scl_fell:
                if self._busy and t_rise is not None:
                    self._min("tHIGH", t - t_rise, tm.t_high)
                if self._busy and self._start_pending:
                    self._min("tHD;STA", t - self._t_start, tm.t_hd_sta)
                    self._start_pending = False
                if self._busy and sample is not None:
                    self._clk = (self._clk + 1) % 9  # clocks in the 9-clock frame
                    self._commit(sample)
                    if self.stretch_on == "bit" and self._state not in ("idle", "ignore"):
                        self._stretch()
                sample = None
                t_fall = t
            elif sda_changed and scl == "1":
                # SDA edge while SCL high: START/Sr (fall) or STOP (rise)
                fb = self._clk if self._busy else 0
                if fb != 0:
                    self._err(f"SDA changed while SCL high inside a byte (clock {fb + 1} of 9): "
                              f"not a valid START/STOP position")
                if sda == "0":
                    if self._busy:
                        if t_rise is not None:
                            self._min("tSU;STA", t - t_rise, tm.t_su_sta)
                        self._begin(t, "Sr")
                    else:
                        if self._t_stop is not None:
                            self._min("tBUF", t - self._t_stop, tm.t_buf)
                        self._begin(t, "S")
                    t_last_rise = None
                else:
                    if self._busy:
                        if t_rise is not None:
                            self._min("tSU;STO", t - t_rise, tm.t_su_sto)
                        if self._start_pending:
                            self._err("START immediately followed by STOP")
                    self._end(t)
                    t_last_rise = None
                sample = None  # the SCL-high period held S/P, not a data bit

            if sda_changed and scl == "0":
                if self._busy and t_fall is not None and not scl_fell:
                    if t - t_fall < tm.t_hd_dat * 1000:
                        self._min("tHD;DAT", t - t_fall, tm.t_hd_dat)
            if sda_changed:
                t_sda = t
            p_scl, p_sda = scl, sda
