# SPDX-License-Identifier: Apache-2.0
"""Vernier host-port bridge for the Tiny Tapeout demo board (RP2350, MicroPython).

Copy this file to the board (``mpremote cp vernier_host.py :``) and run
``import vernier_host; vernier_host.main()`` (or call it from main.py). The
board then bit-bangs the Vernier host SPI port (docs/spec.md section 2) and
serves a line protocol on the USB serial port, used by
``tools.vernier.transport.SerialTransport`` on the PC:

    ?            -> VERNIER <version>
    X <hex>      one SPI transaction (CS_N low for the whole hex string)
                 -> OK <hex received on MISO>
    C <hz>       clock the project at <hz> (RP2 PWM)    -> OK
    R            pulse rst_n low for 10 ms              -> OK
    U <hex>      set ui_in[4:0] (lane inputs P0-P4)     -> OK
    P            read pins                              -> OK <uo_out> <uio_in>
    Q            leave serve()                          -> OK
    errors       -> ERR <text>

Pins (spec 2): ui_in[7] SCK, ui_in[6] MOSI, ui_in[5] CS_N, uo_out[7] MISO;
SPI mode 0, MSB first. Bit-banging from MicroPython is far below the
f_SCK <= f_clk/10 limit, and the port has no minimum rate.

The SPI engine (SpiBitBang) has no board dependency: the same code is run
against the RTL in test/test_host_board.py.

Not yet run on silicon (no CMOS5L chips exist yet); the SDK calls follow the
TT MicroPython SDK v3 README (DemoBoard, ttboard.util.platform).
"""

import binascii

VERSION = "1"
PROJECT = "tt_um_garygaouw_vernier"
DEFAULT_CLOCK_HZ = 50_000_000

SCK_BIT = 7
MOSI_BIT = 6
CSN_BIT = 5
MISO_BIT = 7
HOST_MASK = (1 << SCK_BIT) | (1 << MOSI_BIT) | (1 << CSN_BIT)


class SpiBitBang:
    """SPI mode 0 master on ui_in[7:5] / uo_out[7].

    write_ui(byte) drives all of ui_in, read_uo() returns uo_out as an int.
    The non-host bits of ui_in keep the value in ``self.ui`` (set them with
    set_low_bits). ``steps(data)`` is a generator that yields once after every
    pin change where a half SCK period must pass; the received bytes are left
    in ``self.rx``. ``xfer(data, wait)`` runs it, calling ``wait()`` at every
    yield.
    """

    def __init__(self, write_ui, read_uo, ui=0):
        self._write = write_ui
        self._read = read_uo
        self.ui = (ui & ~HOST_MASK) | (1 << CSN_BIT)
        self.rx = b""

    def _drive(self, sck, mosi, csn):
        v = self.ui & ~HOST_MASK
        v |= (sck << SCK_BIT) | (mosi << MOSI_BIT) | (csn << CSN_BIT)
        self.ui = v
        self._write(v)

    def idle(self):
        self._drive(0, 0, 1)

    def set_low_bits(self, value):
        """ui_in[4:0] (lane inputs P0-P4); host pins unchanged."""
        self.ui = (self.ui & ~0x1F) | (value & 0x1F)
        self._write(self.ui)

    def steps(self, data):
        bits = []
        for b in data:
            for i in range(7, -1, -1):
                bits.append((b >> i) & 1)
        rx_bits = []
        self._drive(0, bits[0] if bits else 0, 0)        # CS_N low, first MOSI bit
        yield
        for i in range(len(bits)):
            rx_bits.append((self._read() >> MISO_BIT) & 1)  # sample before the rise
            self._drive(1, bits[i], 0)
            yield
            nxt = bits[i + 1] if i + 1 < len(bits) else 0
            self._drive(0, nxt, 0)                      # falling edge, MOSI changes
            yield
        self._drive(0, 0, 1)                            # CS_N high
        yield
        out = bytearray()
        for k in range(0, len(rx_bits) - len(rx_bits) % 8, 8):
            v = 0
            for bit in rx_bits[k:k + 8]:
                v = (v << 1) | bit
            out.append(v)
        self.rx = bytes(out)

    def xfer(self, data, wait=None):
        for _ in self.steps(data):
            if wait is not None:
                wait()
        return self.rx


def handle(line, spi, board=None):
    """Execute one protocol line; return the reply line (without newline)."""
    line = line.strip()
    if not line:
        return None
    cmd, _, arg = line.partition(" ")
    arg = arg.strip()
    try:
        if cmd == "?":
            return "VERNIER " + VERSION
        if cmd == "X":
            data = binascii.unhexlify(arg) if arg else b""
            rx = spi.xfer(data, board.half_period if board else None)
            return "OK " + binascii.hexlify(rx).decode()
        if cmd == "U":
            spi.set_low_bits(int(arg, 16))
            return "OK"
        if cmd in ("C", "R", "P"):
            if board is None:
                return "ERR no board"
            if cmd == "C":
                board.clock(int(float(arg)))
                return "OK"
            if cmd == "R":
                board.reset()
                spi.idle()
                return "OK"
            uo, uio = board.pins()
            return "OK %02x %02x" % (uo, uio)
        if cmd == "Q":
            return "OK"
        return "ERR unknown command " + cmd
    except Exception as e:  # report and keep serving
        return "ERR " + str(e)


def serve(readline, write, spi, board=None):
    """Serve the line protocol until 'Q'. readline() returns str ('' = EOF)."""
    while True:
        line = readline()
        if not line:
            return
        reply = handle(line, spi, board)
        if reply is not None:
            write(reply + "\n")
        if line.strip() == "Q":
            return


class _Board:
    """TT demo board glue (MicroPython only)."""

    def __init__(self, clock_hz):
        from ttboard.demoboard import DemoBoard
        from ttboard.mode import RPMode
        import ttboard.util.platform as platform

        self.platform = platform
        self.tt = DemoBoard.get()
        self.tt.mode = RPMode.ASIC_RP_CONTROL
        getattr(self.tt.shuttle, PROJECT).enable()
        self.clock(clock_hz)

    def clock(self, hz):
        self.tt.clock_project_PWM(hz)

    def reset(self):
        import time
        self.tt.reset_project(True)
        time.sleep_ms(10)
        self.tt.reset_project(False)

    def pins(self):
        return self.platform.read_uo_out_byte(), self.platform.read_uio_byte()

    def half_period(self):
        pass  # Python call overhead alone is >> 100 ns (f_clk/10 at 50 MHz)


def main(clock_hz=DEFAULT_CLOCK_HZ):
    import sys

    board = _Board(clock_hz)
    p = board.platform
    spi = SpiBitBang(p.write_ui_in_byte, p.read_uo_out_byte)
    spi.idle()
    board.reset()

    def write(s):
        sys.stdout.write(s)

    serve(sys.stdin.readline, write, spi, board)
