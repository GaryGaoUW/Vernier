"""Independent cocotb bus models for Vernier tests.

Written from the protocol definitions (UART framing, Motorola SPI modes,
NXP UM10204 I2C), not from any Vernier RTL. All models use cocotb 2.x APIs.

    pins.py  pin access helpers (one bit of a vector signal, shared writers,
             the open-drain uio bus in test/tb.v)
    uart.py  UartSource, UartSink
    spi.py   SpiTarget
    i2c.py   I2cTarget, I2cTiming
"""
