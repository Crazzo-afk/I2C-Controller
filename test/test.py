# SPDX-FileCopyrightText: © 2026 YYJR
# SPDX-License-Identifier: Apache-2.0
#
# Smoke tests for the byte-command I2C master.
# A small Python model of an open-drain I2C bus + slave runs alongside the DUT.

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

CMD_START, CMD_WRITE, CMD_READ, CMD_STOP = 0, 1, 2, 3

# uio bit positions
SDA, SCL, STROBE, CMD0, CMD1 = 0, 1, 2, 3, 4
BUSY, NACK, TIMEOUT = 7, 6, 5


class I2CBus:
    """Open-drain SDA/SCL wired-AND + a simple slave.

    slave_addr : 7-bit address the slave answers to (None = nobody home)
    read_byte  : byte the slave returns when the master reads
    """

    S_RX, S_ACKO, S_TXB, S_ACKI, S_IGN = range(5)

    def __init__(self, dut, slave_addr=0x76, read_byte=0xA5):
        self.dut = dut
        self.slave_addr = slave_addr
        self.read_byte = read_byte
        self.ctrl = 0                 # uio_in[4:2]: CMD1 CMD0 STROBE (as bits 2..0)
        self.rx_bytes = []            # bytes the slave received
        self.n_start = self.n_rstart = self.n_stop = 0
        # slave state
        self.slave_low = 0
        self.in_frame = False
        self.state = self.S_RX
        self.bitc = self.bytec = 0
        self.sh = 0
        self.rw = 0
        self.m_ack = 0

    async def run(self):
        dut = self.dut
        p_scl, p_sda = 1, 1
        while True:
            await RisingEdge(dut.clk)
            oe = safe_int(dut.uio_oe, 0)            # X before reset -> lines released
            scl = 0 if (oe >> SCL) & 1 else 1
            sda = 0 if ((oe >> SDA) & 1 or self.slave_low) else 1
            dut.uio_in.value = (self.ctrl << STROBE) | (scl << SCL) | (sda << SDA)

            if p_scl and scl and p_sda and not sda:                 # START / repeated START
                if self.in_frame:
                    self.n_rstart += 1
                else:
                    self.n_start += 1
                self.in_frame, self.state = True, self.S_RX
                self.bitc = self.bytec = 0
                self.sh = 0
                self.slave_low = 0
            elif p_scl and scl and not p_sda and sda and self.in_frame:   # STOP
                self.n_stop += 1
                self.in_frame = False
                self.slave_low = 0
            elif not p_scl and scl and self.in_frame:               # SCL rising
                if self.state == self.S_RX and self.bitc < 8:
                    self.sh = ((self.sh << 1) | sda) & 0xFF
                    self.bitc += 1
                elif self.state == self.S_TXB:
                    self.bitc += 1
                elif self.state == self.S_ACKI:
                    self.m_ack = (sda == 0)
            elif p_scl and not scl and self.in_frame:               # SCL falling
                self._scl_fall()
            p_scl, p_sda = scl, sda

    def _scl_fall(self):
        st = self.state
        if st == self.S_RX and self.bitc == 8:
            if self.bytec == 0:
                self.rw = self.sh & 1
                if self.slave_addr is not None and (self.sh >> 1) == self.slave_addr:
                    self.slave_low, self.state = 1, self.S_ACKO
                else:
                    self.state = self.S_IGN
            else:
                self.rx_bytes.append(self.sh)
                self.slave_low, self.state = 1, self.S_ACKO
            if self.bytec == 0:
                self.rx_bytes.append(self.sh)       # keep the address byte too
        elif st == self.S_ACKO:
            self.slave_low = 0
            self.bytec += 1
            self.bitc = 0
            if self.rw and self.bytec == 1:
                self.state = self.S_TXB
                self.slave_low = 0 if (self.read_byte >> 7) & 1 else 1
            else:
                self.state = self.S_RX
        elif st == self.S_TXB:
            if self.bitc < 8:
                bit = (self.read_byte >> (7 - self.bitc)) & 1
                self.slave_low = 0 if bit else 1
            else:
                self.slave_low, self.state = 0, self.S_ACKI
        elif st == self.S_ACKI:
            self.slave_low = 0
            self.state = self.S_IGN                 # single-byte slave: stop talking


def safe_int(signal, default=0):
    try:
        return int(signal.value)
    except ValueError:                       # X/Z bits (e.g. before reset)
        return default


def bit(signal, n):
    return (int(signal.value) >> n) & 1


async def command(dut, bus, cmd, data):
    """Issue one command and wait for BUSY to fall."""
    dut.ui_in.value = data
    bus.ctrl = cmd << 1                      # CMD on uio[4:3], STROBE low
    await ClockCycles(dut.clk, 3)
    bus.ctrl |= 1                            # STROBE high (>= 4 clk)
    await ClockCycles(dut.clk, 6)
    bus.ctrl &= ~1
    await ClockCycles(dut.clk, 3)
    for _ in range(200_000):
        if not bit(dut.uio_out, BUSY):
            break
        await ClockCycles(dut.clk, 1)
    else:
        raise AssertionError("BUSY never dropped")
    await ClockCycles(dut.clk, 3)


async def setup(dut, **bus_kwargs):
    try:
        clock = Clock(dut.clk, 100, unit="ns")       # cocotb 2.x
    except TypeError:
        clock = Clock(dut.clk, 100, units="ns")      # cocotb 1.x
    cocotb.start_soon(clock.start())
    bus = I2CBus(dut, **bus_kwargs)
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0b11                  # SDA/SCL idle high
    dut.rst_n.value = 0
    cocotb.start_soon(bus.run())
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    return bus


@cocotb.test()
async def test_write(dut):
    """START 0xEC, WRITE 0x55, STOP -> slave sees both bytes, no NACK."""
    bus = await setup(dut, slave_addr=0x76)

    await command(dut, bus, CMD_START, 0xEC)
    assert not bit(dut.uio_out, NACK), "address should be ACKed"
    await command(dut, bus, CMD_WRITE, 0x55)
    assert not bit(dut.uio_out, NACK), "data should be ACKed"
    await command(dut, bus, CMD_STOP, 0x00)

    assert bus.rx_bytes == [0xEC, 0x55], f"slave saw {bus.rx_bytes}"
    assert (bus.n_start, bus.n_rstart, bus.n_stop) == (1, 0, 1)
    assert (int(dut.uio_oe.value) & 0b11) == 0, "bus must be released after STOP"


@cocotb.test()
async def test_read_with_repeated_start(dut):
    """START(W), WRITE reg, repeated START(R), READ with NACK -> uo_out = slave byte."""
    bus = await setup(dut, slave_addr=0x76, read_byte=0xA5)

    await command(dut, bus, CMD_START, 0xEC)
    await command(dut, bus, CMD_WRITE, 0xD0)
    await command(dut, bus, CMD_START, 0xED)            # repeated START, read
    await command(dut, bus, CMD_READ, 0x01)             # bit0 = 1 -> NACK (last byte)
    assert int(dut.uo_out.value) == 0xA5, f"read {int(dut.uo_out.value):#04x}"
    await command(dut, bus, CMD_STOP, 0x00)

    assert bus.n_rstart == 1 and bus.n_start == 1 and bus.n_stop == 1
    assert not bit(dut.uio_out, NACK)


@cocotb.test()
async def test_address_nack(dut):
    """Nobody answers: NACK flag set, automatic STOP, later commands ignored."""
    bus = await setup(dut, slave_addr=None)

    await command(dut, bus, CMD_START, 0xEC)
    assert bit(dut.uio_out, NACK), "NACK flag expected"
    assert not bit(dut.uio_out, BUSY)
    assert bus.n_stop == 1, "automatic STOP expected"

    await command(dut, bus, CMD_WRITE, 0x11)             # bus not held -> ignored
    assert not bit(dut.uio_out, BUSY)
    assert (int(dut.uio_oe.value) & 0b11) == 0
