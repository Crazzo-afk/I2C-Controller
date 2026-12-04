"""
cocotb tests for tt_um_i2c_master.

The testbench contains a small behavioural I2C slave + wired-AND bus model
(I2CBus). Once per clock (on the falling edge) it:
  1. reads what the DUT drives on SDA/SCL (open-drain: oe=1 & out=0 -> pull low),
  2. combines that with whatever the slave pulls low (wired-AND),
  3. feeds the resulting line levels back to the DUT through uio_in[1:0],
  4. runs the slave state machine on those levels and checks I2C rules.

Pin map used by the tests (see src/project.v):
  ui_in[7:0]  BUS            uio[0] SDA   uio[1] SCL
  uio[2] LD_ADDR   uio[3] LD_DATA   uio[4] START
  uo[0] BUSY  uo[1] ACK_ERR  uo[2] ERR_DATA  uo[3] DONE  uo[7:4] OK_CNT
"""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

LD_ADDR = 1 << 2
LD_DATA = 1 << 3
START = 1 << 4

CLK_PERIOD_NS = 100  # 10 MHz -> 1 cycle = 100 ns, so "cycles / 10" = microseconds

# I2C standard-mode minimums (4.0 us / 4.7 us) expressed in 10 MHz clock cycles
MIN_HIGH = 40
MIN_LOW = 47
MIN_BUS_FREE = 47
MIN_SETUP_HOLD_SDA = 20  # generous: real minimum is 250 ns / 0 ns


def _bit(sig, bit, default=1):
    """Read one bit of a signal, treating X/Z as `default` (e.g. before reset)."""
    v = sig.value
    if not v.is_resolvable:
        return default
    return (int(v) >> bit) & 1


class I2CBus:
    """Wired-AND I2C bus + a behavioural slave that records what it sees."""

    def __init__(self, dut, addr7=0x50, ack_addr=True, ack_data=True, stretch=0):
        self.dut = dut
        self.addr7 = addr7
        self.ack_addr = ack_addr
        self.ack_data = ack_data
        self.stretch = stretch  # clock cycles SCL is held low after every SCL fall

        self.ctrl = 0  # value driven on uio_in[7:2] (strobes)

        self.cycle = 0
        self.reset_slave()

    # ------------------------------------------------------------------
    def reset_slave(self):
        self.sda = 1
        self.scl = 1
        self.m_sda_low = False
        self.sda_slave_low = False
        self.scl_slave_low = False
        self.stretch_left = 0

        self.in_txn = False
        self.state = "IDLE"
        self.nbits = 0
        self.byte = 0
        self.next_after_ack = "DATA"

        self.txns = []
        self.cur = None
        self.violations = []

        self.start_cycles = []
        self.stop_cycles = []
        self.scl_rises = []
        self.last_scl_rise = 0
        self.last_scl_fall = 0
        self.last_msda_change = 0
        self.wait_first_fall = False

        self.start_holds = []
        self.stop_setups = []
        self.high_times = []
        self.low_times = []
        self.periods = []

    def flag(self, msg):
        self.violations.append(f"[cycle {self.cycle}] {msg}")

    # ------------------------------------------------------------------
    async def run(self):
        dut = self.dut
        psda, pscl = 1, 1
        while True:
            await FallingEdge(dut.clk)
            self.cycle += 1

            oe = dut.uio_oe
            out = dut.uio_out
            # Open-drain contract: never drive high, never enable the strobe pins
            if dut.uio_oe.value.is_resolvable and dut.uio_out.value.is_resolvable:
                if int(out.value) != 0:
                    self.flag("uio_out is not 0 (pins must be open-drain)")
                if int(oe.value) & 0xFC:
                    self.flag("uio_oe[7:2] should be 0 (unused / input pins)")

            m_sda_low = bool(_bit(oe, 0, 0)) and not _bit(out, 0, 1)
            m_scl_low = bool(_bit(oe, 1, 0)) and not _bit(out, 1, 1)

            sda = 0 if (m_sda_low or self.sda_slave_low) else 1
            scl = 0 if (m_scl_low or self.scl_slave_low) else 1
            self.sda, self.scl = sda, scl
            dut.uio_in.value = self.ctrl | (scl << 1) | sda

            self._step(sda, scl, psda, pscl, m_sda_low)
            self.m_sda_low = m_sda_low
            psda, pscl = sda, scl

    # ------------------------------------------------------------------
    def _step(self, sda, scl, psda, pscl, m_sda_low):
        c = self.cycle

        # master-caused SDA changes: hold check (SDA must not move right after SCL falls)
        if m_sda_low != self.m_sda_low:
            if not scl and not pscl:
                if c - self.last_scl_fall < MIN_SETUP_HOLD_SDA:
                    self.flag("SDA changed too soon after SCL fall (hold violation)")
            self.last_msda_change = c

        # START / STOP: SDA moves while SCL is high
        if scl and pscl and sda != psda:
            if psda == 1 and sda == 0:  # START
                if self.in_txn:
                    self.flag("unexpected (repeated) START inside a transaction")
                self.in_txn = True
                self.state = "ADDR"
                self.nbits = 0
                self.byte = 0
                self.cur = {"addr": None, "acked_addr": None, "data": [], "stop": False}
                self.txns.append(self.cur)
                self.start_cycles.append(c)
                self.wait_first_fall = True
            else:  # STOP
                if not self.in_txn:
                    self.flag("STOP without START")
                else:
                    self.cur["stop"] = True
                    self.stop_setups.append(c - self.last_scl_rise)
                self.in_txn = False
                self.state = "IDLE"
                self.sda_slave_low = False
                self.stop_cycles.append(c)

        # SCL rising edge
        if scl and not pscl:
            if self.scl_rises:
                self.periods.append(c - self.scl_rises[-1])
            self.scl_rises.append(c)
            self.low_times.append(c - self.last_scl_fall)
            if c - self.last_msda_change < MIN_SETUP_HOLD_SDA and self.last_msda_change:
                self.flag("SDA changed too close before SCL rise (setup violation)")
            self.last_scl_rise = c
            if self.state in ("ADDR", "DATA"):
                self.byte = ((self.byte << 1) | sda) & 0xFF
                self.nbits += 1

        # SCL falling edge
        falling = (not scl) and pscl
        if falling:
            self.high_times.append(c - self.last_scl_rise)
            self.last_scl_fall = c
            if self.wait_first_fall:
                self.start_holds.append(c - self.start_cycles[-1])
                self.wait_first_fall = False

            if self.state in ("ADDR", "DATA") and self.nbits == 8:
                b = self.byte
                if self.state == "ADDR":
                    ok = self.ack_addr and (b >> 1) == self.addr7 and (b & 1) == 0
                    self.cur["addr"] = b
                    self.cur["acked_addr"] = ok
                    self.next_after_ack = "DATA" if ok else "IGNORE"
                else:
                    ok = self.ack_data
                    self.cur["data"].append(b)
                    self.next_after_ack = "DATA"
                self.sda_slave_low = ok  # ACK = pull SDA low
                self.state = "ACK"
            elif self.state == "ACK":
                self.sda_slave_low = False
                self.state = self.next_after_ack
                self.nbits = 0
                self.byte = 0

        # clock stretching: hold SCL low for `stretch` cycles after each fall
        if falling and self.stretch and self.in_txn:
            self.scl_slave_low = True
            self.stretch_left = self.stretch
        elif self.scl_slave_low:
            self.stretch_left -= 1
            if self.stretch_left <= 0:
                self.scl_slave_low = False


# ----------------------------------------------------------------------
# Helpers
# ----------------------------------------------------------------------
async def init(dut, bus, ctrl=0):
    """Start clock + bus model and apply reset. `ctrl` pre-sets strobe pins."""
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0x03  # SDA/SCL high
    dut.rst_n.value = 0
    bus.ctrl = ctrl
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    cocotb.start_soon(bus.run())
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


def status(dut):
    v = int(dut.uo_out.value)
    return {
        "busy": v & 1,
        "ack_err": (v >> 1) & 1,
        "err_data": (v >> 2) & 1,
        "done": (v >> 3) & 1,
        "cnt": (v >> 4) & 0xF,
    }


async def strobe(dut, bus, mask, cycles=8):
    bus.ctrl |= mask
    await ClockCycles(dut.clk, cycles)
    bus.ctrl &= ~mask
    await ClockCycles(dut.clk, 4)


async def load(dut, bus, addr=None, data=None):
    if addr is not None:
        dut.ui_in.value = addr
        await ClockCycles(dut.clk, 2)
        await strobe(dut, bus, LD_ADDR)
    if data is not None:
        dut.ui_in.value = data
        await ClockCycles(dut.clk, 2)
        await strobe(dut, bus, LD_DATA)


async def wait_done(dut, timeout=8000):
    """Wait for busy to rise and fall again."""
    for _ in range(200):
        await RisingEdge(dut.clk)
        if status(dut)["busy"]:
            break
    else:
        assert False, "BUSY never asserted after START"
    for _ in range(timeout):
        await RisingEdge(dut.clk)
        if not status(dut)["busy"]:
            break
    else:
        assert False, "BUSY never deasserted (transaction hung)"
    await ClockCycles(dut.clk, 5)


async def write(dut, bus, addr, data, timeout=8000):
    await load(dut, bus, addr, data)
    await strobe(dut, bus, START)
    await wait_done(dut, timeout)
    return status(dut)


def assert_clean(bus, check_timing=True):
    assert not bus.violations, "I2C protocol violations:\n" + "\n".join(bus.violations)
    if check_timing:
        assert all(h >= MIN_HIGH for h in bus.start_holds), f"START hold too short: {bus.start_holds}"
        assert all(s >= MIN_HIGH for s in bus.stop_setups), f"STOP setup too short: {bus.stop_setups}"
        assert all(h >= MIN_HIGH for h in bus.high_times), f"SCL high too short: {min(bus.high_times)}"
        assert all(l >= MIN_LOW for l in bus.low_times), f"SCL low too short: {min(bus.low_times)}"


def expect_txn(bus, idx, addr7, data, rw=0):
    t = bus.txns[idx]
    assert t["addr"] == ((addr7 << 1) | rw), f"addr byte 0x{t['addr']:02X}, expected 0x{(addr7 << 1) | rw:02X}"
    assert t["data"] == [data], f"data {t['data']}, expected [0x{data:02X}]"
    assert t["stop"], "transaction did not end with STOP"


# ----------------------------------------------------------------------
# Tests
# ----------------------------------------------------------------------
@cocotb.test()
async def test_reset_state(dut):
    """After reset: idle, bus released, all status outputs 0."""
    bus = I2CBus(dut)
    await init(dut, bus)
    assert int(dut.uo_out.value) == 0
    assert int(dut.uio_oe.value) == 0, "SDA/SCL must be released (high-Z) in idle"
    assert int(dut.uio_out.value) == 0
    assert (bus.sda, bus.scl) == (1, 1)
    await ClockCycles(dut.clk, 500)
    assert not bus.txns, "spurious bus activity while idle"
    assert_clean(bus)


@cocotb.test()
async def test_write_with_ack(dut):
    """Basic happy path: START, 0xA0, ACK, 0xA5, ACK, STOP + timing checks."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus)

    st = await write(dut, bus, 0x50, 0xA5)

    assert len(bus.txns) == 1
    expect_txn(bus, 0, 0x50, 0xA5)
    assert bus.txns[0]["acked_addr"]
    assert st == {"busy": 0, "ack_err": 0, "err_data": 0, "done": 1, "cnt": 1}, st
    assert (bus.sda, bus.scl) == (1, 1), "bus not idle after STOP"
    assert int(dut.uio_oe.value) == 0

    # 18 data/ack clocks + the STOP's SCL rise = 19 rising edges
    assert len(bus.scl_rises) == 19, f"{len(bus.scl_rises)} SCL pulses"
    # SCL period: 100 cycles nominal (+2 for line-high confirmation) -> ~98 kHz
    assert all(100 <= p <= 104 for p in bus.periods), f"SCL periods: {sorted(set(bus.periods))}"
    assert_clean(bus)
    dut._log.info(f"SCL period = {bus.periods[0]} cycles = {10000/bus.periods[0]:.1f} kHz")


@cocotb.test()
async def test_address_and_data_patterns(dut):
    """Corner/alternating patterns + random ones; also checks OK_CNT counting and wrap at 16."""
    bus = I2CBus(dut)
    await init(dut, bus)
    rng = random.Random(1234)

    cases = [(0x00, 0x00), (0x7F, 0xFF), (0x2A, 0x55), (0x55, 0xAA), (0x01, 0x80), (0x40, 0x01)]
    cases += [(rng.randrange(128), rng.randrange(256)) for _ in range(11)]  # 17 total -> wraps

    for n, (a, d) in enumerate(cases):
        bus.addr7 = a  # slave answers whatever address is being used
        st = await write(dut, bus, a, d)
        expect_txn(bus, n, a, d)
        assert st["ack_err"] == 0 and st["done"] == 1
        assert st["cnt"] == (n + 1) & 0xF, f"txn {n}: OK_CNT={st['cnt']}"

    assert len(bus.txns) == len(cases)
    assert_clean(bus)


@cocotb.test()
async def test_address_nack_aborts(dut):
    """Address NACK: ACK_ERR=1, ERR_DATA=0, no data byte sent, STOP issued, count unchanged."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus)

    st = await write(dut, bus, 0x51, 0xA5)  # nobody answers 0x51

    t = bus.txns[0]
    assert t["addr"] == (0x51 << 1)
    assert not t["acked_addr"]
    assert t["data"] == [], "master sent a data byte after an address NACK"
    assert t["stop"], "master did not issue STOP after NACK"
    assert st == {"busy": 0, "ack_err": 1, "err_data": 0, "done": 0, "cnt": 0}, st
    assert len(bus.scl_rises) == 9 + 1, f"{len(bus.scl_rises)} SCL pulses (expected 9 + STOP rise)"
    assert (bus.sda, bus.scl) == (1, 1)
    assert_clean(bus)

    # error flags clear on the next (good) transaction
    st = await write(dut, bus, 0x50, 0x3C)
    assert st == {"busy": 0, "ack_err": 0, "err_data": 0, "done": 1, "cnt": 1}, st
    expect_txn(bus, 1, 0x50, 0x3C)
    assert_clean(bus)


@cocotb.test()
async def test_data_nack(dut):
    """Data NACK: ACK_ERR=1, ERR_DATA=1, STOP issued, count not incremented."""
    bus = I2CBus(dut, addr7=0x50, ack_data=False)
    await init(dut, bus)

    st = await write(dut, bus, 0x50, 0x99)

    t = bus.txns[0]
    assert t["acked_addr"] and t["data"] == [0x99] and t["stop"]
    assert st == {"busy": 0, "ack_err": 1, "err_data": 1, "done": 0, "cnt": 0}, st
    assert_clean(bus)


@cocotb.test()
async def test_clock_stretching(dut):
    """Slave holds SCL low after every falling edge; master must wait and stay correct."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus)

    for stretch in (10, 60, 333):
        bus.reset_slave()  # clear the recorded transactions / timing between runs
        bus.stretch = stretch
        await ClockCycles(dut.clk, 50)

        t0 = bus.cycle
        base_cnt = status(dut)["cnt"]
        st = await write(dut, bus, 0x50, 0xC3, timeout=40000)
        elapsed = bus.cycle - t0

        expect_txn(bus, 0, 0x50, 0xC3)
        assert st["ack_err"] == 0 and st["done"] == 1
        assert st["cnt"] == (base_cnt + 1) & 0xF
        assert elapsed > 18 * stretch, f"stretch={stretch}: finished too fast ({elapsed} cycles)"
        assert_clean(bus)  # includes SCL-high >= 4 us measured on the real (stretched) line
        dut._log.info(f"stretch={stretch}: OK in {elapsed} cycles")


@cocotb.test()
async def test_start_ignored_while_busy(dut):
    """A START strobe in the middle of a transaction must not restart or corrupt it."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus)

    await load(dut, bus, 0x50, 0x5A)
    await strobe(dut, bus, START)
    await ClockCycles(dut.clk, 700)  # somewhere in the address byte
    assert status(dut)["busy"] == 1
    await load_during_busy(dut, bus)
    await strobe(dut, bus, START)  # ignored
    await wait_done(dut)

    assert len(bus.txns) == 1, f"{len(bus.txns)} transactions started"
    expect_txn(bus, 0, 0x50, 0x5A)  # LD_ADDR/LD_DATA strobes while busy were ignored too
    assert status(dut)["cnt"] == 1
    assert_clean(bus)


async def load_during_busy(dut, bus):
    """Try to overwrite addr/data mid-transaction; the DUT must ignore it."""
    await load(dut, bus, 0x7E, 0xFF)


@cocotb.test()
async def test_start_held_high_through_reset(dut):
    """START already high when reset is released must not launch a transaction."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus, ctrl=START)

    await ClockCycles(dut.clk, 300)
    assert status(dut)["busy"] == 0
    assert not bus.txns, "transaction started because START was high at reset"

    bus.ctrl = 0
    await ClockCycles(dut.clk, 20)
    assert status(dut)["busy"] == 0

    st = await write(dut, bus, 0x50, 0x11)  # a real rising edge still works
    assert st["done"] == 1 and st["cnt"] == 1
    expect_txn(bus, 0, 0x50, 0x11)
    assert_clean(bus)


@cocotb.test()
async def test_back_to_back_bus_free_time(dut):
    """Two transactions in a row: STOP-to-START spacing must meet tBUF (4.7 us)."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus)

    await load(dut, bus, 0x50, 0xDE)
    await strobe(dut, bus, START)
    await wait_done(dut)
    await load(dut, bus, data=0xAD)
    await strobe(dut, bus, START)  # issued as early as the host can
    await wait_done(dut)

    assert len(bus.txns) == 2
    expect_txn(bus, 0, 0x50, 0xDE)
    expect_txn(bus, 1, 0x50, 0xAD)
    gap = bus.start_cycles[1] - bus.stop_cycles[0]
    assert gap >= MIN_BUS_FREE, f"bus-free time only {gap} cycles ({gap / 10:.1f} us)"
    assert status(dut)["cnt"] == 2
    assert_clean(bus)


@cocotb.test()
async def test_reset_mid_transaction(dut):
    """Reset in the middle of a transfer releases the bus and returns to idle."""
    bus = I2CBus(dut, addr7=0x50)
    await init(dut, bus)

    await load(dut, bus, 0x50, 0xF0)
    await strobe(dut, bus, START)
    await ClockCycles(dut.clk, 900)
    assert status(dut)["busy"] == 1

    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_oe.value) == 0, "bus not released during reset"
    assert int(dut.uo_out.value) == 0
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)

    bus.reset_slave()  # a real slave would be resynchronised by the next START/STOP
    await ClockCycles(dut.clk, 200)
    assert status(dut)["busy"] == 0 and not bus.txns

    st = await write(dut, bus, 0x50, 0x0F)
    assert st["done"] == 1 and st["cnt"] == 1
    expect_txn(bus, 0, 0x50, 0x0F)
    assert_clean(bus)
