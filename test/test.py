import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, FallingEdge


async def reset_dut(dut):
    """Aplica reset activo en bajo y deja las entradas limpias."""
    dut.ena.value = 1
    dut.ui_in.value = 0
    dut.uio_in.value = 0xFF  # SDA en alto (pull-up) por defecto
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


@cocotb.test()
async def test_i2c_write_with_ack(dut):
    """Verifica START, envío de dirección (7 bits + W=0), ACK, dato 0xA5, ACK y STOP."""
    # Reloj de 10 MHz (periodo de 100 ns) -> con CLK_DIV=25, SCL ~ 100 kHz
    clock = Clock(dut.clk, 100, unit="ns")
    cocotb.start_soon(clock.start())

    await reset_dut(dut)

    slave_addr = 0x50  # Dirección I2C de 7 bits de prueba
    expected_addr_byte = (slave_addr << 1) | 0  # Escritura (R/W = 0) -> 0xA0
    expected_data_byte = 0xA5

    # Configurar dirección en ui_in[6:0] y lanzar pulso de START en ui_in[7]
    dut.ui_in.value = slave_addr
    await ClockCycles(dut.clk, 2)
    dut.ui_in.value = (1 << 7) | slave_addr
    await ClockCycles(dut.clk, 2)
    dut.ui_in.value = slave_addr  # Volver START a 0 tras iniciar

    # Esperar a que el maestro entre en estado ocupado (busy = uo_out[0])
    for _ in range(200):
        await RisingEdge(dut.clk)
        if int(dut.uo_out.value) & 0x01:
            break

    assert (int(dut.uo_out.value) & 0x01) == 1, "El módulo no activó 'busy' tras START"

    # Monitorear bits transmitidos en SDA cuando SCL está alto (muestreo I2C)
    # y responder con ACK (SDA=0) en el 9º pulso de SCL de cada byte
    sampled_bits = []
    scl_prev = int((int(dut.uio_out.value) >> 1) & 0x1)
    scl_high_pulses = 0

    for _ in range(4000):
        await RisingEdge(dut.clk)
        uio_out_val = int(dut.uio_out.value)
        uio_oe_val = int(dut.uio_oe.value)
        scl = (uio_out_val >> 1) & 0x1
        sda_drv = uio_out_val & 0x1
        sda_oe = uio_oe_val & 0x1

        # Si el maestro libera SDA (sda_oe == 0), el pull-up deja SDA en 1 salvo que el esclavo tire a 0
        sda_line = 0 if (sda_oe == 1 and sda_drv == 0) else 1

        # Flanco de subida de SCL
        if scl_prev == 0 and scl == 1:
            scl_high_pulses += 1
            if scl_high_pulses <= 8:
                sampled_bits.append(sda_line)
            elif scl_high_pulses == 9:
                # Esclavo envía ACK (0) en el 9º ciclo de reloj
                dut.uio_in.value = 0xFE  # bit 0 = 0 (ACK), resto en 1
            elif 10 <= scl_high_pulses <= 17:
                dut.uio_in.value = 0xFF  # liberar SDA para leer bit de dato
                sampled_bits.append(sda_line)
            elif scl_high_pulses == 18:
                # Esclavo envía ACK (0) tras el byte de datos
                dut.uio_in.value = 0xFE

        # Flanco de bajada de SCL tras el 9º o 18º pulso: liberar ACK del esclavo
        if scl_prev == 1 and scl == 0 and scl_high_pulses in (9, 18):
            dut.uio_in.value = 0xFF

        scl_prev = scl

        # Salir cuando termine la transacción (busy vuelve a 0 tras haber iniciado)
        if scl_high_pulses >= 18 and ((int(dut.uo_out.value) & 0x01) == 0):
            break

    assert len(sampled_bits) >= 16, f"Solo se capturaron {len(sampled_bits)} bits, se esperaban 16"

    rx_addr = 0
    for b in sampled_bits[0:8]:
        rx_addr = (rx_addr << 1) | b

    rx_data = 0
    for b in sampled_bits[8:16]:
        rx_data = (rx_data << 1) | b

    assert rx_addr == expected_addr_byte, (
        f"Dirección/R-W incorrecta: se leyó 0x{rx_addr:02X}, se esperaba 0x{expected_addr_byte:02X}"
    )
    assert rx_data == expected_data_byte, (
        f"Dato incorrecto: se leyó 0x{rx_data:02X}, se esperaba 0x{expected_data_byte:02X}"
    )

    uo_final = int(dut.uo_out.value)
    ack_err = (uo_final >> 1) & 0x1
    tx_cnt = (uo_final >> 2) & 0x3F

    assert ack_err == 0, "Se reportó ack_error=1 a pesar de enviar ACK"
    assert tx_cnt == 1, f"Se esperaba tx_count=1, se obtuvo {tx_cnt}"
    dut._log.info(f"OK -> Addr+W: 0x{rx_addr:02X}, Data: 0x{rx_data:02X}, tx_count: {tx_cnt}")
