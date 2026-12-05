<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This is a single-master I2C controller built as a **byte-command engine**. The host (the RP2040, or any microcontroller/FPGA) decides what to send; the chip performs one I2C primitive per command and holds SCL low between commands. Because of that, a transfer can be any length: write N bytes, read N bytes, chain segments with repeated START.

A command is executed by putting a byte on `ui[7:0]`, selecting the command on `CMD[1:0]` and raising `STROBE`:

| CMD1 CMD0 | Command | Function |
|:---:|---|---|
| 00 | START | START (bus idle) or repeated START (bus held), then sends `ui[7:0]` as the address byte `{addr[6:0], R/W}` |
| 01 | WRITE | Sends `ui[7:0]` as one data byte |
| 10 | READ  | Receives one byte into `uo[7:0]`, then sends ACK (`ui[0]`=0) or NACK (`ui[0]`=1). Use NACK for the last byte |
| 11 | STOP  | Sends STOP and releases the bus |

* **STROBE** is sampled on its rising edge (2-flop synchronized). Keep `ui` and `CMD` stable until `BUSY` rises, keep STROBE high at least 4 clock cycles, then wait for `BUSY` to fall. Commands strobed while `BUSY` is high are ignored. STROBE idles low.
* WRITE, READ and STOP are ignored unless a START was done and the bus is still held, so a STOP at the end of any sequence is always safe.
* If the address or a data byte is **NACKed**, the `NACK` flag is set and the controller sends a STOP by itself.
* **Clock stretching** by the slave is supported. If SCL stays low longer than the timeout (250 000 clock cycles = 25 ms at 10 MHz) the transfer is aborted, both lines are released and `TIMEOUT` is set.
* `NACK` and `TIMEOUT` are cleared when the next command is accepted.
* SDA and SCL are open-drain: the chip only pulls them low or releases them. External pull-ups (e.g. 4.7 kΩ to 3.3 V) are required; most sensor breakout boards already have them.
* With a 10 MHz clock SCL runs at about 98 kHz. The clock divider and the timeout are Verilog parameters (`CLK_DIV`, `TIMEOUT_CYCLES`).

### Example sequences (BMP280 at 0x76: write byte 0xEC, read byte 0xED)

| Goal | Commands |
|---|---|
| Write register 0xF4 = 0x27 | START 0xEC, WRITE 0xF4, WRITE 0x27, STOP |
| Read the chip ID (0xD0, returns 0x58) | START 0xEC, WRITE 0xD0, START 0xED, READ (NACK), STOP |
| Read 6 bytes from 0xF7 | START 0xEC, WRITE 0xF7, START 0xED, READ (ACK) x5, READ (NACK), STOP |
| Stream data to an I2C OLED | START (addr+W), WRITE control byte, WRITE data x N, STOP |

## How to test

1. Connect SDA (`uio[0]`) and SCL (`uio[1]`) to an I2C device with pull-ups and power it at 3.3 V.
2. Provide a 10 MHz clock and release reset.
3. For each command: set `ui`, set `CMD[1:0]` (`uio[4:3]`), raise `STROBE` (`uio[2]`) for a few clock cycles, lower it, and wait until `BUSY` (`uio[7]`) is low.
4. After a READ command the received byte is on `uo[7:0]`. Check `NACK` (`uio[6]`) and `TIMEOUT` (`uio[5]`) after each command.

Quick check with a BMP280: START 0xEC, WRITE 0xD0, START 0xED, READ (NACK), STOP. `uo[7:0]` should read 0x58 and `NACK` must stay low.

The cocotb tests in `test/` run the design against a small Python I2C slave model (write, read with repeated START, address NACK). A Verilog testbench with a register-file slave also covers burst reads, a 41-byte stream, data NACK, clock stretching and timeout.

## External hardware

An I2C device with pull-ups on SDA and SCL, for example a BMP280 breakout (3.3 V, address 0x76 or 0x77 depending on SDO). Other I2C targets such as EEPROMs, RTCs, IMUs or small OLED displays should work the same way, since the host controls the byte stream.
