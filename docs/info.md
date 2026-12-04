<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

This project is a single-master I2C write controller (standard mode, 7-bit addressing). Each time the host starts it, it performs one complete write transaction:

START | ADDR[6:0] + W(0) | ACK | DATA[7:0] | ACK | STOP

The address and data byte are loaded beforehand from the 8-bit input bus, so the same hardware can talk to any 7-bit slave address with any data byte.

Features
7-bit address, write transactions, one data byte per transaction
Open-drain SDA and SCL (the chip only pulls low or releases the line; external pull-ups are required)
Clock-stretching support: if a slave holds SCL low, the controller waits until the line is actually high
NACK handling: a NACK on the address aborts the transaction (the data byte is not sent) and a STOP is issued
Separate flags for "address NACKed" and "data NACKed"
All asynchronous inputs (SDA, SCL, strobes) go through 2-flop synchronizers
A START request that is already high while reset is released is ignored (it needs a fresh rising edge)
START/LD requests that arrive while the controller is busy are ignored

Pin description
Pin	Name	Dir	Description
ui[6:0]	BUS[6:0]	in	Shared value bus: 7-bit slave address, or data bits 6:0
ui[7]	BUS[7]	in	Data bit 7 (not used for the address)
uo[0]	BUSY	out	High from START until the STOP condition has finished
uo[1]	ACK_ERR	out	A NACK was received. Cleared when the next transaction starts
uo[2]	ERR_DATA	out	Only meaningful with ACK_ERR=1: 0 = address NACKed, 1 = data NACKed
uo[3]	DONE	out	Last transaction finished with no NACK. Cleared when the next one starts
uo[7:4]	OK_CNT[3:0]	out	Number of successful transactions since reset (wraps from 15 to 0)
uio[0]	SDA	in/out	I2C data, open-drain (needs external pull-up)
uio[1]	SCL	in/out	I2C clock, open-drain (needs external pull-up)
uio[2]	LD_ADDR	in	Rising edge latches BUS[6:0] as the slave address
uio[3]	LD_DATA	in	Rising edge latches BUS[7:0] as the data byte
uio[4]	START	in	Rising edge starts a transaction
uio[7:5]	(unused)	in	Unused inputs

## How to test

Without any slave device

Connect pull-up resistors (see below) and leave the bus empty. Load any address, load any data, pulse START. BUSY should go high for about 200 us, then low, with ACK_ERR = 1 and ERR_DATA = 0 (nobody answered the address). Only the START, the address byte, a 9th clock and the STOP appear on the bus, no data byte is sent.

With an I2C slave

Connect SDA and SCL to a slave (for example a 24C02 EEPROM at address 0x50, a PCF8574 I/O expander, or any sensor that accepts a write). Then:

Set ui_in = 0x50, pulse LD_ADDR.
Set ui_in = 0xA5, pulse LD_DATA.
Pulse START.

On a logic analyzer you should see START, 0xA0, ACK, 0xA5, ACK, STOP. Afterwards DONE = 1, ACK_ERR = 0 and OK_CNT has incremented by one. (The first byte written to an EEPROM is interpreted as its internal word address.)

Pointing the controller at an address that no device answers should give ACK_ERR = 1, ERR_DATA = 0 and DONE = 0. A slave that answers the address but NACKs the data byte gives ACK_ERR = 1, ERR_DATA = 1.

## External hardware

Two pull-up resistors, one on SDA (uio[0]) and one on SCL (uio[1]), to the same supply as the I2C slave (typically 3.3 V). Use roughly 4.7 kOhm for 100 kHz operation. Both lines are open-drain, so without pull-ups nothing will work.
Some way to drive ui_in[7:0] and uio[4:2] (the on-board DIP switches and buttons of the Tiny Tapeout demo board work, or a microcontroller such as the RP2040 on the demo board).
A logic analyzer or oscilloscope on SDA/SCL is very helpful for checking the waveforms.
An I2C slave device to talk to (optional, see "How to test").
