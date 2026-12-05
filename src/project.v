/*
 * Copyright (c) 2026 YYJR
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Single-master I2C byte-command engine.
//
// The host (RP2040, or an FPGA sequencer) does the
// thinking; the chip does one I2C primitive per command and holds SCL low
// between commands, so any number of bytes can be written or read.
//
// Pins
//   ui[7:0]    TX byte (address+R/W for START, data for WRITE, bit0 = NACK for READ)
//   uo[7:0]    RX byte (last byte received by READ)
//   uio[0]     SDA     open-drain (needs pull-up)
//   uio[1]     SCL     open-drain (needs pull-up, clock stretching supported)
//   uio[2]     STROBE  in : rising edge executes the command on CMD / ui
//   uio[3]     CMD0    in
//   uio[4]     CMD1    in
//   uio[5]     TIMEOUT out: SCL stuck low too long, transfer aborted (bus released)
//   uio[6]     NACK    out: START address or WRITE byte was NACKed (bus auto-STOPped)
//   uio[7]     BUSY    out: command in progress
//
// CMD[1:0] = {CMD1, CMD0}
//   00 START  START (bus idle) or repeated START (bus held), then send ui as
//             the address byte {addr7, R/W}. Sets NACK if nobody answers.
//   01 WRITE  send ui as one byte. Sets NACK if the slave NACKs.
//   10 READ   receive one byte into uo, then send ACK (ui[0]=0) or NACK (ui[0]=1).
//             Use NACK on the last byte of a read.
//   11 STOP   send STOP, release the bus.
//
// WRITE / READ / STOP are ignored unless a START has been done and the bus
// is still held, so an unconditional STOP at the end of a sequence is safe.
// A NACK (on address or data) triggers an automatic STOP.
// NACK and TIMEOUT are cleared whenever a new command is accepted.
//
// Host protocol: set ui and CMD, then raise STROBE. Keep ui/CMD stable until
// BUSY goes high (>= 4 clk cycles), lower STROBE, then wait for BUSY low.
// Commands strobed while BUSY is high are ignored. STROBE idles low.
//
// Sequence examples (7-bit addr 0x76 -> write byte 0xEC, read byte 0xED)
//   write reg 0xF4 = 0x27 : START 0xEC, WRITE 0xF4, WRITE 0x27, STOP
//   read 6 bytes @ 0xF7   : START 0xEC, WRITE 0xF7, START 0xED,
//                           READ(ACK) x5, READ(NACK), STOP
//   OLED stream           : START 0x78, WRITE 0x40, WRITE data x N, STOP

module tt_um_i2c_master #(
    // One I2C phase = CLK_DIV clk cycles, 4 phases per SCL period.
    // clk = 10 MHz, CLK_DIV = 25 -> SCL ~ 98 kHz.
    parameter [7:0]  CLK_DIV        = 8'd25,
    // Max clk cycles SCL may stay low after we released it (25 ms at 10 MHz).
    parameter [17:0] TIMEOUT_CYCLES = 18'd250000
) (
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    input  wire       ena,
    input  wire       clk,
    input  wire       rst_n
);

    localparam [2:0] ST_IDLE  = 3'd0,   // bus free
                     ST_HELD  = 3'd1,   // bus ours, SCL low, waiting for command
                     ST_START = 3'd2,
                     ST_TX    = 3'd3,
                     ST_RXACK = 3'd4,   // read slave ACK after a TX byte
                     ST_RX    = 3'd5,
                     ST_TXACK = 3'd6,   // send ACK/NACK after an RX byte
                     ST_STOP  = 3'd7;

    localparam [1:0] CMD_START = 2'd0,
                     CMD_WRITE = 2'd1,
                     CMD_READ  = 2'd2,
                     CMD_STOP  = 2'd3;

    // ------------------------------------------------------------------
    // Input synchronizers
    // ------------------------------------------------------------------
    reg [1:0] sda_sync, scl_sync, strobe_sync, cmd0_sync, cmd1_sync;
    reg       strobe_prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sda_sync    <= 2'b11;
            scl_sync    <= 2'b11;
            strobe_sync <= 2'b11;   
            cmd0_sync   <= 2'b00;
            cmd1_sync   <= 2'b00;
            strobe_prev <= 1'b1;
        end else begin
            sda_sync    <= {sda_sync[0],    uio_in[0]};
            scl_sync    <= {scl_sync[0],    uio_in[1]};
            strobe_sync <= {strobe_sync[0], uio_in[2]};
            cmd0_sync   <= {cmd0_sync[0],   uio_in[3]};
            cmd1_sync   <= {cmd1_sync[0],   uio_in[4]};
            strobe_prev <= strobe_sync[1];
        end
    end

    wire       sda_in      = sda_sync[1];
    wire       scl_in      = scl_sync[1];
    wire       strobe_rise = strobe_sync[1] & ~strobe_prev;
    wire [1:0] cmd         = {cmd1_sync[1], cmd0_sync[1]};

    // ------------------------------------------------------------------
    // Core FSM
    // ------------------------------------------------------------------
    reg [2:0]  state;
    reg [7:0]  clk_cnt;
    reg [1:0]  phase;
    reg [2:0]  bit_idx;
    reg [7:0]  shift_reg;
    reg [7:0]  rx_data;
    reg        ack_bit;       // value to send in TXACK: 0 = ACK, 1 = NACK
    reg        scl_rel;       // 1 = SCL released, 0 = pulled low
    reg        sda_rel;
    reg        busy;
    reg        nack;
    reg        timeout;
    reg [17:0] to_cnt;

    wire stretch = scl_rel & ~scl_in;
    wire tick    = (clk_cnt == (CLK_DIV - 8'd1)) & ~stretch;
    wire held    = (state == ST_HELD);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            clk_cnt   <= 8'd0;
            phase     <= 2'd0;
            bit_idx   <= 3'd7;
            shift_reg <= 8'd0;
            rx_data   <= 8'd0;
            ack_bit   <= 1'b0;
            scl_rel   <= 1'b1;
            sda_rel   <= 1'b1;
            busy      <= 1'b0;
            nack      <= 1'b0;
            timeout   <= 1'b0;
            to_cnt    <= 18'd0;
        end else if (state == ST_IDLE || state == ST_HELD) begin
            // Waiting for a command
            clk_cnt <= 8'd0;
            phase   <= 2'd0;
            to_cnt  <= 18'd0;
            if (state == ST_IDLE) begin
                scl_rel <= 1'b1;
                sda_rel <= 1'b1;
            end

            if (strobe_rise) begin
                case (cmd)
                    CMD_START: begin
                        busy      <= 1'b1;
                        nack      <= 1'b0;
                        timeout   <= 1'b0;
                        shift_reg <= ui_in;
                        bit_idx   <= 3'd7;
                        state     <= ST_START;
                    end
                    CMD_WRITE: if (held) begin
                        busy      <= 1'b1;
                        nack      <= 1'b0;
                        timeout   <= 1'b0;
                        shift_reg <= ui_in;
                        bit_idx   <= 3'd7;
                        state     <= ST_TX;
                    end
                    CMD_READ: if (held) begin
                        busy      <= 1'b1;
                        nack      <= 1'b0;
                        timeout   <= 1'b0;
                        ack_bit   <= ui_in[0];
                        bit_idx   <= 3'd7;
                        state     <= ST_RX;
                    end
                    CMD_STOP: if (held) begin
                        busy      <= 1'b1;
                        nack      <= 1'b0;
                        timeout   <= 1'b0;
                        state     <= ST_STOP;
                    end
                endcase
            end
        end else begin
            // Executing a command
            if (!stretch) begin
                clk_cnt <= tick ? 8'd0 : clk_cnt + 8'd1;
                to_cnt  <= 18'd0;
            end else if (to_cnt == (TIMEOUT_CYCLES - 18'd1)) begin
                // SCL stuck low: give up and release the bus
                state   <= ST_IDLE;
                scl_rel <= 1'b1;
                sda_rel <= 1'b1;
                busy    <= 1'b0;
                timeout <= 1'b1;
                to_cnt  <= 18'd0;
            end else begin
                to_cnt <= to_cnt + 18'd1;
            end

            if (tick) begin
                phase <= phase + 2'd1;

                case (state)
                    // (Repeated) START. SDA is released while SCL is low, then
                    // SCL rises, then SDA falls while SCL is high.
                    ST_START: begin
                        case (phase)
                            2'd0: sda_rel <= 1'b1;
                            2'd1: scl_rel <= 1'b1;
                            2'd2: sda_rel <= 1'b0;
                            2'd3: begin
                                scl_rel <= 1'b0;
                                state   <= ST_TX;      // shift_reg holds the address byte
                            end
                        endcase
                    end

                    ST_TX: begin
                        case (phase)
                            2'd0: sda_rel <= shift_reg[bit_idx];
                            2'd1: scl_rel <= 1'b1;
                            2'd2: ;
                            2'd3: begin
                                scl_rel <= 1'b0;
                                if (bit_idx == 3'd0) state   <= ST_RXACK;
                                else                 bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    ST_RXACK: begin
                        case (phase)
                            2'd0: sda_rel <= 1'b1;
                            2'd1: scl_rel <= 1'b1;
                            2'd2: if (sda_in) nack <= 1'b1;
                            2'd3: begin
                                scl_rel <= 1'b0;
                                if (nack) begin
                                    state <= ST_STOP;       // auto STOP after NACK
                                end else begin
                                    state <= ST_HELD;
                                    busy  <= 1'b0;
                                end
                            end
                        endcase
                    end

                    ST_RX: begin
                        case (phase)
                            2'd0: sda_rel <= 1'b1;
                            2'd1: scl_rel <= 1'b1;
                            2'd2: shift_reg <= {shift_reg[6:0], sda_in};
                            2'd3: begin
                                scl_rel <= 1'b0;
                                if (bit_idx == 3'd0) begin
                                    rx_data <= shift_reg;
                                    state   <= ST_TXACK;
                                end else begin
                                    bit_idx <= bit_idx - 3'd1;
                                end
                            end
                        endcase
                    end

                    ST_TXACK: begin
                        case (phase)
                            2'd0: sda_rel <= ack_bit;       // 0 = pull low = ACK
                            2'd1: scl_rel <= 1'b1;
                            2'd2: ;
                            2'd3: begin
                                scl_rel <= 1'b0;
                                state   <= ST_HELD;
                                busy    <= 1'b0;
                            end
                        endcase
                    end

                    // STOP: SDA rises while SCL is high
                    ST_STOP: begin
                        case (phase)
                            2'd0: sda_rel <= 1'b0;
                            2'd1: scl_rel <= 1'b1;
                            2'd2: ;
                            2'd3: begin
                                sda_rel <= 1'b1;
                                state   <= ST_IDLE;
                                busy    <= 1'b0;
                            end
                        endcase
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

    assign uo_out  = rx_data;
    assign uio_out = {busy, nack, timeout, 5'b00000};
    assign uio_oe  = {3'b111, 3'b000, ~scl_rel, ~sda_rel};

    wire _unused = &{ena, uio_in[7:5], 1'b0};

endmodule

`default_nettype wire
