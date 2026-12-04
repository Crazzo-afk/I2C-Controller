/*
 * Copyright (c) 2026 YYJR
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

// Single-master I2C write controller (7-bit address, one data byte per
// transaction, standard mode ~100 kHz at 10 MHz clk).
//
// Pin interface
//   ui_in[7:0]  BUS      shared 8-bit value bus (address on [6:0], data on [7:0])
//   uio[0]      SDA      open-drain, needs external pull-up
//   uio[1]      SCL      open-drain, needs external pull-up (clock stretching supported)
//   uio[2]      LD_ADDR  rising edge: latch BUS[6:0] as the 7-bit slave address
//   uio[3]      LD_DATA  rising edge: latch BUS[7:0] as the data byte
//   uio[4]      START    rising edge: begin a write transaction (ignored while busy)
//   uio[7:5]    unused inputs
//   uo[0]       BUSY     high from START until the STOP condition is finished
//   uo[1]       ACK_ERR  a NACK was received (cleared on next START)
//   uo[2]       ERR_DATA with ACK_ERR: 0 = address NACKed, 1 = data NACKed
//   uo[3]       DONE     last transaction completed with no NACK (cleared on next START)
//   uo[7:4]     OK_CNT   number of successful transactions (wraps at 16)
//
// Host protocol: put a value on BUS, raise the matching strobe, keep BUS
// stable while the strobe is high (>= 4 clk cycles), then lower the strobe.
// All strobes/SDA/SCL inputs are 2-flop synchronized.

module tt_um_i2c_master (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

    // One I2C "phase" = CLK_DIV clk cycles; 4 phases per SCL period.
    // clk = 10 MHz, CLK_DIV = 25 -> SCL ~ 98 kHz (2 extra cycles per SCL rise
    // are spent confirming that the line really went high).
    localparam [7:0] CLK_DIV = 8'd25;

    localparam [2:0] ST_IDLE  = 3'd0,
                     ST_START = 3'd1,
                     ST_TX    = 3'd2,   // 8 bits, used for address and data
                     ST_ACK   = 3'd3,
                     ST_STOP  = 3'd4;

    // ------------------------------------------------------------------
    // Input synchronizers (reset to 1 = idle level, so a pin that is held
    // high during reset does not create a false rising edge)
    // ------------------------------------------------------------------
    reg [1:0] sda_sync, scl_sync;
    reg [1:0] ld_addr_sync, ld_data_sync, start_sync;
    reg       ld_addr_prev, ld_data_prev, start_prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sda_sync     <= 2'b11;
            scl_sync     <= 2'b11;
            ld_addr_sync <= 2'b11;
            ld_data_sync <= 2'b11;
            start_sync   <= 2'b11;
            ld_addr_prev <= 1'b1;
            ld_data_prev <= 1'b1;
            start_prev   <= 1'b1;
        end else begin
            sda_sync     <= {sda_sync[0],     uio_in[0]};
            scl_sync     <= {scl_sync[0],     uio_in[1]};
            ld_addr_sync <= {ld_addr_sync[0], uio_in[2]};
            ld_data_sync <= {ld_data_sync[0], uio_in[3]};
            start_sync   <= {start_sync[0],   uio_in[4]};
            ld_addr_prev <= ld_addr_sync[1];
            ld_data_prev <= ld_data_sync[1];
            start_prev   <= start_sync[1];
        end
    end

    wire sda_in       = sda_sync[1];
    wire scl_in       = scl_sync[1];
    wire ld_addr_rise = ld_addr_sync[1] & ~ld_addr_prev;
    wire ld_data_rise = ld_data_sync[1] & ~ld_data_prev;
    wire start_rise   = start_sync[1]   & ~start_prev;

    // ------------------------------------------------------------------
    // Core FSM
    // ------------------------------------------------------------------
    reg [2:0] state;
    reg [7:0] clk_cnt;
    reg [1:0] phase;        // 0..3 within one SCL period
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;
    reg [6:0] addr_reg;
    reg [7:0] data_reg;
    reg       stage;        // 0 = address byte, 1 = data byte

    reg       scl_rel;      // 1 = SCL released (high), 0 = pulled low
    reg       sda_rel;      // 1 = SDA released (high), 0 = pulled low

    reg       busy;
    reg       ack_error;
    reg       err_stage;
    reg       done;
    reg [3:0] ok_count;

    // We released SCL but the line is still low: a slave is stretching it
    // (or the line has not risen yet). Freeze the timing until it is high.
    wire stretch = scl_rel & ~scl_in;
    wire tick    = (clk_cnt == (CLK_DIV - 8'd1)) & ~stretch;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            clk_cnt   <= 8'd0;
            phase     <= 2'd0;
            bit_idx   <= 3'd7;
            shift_reg <= 8'd0;
            addr_reg  <= 7'd0;
            data_reg  <= 8'd0;
            stage     <= 1'b0;
            scl_rel   <= 1'b1;
            sda_rel   <= 1'b1;
            busy      <= 1'b0;
            ack_error <= 1'b0;
            err_stage <= 1'b0;
            done      <= 1'b0;
            ok_count  <= 4'd0;
        end else if (state == ST_IDLE) begin
            scl_rel <= 1'b1;
            sda_rel <= 1'b1;
            busy    <= 1'b0;
            clk_cnt <= 8'd0;
            phase   <= 2'd0;

            if (ld_addr_rise) addr_reg <= ui_in[6:0];
            if (ld_data_rise) data_reg <= ui_in;

            if (start_rise) begin
                state     <= ST_START;
                busy      <= 1'b1;
                ack_error <= 1'b0;
                err_stage <= 1'b0;
                done      <= 1'b0;
                stage     <= 1'b0;
            end
        end else begin
            if (!stretch) begin
                if (tick) clk_cnt <= 8'd0;
                else      clk_cnt <= clk_cnt + 8'd1;
            end

            if (tick) begin
                phase <= phase + 2'd1;

                case (state)
                    // START: SDA falls while SCL is high
                    ST_START: begin
                        case (phase)
                            2'd0: begin scl_rel <= 1'b1; sda_rel <= 1'b1; end
                            2'd1: sda_rel <= 1'b0;
                            2'd2: ;
                            2'd3: begin
                                scl_rel   <= 1'b0;
                                shift_reg <= {addr_reg, 1'b0};  // 7-bit addr + W
                                bit_idx   <= 3'd7;
                                state     <= ST_TX;
                            end
                        endcase
                    end

                    // 8 data bits, MSB first. SDA changes only while SCL is low.
                    ST_TX: begin
                        case (phase)
                            2'd0: sda_rel <= shift_reg[bit_idx];
                            2'd1: scl_rel <= 1'b1;
                            2'd2: ;
                            2'd3: begin
                                scl_rel <= 1'b0;
                                if (bit_idx == 3'd0) state   <= ST_ACK;
                                else                 bit_idx <= bit_idx - 3'd1;
                            end
                        endcase
                    end

                    // 9th clock: release SDA, sample slave ACK (0) / NACK (1)
                    ST_ACK: begin
                        case (phase)
                            2'd0: sda_rel <= 1'b1;
                            2'd1: scl_rel <= 1'b1;
                            2'd2: begin
                                if (sda_in) begin
                                    ack_error <= 1'b1;
                                    err_stage <= stage;
                                end
                            end
                            2'd3: begin
                                scl_rel <= 1'b0;
                                if (stage == 1'b0 && !ack_error) begin
                                    stage     <= 1'b1;
                                    shift_reg <= data_reg;
                                    bit_idx   <= 3'd7;
                                    state     <= ST_TX;
                                end else begin
                                    state <= ST_STOP;   // data sent, or NACK abort
                                end
                            end
                        endcase
                    end

                    // STOP: SDA rises while SCL is high
                    ST_STOP: begin
                        case (phase)
                            2'd0: begin scl_rel <= 1'b0; sda_rel <= 1'b0; end
                            2'd1: scl_rel <= 1'b1;
                            2'd2: ;
                            2'd3: begin
                                sda_rel <= 1'b1;
                                state   <= ST_IDLE;
                                if (!ack_error) begin
                                    done     <= 1'b1;
                                    ok_count <= ok_count + 4'd1;
                                end
                            end
                        endcase
                    end

                    default: state <= ST_IDLE;
                endcase
            end
        end
    end

    // Open-drain outputs: never drive 1, only pull low or release.
    assign uio_out = 8'h00;
    assign uio_oe  = {6'b000000, ~scl_rel, ~sda_rel};

    assign uo_out  = {ok_count, done, err_stage, ack_error, busy};

    wire _unused = &{ena, uio_in[7:5], 1'b0};

endmodule

`default_nettype wire
