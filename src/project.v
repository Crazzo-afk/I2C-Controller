/*
 * Copyright (c) 2026 YYJR
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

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

    // Parámetro divisor para generar SCL (ej. clk = 10 MHz -> SCL = 100 kHz -> DIV = 25 por cuarto de ciclo)
    localparam reg [7:0] CLK_DIV = 8'd25;

    // Estados de la máquina de estados (FSM) I2C
    localparam [2:0] ST_IDLE     = 3'd0,
                     ST_START    = 3'd1,
                     ST_ADDR     = 3'd2,
                     ST_ACK_ADDR = 3'd3,
                     ST_DATA     = 3'd4,
                     ST_ACK_DATA = 3'd5,
                     ST_STOP     = 3'd6;

    reg [2:0] state;
    reg [7:0] clk_cnt;
    reg [1:0] phase;      // 4 fases por cada bit SCL (0, 1, 2, 3)
    reg [2:0] bit_idx;
    reg [7:0] shift_reg;

    reg scl_out;
    reg sda_out;
    reg sda_oe;           // 1 = fuerza 0 en SDA, 0 = libera SDA (pull-up externo)

    reg busy;
    reg ack_error;
    reg [5:0] tx_count;
    reg start_d;

    wire start_edge = ui_in[7] && !start_d;
    wire sda_in     = uio_in[0];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= ST_IDLE;
            clk_cnt   <= 8'd0;
            phase     <= 2'd0;
            bit_idx   <= 3'd7;
            shift_reg <= 8'd0;
            scl_out   <= 1'b1;
            sda_out   <= 1'b1;
            sda_oe    <= 1'b0;
            busy      <= 1'b0;
            ack_error <= 1'b0;
            tx_count  <= 6'd0;
            start_d   <= 1'b0;
        end else begin
            start_d <= ui_in[7];

            if (state == ST_IDLE) begin
                scl_out <= 1'b1;
                sda_out <= 1'b1;
                sda_oe  <= 1'b0;
                busy    <= 1'b0;
                clk_cnt <= 8'd0;
                phase   <= 2'd0;

                if (start_edge) begin
                    state     <= ST_START;
                    busy      <= 1'b1;
                    ack_error <= 1'b0;
                    // Dirección de 7 bits + bit W (0 = escritura)
                    shift_reg <= {ui_in[6:0], 1'b0};
                end
            end else begin
                // Generador de tiempo de 4 fases por bit I2C
                if (clk_cnt < (CLK_DIV - 8'd1)) begin
                    clk_cnt <= clk_cnt + 8'd1;
                end else begin
                    clk_cnt <= 8'd0;
                    phase   <= phase + 2'd1;

                    case (state)
                        // Condición de START: SDA baja mientras SCL está en alto
                        ST_START: begin
                            case (phase)
                                2'd0: begin scl_out <= 1'b1; sda_oe <= 1'b0; end
                                2'd1: begin scl_out <= 1'b1; sda_oe <= 1'b1; sda_out <= 1'b0; end
                                2'd2: begin scl_out <= 1'b1; sda_oe <= 1'b1; sda_out <= 1'b0; end
                                2'd3: begin
                                    scl_out <= 1'b0;
                                    bit_idx <= 3'd7;
                                    state   <= ST_ADDR;
                                end
                            endcase
                        end

                        // Envío de 7 bits de dirección + 1 bit R/W
                        ST_ADDR: begin
                            case (phase)
                                2'd0: begin
                                    scl_out <= 1'b0;
                                    if (shift_reg[bit_idx] == 1'b0) begin
                                        sda_oe  <= 1'b1;
                                        sda_out <= 1'b0;
                                    end else begin
                                        sda_oe  <= 1'b0; // Alta impedancia (pull-up = 1)
                                    end
                                end
                                2'd1: scl_out <= 1'b1;
                                2'd2: scl_out <= 1'b1;
                                2'd3: begin
                                    scl_out <= 1'b0;
                                    if (bit_idx == 3'd0) begin
                                        state <= ST_ACK_ADDR;
                                    end else begin
                                        bit_idx <= bit_idx - 3'd1;
                                    end
                                end
                            endcase
                        end

                        // Lectura de ACK del esclavo tras dirección
                        ST_ACK_ADDR: begin
                            case (phase)
                                2'd0: begin
                                    scl_out <= 1'b0;
                                    sda_oe  <= 1'b0; // Liberar SDA para que el esclavo responda
                                end
                                2'd1: scl_out <= 1'b1;
                                2'd2: begin
                                    scl_out <= 1'b1;
                                    if (sda_in != 1'b0) begin
                                        ack_error <= 1'b1; // NACK recibido
                                    end
                                end
                                2'd3: begin
                                    scl_out   <= 1'b0;
                                    bit_idx   <= 3'd7;
                                    shift_reg <= 8'hA5; // Dato de prueba a transmitir
                                    state     <= ST_DATA;
                                end
                            endcase
                        end

                        // Envío de 8 bits de datos
                        ST_DATA: begin
                            case (phase)
                                2'd0: begin
                                    scl_out <= 1'b0;
                                    if (shift_reg[bit_idx] == 1'b0) begin
                                        sda_oe  <= 1'b1;
                                        sda_out <= 1'b0;
                                    end else begin
                                        sda_oe  <= 1'b0;
                                    end
                                end
                                2'd1: scl_out <= 1'b1;
                                2'd2: scl_out <= 1'b1;
                                2'd3: begin
                                    scl_out <= 1'b0;
                                    if (bit_idx == 3'd0) begin
                                        state <= ST_ACK_DATA;
                                    end else begin
                                        bit_idx <= bit_idx - 3'd1;
                                    end
                                end
                            endcase
                        end

                        // Lectura de ACK del esclavo tras dato
                        ST_ACK_DATA: begin
                            case (phase)
                                2'd0: begin
                                    scl_out <= 1'b0;
                                    sda_oe  <= 1'b0;
                                end
                                2'd1: scl_out <= 1'b1;
                                2'd2: begin
                                    scl_out <= 1'b1;
                                    if (sda_in != 1'b0) begin
                                        ack_error <= 1'b1;
                                    end
                                end
                                2'd3: begin
                                    scl_out <= 1'b0;
                                    state   <= ST_STOP;
                                end
                            endcase
                        end

                        // Condición de STOP: SDA sube mientras SCL está en alto
                        ST_STOP: begin
                            case (phase)
                                2'd0: begin scl_out <= 1'b0; sda_oe <= 1'b1; sda_out <= 1'b0; end
                                2'd1: begin scl_out <= 1'b1; sda_oe <= 1'b1; sda_out <= 1'b0; end
                                2'd2: begin scl_out <= 1'b1; sda_oe <= 1'b0; end // SDA sube a 1
                                2'd3: begin
                                    tx_count <= tx_count + 6'd1;
                                    state    <= ST_IDLE;
                                end
                            endcase
                        end

                        default: state <= ST_IDLE;
                    endcase
                end
            end
        end
    end

    // Asignación de pines bidireccionales uio (uio[0] = SDA, uio[1] = SCL)
    assign uio_out = {6'b000000, scl_out, sda_out};
    assign uio_oe  = {6'b000000, 1'b1,    sda_oe};

    // Asignación de salidas dedicadas uo_out
    assign uo_out  = {tx_count, ack_error, busy};

    // Evitar warnings por señales no usadas
    wire _unused = &{ena, uio_in[7:1], 1'b0};

endmodule
