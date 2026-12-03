`timescale 1ns/1ps
module can_simplified #(
    parameter int CLKS_PER_BIT = 100
)(
    input logic clk,
    input logic rst_n,
    input logic tx_start_i,
    input logic [10:0] tx_id_i,
    input logic [7:0] tx_data_i,
    output logic tx_busy_o,
    output logic tx_done_o,
    output logic arb_lost_o,
    output logic [10:0] rx_id_o,
    output logic [7:0] rx_data_o,
    output logic rx_valid_o,
    output logic can_tx_o,
    input logic can_rx_i
);

    typedef enum logic [2:0] {
        IDLE,
        TX_DATA,
        TX_ACK,
        TX_END,
        RX_DATA,
        RX_ACK,
        RX_END
    } state_t;

    state_t state;

    logic [1:0] rx_sync;
    logic rx_bit;
    logic sof_edge;

    logic [$clog2(CLKS_PER_BIT)-1:0] timer;
    logic bit_tick;
    logic sample_tick;

    logic [26:0] tx_shift;
    logic [26:0] rx_shift;
    logic [5:0] bit_cnt;
    logic [7:0] crc_tx;
    logic [7:0] crc_rx;
    logic [2:0] end_cnt;
    logic ack_received;

    function automatic logic [7:0] crc8(input logic [18:0] data);
        logic [7:0] crc;
        logic feedback;
        begin
            crc = 8'h00;
            for (int i = 18; i >= 0; i--) begin
                feedback = crc[7] ^ data[i];
                crc = {crc[6:0], 1'b0};
                if (feedback)
                    crc = crc ^ 8'h07;
            end
            return crc;
        end
    endfunction

    assign rx_bit = rx_sync[1];
    assign sof_edge = (rx_sync == 2'b10);
    assign bit_tick = (timer == CLKS_PER_BIT - 1);
    assign sample_tick = (timer == (CLKS_PER_BIT * 3) / 4);
    assign tx_busy_o = (state == TX_DATA || state == TX_ACK || state == TX_END);

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            rx_sync <= 2'b11;
        else
            rx_sync <= {rx_sync[0], can_rx_i};
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            timer <= '0;
        else if ((state == IDLE && (tx_start_i || sof_edge)) || bit_tick)
            timer <= '0;
        else
            timer <= timer + 1'b1;
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            tx_shift <= '0;
            rx_shift <= '0;
            bit_cnt <= '0;
            end_cnt <= '0;
            crc_tx <= '0;
            crc_rx <= '0;
            rx_id_o <= '0;
            rx_data_o <= '0;
            tx_done_o <= 1'b0;
            rx_valid_o <= 1'b0;
            arb_lost_o <= 1'b0;
            can_tx_o <= 1'b1;
            ack_received <= 1'b0;
        end else begin
            tx_done_o <= 1'b0;
            rx_valid_o <= 1'b0;
            arb_lost_o <= 1'b0;

            case (state)

                IDLE: begin
                    can_tx_o <= 1'b1;

                    if (tx_start_i && !sof_edge) begin
                        tx_shift <= {tx_id_i, tx_data_i, 8'h00};
                        crc_tx <= crc8({tx_id_i, tx_data_i});
                        bit_cnt <= 6'd26;
                        can_tx_o <= 1'b0;
                        state <= TX_DATA;
                    end else if (sof_edge) begin
                        rx_shift <= '0;
                        bit_cnt <= 6'd26;
                        state <= RX_DATA;
                    end
                end

                TX_DATA: begin
                    if (sample_tick && can_tx_o && !rx_bit) begin
                        arb_lost_o <= 1'b1;
                        can_tx_o <= 1'b1;
                        state <= IDLE;
                    end

                    if (bit_tick) begin
                        if (bit_cnt > 0) begin
                            can_tx_o <= tx_shift[26];
                            tx_shift <= {tx_shift[25:0], 1'b0};
                            bit_cnt <= bit_cnt - 1'b1;
                        end else begin
                            can_tx_o <= 1'b1;
                            ack_received <= 1'b0;
                            state <= TX_ACK;
                        end
                    end
                end

                TX_ACK: begin
                    if (sample_tick)
                        ack_received <= !rx_bit;

                    if (bit_tick) begin
                        can_tx_o <= 1'b1;
                        end_cnt <= 3'd7;
                        state <= TX_END;
                    end
                end

                TX_END: begin
                    if (bit_tick) begin
                        if (end_cnt > 1)
                            end_cnt <= end_cnt - 1'b1;
                        else begin
                            can_tx_o <= 1'b1;
                            tx_done_o <= ack_received;
                            state <= IDLE;
                        end
                    end
                end

                RX_DATA: begin
                    if (sample_tick) begin
                        rx_shift <= {rx_shift[25:0], rx_bit};

                        if (bit_cnt > 0)
                            bit_cnt <= bit_cnt - 1'b1;
                        else begin
                            crc_rx <= crc8(rx_shift[26:8]);
                            state <= RX_ACK;
                        end
                    end
                end

                RX_ACK: begin
                    can_tx_o <= 1'b0;

                    if (bit_tick) begin
                        can_tx_o <= 1'b1;

                        if (crc_rx == rx_shift[7:0]) begin
                            rx_id_o <= rx_shift[26:16];
                            rx_data_o <= rx_shift[15:8];
                            rx_valid_o <= 1'b1;
                        end

                        end_cnt <= 3'd7;
                        state <= RX_END;
                    end
                end

                RX_END: begin
                    can_tx_o <= 1'b1;

                    if (bit_tick) begin
                        if (end_cnt > 1)
                            end_cnt <= end_cnt - 1'b1;
                        else
                            state <= IDLE;
                    end
                end

                default: begin
                    state <= IDLE;
                    can_tx_o <= 1'b1;
                end
            endcase
        end
    end

endmodule
