module Auth_blk (
    input  logic clk, rst_n,
    input  logic RX, rider_off,
    output logic pwr_up
);
    logic [7:0] rx_data;
    logic rx_rdy, clr_rx_rdy;

    typedef enum logic [1:0] {
        OFF,
        AUTHORIZED,
        WAIT_OFF
    } state_t;

    state_t state, next_state;

    // BLE command byte and receive-ready handshake
    UART_rx uart_rx1 (
        .clk(clk),
        .rst_n(rst_n),
        .RX(RX),
        .clr_rdy(clr_rx_rdy),
        .rx_data(rx_data),
        .rdy(rx_rdy)
    );

    // one-clock byte consumption, even for unknown commands
    assign clr_rx_rdy = rx_rdy;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= OFF;
        else
            state <= next_state;
    end

    always_comb begin
        next_state = state;
        // power off by default for OFF and invalid states
        pwr_up = 1'b0;

        case (state)
            OFF: begin
                // 0x47 ('G') connection command
                if (rx_rdy && rx_data == 8'h47)
                    next_state = AUTHORIZED;
            end

            AUTHORIZED: begin
                pwr_up = 1'b1;

                // 0x53 ('S') disconnect with rider-dependent shutdown
                if (rx_rdy && rx_data == 8'h53) begin
                    if (rider_off)
                        next_state = OFF;
                    else
                        next_state = WAIT_OFF;
                end
            end

            WAIT_OFF: begin
                // power held during pending step-off
                pwr_up = 1'b1;

                // reconnect priority over simultaneous rider-off
                if (rx_rdy && rx_data == 8'h47)
                    // step-off after disconnect as the normal shutdown path
                    next_state = AUTHORIZED;
                else if (rider_off)
                    next_state = OFF;
            end

            default: next_state = OFF;
        endcase
    end

endmodule