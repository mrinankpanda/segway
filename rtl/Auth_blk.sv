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

    //instantiates UART receiver
    UART_rx uart_rx1 (
        .clk(clk),
        .rst_n(rst_n),
        .RX(RX),
        .clr_rdy(clr_rx_rdy),
        .rx_data(rx_data),
        .rdy(rx_rdy)
    );

    // clears ready after reading each byte it receives
    assign clr_rx_rdy = rx_rdy;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            state <= OFF;
        else
            state <= next_state;
    end

    always_comb begin
        next_state = state;
        pwr_up = 1'b0;

        case (state)
            //if it receives that it is connected then it powers it up
            OFF: begin
                if (rx_rdy && rx_data == 8'h47)
                    next_state = AUTHORIZED;
            end

            AUTHORIZED: begin
                pwr_up = 1'b1;

                //if it receives that its disconnected and the rider is off it turns it off. If not it remains on.
                if (rx_rdy && rx_data == 8'h53) begin
                    if (rider_off)
                        next_state = OFF;
                    else
                        next_state = WAIT_OFF;
                end
            end

            WAIT_OFF: begin
                // Keep power on until the rider leaves or reconnects
                pwr_up = 1'b1;

                // Reconnect wins if rider-off arrives concurrently.
                if (rx_rdy && rx_data == 8'h47)
                    next_state = AUTHORIZED;
                else if (rider_off)
                    next_state = OFF;
            end

            default: next_state = OFF;
        endcase
    end

endmodule