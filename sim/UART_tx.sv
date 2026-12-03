module UART_tx (
    input  logic clk, rst_n, trmt,
    input  logic [7:0] tx_data,
    output logic TX, tx_done
);
    logic [12:0] counter;
    logic [3:0] bits_sent;
    logic [8:0] shift_reg;

    // States for waiting, transmitting the UART data, and completing transmission
    typedef enum logic [1:0] {
        IDLE,
        SEND,
        DONE
    } state_t;

    state_t state, next_state;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            counter   <= 0;
            shift_reg <= '1;
            bits_sent <= 0;
            tx_done   <= 0;
            state     <= IDLE;
        end else begin
            state <= next_state;

            case (state)
                IDLE: begin
                    counter   <= 0;
                    bits_sent <= 0;

                    if (trmt) begin
                        // Load the data with a 0 in the lsb
                        shift_reg <= {tx_data, 1'b0};
                        tx_done   <= 0;
                    end
                end

                SEND: begin
                    if (counter == 13'd5207) begin
                        counter   <= 0;
                        // Shift in ones for the stop bit and idle.
                        shift_reg <= {1'b1, shift_reg[8:1]};
                        bits_sent <= bits_sent + 1'b1;

                        // Count the start, payload, and stop intervals.
                        if (bits_sent == 4'd9)
                            tx_done <= 1;
                    end else begin
                        counter <= counter + 1'b1;
                    end
                end

                DONE: begin
                    counter   <= 0;
                    bits_sent <= 0;

                    if (trmt) begin
                        shift_reg <= {tx_data, 1'b0};
                        tx_done   <= 0;
                    end else begin
                        shift_reg <= '1;
                    end
                end
            endcase
        end
    end

    always_comb begin
        next_state = IDLE;

        case (state)
            IDLE: begin
                if (trmt)
                    next_state = SEND;
                else
                    next_state = IDLE;
            end

            SEND: begin
                if ((bits_sent == 4'd9) && (counter == 13'd5207))
                    next_state = DONE;
                else
                    next_state = SEND;
            end

            DONE: begin
                if (trmt)
                    next_state = SEND;
                else
                    next_state = IDLE;
            end

            default: next_state = IDLE;
        endcase
    end

    // Drive TX from the shift register's least significant bit.
    assign TX = shift_reg[0];

endmodule