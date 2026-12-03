module UART_rx (
    input logic clk, rst_n, RX, clr_rdy,
    output logic [7:0] rx_data,
    output logic rdy
);
    logic RX1, RX2, RX3;
    logic [12:0] counter;
    logic [8:0] shift_reg;
    logic first;

    logic [3:0] bits_sent;
    logic falling_edge;


    typedef enum logic {
        IDLE,
        READ
    } state_t;
    
    state_t state, next_state;

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            rdy <= 0;
            shift_reg <= '0;
            bits_sent <= 0;
            first <= 1;
            // idle high to avoid a false start during reset
            RX1 <= 1;
            RX2 <= 1;
            RX3 <= 1;
            counter <= 0;
        end else begin
            // two-flop RX synchronizer plus one cycle for edge detection
            RX1 <= RX;
            RX2 <= RX1;
            RX3 <= RX2;
            // ready clear on consumption or a fresh start bit
            if (clr_rdy || ((state == IDLE) && falling_edge))
                rdy <= 1'b0;
            // ready set on the tenth sample, including the stop bit
            else if ((state == READ) && !first &&
                    (bits_sent == 4'd9) && (counter == 0))
                rdy <= 1'b1;

            state <= next_state;
            case (state)
                // bit timing reset between frames
                IDLE : begin
                    counter <= 0;
                    first <= 1;
                    bits_sent <= 0;
                end
                READ : begin
                    if (first) begin
                        bits_sent <= 0;
                        first <= 0;
                        // first sample at the middle of the start bit
                        counter <= 2603;
                    end else if(counter == 0) begin
                        // LSB-first receive with the newest bit entering at the top
                        shift_reg <= {RX2, shift_reg[8:1]};
                        // 5208 clocks per bit, including zero
                        counter <= 5207;
                        bits_sent <= bits_sent + 1;
                    end else begin
                        counter <= counter - 1;
                    end
                end
            endcase
        end
    end

    

    always_comb begin
        case (state)
                IDLE : begin
                    if (falling_edge) begin
                        next_state = READ;
                    end else begin
                        next_state = IDLE;
                    end
                end
                READ : begin
                    // return to idle after the stop-bit sample
                    if ((bits_sent == 4'd9) && (counter == 0)) begin
                    next_state = IDLE;
                    end else begin
                        next_state = READ;
                    end
                end
                default : begin
                    next_state = IDLE;
                end
        endcase

    end
    
    // start edge from two successive synchronized RX samples
    assign falling_edge = RX3 & !RX2;
    // stop bit outside the eight-bit payload
    assign rx_data = shift_reg[7:0];

endmodule