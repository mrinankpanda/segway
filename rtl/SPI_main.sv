module SPI_main (
    input logic clk, rst_n, wrt, MISO,
    input logic [15:0] wt_data,

    output logic done,
    output logic SS_n, SCLK, MOSI,
    output logic [15:0] rd_data
);
    logic [3:0] SCLK_div;
    logic [15:0] shift_reg;
    logic [4:0] bit_counter;
    logic MISO_sample;
    logic porch;

    logic init, start, set_done;

    logic ld_SCLK, count_en, shift_en, sample_en;
    logic clr_porch, clr_rd;

    typedef enum logic [1:0] {
        IDLE,
        SHIFT,
        DONE
    } state_t;
    state_t state, next_state;

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            shift_reg <= '0;
            state <= IDLE;
            SCLK_div <= 4'b1011;
            bit_counter <= 0;
            rd_data <= '0;
            MISO_sample <= 0;
            porch <= 1;
            SS_n <= 1'b1;
            done <= 1'b0;
        end else begin
            state <= next_state;

            if (start) begin
                SS_n <= 1'b0;
                done <= 1'b0;
            end else if (set_done) begin
                SS_n <= 1'b1;
                // Hold completion until the caller starts another frame.
                done <= 1'b1;
            end

            // Load the divider or count to generate SCLK.
            if (ld_SCLK)
                // Keep SCLK high while chip select settles.
                SCLK_div <= 4'b1011;
            else if (count_en)
                SCLK_div <= SCLK_div + 1'b1;

            // Load outgoing data or shift in the sampled MISO bit.
            if (init) begin
                shift_reg <= wt_data;
                bit_counter <= 0;
                porch <= 1;
            end else begin
                if (shift_en) begin
                    bit_counter <= bit_counter + 1'b1;
                    shift_reg <= {shift_reg[14:0], MISO_sample};
                end

                if (clr_porch)
                    porch <= 0;
            end

            // Sample MISO on the rising edge of SCLK.
            if (sample_en) begin
                MISO_sample <= MISO;
            end

            if (clr_rd) begin
                rd_data <= '0;
            end else if (set_done) begin
                rd_data <= shift_reg;
            end
        end
    end

    assign MOSI = shift_reg[15];
    assign SCLK = SCLK_div[3];

    always_comb begin
        next_state = state;
        init = 0;
        start = 0;
        set_done = 0;
        ld_SCLK = 0;
        count_en = 0;
        shift_en = 0;
        sample_en = 0;
        clr_porch = 0;
        clr_rd = 0;

        case (state)
            IDLE: begin
                init = 1;
                ld_SCLK = 1;
                clr_rd = 1;

                //starts if wrt signal is asserted
                if (wrt) begin
                    start = 1;
                    next_state = SHIFT;
                end
            end

            SHIFT: begin
                count_en = 1;

                if (SCLK_div == 4'b1111) begin
                    // skips shifting on the first falling edge.
                    if (porch == 1) begin
                        clr_porch = 1;
                    end else begin
                        shift_en = 1;

                        // prevents another falling edge after the last bit
                        if (bit_counter == 5'd15)
                            ld_SCLK = 1;
                    end
                end

                if (SCLK_div == 4'b0111) begin
                    sample_en = 1;
                end

                // Complete only after shifting in the final sample.
                if (bit_counter == 5'd16) begin
                    set_done = 1;
                    next_state = DONE;
                end
            end

            DONE: begin
                //starts shifting again if wrt is asserted
                if (wrt) begin
                    init = 1;
                    start = 1;
                    ld_SCLK = 1;
                    next_state = SHIFT;
                end
            end

            default: begin
                next_state = IDLE;
            end
        endcase
    end

endmodule