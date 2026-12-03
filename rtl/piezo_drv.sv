module piezo_drv #(parameter fast_sim = 1) (
    input  logic clk,
    input  logic rst_n,
    input  logic en_steer,
    input  logic too_fast,
    input  logic batt_low,
    output logic piezo,
    output logic piezo_n
);

    typedef enum logic [2:0] {
        G6,
        C7,
        E7,
        G7,
        NONE
    } state_t;
    state_t note_state, note_next_state;

    typedef enum logic [1:0] {
        s_none,
        s_en_steer,
        s_too_fast,
        s_batt_low
    } s_state;
    s_state state, next_state;

    // Each pitch constant gives a square-wave half-period.
    localparam g6clocks = 15944;
    localparam c7clocks = 11945;
    localparam e7clocks = 9480;
    localparam g7clocks = 7972;
    localparam increment = fast_sim ? 64 : 1;

    logic [24:0] note_duration;
    logic [13:0] note_freq_duration;
    logic [27:0] repeat_duration;
    logic [24:0] next_note_duration;
    logic [27:0] next_repeat_duration;

    logic [3:0] note_index;
    logic [3:0] next_note_index;

    logic en_steer_q, too_fast_q, batt_low_q;

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            en_steer_q <= 1'b0;
            too_fast_q <= 1'b0;
            batt_low_q <= 1'b0;
        end else begin
            en_steer_q <= en_steer;
            too_fast_q <= too_fast;
            batt_low_q <= batt_low;
        end
    end

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            note_freq_duration <= 0;
            piezo <= 0;
            piezo_n <= 1;
            note_state <= NONE;
        end else begin
            note_state <= note_next_state;

            if (note_next_state == NONE) begin
                note_freq_duration <= 0;
                piezo <= 0;
                piezo_n <= 1;
            end else if ((note_next_state != note_state) ||
                         (state != next_state)) begin
                note_freq_duration <= 0;
            end else begin
                case (note_state)
                    G6 : begin
                        if (note_freq_duration >= g6clocks - increment) begin
                            note_freq_duration <= 0;
                            piezo <= !piezo;
                            piezo_n <= !piezo_n;
                        end else begin
                            note_freq_duration <= note_freq_duration + increment;
                        end
                    end
                    C7 : begin
                        if (note_freq_duration >= c7clocks - increment) begin
                            note_freq_duration <= 0;
                            piezo <= !piezo;
                            piezo_n <= !piezo_n;
                        end else begin
                            note_freq_duration <= note_freq_duration + increment;
                        end
                    end
                    E7 : begin
                        if (note_freq_duration >= e7clocks - increment) begin
                            note_freq_duration <= 0;
                            piezo <= !piezo;
                            piezo_n <= !piezo_n;
                        end else begin
                            note_freq_duration <= note_freq_duration + increment;
                        end
                    end
                    G7 : begin
                        if (note_freq_duration >= g7clocks - increment) begin
                            note_freq_duration <= 0;
                            piezo <= !piezo;
                            piezo_n <= !piezo_n;
                        end else begin
                            note_freq_duration <= note_freq_duration + increment;
                        end
                    end
                    default : begin
                        note_freq_duration <= 0;
                        piezo <= 0;
                        piezo_n <= 1;
                    end
                endcase
            end
        end
    end

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            state <= s_none;
            note_duration <= 0;
            repeat_duration <= 0;
            note_index <= 0;
        end else begin
            state <= next_state;
            repeat_duration <= next_repeat_duration;
            note_duration <= next_note_duration;
            note_index <= next_note_index;
        end
    end

    always_comb begin
        next_state = state;

        // Overspeed can interrupt a melody mid-note.
        if (too_fast_q) begin
            next_state = s_too_fast;
        end else if ((state == s_none) || (state == s_too_fast) ||
                     (note_index == 7)) begin
            // Low battery takes priority over steering confirmation.
            if (batt_low_q) begin
                next_state = s_batt_low;
            end else if (en_steer_q) begin
                next_state = s_en_steer;
            end else begin
                next_state = s_none;
            end
        end
    end

    localparam SHORT_NOTE = 4194304;
    localparam MID_NOTE = 8388608;
    localparam LONG_NOTE = 16777216;
    logic [24:0] note_limit;

    always_comb begin
        note_limit = 0;
        case (state)
            s_en_steer: begin
                case (note_index)
                    0, 1, 2, 3: note_limit = MID_NOTE - increment;
                    4, 5: note_limit = SHORT_NOTE - increment;
                    6: note_limit = LONG_NOTE - increment;
                    default: note_limit = 0;
                endcase
            end
            s_too_fast: begin
                case (note_index)
                    0, 1, 2: note_limit = MID_NOTE - increment;
                    default: note_limit = 0;
                endcase
            end
            s_batt_low: begin
                case (note_index)
                    0: note_limit = LONG_NOTE - increment;
                    1, 2: note_limit = SHORT_NOTE - increment;
                    3, 4, 5, 6: note_limit = MID_NOTE - increment;
                    default: note_limit = 0;
                endcase
            end
            default: note_limit = 0;
        endcase
    end

    always_comb begin
        next_note_index = note_index;
        next_note_duration = note_duration;
        next_repeat_duration = repeat_duration;

        case (state)
            s_en_steer, s_too_fast, s_batt_low: begin
                if (state == s_too_fast) begin
                    next_repeat_duration = 0;
                end
                if (note_limit != 0) begin
                    if (note_duration >= note_limit) begin
                        // Loop three notes while overspeed persists.
                        next_note_index = (state == s_too_fast && note_index == 2)
                            ? 0 : note_index + 1;
                        next_note_duration = 0;
                    end else begin
                        next_note_duration = note_duration + increment;
                    end
                end
            end
            default: begin
                next_note_index = 0;
                next_note_duration = 0;
                next_repeat_duration = 0;
            end
        endcase

        // Count the repeat interval during playback too.
        if ((state == s_en_steer) || (state == s_batt_low)) begin
            if (repeat_duration < 150000000 - increment) begin
                next_repeat_duration = repeat_duration + increment;
            end

            // Index 7 is the silent repeat gap.
            if (note_index == 7) begin
                next_note_duration = 0;
                if (repeat_duration >= 150000000 - increment) begin
                    next_note_index = 0;
                    next_repeat_duration = 0;
                end
            end
        end

        if (state != next_state) begin
            next_note_index = 0;
            next_note_duration = 0;
            next_repeat_duration = 0;
        end
    end

    // Keep the note and its index lined up on the same clock edge.
    always_comb begin
        note_next_state = NONE;

        case (next_state)
            s_en_steer : begin
                if (next_note_index == 0) begin
                    note_next_state = G6;
                end else if (next_note_index == 1) begin
                    note_next_state = C7;
                end else if (next_note_index == 2) begin
                    note_next_state = E7;
                end else if (next_note_index == 3) begin
                    note_next_state = G7;
                end else if (next_note_index == 4) begin
                    note_next_state = G7;
                end else if (next_note_index == 5) begin
                    note_next_state = E7;
                end else if (next_note_index == 6) begin
                    note_next_state = G7;
                end
            end
            s_too_fast : begin
                if (next_note_index == 0) begin
                    note_next_state = G6;
                end else if (next_note_index == 1) begin
                    note_next_state = C7;
                end else if (next_note_index == 2) begin
                    note_next_state = E7;
                end
            end
            s_batt_low : begin
                if (next_note_index == 0) begin
                    note_next_state = G7;
                end else if (next_note_index == 1) begin
                    note_next_state = E7;
                end else if (next_note_index == 2) begin
                    note_next_state = G7;
                end else if (next_note_index == 3) begin
                    note_next_state = G7;
                end else if (next_note_index == 4) begin
                    note_next_state = E7;
                end else if (next_note_index == 5) begin
                    note_next_state = C7;
                end else if (next_note_index == 6) begin
                    note_next_state = G6;
                end
            end
            default : begin
                note_next_state = NONE;
            end
        endcase
    end

endmodule