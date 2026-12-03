module PWM11 (
    input logic clk,
    input logic rst_n,
    input logic [10:0] duty,

    output logic PWM1, PWM2,
    output logic PWM_synch,
    output logic ovr_I_blank
);
    logic [10:0] cnt;

    // Count from 0 to 2047, then wrap around to 0.
    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            cnt <= 0;
        end else begin
            cnt <= cnt + 1;
        end
    end

    assign PWM_synch = ~|cnt;

    PWM11_channel channel (
        .clk(clk), .rst_n(rst_n), .duty(duty), .cnt(cnt),
        .PWM1(PWM1), .PWM2(PWM2), .ovr_I_blank(ovr_I_blank)
    );
endmodule

module PWM11_channel (
    input logic clk,
    input logic rst_n,
    input logic [10:0] duty,
    input logic [10:0] cnt,

    output logic PWM1, PWM2,
    output logic ovr_I_blank
);
    localparam logic [10:0] NONOVERLAP = 11'h040;

    logic [11:0] duty_plus_nonoverlap;

    // extra carry bit to prevent dead-time wraparound
    assign duty_plus_nonoverlap = {1'b0, duty} + {1'b0, NONOVERLAP};

    // Turn PWM2 on after duty plus dead time and off at the end of the period.
    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            PWM2 <= 0;
        end else if (&cnt) begin
            PWM2 <= 0;
        end else if (cnt >= duty_plus_nonoverlap) begin
            PWM2 <= 1;
        end
    end

    // Turn PWM1 on after the initial dead time and off when the count reaches duty.
    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            PWM1 <= 0;
        end else if (cnt >= duty) begin
            // forward pulses suppressed when duty fits inside dead time
            PWM1 <= 0;
        end else if (cnt >= NONOVERLAP) begin
            PWM1 <= 1;
        end
    end

    // current spike blanking just after bridge turn-on
    assign ovr_I_blank =
        ((cnt > NONOVERLAP) &&
         (cnt < ({1'b0, NONOVERLAP} + 12'd128))) ||
        (({1'b0, cnt} > duty_plus_nonoverlap) &&
         ({1'b0, cnt} < (duty_plus_nonoverlap + 12'd128)));
endmodule