module SegwayMath (
    input logic signed [11:0] PID_cntrl,
    input logic [7:0] ss_tmr,
    input logic [11:0] steer_pot,
    input logic en_steer,
    input logic pwr_up,

    output logic signed [11:0] lft_spd, rght_spd,
    output logic too_fast
);

    logic signed [8:0] ss_tmr_extended;
    logic signed [19:0] mult_20;
    logic signed [11:0] PID_ss;
    logic [11:0] steer_pot_clipped;
    logic signed [11:0] steer_pot_sub;
    logic signed [11:0] steer_pot_mult;
    logic signed [11:0] steer_delta;
    logic signed [12:0] PID_ss_extended;
    logic signed [12:0] lft_torque, rght_torque;

    // Keep the unsigned ramp positive in signed math.
    assign ss_tmr_extended = $signed({1'b0, ss_tmr});
    assign mult_20 = PID_cntrl * ss_tmr_extended;
    // Treat the soft-start ramp as an eight-bit fraction.
    assign PID_ss = mult_20 >>> 8;
    assign steer_pot_clipped = (steer_pot > 12'hE00) ? 12'hE00 : (steer_pot < 12'h200) ? 12'h200 : steer_pot;
    assign steer_pot_sub = steer_pot_clipped - 12'h7FF;
    assign steer_pot_mult = (steer_pot_sub * 16'sd3) >>> 4;
    // Widen before mixing steering to keep overflow visible.
    assign PID_ss_extended = {PID_ss[11], PID_ss};
    assign steer_delta = en_steer ? steer_pot_mult : 12'sd0;
    assign lft_torque = PID_ss_extended + steer_delta;
    assign rght_torque = PID_ss_extended - steer_delta;

    localparam logic signed [12:0] MIN_DUTY = 13'sd168;
    // Use extra gain near zero torque.
    localparam logic signed [12:0] LOW_TORQUE_BAND = 13'sd42;
        localparam logic signed [12:0] POS_LIMIT = 13'sd2047 - MIN_DUTY;
    localparam logic signed [12:0] NEG_LIMIT = -13'sd2048 + MIN_DUTY;

    always_comb begin
        if (!pwr_up)
            lft_spd = 12'sd0;
        else if (lft_torque[12]) begin
            // Clamp before adding the signed minimum-drive offset.
            if (lft_torque <= NEG_LIMIT)
                lft_spd = 12'sh800;
            else if (lft_torque <= -LOW_TORQUE_BAND)
                lft_spd = lft_torque[11:0] - MIN_DUTY[11:0];
            else
                lft_spd = lft_torque[11:0] << 2;
        end else begin
            if (lft_torque >= POS_LIMIT)
                lft_spd = 12'sh7FF;
            else if (lft_torque >= LOW_TORQUE_BAND)
                lft_spd = lft_torque[11:0] + MIN_DUTY[11:0];
            else
                lft_spd = lft_torque[11:0] << 2;
        end
    end

    always_comb begin
        if (!pwr_up)
            rght_spd = 12'sd0;
        else if (rght_torque[12]) begin
            if (rght_torque <= NEG_LIMIT)
                rght_spd = 12'sh800;
            else if (rght_torque <= -LOW_TORQUE_BAND)
                rght_spd = rght_torque[11:0] - MIN_DUTY[11:0];
            else
                rght_spd = rght_torque[11:0] << 2;
        end else begin
            if (rght_torque >= POS_LIMIT)
                rght_spd = 12'sh7FF;
            else if (rght_torque >= LOW_TORQUE_BAND)
                rght_spd = rght_torque[11:0] + MIN_DUTY[11:0];
            else
                rght_spd = rght_torque[11:0] << 2;
        end
    end

    // Check forward torque before duty compensation.
    assign too_fast = pwr_up && ((lft_torque > 13'sd1368) || (rght_torque > 13'sd1368));

endmodule