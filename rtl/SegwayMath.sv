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

    // zero extension for signed ramp multiplication
    assign ss_tmr_extended = $signed({1'b0, ss_tmr});
    assign mult_20 = PID_cntrl * ss_tmr_extended;
    // eight-bit fraction for soft-start gain
    assign PID_ss = mult_20 >>> 8;
    // limited pot travel before subtracting the center value
    assign steer_pot_clipped = (steer_pot > 12'hE00) ? 12'hE00 : (steer_pot < 12'h200) ? 12'h200 : steer_pot;
    // ADC midpoint as zero steering demand
    assign steer_pot_sub = steer_pot_clipped - 12'h7FF;
    // 3/16 steering gain from multiply and shift
    assign steer_pot_mult = (steer_pot_sub * 16'sd3) >>> 4;
    // extra bit for steering mix before saturation
    assign PID_ss_extended = {PID_ss[11], PID_ss};
    // straight-line balance with the steering offset gated off
    assign steer_delta = en_steer ? steer_pot_mult : 12'sd0;
    // equal and opposite steering offsets around the balance command
    assign lft_torque = PID_ss_extended + steer_delta;
    assign rght_torque = PID_ss_extended - steer_delta;

    localparam logic signed [12:0] MIN_DUTY = 13'sd168;
    // extra gain near zero torque for the motor dead zone
    localparam logic signed [12:0] LOW_TORQUE_BAND = 13'sd42;
        localparam logic signed [12:0] POS_LIMIT = 13'sd2047 - MIN_DUTY;
    // negative command limit with room for the duty offset
    localparam logic signed [12:0] NEG_LIMIT = -13'sd2048 + MIN_DUTY;

    always_comb begin
        // zero command for neutral duty when balance power is off
        if (!pwr_up)
            lft_spd = 12'sd0;
        else if (lft_torque[12]) begin
            // saturation before the minimum-drive offset
            if (lft_torque <= NEG_LIMIT)
                lft_spd = 12'sh800;
            else if (lft_torque <= -LOW_TORQUE_BAND)
                lft_spd = lft_torque[11:0] - MIN_DUTY[11:0];
            // 4x gain for small negative torque commands
            else
                lft_spd = lft_torque[11:0] << 2;
        end else begin
            if (lft_torque >= POS_LIMIT)
                lft_spd = 12'sh7FF;
            // positive duty offset beyond the low-torque band
            else if (lft_torque >= LOW_TORQUE_BAND)
                lft_spd = lft_torque[11:0] + MIN_DUTY[11:0];
            else
                lft_spd = lft_torque[11:0] << 2;
        end
    end

    // same piecewise duty mapping for the right wheel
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

    // forward torque threshold before duty compensation
    assign too_fast = pwr_up && ((lft_torque > 13'sd1368) || (rght_torque > 13'sd1368));

endmodule