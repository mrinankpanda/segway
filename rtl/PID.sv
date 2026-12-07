module PID #(parameter logic fast_sim = 1'b1) (
    input logic clk, rst_n, vld, pwr_up, rider_off,
    input logic signed [15:0] ptch,
    input logic signed [15:0] ptch_rt,
    output logic signed [11:0] PID_cntrl,
    output logic [7:0] ss_tmr
);
    logic signed [12:0] D_term;
    logic signed [14:0] I_term;
    logic signed [9:0] ptch_err_sat;
    logic signed [14:0] P_term;
    logic signed [15:0] sum;
    logic signed [11:0] out;
    localparam logic signed [4:0] P_COEFF = 5'sh09;


    logic signed [17:0] integrator;
    logic signed [17:0] ptch_err_sat_extended;
    logic signed [17:0] added;
    logic ov;
    logic [17:0] mux1, mux2, reg1;
    logic [26:0] mux3, mux4;
    logic [26:0] long_tmr;

    // extra sign bits for the wider integrator
    assign ptch_err_sat_extended = {{8{ptch_err_sat[9]}}, ptch_err_sat};
    // overflow when a same-sign sum flips sign
    assign ov = ptch_err_sat_extended[17] == reg1[17] && ptch_err_sat_extended[17] != added[17];
    // old integral kept on overflow or no new sample
    assign mux1 = (vld && !ov) ? added : reg1;
    assign integrator = mux2;
    assign added = reg1 + ptch_err_sat_extended;
    // integral cleared first on step-off
    assign mux2 = rider_off ? 18'd0 : mux1;

    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            reg1 <= 18'd0;
        end else begin
            reg1 <= mux2;
        end
    end

    // soft-start timer ticking even between samples
    always_ff @(posedge clk, negedge rst_n) begin
        if (!rst_n) begin
            long_tmr <= 0;
        end else begin
            long_tmr <= mux4;
        end
    end

    // ramp capped at 255
    generate
        if (fast_sim) begin : gen_fast_timer
            // 256 counts per fast_sim clock
            assign mux3 = (&long_tmr[26:19])
                        ? long_tmr : long_tmr + 27'd256;
        end else begin : gen_normal_timer
            assign mux3 = (&long_tmr[26:19])
                        ? long_tmr : long_tmr + 27'd1;
        end
    endgenerate
    // soft-start reset on power loss
    assign mux4 = pwr_up ? mux3 : 27'd0;
    // top eight timer bits for the ramp value
    assign ss_tmr = long_tmr[26:19];



    // negative rate feedback with a 1/64 scale
    assign D_term = -(ptch_rt >>> 6);
    
    generate
        if (fast_sim) begin : gen_fast
            // higher integral gain with clamping in fast_sim
            assign I_term =
                (!integrator[17] && |integrator[16:15]) ? 15'sh3FFF : (integrator[17] && !(&integrator[16:15])) ? 15'sh4000 : integrator[15:1];
        end else begin : gen_normal
            // normal integral gain of 1/64 with sign extension
            assign I_term = {{3{integrator[17]}}, integrator[17:6]};
        end
    endgenerate

    // pitch error clamped to the signed 10-bit range
    always_comb begin
        if(ptch[15]) begin
            // upper bits all ones for an in-range negative value
            if (~(&(ptch[14:9]))) begin
                ptch_err_sat = 10'b1000000000;
            end else begin
                ptch_err_sat = ptch[9:0];
            end
        end else begin
            if (|(ptch[14:9])) begin
                ptch_err_sat = 10'b0111111111;
            end else begin
                ptch_err_sat = ptch[9:0];
            end
        end
    end

    // proportional term from the clipped pitch error
    assign P_term = ptch_err_sat * P_COEFF;
    assign sum = P_term + D_term + I_term;

    // clamp to -2048 through 2047 before cutting bits
    always_comb begin
        if(sum[15]) begin
            // upper bits checked before narrowing the sum
            if (!(&(sum[14:11]))) begin
                out = 12'b100000000000;
            end else begin
                out = sum[11:0];
            end
        end else begin
            if (|(sum[14:11])) begin
                out = 12'b011111111111;
            end else begin
                out = sum[11:0];
            end
        end
    end

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            PID_cntrl <= '0;
        end else begin
            PID_cntrl <= out;
        end
    end

endmodule