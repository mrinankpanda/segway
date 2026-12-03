module inertial_integrator (
    input  logic               clk,
    input  logic               rst_n,
    input  logic               vld,
    input  logic signed [15:0] ptch_rt,
    input  logic signed [15:0] AZ,
    output logic signed [15:0] ptch
);

    logic signed [26:0] ptch_int;
    logic signed [16:0] ptch_delta;
    // 11 fractional bits in the pitch accumulator
    assign ptch = ptch_int[26:11];
    localparam logic [15:0] PTCH_RT_OFFSET = 16'h0050;
    logic signed [15:0] ptch_rt_comp;
    // gyro zero-rate bias removal before integration
    assign ptch_rt_comp = ptch_rt - PTCH_RT_OFFSET;
    localparam logic [15:0] AZ_OFFSET = 16'h00A0;
    logic signed [15:0] AZ_comp;
    // accelerometer bias removal before pitch conversion
    assign AZ_comp = AZ - AZ_OFFSET;
    logic signed [15:0] fusion_ptch_offset, ptch_acc;
    logic fusion_up_q;
    logic signed [25:0] ptch_acc_product;
    // 327/8192 acceleration scaling for pitch fusion
    assign ptch_acc_product = AZ_comp * $signed(327);
    // sign extension after the fixed-point shift
    assign ptch_acc = {{3{ptch_acc_product[25]}}, ptch_acc_product[25:13]};


    always_ff @(posedge clk) begin
        // synchronous reset for the pitch accumulator and correction bit
        if (!rst_n) begin
            ptch_int <= 0;
            fusion_up_q <= 1'b0;
        end else begin
            // registered correction direction from the pitch comparison
            fusion_up_q <= (ptch_acc > ptch);
            // one integration step per valid sample
            if (vld) begin
                ptch_int <= ptch_int + ptch_delta;
            end
        end
    end

    // pitch correction toward the accelerometer estimate
    assign fusion_ptch_offset = fusion_up_q ? 16'sd1024 : -16'sd1024;
    // negative gyro sign plus the small accelerometer correction
    assign ptch_delta = fusion_ptch_offset - ptch_rt_comp;


endmodule