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
    // Keep 11 fractional bits in the accumulator.
    assign ptch = ptch_int[26:11];
    localparam logic [15:0] PTCH_RT_OFFSET = 16'h0050;
    logic signed [15:0] ptch_rt_comp;
    assign ptch_rt_comp = ptch_rt - PTCH_RT_OFFSET;
    localparam logic [15:0] AZ_OFFSET = 16'h00A0;
    logic signed [15:0] AZ_comp;
    assign AZ_comp = AZ - AZ_OFFSET;
    logic signed [15:0] fusion_ptch_offset, ptch_acc;
    logic fusion_up_q;
    logic signed [25:0] ptch_acc_product;
    // Scale acceleration by 327/8192 for the pitch comparison.
    assign ptch_acc_product = AZ_comp * $signed(327);
    assign ptch_acc = {{3{ptch_acc_product[25]}}, ptch_acc_product[25:13]};


    always_ff @(posedge clk) begin
        if (!rst_n) begin
            ptch_int <= 0;
            fusion_up_q <= 1'b0;
        end else begin
            fusion_up_q <= (ptch_acc > ptch);
            // Integrate each sensor sample once.
            if (vld) begin
                ptch_int <= ptch_int + ptch_delta;
            end
        end
    end

    // Nudge integrated pitch toward the accelerometer estimate.
    assign fusion_ptch_offset = fusion_up_q ? 16'sd1024 : -16'sd1024;
    assign ptch_delta = fusion_ptch_offset - ptch_rt_comp;


endmodule