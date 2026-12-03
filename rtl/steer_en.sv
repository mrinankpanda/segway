module steer_en(clk, rst_n, lft_ld, rght_ld, en_steer, rider_off);

parameter fast_sim = 1;

input clk, rst_n;
input [11:0] lft_ld, rght_ld;
output reg en_steer, rider_off;

localparam [12:0] MIN_RIDER_WT = 13'h200,
                  WT_HYSTERESIS = 13'h040;
localparam WAIT_RIDER = 2'b00, WAIT_BALANCE = 2'b01, STEERING = 2'b10;

reg [1:0] state, nxt_state;
reg [25:0] tmr;
reg clr_tmr;
wire tmr_full, sum_gt_min, sum_lt_min, diff_gt_1_4, diff_gt_15_16;
wire [12:0] sum;
wire [11:0] abs_diff;
wire [16:0] sum_x15;

// keep carry when adding 2 unsigned ADC
assign sum = {1'b0, lft_ld} + {1'b0, rght_ld};
assign abs_diff = (lft_ld >= rght_ld) ? lft_ld - rght_ld : rght_ld - lft_ld;

// separate on/off thresholds prevent noise near the minimum weight from oscillating rider_off
assign sum_gt_min = sum > (MIN_RIDER_WT + WT_HYSTERESIS);
assign sum_lt_min = sum < (MIN_RIDER_WT - WT_HYSTERESIS);
assign diff_gt_1_4 = {1'b0, abs_diff} > (sum >> 2);

// dropping four bits divides by 16
assign sum_x15 = {sum, 4'b0000} - {4'b0000, sum};
// Allow more imbalance once steering is enabled.
assign diff_gt_15_16 = {1'b0, abs_diff} > sum_x15[16:4];

// 50 MHz: 2^26 clocks = 1.34 seconds
assign tmr_full = fast_sim ? (&tmr[14:0]) : (&tmr);

always @(posedge clk or negedge rst_n)
  if (!rst_n)
    tmr <= 26'd0;
  else if (clr_tmr)
    tmr <= 26'd0;
  else
    tmr <= tmr + 26'd1;

always @(posedge clk or negedge rst_n)
  if (!rst_n)
    state <= WAIT_RIDER;
  else
    state <= nxt_state;

// same behaviour from the previous but a timer to delay the transition to STEERING state
always @(*) begin
  nxt_state = state;
  clr_tmr = 0;
  en_steer = 0;
  rider_off = 0;

  case (state)
    WAIT_RIDER: begin
      rider_off = 1;
      clr_tmr = 1;
      if (sum_gt_min)
        nxt_state = WAIT_BALANCE;
    end
    WAIT_BALANCE: begin
      if (sum_lt_min) begin
        rider_off = 1;
        clr_tmr = 1;
        nxt_state = WAIT_RIDER;
      end else if (diff_gt_1_4)
        // Require a continuous stretch of balanced loading.
        clr_tmr = 1;
      else if (tmr_full)
        nxt_state = STEERING;
    end
    STEERING: begin
      if (sum_lt_min) begin
        rider_off = 1;
        clr_tmr = 1;
        nxt_state = WAIT_RIDER;
      end else if (diff_gt_15_16) begin
        clr_tmr = 1;
        nxt_state = WAIT_BALANCE;
      end else
        en_steer = 1;
    end
    default: begin
      nxt_state = WAIT_RIDER;
      rider_off = 1;
      clr_tmr = 1;
    end
  endcase
end

endmodule
