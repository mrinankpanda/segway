module balance_cntrl #(
  parameter fast_sim = 1
)(
  input  logic        clk,
  input  logic        rst_n,
  input  logic        vld,
  input  logic [15:0] ptch,
  input  logic [15:0] ptch_rt,
  input  logic        pwr_up,
  input  logic        rider_off,
  input  logic [11:0] steer_pot,
  input  logic        en_steer,
  output logic [11:0] lft_spd,
  output logic [11:0] rght_spd,
  output logic        too_fast
);

  logic [11:0] PID_cntrl;
  logic [7:0]  ss_tmr;
  logic inertial_ready;
  logic en_steer_q;
  logic balance_pwr_up;

  // balance enable after the first complete inertial sample
  assign balance_pwr_up = pwr_up && inertial_ready;

  // same enable for pitch control and the soft-start timer
  PID #(.fast_sim(fast_sim)) iPID (
    .clk(clk),
    .rst_n(rst_n),
    .vld(vld),
    .ptch(ptch),
    .ptch_rt(ptch_rt),
    .pwr_up(balance_pwr_up),
    .rider_off(rider_off),
    .PID_cntrl(PID_cntrl),
    .ss_tmr(ss_tmr)
  );

  always_ff @(posedge clk, negedge rst_n) begin
      if (!rst_n) begin
          // sensor-ready flag cleared by reset
          inertial_ready <= 1'b0;
          en_steer_q <= 1'b0;
      end else begin
          en_steer_q <= en_steer;
          // sensor-ready latch set by the first valid sample
          if (vld) begin
              inertial_ready <= 1'b1;
          end
      end
  end

  SegwayMath iMATH (
    .PID_cntrl(PID_cntrl),
    .ss_tmr(ss_tmr),
    .steer_pot(steer_pot),
    .en_steer(en_steer_q),
    .pwr_up(balance_pwr_up),
    .lft_spd(lft_spd),
    .rght_spd(rght_spd),
    .too_fast(too_fast)
  );

endmodule
