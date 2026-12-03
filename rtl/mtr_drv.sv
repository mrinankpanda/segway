module mtr_drv(clk,rst_n,lft_spd,rght_spd,OVR_I_lft,OVR_I_rght,PWM1_lft,
               PWM2_lft,PWM1_rght,PWM2_rght,OVR_I_shtdwn);
			   
  input clk,rst_n;
  input [11:0] lft_spd, rght_spd;	// 12-bit signed commands with negative for reverse
  input OVR_I_lft, OVR_I_rght;
  
  output PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;
  output reg OVR_I_shtdwn;
  
  reg [11:0] lft_spd_synch,rght_spd_synch;
  reg [11:0] lft_cmd_q, rght_cmd_q;
  reg OVR_I_ff1,OVR_I_ff2,OVR_I_ff3;

  reg [4:0] OVR_I_cnt;
  reg [3:0] PWM_cycle_cnt;
  reg OVR_I_inc_blank_n;
  
  wire [10:0] lft_mag, rght_mag;	// unused magnitude nets from the older drive scheme
  wire PWM_lft,PWM_rght,PWM_lft_n,PWM_rght_n;
  reg [10:0] pwm_cnt;
  wire PWM_synch;						// period boundary from the shared counter
  wire OVR_I_rise;
  wire ovr_I_blank_L;
  wire ovr_I_blank_R;
  
  // legacy shutdown indicator outside the module ports
  assign LED = {OVR_I_shtdwn,7'h00};
  
  always_ff @(posedge clk, negedge rst_n) begin
    if (!rst_n) begin
      // midscale startup duty for both wheels
      lft_cmd_q <= 12'h800;
      rght_cmd_q <= 12'h800;
      lft_spd_synch <= 12'h800;
      rght_spd_synch <= 12'h800;
    end else begin
      // midscale PWM duty for signed zero
      lft_cmd_q <= lft_spd + 12'h800;
      rght_cmd_q <= rght_spd + 12'h800;

      // duty held constant until the next PWM period
      if (PWM_synch) begin
        lft_spd_synch <= lft_cmd_q;
        rght_spd_synch <= rght_cmd_q;
      end
    end
  end
  
  
  // 11-bit counter shared by both PWM channels
  always_ff @(posedge clk, negedge rst_n) begin
    if (!rst_n) begin
      pwm_cnt <= 11'd0;
    end else begin
      pwm_cnt <= pwm_cnt + 11'd1;
    end
  end

  assign PWM_synch = ~|pwm_cnt;

  // shared counter for aligned PWM periods
  PWM11_channel iPWM_lft(
    // upper 11 bits of the biased command as duty
    .clk(clk), .rst_n(rst_n), .duty(lft_spd_synch[11:1]),
    .cnt(pwm_cnt), .ovr_I_blank(ovr_I_blank_L),
    .PWM1(PWM_lft), .PWM2(PWM_lft_n)
  );

  PWM11_channel iPWM_rght(
    .clk(clk), .rst_n(rst_n), .duty(rght_spd_synch[11:1]),
    .cnt(pwm_cnt), .ovr_I_blank(ovr_I_blank_R),
    .PWM1(PWM_rght), .PWM2(PWM_rght_n)
  );
  
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n) begin
	  OVR_I_ff1 <= 1'b0;
	  OVR_I_ff2 <= 1'b0;
	  OVR_I_ff3 <= 1'b0;
	end else begin
	  // independent blanking before combining the two comparator inputs
	  OVR_I_ff1 <= (~ovr_I_blank_L & OVR_I_lft) | (~ovr_I_blank_R & OVR_I_rght);
	  // second synchronizer flop before the edge detector
	  OVR_I_ff2 <= OVR_I_ff1;
	  OVR_I_ff3 <= OVR_I_ff2;
	end
	
  // one clock pulse on a new qualified trip
  assign OVR_I_rise = OVR_I_ff2 & ~OVR_I_ff3;
  
  // decaying fault count for repeated overcurrent trips
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
      OVR_I_cnt <= 5'h00;
    else if (OVR_I_rise & OVR_I_inc_blank_n)
	  // one count per qualified rising edge
      OVR_I_cnt <= OVR_I_cnt + 1;
    else if ((&PWM_cycle_cnt) & PWM_synch & (|OVR_I_cnt))
	  // one count of decay every 16 PWM periods
	  OVR_I_cnt <= OVR_I_cnt - 1;

  // one fault count and one transient trip per PWM period
  always_ff @(posedge clk)
    if (PWM_synch)
	  OVR_I_inc_blank_n <= 1'b1;		// fault counter rearmed at the period boundary
	else if (OVR_I_rise)
	  // transient trip held through the current PWM period
	  OVR_I_inc_blank_n <= 1'b0;
	  
  // four-bit period counter for fault-count decay
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  PWM_cycle_cnt <= 4'h0;
	else if (PWM_synch)
	  PWM_cycle_cnt <= PWM_cycle_cnt + 1;
	  
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	   OVR_I_shtdwn <= 1'b0;
	 // latched trip once the fault count reaches 31
	 else if (OVR_I_cnt==5'h1F)
	   // reset-only recovery from latched shutdown
	   OVR_I_shtdwn <= 1'b1;
	  

  // both bridges off on either qualified overcurrent event
  assign PWM1_lft = (OVR_I_ff2 | ~OVR_I_inc_blank_n | OVR_I_shtdwn) ? 1'b0 : PWM_lft;
  assign PWM2_lft = (OVR_I_ff2 | ~OVR_I_inc_blank_n | OVR_I_shtdwn) ? 1'b0 : PWM_lft_n;
  assign PWM1_rght = (OVR_I_ff2 | ~OVR_I_inc_blank_n | OVR_I_shtdwn) ? 1'b0 : PWM_rght;
  assign PWM2_rght = (OVR_I_ff2 | ~OVR_I_inc_blank_n | OVR_I_shtdwn) ? 1'b0 : PWM_rght_n;
  
endmodule
  
  
  