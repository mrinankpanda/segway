`timescale 1ns/1ps
module SegwayModel(clk,RST_n,SS_n,SCLK,MISO,MOSI,INT,PWM1_lft,PWM2_lft,
                   PWM1_rght,PWM2_rght,rider_lean);

  input clk;				// same 50 MHz clock as the DUT
  input RST_n;				// unsynchronized raw reset input
  input SS_n;				// active low secondary select to inertial sensor
  input SCLK;				// Serial clock
  input MOSI;				// serial data in from main
  input PWM1_lft,PWM2_lft;	// left motor PWM controls
  input PWM1_rght,PWM2_rght; // right motor PWM controls
  input signed [15:0] rider_lean;		// signed forward or backward lean stimulus
										// model lean range from -8192 to +8191

  
  output MISO;				// serial data out to main
  output reg INT;			// latched data-ready interrupt
  
  localparam MIN_DUTY = 15'h00A7;		// boundary of the low-torque duty region
  localparam TORQUE_GAIN = 6'h1F;		// gain above the low-duty region before the final shift
  localparam FRICTION_TORQUE = 14'h0190;	// wheel breakaway torque
  localparam PTCH_RT_OFFSET = 16'h0050;		// modeled gyro zero-rate bias
  // modeled accelerometer bias at zero angle
  localparam AZ_OFFSET = 16'h00A0;
  
  typedef enum reg[1:0] {IDLE,HALF1,HALF2} state_t;
  state_t state,nstate;
  reg [15:0] shft_reg_tx;	// MISO data shifted on falling edges
  reg [15:0] shft_reg_rx;	// MOSI data captured on rising edges
  reg [3:0] bit_cnt;		// frame position for command and response bytes
  reg write_reg;			// write flag held until chip-select release
  reg POR_n;				// Power On Reset active low
  // register storage for the seven-bit sensor address
  reg [7:0]registers[0:127];
  reg internal_clk;				// independent 12.5 MHz sensor clock
  reg [10:0] update_period;		// accelerated sample timing, about 6.1 kHz
  reg clr_INT;
  
  reg PWM1_rght_ff1, PWM2_rght_ff1;					// previous PWM levels for edge detection
  reg PWM1_lft_ff1, PWM2_lft_ff1;					// previous PWM levels for edge detection
  reg [10:0] lft1_cnt,lft2_cnt;				// high-cycle counts for the forward and reverse pulses
  reg [10:0] rght1_cnt,rght2_cnt;			// high-cycle counts for the forward and reverse pulses
  reg signed [11:0] lft_duty;						// signed representation of drive to left motor
  reg signed [11:0] rght_duty;						// signed representation of drive to right motor
  reg rst_n, rst_synch;								// two-flop reset synchronizer
  reg [11:0] time_since_rise_lft;					// left forward-PWM inactivity timer
  reg [11:0] time_since_rise_rght;					// right forward-PWM inactivity timer
  reg [11:0] time_since_calc;

  reg signed [15:0] az;									// Z acceleration estimate from platform angle
  reg signed [15:0] torque_lft,torque_rght;				// torque applied to motor, computed from PWM duty
  reg any_are_one_ff1;									// previous combined PWM activity
  reg calc_physics;										// physics update pulse from PWM activity or timeout
  reg signed [15:0] net_torque;							// torque of rider lean minus motor torque
  reg signed [15:0] omega_lft,omega_rght;				// angular velocities of wheels
  reg signed [19:0] theta_lft,theta_rght;				// amount wheels have rotated since start
  reg signed [19:0] rotation_platform;					// rotation of Segway platform in the plane (steering)
  reg signed [15:0] omega_platform;						// angular velocity of platform
  reg signed [15:0] theta_platform;						// angular position of platform
  
  logic ld_tx_reg, shft_tx, init;
  logic set_write,clr_write;
  logic [7:0] tx_data;
  
  wire NEMO_setup;		// sensor sample timer enabled by the setup writes
  wire lft_rise,rght_rise					;		// rising edges of forward PWM
  wire lft_fall, rght_fall;							// falling edges of reverse PWM
  wire any_are_one, last_fall;						// combined PWM activity and transition back to all low
  wire signed [15:0] ptch_rate;
  wire signed [19:0] temp20;
	
  
  // transmit shift register loaded with the reply byte
  always_ff @(negedge SCLK, negedge POR_n)
    if (!POR_n)
	  shft_reg_tx <= 16'h0000;
	else if (init)
	  shft_reg_tx <= 16'h0000;
	else if (ld_tx_reg)						// reply byte loaded after the SPI command byte
	  shft_reg_tx <= {tx_data,8'h00};
	else if (shft_tx)
	  shft_reg_tx <= {shft_reg_tx[14:0],1'b0};

  // MOSI capture only while chip select is active
  always_ff @(posedge SCLK, negedge POR_n)
    if (!POR_n)
	  shft_reg_rx <= 16'h0000;
	else if (!SS_n)
	  shft_reg_rx <= {shft_reg_rx[14:0],MOSI};
	  
  // SPI bit count restarted at every select
  always_ff @(negedge SCLK)
    if (init)
	  bit_cnt <= 4'b0000;
	else if (shft_tx)
	  bit_cnt <= bit_cnt + 1;
	  
  // pending write captured before the last response bit
  always_ff @(negedge SCLK, negedge POR_n)
    if (!POR_n)
	  write_reg <= 1'b0;
	else if (set_write)
	  write_reg <= 1'b1;
	else if (write_reg)		// write flag limited to one SCLK period
	  write_reg <= 1'b0;
	 
  // register write committed on chip-select release
  always_ff @(posedge SS_n)
    if (write_reg)
      registers[shft_reg_rx[14:8]] <= shft_reg_rx[7:0];
	
  // sensor sample timing independent of the controller clock
  always_ff @(posedge internal_clk, negedge POR_n)
    if (!POR_n)
	  update_period <= 11'h0000;
	else if (NEMO_setup)
	  update_period <= update_period + 1;
	
  always_ff @(posedge internal_clk, negedge POR_n)
    if (!POR_n)
	  INT <= 1'b0;
	// data-ready held until the pitch read
	else if (clr_INT)
	  INT <= 1'b0;
	// latched interrupt set when the sample timer wraps
	else if (&update_period)
	  INT <= 1'b1;
	
  // SPI FSM clocked by falling serial edges
  always @(negedge SCLK, negedge POR_n)
    if (!POR_n)
	  state <= IDLE;
	else
	  state <= nstate;

  always_comb
    begin
	  // default response and control strobes between frames
	  ld_tx_reg = 0;
      shft_tx = 0;
      init = 0;
	  tx_data = 16'h0000;
	  set_write = 0;
      nstate = IDLE;	  

      case (state)
        IDLE : begin
          if (!SS_n) begin
		    init = 1;
            nstate = HALF1;
          end
        end
		HALF1 : begin
		  // first byte for read/write and register address
		  shft_tx = 1;
		  if (bit_cnt==4'b0111) begin
		    ld_tx_reg = 1;
			tx_data = response(shft_reg_rx[7:0]);		// reply from the first eight received bits
		    nstate = HALF2;
	      end else
		    nstate = HALF1;
		end
		HALF2 : begin
		  // second byte for read data or write payload
		  shft_tx = 1;		
		  if (bit_cnt==4'b1110) begin
		    set_write = ~shft_reg_rx[14];				// write flag from the command's active-low write bit
		    nstate = IDLE;
		  end else
		    nstate = HALF2;
		end
      endcase
    end
	
  // high impedance on MISO outside a selected frame
  assign MISO = (SS_n) ? 1'bz : shft_reg_tx[15];

  // OR of all four PWM outputs for the physics tick
  assign any_are_one = PWM1_lft | PWM2_lft | PWM1_rght | PWM2_rght;
  
  // one-cycle PWM history for edge detection
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n) begin
	  PWM1_lft_ff1 <= 1'b0;
	  PWM2_lft_ff1 <= 1'b0;
	  PWM1_rght_ff1 <= 1'b0;
	  PWM2_rght_ff1 <= 1'b0;
	  any_are_one_ff1 <= 1'b0;
	end else begin
	  PWM1_lft_ff1 <= PWM1_lft;
	  PWM2_lft_ff1 <= PWM2_lft;
	  PWM1_rght_ff1 <= PWM1_rght;
	  PWM2_rght_ff1 <= PWM2_rght;
	  any_are_one_ff1 <= any_are_one;
	end
	
  assign lft_rise = (PWM1_lft & ~PWM1_lft_ff1);
  assign rght_rise = (PWM1_rght & ~PWM1_rght_ff1);
	
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n) begin
	  lft1_cnt <= 11'h000;
	  lft2_cnt <= 11'h000;
	// new pulse-width measurement on the forward edge
	end else if (lft_rise) begin
	  lft1_cnt <= 11'h001;
	  lft2_cnt <= 11'h001;
	end else begin
	  // separate high-cycle counts for forward and reverse PWM
	  lft1_cnt <= (PWM1_lft) ? lft1_cnt + 1 : lft1_cnt;
	  lft2_cnt <= (PWM2_lft) ? lft2_cnt + 1 : lft2_cnt;
	end
	
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n) begin
	  rght1_cnt <= 11'h000;
	  rght2_cnt <= 11'h000;
	// same pulse-width measurement for the right wheel
	end else if (rght_rise) begin
	  rght1_cnt <= 11'h001;
	  rght2_cnt <= 11'h001;
	end else begin
	  rght1_cnt <= (PWM1_rght) ? rght1_cnt + 1 : rght1_cnt;
	  rght2_cnt <= (PWM2_rght) ? rght2_cnt + 1 : rght2_cnt;
	end
	
  // elapsed clocks since the last left forward edge
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  time_since_rise_lft <= 12'h0000;
	else if (lft_rise)
	  time_since_rise_lft <= 12'h0000;
	else
	  time_since_rise_lft <= time_since_rise_lft + 1;
	  
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  time_since_rise_rght <= 12'h000;
	else if (rght_rise)
	  time_since_rise_rght <= 12'h000;
	else
	  // right timeout based on the left elapsed count in this model
	  time_since_rise_rght <= time_since_rise_lft + 1;	

  // fallback timer for updates without a PWM edge
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  time_since_calc <= 12'h000;
	else if (calc_physics || time_since_calc[11])
	  time_since_calc <= 12'h001;
	else
	  time_since_calc <= time_since_calc + 1;	  
	  
  // reverse falling edge as the end of a duty measurement
  assign lft_fall = (~PWM2_lft & PWM2_lft_ff1);
  assign rght_fall = (~PWM2_rght & PWM2_rght_ff1);
  assign last_fall = ~any_are_one & any_are_one_ff1;
  
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  lft_duty <= 12'h000;
	else if (time_since_rise_lft[11])
	  // duty timeout after a period without forward PWM
	  lft_duty <= 1'b0;
	// signed drive from forward minus reverse high cycles
	else if (lft_fall)
	  lft_duty <= ((|lft1_cnt)===1'bx) ? 12'h000 : {1'b0,lft1_cnt} -  {1'b0,lft2_cnt};

  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  rght_duty <= 12'h000;
	else if (time_since_rise_rght[11])
	  rght_duty <= 1'b0;
	else if (rght_fall)
	  // zero drive estimate for an unknown forward count
	  rght_duty <= ((|rght1_cnt)===1'bx) ? 12'h000 : {1'b0,rght1_cnt} - {1'b0,rght2_cnt};	 

  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
      calc_physics <= 1'b0;
    // periodic physics tick with PWM inactive
    else if (time_since_calc[11])
	  calc_physics <= 1'b1;
	// edge-driven physics update when all four PWM pins go low
	else
      calc_physics <= last_fall;
	  
 
  // one step of the course-provided wheel and platform model
  always @(posedge calc_physics) begin
    torque_lft = torque(lft_duty);
	torque_rght = torque(rght_duty);
	omega_lft = omega(omega_lft,torque_lft);		// left wheel velocity from accumulated torque
	omega_rght = omega(omega_rght,torque_rght);		// right wheel velocity from accumulated torque
	theta_lft = theta(theta_lft,omega_lft);			// left wheel angle from accumulated velocity
	theta_rght = theta(theta_rght,omega_rght);		// right wheel angle from accumulated velocity
	rotation_platform = theta_lft - theta_rght;		// steering rotation from the wheel angle difference
	net_torque = rider_lean - torque_lft - torque_rght;		// rider lean opposed by both motor torques
	omega_platform = omega_plat(omega_platform,net_torque);	// platform rate from net torque after friction
	theta_platform = theta_plat(theta_platform,omega_platform); // platform pitch from integrated platform rate
	az = {{3{theta_platform[15]}},theta_platform[15:3]} + AZ_OFFSET;	// scaled angle plus modeled accelerometer bias
  end
	
  assign MISO = (SS_n) ? 1'bz : shft_reg_tx[15];

  // independent sensor power-on reset and initially stationary plant
  initial begin
    POR_n = 0;
	clr_INT = 0;
	internal_clk = 0;
	omega_lft = 16'h0000;
	omega_rght = 16'h0000;
	theta_lft = 20'h00000;
	theta_rght = 20'h00000;
	omega_platform = 16'h0000;
	theta_platform = 16'h0000;
	az = 16'h0000;
	#10;
	POR_n = 1;
  end
  
  always
    #40 internal_clk = ~internal_clk;	// 40 ns half-period for a 12.5 MHz sensor clock
  
  // gyro scale fitted to the modeled pitch response
  assign temp20 = omega_platform*$signed(-5'd12);
  assign ptch_rate = temp20[19:4] + PTCH_RT_OFFSET;
  
  function [7:0] response (input [7:0] in_byte);
    if (in_byte[7])	begin		// read commands via the high command bit
	  case (in_byte[6:0])
	    // low-byte gyro read as the data-ready acknowledgment
	    7'h22 : begin response = ptch_rate[7:0]; clr_INT=1; end
		// high-byte gyro read to release the clear request
		7'h23 : begin response = ptch_rate[15:8]; clr_INT=0; end
	    7'h2C : response = az[7:0];
		7'h2D : response = az[15:8];
	    default : response = registers[in_byte[6:0]];	// ordinary register reads from the register array
	  endcase
	end else					// write frame reply
	  response = 8'hA5;			// placeholder write response
  endfunction
  
  // data generation only after the expected interrupt and gyro setup
  assign NEMO_setup = ((registers[7'h0d]===8'h02) && (registers[7'h11]===8'h50)) ? 1'b1 : 1'b0;
  

  
  function signed [15:0] torque (input [11:0] duty);
    reg [11:0] duty_abs;
	reg [15:0] torque_abs;

    // torque magnitude computed separately from direction
    duty_abs = (duty[11]) ? -duty : duty;
	
	if (duty_abs>MIN_DUTY)
	  torque_abs = TORQUE_GAIN*(duty_abs-MIN_DUTY) + MIN_DUTY;
	else
	  torque_abs = {duty_abs[11:0],3'b000};		// 8x duty gain in the low-duty region

	// motor direction restored after the magnitude scaling
	torque = (duty[11])? -torque_abs[15:1] : torque_abs[15:1];
  endfunction
  
  function signed [15:0] omega (input signed [15:0] omega1,torque);
    reg [14:0] torque_abs;
	reg [14:0] omega_abs;

	reg [15:0] friction;
	
	// one's-complement magnitude for the friction comparison
	omega_abs = (omega1[15]) ? ~omega1 : omega1;
	
	// speed-dependent drag with a fixed low-speed term
	friction = (omega_abs>14'h0300) ? {{10{omega1[15]}},omega1[15:10]} :
	           (omega1[15]) ? 16'hFFF8 :
               (|omega1) ? 16'h0008 : 16'h0000;
	
	torque_abs = (torque[15]) ? ~torque : torque;
	
	// low-speed stall below static friction threshold
	if ((torque_abs<FRICTION_TORQUE) && (omega_abs<16'h0030))
	  omega = 16'h0000;
	else
	  omega = omega1 + {{7{torque[15]}},torque[15:7]} - friction;
  endfunction
  
  function signed [19:0] theta (input signed [19:0] theta1, input signed [15:0] omega);

	// scaled velocity step into the wheel position
	theta = theta1 + {{11{omega[15]}},omega[15:7]};
	
  endfunction
  
  function signed [15:0] omega_plat (input signed [15:0] omega1,torque);
	
	reg [15:0] friction;
	reg [14:0] omega_abs;
	
	omega_abs = (omega1[15]) ? ~omega1 : omega1;
	
	// lighter low-speed friction for the platform
	friction = (omega_abs>14'h0300) ? {{10{omega1[15]}},omega1[15:10]} :
	           (omega1[15]) ? 16'hFFFC :
               (|omega1) ? 16'h0004 : 16'h0000;
			   
	omega_plat = omega1 + {{3{torque[15]}},torque[15:3]} - friction;
	  
  endfunction
  
  function signed [15:0] theta_plat (input signed [15:0] theta1,omega);
	
	// platform angle step from the scaled gyro rate
	theta_plat = theta1 + {{6{omega[15]}},omega[15:6]};
	  
  endfunction
  
  function [15:0] satSum16 (input [15:0] in1,in2);
    reg [15:0] simp_sum;

    simp_sum = in1 + in2;
    // same-sign overflow clamped to a signed 16-bit limit
    if (in1[15] && in2[15] && !simp_sum[15])
	satSum16 = 16'h8000;
    else if (!in1[15] && !in2[15] && simp_sum[15])
	satSum16 = 16'h7FFF;
    else
	satSum16 = simp_sum;
  endfunction
  
  // model reset release on the same falling edges as the DUT
  always_ff @(negedge clk, negedge RST_n)
    if (!RST_n) begin
	  rst_synch <= 1'b0;
	  rst_n <= 1'b0;
	end else begin
	  rst_synch <= 1'b1;
	  rst_n <= rst_synch;
	end
  
endmodule  
  
