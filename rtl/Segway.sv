module Segway(clk,RST_n,INERT_SS_n,INERT_MOSI,INERT_SCLK,
              INERT_MISO,INERT_INT,A2D_SS_n,A2D_MOSI,A2D_SCLK,
			  A2D_MISO,PWM1_lft,PWM2_lft,PWM1_rght,PWM2_rght,
			  OVR_I_lft,OVR_I_rght,piezo_n,piezo,RX);
			  
  input clk,RST_n;
  input INERT_MISO;						// Serial in from inertial sensor
  input A2D_MISO;						// Serial in from A2D
  input INERT_INT;						// asynchronous gyro data-ready signal
  input OVR_I_lft,OVR_I_rght;			// raw overcurrent inputs from each bridge
  input RX;								// UART input from BLE module

  
  output A2D_SS_n, INERT_SS_n;			// active-low SPI selects for the two peripherals
  output A2D_MOSI, INERT_MOSI;			// MOSI signals to A2D and inertial sensor
  output A2D_SCLK, INERT_SCLK;			// SCLK signals to A2D and inertial sensor
  output PWM1_lft, PWM2_lft;  			// left motor speed/direction controls
  output PWM1_rght,PWM2_rght;			// right motor speed/direction controls
  output piezo_n,piezo;					// complementary piezo drive
    
  wire rst_n;							// shared reset after synchronized release
  wire vld;								// one-clock strobe for a complete inertial sample
  wire [15:0] ptch;						// fused pitch estimate
  wire [15:0] ptch_rt;
  wire signed [11:0] lft_spd, rght_spd;	// signed wheel commands with zero at neutral
  wire lft_rev, rght_rev;				// unused direction signals from the older motor interface
  wire [11:0] lft_ld, rght_ld;		    // measurements from load cells
  wire [11:0] batt;						// proportional to battery measurement
  wire [11:0] steer_pot;
  wire norm_mode;						// unused legacy mode signal
  wire en_steer;						// steering enabled
  wire rider_off;						// step-off input to the authorization FSM
  wire batt_low;
  wire too_fast;
  wire pwr_up;							// rider authorization into the balance controller
  wire OVR_I_lft,OVR_I_rght;
  
  localparam BATT_THRES = 12'h800;
  // The physics model uses accelerated sensor and control timing.
`ifdef SYNTHESIS
  parameter fast_sim = 0;
`else
  parameter fast_sim = 1;
`endif
  
  // UART connect and disconnect with power held until step-off
  Auth_blk iAuth(.clk(clk),.rst_n(rst_n),.RX(RX),.rider_off(rider_off),.pwr_up(pwr_up));

						
  // gyro and accelerometer SPI samples feeding the pitch estimate
  inert_intf #(fast_sim) iNEMO(.clk(clk),.rst_n(rst_n),.ptch(ptch),.ptch_rt(ptch_rt),
                   .vld(vld),.SS_n(INERT_SS_n),.SCLK(INERT_SCLK),
				   .MOSI(INERT_MOSI),.MISO(INERT_MISO),
				   .INT(INERT_INT));
  
  // pitch control with steering only when the rider is balanced
  balance_cntrl #(fast_sim) iBAL(.clk(clk),.rst_n(rst_n),.vld(vld),.ptch(ptch),
                     .ptch_rt(ptch_rt),.pwr_up(pwr_up),.rider_off(rider_off),
					 .steer_pot(steer_pot),.en_steer(en_steer),.lft_spd(lft_spd),
					 .rght_spd(rght_spd),.too_fast(too_fast));


  // rider presence and balance from the two load cells
  steer_en #(fast_sim) iSTR(.clk(clk),.rst_n(rst_n),.lft_ld(lft_ld),
                            .rght_ld(rght_ld),
							.en_steer(en_steer),.rider_off(rider_off));

  
  // wheel commands into PWM with a shared fault shutdown
  mtr_drv iDRV(.clk(clk),.rst_n(rst_n),.lft_spd(lft_spd),
               .rght_spd(rght_spd),.PWM1_lft(PWM1_lft),.PWM2_lft(PWM2_lft),
			   .PWM1_rght(PWM1_rght),.PWM2_rght(PWM2_rght),
			   .OVR_I_lft(OVR_I_lft),.OVR_I_rght(OVR_I_rght));
	  
	  
  // one ADC request per inertial sample
  A2D_intf iA2D(.clk(clk),.rst_n(rst_n),.nxt(vld),.lft_ld(lft_ld),.rght_ld(rght_ld),
                .batt(batt),.steer_pot(steer_pot),.SS_n(A2D_SS_n),.SCLK(A2D_SCLK),
				.MOSI(A2D_MOSI),.MISO(A2D_MISO));
		

  // battery warning below the ADC threshold, including startup at zero
  assign batt_low = (batt<BATT_THRES) ? 1'b1 : 1'b0;
  // audible overspeed, battery, and steering alerts
  piezo_drv #(fast_sim) iBUZZ(.clk(clk),.rst_n(rst_n),.en_steer(en_steer),.too_fast(too_fast),
              .batt_low(batt_low),.piezo(piezo),.piezo_n(piezo_n));
				  

  // shared reset release on falling clock edges
  rst_synch iRST(.clk(clk),.RST_n(RST_n),.rst_n(rst_n));
  
endmodule
