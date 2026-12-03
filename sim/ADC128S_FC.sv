module ADC128S_FC(clk,rst_n,SS_n,SCLK,MISO,MOSI,ld_cell_lft,ld_cell_rght,steerPot,batt);

  input clk,rst_n;		// clock and active-low async reset
  input SS_n;			// active low secondary select
  input SCLK;			// Serial clock
  input MOSI;			// serial data in from main
  input [11:0] ld_cell_lft;		// testbench value for left load, channel 0
  input [11:0] ld_cell_rght;	// testbench value for right load, channel 4
  input [11:0] steerPot;		// steering potentiometer, channel 5
  input [11:0] batt;			// battery reading, channel 6
  
  output MISO;			// serial data out to main
  
  wire [15:0] A2D_data,cmd;
  wire rdy_rise;
	
  typedef enum reg {FIRST,SECOND} state_t;
  
  state_t state,nxt_state;
  
  reg rdy_ff;				// previous ready level for edge detection
  reg [2:0] channel;		// most recently selected channel
  reg [11:0] value;
  
  logic update_ch;

  // SPI shift model carrying commands in and conversion results out
  SPI_ADC128S iSPI(.clk(clk),.rst_n(rst_n),.SS_n(SS_n),.SCLK(SCLK),.MISO(MISO),
                 .MOSI(MOSI),.A2D_data(A2D_data),.cmd(cmd),.rdy(rdy));

	  
  // channel field latched after the conversion command
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  channel <= 3'b000;
	else if (update_ch) begin
	  channel <= cmd[13:11];
	  // warning check on the previously latched channel
	  if ((channel!=3'b000) && (channel!=3'b100) && (channel!=3'b101) && (channel!=3'b110))
	    $display("WARNING: Only channels 0,4,5,6 of A2D valid for this version of ADC128S\n");
	end
	
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  // unknown output before the first conversion
	  value <= 12'hxxx;
	else if (update_ch)
	  // selected testbench input sampled at command completion
	  value <= (cmd[13:11]==3'b000) ? ld_cell_lft :
	           (cmd[13:11]==3'b100) ? ld_cell_rght :
			   (cmd[13:11]==3'b101) ? steerPot :
			   (cmd[13:11]==3'b110) ? batt :
			   12'hxxx;		// unknown result for an unsupported channel
	  
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  // first frame after reset reserved for conversion
	  state <= FIRST;
	else
	  state <= nxt_state;
	  
  // one ready event per completed SPI frame
  always_ff @(posedge clk, negedge rst_n)
    if (!rst_n)
	  rdy_ff <= 1'b0;
	else
	  rdy_ff <= rdy;
  assign rdy_rise = rdy & ~rdy_ff;
  

  always_comb
    begin
      // conversion held unless the first frame just completed
      update_ch = 0;
      nxt_state = FIRST;	  

      case (state)
        FIRST : begin
          if (rdy_rise) begin
		    update_ch = 1;
            nxt_state = SECOND;
          end
        end
		// first frame's conversion returned on readback
		SECOND : begin		
		  if (rdy_rise)
			nxt_state = FIRST;
		  else
		    nxt_state = SECOND;
		end
      endcase
    end
	
  // zero-padded 12-bit result in a 16-bit SPI frame
  assign A2D_data = {4'b0000,value};

endmodule  
  