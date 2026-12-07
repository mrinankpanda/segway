`timescale 1ns/1ps

module Segway_tb();

    //// Interconnects to DUT/support defined as type wire /////
    wire SS_n,SCLK,MOSI,MISO,INT;				// to inertial sensor
    wire A2D_SS_n,A2D_SCLK,A2D_MOSI,A2D_MISO;	// to A2D converter
    wire RX_TX;
    wire PWM1_rght, PWM2_rght, PWM1_lft, PWM2_lft;
    wire piezo,piezo_n;
    wire cmd_sent;
    wire rst_n;					// synchronized global reset

    ////// Stimulus is declared as type reg ///////
    reg clk, RST_n;
    reg [7:0] cmd;				// command host is sending to DUT
    reg send_cmd;				// asserted to initiate sending of command
    reg signed [15:0] rider_lean;
    reg [11:0] ld_cell_lft, ld_cell_rght,steerPot,batt;	// A2D values
    reg OVR_I_lft, OVR_I_rght;

    reg [3:0] pwm_seen;
    localparam integer PWM_PERIOD = 2048;

    ///// Internal registers for testing purposes??? /////////


    ////////////////////////////////////////////////////////////////
    // Instantiate Physical Model of Segway with Inertial sensor //
    //////////////////////////////////////////////////////////////	
    SegwayModel iPHYS(.clk(clk),.RST_n(RST_n),.SS_n(SS_n),.SCLK(SCLK),
                    .MISO(MISO),.MOSI(MOSI),.INT(INT),.PWM1_lft(PWM1_lft),
                    .PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
                    .PWM2_rght(PWM2_rght),.rider_lean(rider_lean));				  

    /////////////////////////////////////////////////////////
    // Instantiate Model of A2D for load cell and battery //
    ///////////////////////////////////////////////////////
    ADC128S_FC iA2D(.clk(clk),.rst_n(RST_n),.SS_n(A2D_SS_n),.SCLK(A2D_SCLK),
                .MISO(A2D_MISO),.MOSI(A2D_MOSI),.ld_cell_lft(ld_cell_lft),.ld_cell_rght(ld_cell_rght),
                .steerPot(steerPot),.batt(batt));			
        
    ////// Instantiate DUT ////////
    Segway iDUT(.clk(clk),.RST_n(RST_n),.INERT_SS_n(SS_n),.INERT_MOSI(MOSI),
                .INERT_SCLK(SCLK),.INERT_MISO(MISO),.INERT_INT(INT),.A2D_SS_n(A2D_SS_n),
                .A2D_MOSI(A2D_MOSI),.A2D_SCLK(A2D_SCLK),.A2D_MISO(A2D_MISO),
                .PWM1_lft(PWM1_lft),.PWM2_lft(PWM2_lft),.PWM1_rght(PWM1_rght),
                .PWM2_rght(PWM2_rght),.OVR_I_lft(OVR_I_lft),.OVR_I_rght(OVR_I_rght),
                .piezo_n(piezo_n),.piezo(piezo),.RX(RX_TX));

    //// Instantiate UART_tx (mimics command from BLE module) //////
    UART_tx iTX(.clk(clk),.rst_n(rst_n),.TX(RX_TX),.trmt(send_cmd),.tx_data(cmd),.tx_done(cmd_sent));

    /////////////////////////////////////
    // Instantiate reset synchronizer //
    ///////////////////////////////////
    rst_synch iRST(.clk(clk),.RST_n(RST_n),.rst_n(rst_n));

    always begin
        // 50 MHz board clock
        #10 clk = ~clk;
    end

    // bridge overlap check after reset
    always @(negedge clk) begin
        if (rst_n && ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))) begin
            $error("Motor PWM outputs overlapped");
            $stop;
        end
    end

    task send_byte_uart(input [7:0] data);
        // UART stimulus on the falling edge, away from RX sampling
        @(negedge clk);
        cmd = data;
        send_cmd = 1;
        @(negedge clk);
        send_cmd = 0;
        @(posedge cmd_sent);
        // short  gap between UART bytes
        repeat (8) begin
            @(negedge clk);
        end
    endtask

    // forward minus reverse high clocks over one PWM period
    task measure_pwm(output integer left, output integer right);
        reg [3:0] pwm;
        left = 0;
        right = 0;
        pwm_seen = 4'b0000;
        repeat (PWM_PERIOD) begin
            // falling-edge samples after the PWM registers settle
            @(negedge clk);
            pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};
            pwm_seen = pwm_seen | pwm;
            left = left + (PWM1_lft ? 1 : 0) - (PWM2_lft ? 1 : 0);
            right = right + (PWM1_rght ? 1 : 0) - (PWM2_rght ? 1 : 0);
        end
    endtask

    task check_neutral_pwm;
        integer left, right;
        // two periods for new duty values to settle
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
        end
        measure_pwm(left, right);
        // Neutral PWM has 960 forward clocks and 959 reverse clocks.
        if (left !== 1 || right !== 1) begin
            $error("PWM count wasn't 1 for right or left");
            $stop;
        end
        // both phases present on each side at neutral
        if (pwm_seen !== 4'b1111) begin
            $error("Expected activity on all four PWM outputs at neutral");
            $stop;
        end
    endtask


    // task definitions included at module scope
    `include "Segway_tb_startup.sv"
    `include "Segway_tb_riding.sv"
    `include "Segway_tb_disconnect.sv"

    initial begin
        // one sequence with each test picking up the previous state
        test_startup();
        test_riding();
        test_disconnect();

        `include "Segway_tb_safety.sv"

        $display("ALL SEGWAY TESTS PASSED");
        $stop;
    end

    initial begin
        // watches for a stuck wait
        #100ms;
        $error("Testbench timed out");
        $stop;
    end
endmodule
