`timescale 1ns/1ps

module Segway_gate_tb;
    localparam integer PWM_PERIOD = 2048;

    logic clk = 1'b0;
    logic RST_n = 1'b1;
    wire PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;
    wire [3:0] pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

    Segway iDUT (
        .clk(clk), .RST_n(RST_n), .RX(1'b1),
        .INERT_SS_n(), .INERT_MOSI(), .INERT_SCLK(),
        .INERT_MISO(1'b0), .INERT_INT(1'b0),
        .A2D_SS_n(), .A2D_MOSI(), .A2D_SCLK(), .A2D_MISO(1'b0),
        .OVR_I_lft(1'b0), .OVR_I_rght(1'b0),
        .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
        .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght),
        .piezo(), .piezo_n()
    );

    always #10 clk = ~clk;

    initial begin
        @(posedge clk);
        #2 RST_n = 1'b0;
        repeat (5) @(posedge clk);
        #2 RST_n = 1'b1;

        // Verify that both PWM phases appear after reset.
        repeat (2 * PWM_PERIOD) @(negedge clk);

        @(posedge PWM1_lft);
        @(negedge clk);
        if (pwm !== 4'b1010)
            $fatal(1, "Expected both forward PWM outputs, got %b", pwm);

        @(posedge PWM2_lft);
        @(negedge clk);
        if (pwm !== 4'b0101)
            $fatal(1, "Expected both reverse PWM outputs, got %b", pwm);

        $display("SEGWAY GATE TEST PASSED");
        $finish;
    end

    initial begin
        #1ms;
        $fatal(1, "Timed out waiting for PWM after reset");
    end
endmodule