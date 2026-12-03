`timescale 1ns/1ps

module Segway_gate_tb;
    localparam integer PWM_PERIOD = 2048;

    logic clk = 1'b0;
    logic RST_n = 1'b1;
    logic OVR_I_lft = 1'b0;
    logic OVR_I_rght = 1'b0;
    logic check_pwm = 1'b0;

    wire PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;
    wire [3:0] pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

    Segway iDUT (
        .clk(clk), .RST_n(RST_n), .RX(1'b1),
        .INERT_SS_n(), .INERT_MOSI(), .INERT_SCLK(),
        .INERT_MISO(1'b0), .INERT_INT(1'b0),
        .A2D_SS_n(), .A2D_MOSI(), .A2D_SCLK(), .A2D_MISO(1'b0),
        .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
        .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght),
        .OVR_I_lft(OVR_I_lft), .OVR_I_rght(OVR_I_rght),
        .piezo_n(), .piezo()
    );

    // The board runs at 50 MHz. The 3 ns synthesis target is checked in STA.
    always #10 clk = ~clk;

    always @(negedge clk) begin
        if (check_pwm) begin
            if ((^pwm) === 1'bx)
                $fatal(1, "Unknown motor PWM after reset");
            if ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))
                $fatal(1, "Motor PWM outputs overlapped");
        end
    end

    task automatic reset_and_check_neutral;
        check_pwm = 1'b0;
        @(posedge clk);
        #2 RST_n = 1'b0;
        repeat (5) @(posedge clk);
        // Avoid a clock-edge race during reset release.
        #2 RST_n = 1'b1;
        repeat (2 * PWM_PERIOD) @(negedge clk);
        #1 check_pwm = 1'b1;
        // RX is idle, so the controller is unauthorized and commands neutral.
        @(posedge PWM1_lft);
        @(negedge clk);
        if (pwm !== 4'b1010)
            $fatal(1, "Expected both forward PWM pins at neutral");
        @(posedge PWM2_lft);
        @(negedge clk);
        if (pwm !== 4'b0101)
            $fatal(1, "Expected both reverse PWM pins at neutral");
    endtask

    task automatic pulse_overcurrent(input bit left_motor);
        OVR_I_lft = left_motor;
        OVR_I_rght = !left_motor;
        @(negedge clk);
        OVR_I_lft = 1'b0;
        OVR_I_rght = 1'b0;
    endtask

    task automatic check_overcurrent_shutdown(input bit left_motor);
        // The blanking interval lasts 128 clocks after the forward PWM rises.
        @(posedge PWM1_lft);
        repeat (32) @(negedge clk);
        pulse_overcurrent(left_motor);
        repeat (5) begin
            @(negedge clk);
            if (pwm !== 4'b1010)
                $fatal(1, "Blanked overcurrent pulse interrupted PWM");
        end

        @(posedge PWM1_lft);
        repeat (200) @(negedge clk);
        pulse_overcurrent(left_motor);
        // Allow fault synchronization and netlist propagation.
        repeat (5) @(negedge clk);
        if (pwm !== 4'b0000)
            $fatal(1, "Unblanked overcurrent pulse did not interrupt both motors");

        // Keep the stimulus at the same PWM phase even after outputs stop.
        repeat (PWM_PERIOD - 6) @(negedge clk);
        pulse_overcurrent(left_motor);
        repeat (34) begin
            repeat (PWM_PERIOD - 1) @(negedge clk);
            pulse_overcurrent(left_motor);
        end
        // Stop pulsing. A transient trip would recover at the next PWM period.
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
            if (pwm !== 4'b0000)
                $fatal(1, "Overcurrent did not latch both motors off");
        end
    endtask

    initial begin
        $display("Checking neutral PWM and left overcurrent");
        reset_and_check_neutral();
        check_overcurrent_shutdown(1'b1);

        $display("Checking reset recovery and right overcurrent");
        reset_and_check_neutral();
        check_overcurrent_shutdown(1'b0);

        $display("Checking reset recovery after right overcurrent");
        reset_and_check_neutral();

        $display("SEGWAY GATE TEST PASSED");
        $finish;
    end

    initial begin
        #5ms;
        $fatal(1, "Gate test timed out. Check the last stage printed.");
    end
endmodule
