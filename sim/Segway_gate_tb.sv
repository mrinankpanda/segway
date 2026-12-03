`timescale 1ns/1ps

module Segway_gate_tb;
    localparam integer PWM_PERIOD = 2048;

    logic clk = 1'b0;
    logic RST_n = 1'b1;
    logic OVR_I_lft = 1'b0;
    logic OVR_I_rght = 1'b0;
    logic check_pwm = 1'b0;

    wire PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;
    // pin order for the expected forward and reverse patterns
    wire [3:0] pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

    // synthesized controller with the sensors held inactive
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

    // 50 MHz board clock for simulation, 3 ns goal for STA
    always #10 clk = ~clk;

    // post-reset X and bridge-overlap checks after rising-edge logic settles
    always @(negedge clk) begin
        if (check_pwm) begin
            if ((^pwm) === 1'bx)
                $fatal(1, "Unknown motor PWM after reset");
            if ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))
                $fatal(1, "Motor PWM outputs overlapped");
        end
    end

    task automatic reset_and_check_neutral;
        // assertions off during reset and PWM startup
        check_pwm = 1'b0;
        @(posedge clk);
        #2 RST_n = 1'b0;
        repeat (5) @(posedge clk);
        // reset release offset from the clock edge
        #2 RST_n = 1'b1;
        // two full PWM periods for command and output settling
        repeat (2 * PWM_PERIOD) @(negedge clk);
        #1 check_pwm = 1'b1;
        // idle UART and no inertial sample for neutral commands
        @(posedge PWM1_lft);
        @(negedge clk);
        if (pwm !== 4'b1010)
            $fatal(1, "Expected both forward PWM pins at neutral");
        // both reverse pins active on the opposite PWM phase
        @(posedge PWM2_lft);
        @(negedge clk);
        if (pwm !== 4'b0101)
            $fatal(1, "Expected both reverse PWM pins at neutral");
    endtask

    task automatic pulse_overcurrent(input bit left_motor);
        // single comparator pulse on the selected motor
        OVR_I_lft = left_motor;
        OVR_I_rght = !left_motor;
        @(negedge clk);
        OVR_I_lft = 1'b0;
        OVR_I_rght = 1'b0;
    endtask

    task automatic check_overcurrent_shutdown(input bit left_motor);
        // fault stimulus inside the 128-clock blanking window
        @(posedge PWM1_lft);
        repeat (32) @(negedge clk);
        pulse_overcurrent(left_motor);
        repeat (5) begin
            @(negedge clk);
            if (pwm !== 4'b1010)
                $fatal(1, "Blanked overcurrent pulse interrupted PWM");
        end

        // separate PWM period for the unblanked fault test
        @(posedge PWM1_lft);
        // 200-clock offset beyond the forward turn-on blanking
        repeat (200) @(negedge clk);
        pulse_overcurrent(left_motor);
        // margin for fault synchronization and gate delays
        repeat (5) @(negedge clk);
        if (pwm !== 4'b0000)
            $fatal(1, "Unblanked overcurrent pulse did not interrupt both motors");

        // same PWM phase after the bridge outputs go low
        repeat (PWM_PERIOD - 6) @(negedge clk);
        pulse_overcurrent(left_motor);
        // one pulse per period, with extra pulses for count decay
        repeat (34) begin
            repeat (PWM_PERIOD - 1) @(negedge clk);
            pulse_overcurrent(left_motor);
        end
        // pulse-free periods for distinguishing latch from transient recovery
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
        // reset-only recovery check before right-side fault injection
        reset_and_check_neutral();
        check_overcurrent_shutdown(1'b0);

        $display("Checking reset recovery after right overcurrent");
        reset_and_check_neutral();

        // pass marker consumed by the Questa runner
        $display("SEGWAY GATE TEST PASSED");
        $finish;
    end

    initial begin
        // watchdog for missing netlist edges or a stalled test
        #5ms;
        $fatal(1, "Gate test timed out. Check the last stage printed.");
    end
endmodule
