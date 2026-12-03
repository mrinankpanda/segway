`timescale 1ns/1ps

module Segway_tb;
    localparam integer PWM_PERIOD = 2048;
    localparam integer STEERING_DRIVE_MARGIN = 32; // minimum PWM count difference for a turn

    reg clk, RST_n;
    reg [7:0] cmd;
    reg send_cmd;
    reg signed [15:0] rider_lean;
    reg [11:0] ld_cell_lft, ld_cell_rght, steerPot, batt;
    reg OVR_I_lft, OVR_I_rght;

    wire SS_n, SCLK, MOSI, MISO, INT;
    wire A2D_SS_n, A2D_SCLK, A2D_MOSI, A2D_MISO;
    wire PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;
    wire piezo, piezo_n, RX_TX, cmd_sent, rst_n;
    reg [3:0] pwm_seen;

    // wheel PWM fed back into the gyro model
    SegwayModel iPHYS (
        .clk(clk), .RST_n(RST_n), .SS_n(SS_n), .SCLK(SCLK),
        .MISO(MISO), .MOSI(MOSI), .INT(INT), .rider_lean(rider_lean),
        .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
        .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght)
    );

    // ADC inputs from the test's load, steering, and battery values
    ADC128S_FC iA2D (
        .clk(clk), .rst_n(RST_n), .SS_n(A2D_SS_n), .SCLK(A2D_SCLK),
        .MISO(A2D_MISO), .MOSI(A2D_MOSI), .ld_cell_lft(ld_cell_lft),
        .ld_cell_rght(ld_cell_rght), .steerPot(steerPot), .batt(batt)
    );

    // Exercise the same top-level defaults as an external simulation bench.
    Segway iDUT (
        .clk(clk), .RST_n(RST_n), .RX(RX_TX),
        .INERT_SS_n(SS_n), .INERT_SCLK(SCLK), .INERT_MOSI(MOSI),
        .INERT_MISO(MISO), .INERT_INT(INT),
        .A2D_SS_n(A2D_SS_n), .A2D_SCLK(A2D_SCLK),
        .A2D_MOSI(A2D_MOSI), .A2D_MISO(A2D_MISO),
        .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
        .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght),
        .OVR_I_lft(OVR_I_lft), .OVR_I_rght(OVR_I_rght),
        .piezo(piezo), .piezo_n(piezo_n)
    );

    // real UART frames for the connect and disconnect bytes
    UART_tx iTX (
        .clk(clk), .rst_n(rst_n), .TX(RX_TX),
        .trmt(send_cmd), .tx_data(cmd), .tx_done(cmd_sent)
    );

    // same reset timing for the UART driver and DUT
    rst_synch iRST (.clk(clk), .RST_n(RST_n), .rst_n(rst_n));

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
        // short idle gap between UART bytes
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
            if ($isunknown(pwm)) begin
                $error("Unknown motor PWM during measurement: %b", pwm);
                $stop;
            end
            // one seen bit for each of the four PWM pins
            if (PWM1_lft) begin
                pwm_seen[3] = 1'b1;
            end
            if (PWM2_lft) begin
                pwm_seen[2] = 1'b1;
            end
            if (PWM1_rght) begin
                pwm_seen[1] = 1'b1;
            end
            if (PWM2_rght) begin
                pwm_seen[0] = 1'b1;
            end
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
        // small margin around zero net drive
        if (left < -2 || left > 2 || right < -2 || right > 2) begin
            $error("Expected neutral PWM, measured %0d and %0d", left, right);
            $stop;
        end
        // both phases present on each side at neutral
        if (pwm_seen !== 4'b1111) begin
            $error("Expected activity on all four PWM outputs at neutral");
            $stop;
        end
    endtask

    task check_overcurrent(input left_motor);
        integer pulse;
        // three ignored pulses, then 36 trips to get past fault-count decay
        for (pulse = 0; pulse < 39; pulse = pulse + 1) begin
            @(posedge iDUT.iDRV.PWM_synch);
            if (pulse < 3) begin
                // count 100 inside the blanking window at neutral
                repeat (100) begin
                    @(negedge clk);
                end
            end else begin
                // early pulse outside the turn-on blanking window
                @(negedge clk);
            end

            OVR_I_lft = left_motor;
            OVR_I_rght = !left_motor;
            @(negedge clk);
            OVR_I_lft = 0;
            OVR_I_rght = 0;

            if (pulse < 3) begin
                // time for the fault signal to reach the counter
                repeat (4) begin
                    @(negedge clk);
                end
                if (iDUT.iDRV.OVR_I_cnt !== 5'd0) begin
                    $error("Current pulse inside blanking was counted");
                    $stop;
                end
            end
        end
        repeat (4) begin
            @(negedge clk);
        end
        if (iDUT.iDRV.OVR_I_shtdwn !== 1'b1) begin
            $error("Overcurrent did not trigger shutdown");
            $stop;
        end

        // full PWM period with both bridges off after the latch
        repeat (PWM_PERIOD) begin
            @(negedge clk);
            if ({PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght} !== 4'b0000) begin
                $error("Motor output was active during shutdown");
                $stop;
            end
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
        // inline force and release checks in the same initial block
        `include "Segway_tb_safety.sv"

        $display("ALL SEGWAY TESTS PASSED");
        $stop;
    end

    initial begin
        // watchdog for a stuck wait
        #100ms;
        $error("Testbench timed out. Check the last test printed.");
        $stop;
    end
endmodule
