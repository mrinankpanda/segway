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

    integer test_num;
    integer pulse_num;
    logic [1:0] fault_pins;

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

    always begin
        #10 clk = ~clk;
    end

    always @(negedge clk) begin
        if (check_pwm) begin
            if ((^pwm) === 1'bx) begin
                $error("Unknown motor PWM after reset");
                $stop;
            end

            if ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght)) begin
                $error("Motor PWM outputs overlapped");
                $stop;
            end
        end
    end

    initial begin
        // Pass 0 tests left, pass 1 tests right, and pass 2 checks recovery.
        for (test_num = 0; test_num < 3; test_num = test_num + 1) begin
            $display("Checking gate test pass %0d", test_num);

            check_pwm = 1'b0;
            @(posedge clk);
            #2 RST_n = 1'b0;

            repeat (5) begin
                @(posedge clk);
            end

            #2 RST_n = 1'b1;

            repeat (2 * PWM_PERIOD) begin
                @(negedge clk);
            end

            #1 check_pwm = 1'b1;

            // Check both phases of neutral PWM.
            @(posedge PWM1_lft);
            @(negedge clk);
            if (pwm !== 4'b1010) begin
                $error("Expected both forward PWM pins at neutral");
                $stop;
            end

            @(posedge PWM2_lft);
            @(negedge clk);
            if (pwm !== 4'b0101) begin
                $error("Expected both reverse PWM pins at neutral");
                $stop;
            end

            if (test_num < 2) begin
                if (test_num == 0) begin
                    fault_pins = 2'b10;
                end else begin
                    fault_pins = 2'b01;
                end

                // A pulse 32 clocks after turn-on is inside the blanking window.
                @(posedge PWM1_lft);
                repeat (32) begin
                    @(negedge clk);
                end

                {OVR_I_lft, OVR_I_rght} = fault_pins;
                @(negedge clk);
                {OVR_I_lft, OVR_I_rght} = 2'b00;

                repeat (5) begin
                    @(negedge clk);
                    if (pwm !== 4'b1010) begin
                        $error("Blanked overcurrent pulse interrupted PWM");
                        $stop;
                    end
                end

                // A pulse 200 clocks after turn-on should interrupt PWM.
                @(posedge PWM1_lft);
                repeat (200) begin
                    @(negedge clk);
                end

                {OVR_I_lft, OVR_I_rght} = fault_pins;
                @(negedge clk);
                {OVR_I_lft, OVR_I_rght} = 2'b00;

                repeat (5) begin
                    @(negedge clk);
                end

                if (pwm !== 4'b0000) begin
                    $error("Unblanked overcurrent did not interrupt both motors");
                    $stop;
                end

                // Six clocks have passed since the last pulse started.
                // Wait until the same point in the next PWM period.
                repeat (PWM_PERIOD - 6) begin
                    @(negedge clk);
                end

                for (pulse_num = 0; pulse_num < 35; pulse_num = pulse_num + 1) begin
                    {OVR_I_lft, OVR_I_rght} = fault_pins;
                    @(negedge clk);
                    {OVR_I_lft, OVR_I_rght} = 2'b00;

                    if (pulse_num < 34) begin
                        repeat (PWM_PERIOD - 1) begin
                            @(negedge clk);
                        end
                    end
                end

                // Both motors should stay off after the pulses stop.
                repeat (2 * PWM_PERIOD) begin
                    @(negedge clk);
                    if (pwm !== 4'b0000) begin
                        $error("Overcurrent did not latch both motors off");
                        $stop;
                    end
                end
            end
        end

        $display("SEGWAY GATE TEST PASSED");
        $stop;
    end

    initial begin
        #5ms;
        $error("Gate test timed out");
        $stop;
    end
endmodule