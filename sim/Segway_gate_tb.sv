`timescale 1ns/1ps

module Segway_gate_tb;
    localparam integer PWM_PERIOD = 2048;

    logic clk = 1'b0;
    logic RST_n = 1'b1;
    logic OVR_I_lft = 1'b0;
    logic OVR_I_rght = 1'b0;
    logic check_pwm = 1'b0;

    wire PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght;
    // PWM order for checking both outputs on each side
    wire [3:0] pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};

    integer test_num;
    integer pulse_num;
    logic [1:0] fault_pins;

    // netlist DUT with UART idle and sensors inactive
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

    // 50 MHz board clock
    always begin
        #10 clk = ~clk;
    end

    // falling-edge checks for Xs and overlapping drive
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
        // left fault first, right fault next, then reset recovery
        for (test_num = 0; test_num < 3; test_num = test_num + 1) begin
            $display("Checking gate test pass %0d", test_num);

            // checks off during reset and startup
            check_pwm = 1'b0;
            @(posedge clk);
            #2 RST_n = 1'b0;

            repeat (5) begin
                @(posedge clk);
            end

            // reset release away from the clock edge
            #2 RST_n = 1'b1;

            // two periods for neutral PWM to settle
            repeat (2 * PWM_PERIOD) begin
                @(negedge clk);
            end

            #1 check_pwm = 1'b1;

            // both forward and reverse phases at neutral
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

            // fault pulses only in the left and right passes
            if (test_num < 2) begin
                if (test_num == 0) begin
                    fault_pins = 2'b10;
                end else begin
                    fault_pins = 2'b01;
                end

                // fault at 32 clocks, inside the blanking window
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

                // fault at 200 clocks, past the blanking window
                @(posedge PWM1_lft);
                repeat (200) begin
                    @(negedge clk);
                end

                {OVR_I_lft, OVR_I_rght} = fault_pins;
                @(negedge clk);
                {OVR_I_lft, OVR_I_rght} = 2'b00;

                // time for the fault synchronizer and gate delays
                repeat (5) begin
                    @(negedge clk);
                end

                if (pwm !== 4'b0000) begin
                    $error("Unblanked overcurrent did not interrupt both motors");
                    $stop;
                end

                // six clocks used since the last pulse started
                // remaining clocks to the same point in the next period
                repeat (PWM_PERIOD - 6) begin
                    @(negedge clk);
                end

                // one fault pulse per period, with extra pulses for decay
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

                // both motors still off for two pulse-free periods
                repeat (2 * PWM_PERIOD) begin
                    @(negedge clk);
                    if (pwm !== 4'b0000) begin
                        $error("Overcurrent did not latch both motors off");
                        $stop;
                    end
                end
            end
        end

        // pass marker for the post-synthesis runner
        $display("SEGWAY GATE TEST PASSED");
        $stop;
    end

    initial begin
        // watchdog for missing PWM edges
        #5ms;
        $error("Gate test timed out");
        $stop;
    end
endmodule