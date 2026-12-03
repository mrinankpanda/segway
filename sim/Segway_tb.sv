`timescale 1ns/1ps

module Segway_tb;
    localparam integer PWM_PERIOD = 2048;
    localparam integer STEERING_DRIVE_MARGIN = 32; // Minimum on-cycle difference for a turn.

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

    SegwayModel iPHYS (
        .clk(clk), .RST_n(RST_n), .SS_n(SS_n), .SCLK(SCLK),
        .MISO(MISO), .MOSI(MOSI), .INT(INT), .rider_lean(rider_lean),
        .PWM1_lft(PWM1_lft), .PWM2_lft(PWM2_lft),
        .PWM1_rght(PWM1_rght), .PWM2_rght(PWM2_rght)
    );

    ADC128S_FC iA2D (
        .clk(clk), .rst_n(RST_n), .SS_n(A2D_SS_n), .SCLK(A2D_SCLK),
        .MISO(A2D_MISO), .MOSI(A2D_MOSI), .ld_cell_lft(ld_cell_lft),
        .ld_cell_rght(ld_cell_rght), .steerPot(steerPot), .batt(batt)
    );

    Segway #(.fast_sim(1)) iDUT (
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

    UART_tx iTX (
        .clk(clk), .rst_n(rst_n), .TX(RX_TX),
        .trmt(send_cmd), .tx_data(cmd), .tx_done(cmd_sent)
    );

    rst_synch iRST (.clk(clk), .RST_n(RST_n), .rst_n(rst_n));

    always begin
        #10 clk = ~clk;
    end

    // Catch unsafe overlap on either motor bridge.
    always @(negedge clk) begin
        if (rst_n && ((PWM1_lft && PWM2_lft) || (PWM1_rght && PWM2_rght))) begin
            $error("Motor PWM outputs overlapped");
            $stop;
        end
    end

    task send_byte_uart(input [7:0] data);
        @(negedge clk);
        cmd = data;
        send_cmd = 1;
        @(negedge clk);
        send_cmd = 0;
        @(posedge cmd_sent);
        repeat (8) begin
            @(negedge clk);
        end
    endtask

    // Count forward minus reverse drive over one PWM period.
    task measure_pwm(output integer left, output integer right);
        reg [3:0] pwm;
        left = 0;
        right = 0;
        pwm_seen = 4'b0000;
        repeat (PWM_PERIOD) begin
            // Sample after the positive-edge PWM registers settle.
            @(negedge clk);
            pwm = {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght};
            if ($isunknown(pwm)) begin
                $error("Unknown motor PWM during measurement: %b", pwm);
                $stop;
            end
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
        // Allow two PWM periods for the new motor commands to settle.
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
        end
        measure_pwm(left, right);
        if (left < -2 || left > 2 || right < -2 || right > 2) begin
            $error("Expected neutral PWM, measured %0d and %0d", left, right);
            $stop;
        end
        if (pwm_seen !== 4'b1111) begin
            $error("Expected activity on all four PWM outputs at neutral");
            $stop;
        end
    endtask

    task check_overcurrent(input left_motor);
        integer pulse;
        // Send three blanked pulses, then 36 unblanked pulses to reach shutdown.
        for (pulse = 0; pulse < 39; pulse = pulse + 1) begin
            @(posedge iDUT.iDRV.PWM_synch);
            if (pulse < 3) begin
                // At neutral PWM, cycle 100 is in the blanking window.
                repeat (100) begin
                    @(negedge clk);
                end
            end else begin
                @(negedge clk);
            end

            OVR_I_lft = left_motor;
            OVR_I_rght = !left_motor;
            @(negedge clk);
            OVR_I_lft = 0;
            OVR_I_rght = 0;

            if (pulse < 3) begin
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

        repeat (PWM_PERIOD) begin
            @(negedge clk);
            if ({PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght} !== 4'b0000) begin
                $error("Motor output was active during shutdown");
                $stop;
            end
        end
    endtask

    integer left_drive, right_drive;
    time balanced_at;

    initial begin
        clk = 0;
        RST_n = 0;
        cmd = 0;
        send_cmd = 0;
        rider_lean = 0;
        ld_cell_lft = 12'h090;
        ld_cell_rght = 12'h050;
        steerPot = 12'h7FF;
        batt = 12'h600;
        OVR_I_lft = 0;
        OVR_I_rght = 0;

        // Startup, ADC readings, low battery, and authentication.
        $display("Checking ADC startup and low battery");
        repeat (6) begin
            @(posedge clk);
        end
        #1 RST_n = 1;
        repeat (4) begin
            @(negedge clk);
        end
        #4ms; // Let the ADC update all four readings.
        if ({iDUT.lft_ld, iDUT.rght_ld, iDUT.steer_pot, iDUT.batt} !==
            {ld_cell_lft, ld_cell_rght, steerPot, batt}) begin
            $error("ADC registers did not match the sensor inputs");
            $stop;
        end
        if (iDUT.batt_low !== 1'b1) begin
            $error("Low battery did not assert");
            $stop;
        end
        @(posedge piezo);
        @(negedge clk);
        if (piezo_n !== 1'b0) begin
            $error("Piezo outputs were not complementary");
            $stop;
        end

        $display("Checking authentication");
        batt = 12'hC00;
        wait (iDUT.batt === 12'hC00);
        @(negedge clk);
        if (iDUT.batt_low !== 1'b0 || iDUT.pwr_up !== 1'b0) begin
            $error("Bad battery or power status before authentication");
            $stop;
        end
        send_byte_uart(8'h41);
        if (iDUT.pwr_up !== 1'b0) begin
            $error("Invalid UART command enabled power");
            $stop;
        end
        send_byte_uart(8'h47);
        if (iDUT.pwr_up !== 1'b1) begin
            $error("Connect command did not enable power");
            $stop;
        end

        // Steering, forward and backward balance response, and rider step-off.
        $display("Checking steering enable and both turn directions");
        @(negedge clk);
        ld_cell_lft = 12'h380;
        ld_cell_rght = 12'h050;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        #2ms; // Hold the uneven load past the fast-mode steering delay.
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b0) begin
            $error("An unbalanced rider should be detected with steering disabled");
            $stop;
        end

        #20ms; // The fast-mode startup low-battery melody lasts about 18 ms.
        @(negedge clk);
        ld_cell_lft = 12'h380;
        ld_cell_rght = 12'h3C0;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        balanced_at = $time;
        wait (iDUT.en_steer === 1'b1);
        // The fast-mode steering delay is about 655 us.
        if ($time - balanced_at < 650us) begin
            $error("Steering enabled too early");
            $stop;
        end
        @(posedge piezo);
        @(negedge clk);

        steerPot = 12'hD80;
        wait (iDUT.steer_pot === 12'hD80);
        // Allow two PWM periods for the new motor commands to settle.
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
        end
        measure_pwm(left_drive, right_drive);
        if (left_drive <= right_drive + STEERING_DRIVE_MARGIN) begin
            $error("High steering input should drive the left wheel harder");
            $stop;
        end

        steerPot = 12'h280;
        wait (iDUT.steer_pot === 12'h280);
        // Allow two PWM periods for the new motor commands to settle.
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
        end
        measure_pwm(left_drive, right_drive);
        if (right_drive <= left_drive + STEERING_DRIVE_MARGIN) begin
            $error("Low steering input should drive the right wheel harder");
            $stop;
        end

        steerPot = 12'h7FF;
        @(negedge clk);
        ld_cell_lft = 12'h100;
        ld_cell_rght = 12'h100;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b1) begin
            $error("Rider detection did not hold inside the hysteresis band");
            $stop;
        end
        @(negedge clk);
        ld_cell_lft = 12'h600;
        ld_cell_rght = 12'h000;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b0) begin
            $error("One-sided load should disable steering");
            $stop;
        end

        $display("Checking forward and backward balance response");
        wait (iDUT.steer_pot === 12'h7FF);
        @(negedge clk);
        rider_lean = 16'sd1800;
        wait ($signed(iDUT.lft_spd) > 12'sd32);
        @(negedge clk);
        if (iDUT.lft_spd !== iDUT.rght_spd) begin
            $error("Forward lean did not drive both wheels equally");
            $stop;
        end
        rider_lean = -16'sd1800;
        wait ($signed(iDUT.lft_spd) < -12'sd32);
        @(negedge clk);
        if (iDUT.lft_spd !== iDUT.rght_spd) begin
            $error("Backward lean did not drive both wheels equally");
            $stop;
        end
        rider_lean = 0;

        $display("Checking disconnect and rider step-off");
        send_byte_uart(8'h53);
        if (iDUT.pwr_up !== 1'b1) begin
            $error("Disconnect cut power while the rider was on");
            $stop;
        end
        @(negedge clk);
        ld_cell_lft = 12'h000;
        ld_cell_rght = 12'h000;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        repeat (2) begin
            @(negedge clk);
        end
        if (iDUT.rider_off !== 1'b1 || iDUT.pwr_up !== 1'b0) begin
            $error("Rider step-off after disconnect did not turn off power");
            $stop;
        end
        check_neutral_pwm();
        send_byte_uart(8'h47);
        if (iDUT.pwr_up !== 1'b1) begin
            $error("Reconnect did not enable power");
            $stop;
        end

        // Reconnect check ends here. Power is on and steering is disabled.
        begin
            time first_edge;

            $display("Checking overspeed warning");
            @(negedge clk);
            // Bypass soft-start to test the exact threshold.
            force iDUT.iBAL.ss_tmr = 8'd255;
            force iDUT.iBAL.PID_cntrl = 12'sd1374;
            @(negedge clk);

            // Exactly 1536 is still below the warning condition.
            if (iDUT.lft_spd !== 12'sd1536 || iDUT.too_fast !== 1'b0)
                $fatal(1, "Unexpected overspeed warning at the threshold");

            force iDUT.iBAL.PID_cntrl = 12'sd1375;
            @(negedge clk);

            if (iDUT.lft_spd !== 12'sd1537 || iDUT.too_fast !== 1'b1)
                $fatal(1, "Overspeed warning did not assert above the threshold");

            // The first overspeed note has a 10 us period in fast_sim.
            @(posedge piezo);
            first_edge = $time;
            @(posedge piezo);
            if ($time - first_edge != 10us || piezo_n !== 1'b0)
                $fatal(1, "Incorrect overspeed piezo output");

            @(negedge clk);
            force iDUT.iBAL.PID_cntrl = 12'sd1374;
            @(negedge clk);
            if (iDUT.too_fast !== 1'b0)
                $fatal(1, "Overspeed warning did not clear at the threshold");

            release iDUT.iBAL.PID_cntrl;
            release iDUT.iBAL.ss_tmr;
        end

        // Your existing final send_byte_uart(8'h53); follows here.
        send_byte_uart(8'h53);
        if (iDUT.pwr_up !== 1'b0) begin
            $error("Disconnect with no rider did not turn off power");
            $stop;
        end

        // Left and right overcurrent shutdown and reset recovery.
        $display("Checking left and right overcurrent shutdown");
        check_overcurrent(1'b1);

        // Both wheels share the shutdown latch. Clear it before testing the right side.
        @(posedge clk);
        #1 RST_n = 0;
        repeat (5) begin
            @(posedge clk);
        end
        #1 RST_n = 1;
        repeat (4) begin
            @(negedge clk);
        end
        if (iDUT.iDRV.OVR_I_shtdwn !== 1'b0) begin
            $error("Reset did not clear shutdown");
            $stop;
        end
        check_neutral_pwm();

        check_overcurrent(1'b0);

        $display("ALL SEGWAY TESTS PASSED");
        $stop;
    end

    initial begin
        #100ms;
        $error("Testbench timed out. Check the last test printed.");
        $stop;
    end
endmodule