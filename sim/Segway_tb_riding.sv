    // Sample the signed platform angle over one million clocks per step.
    task check_balance_step(input logic signed [15:0] lean, input bit expect_forward);
        localparam integer LEVEL_BAND = 512; // model angle counts around upright
        integer sample;
        logic signed [15:0] angle;
        bit saw_excursion;

        rider_lean = lean;
        saw_excursion = 0;
        for (sample = 1; sample <= 40; sample = sample + 1) begin
            repeat (25000) @(negedge clk);
            angle = iPHYS.theta_platform;
            if ($isunknown(angle))
                $fatal(1, "Unknown platform angle after lean changed to %0d", lean);
            if (sample <= 10 && (expect_forward ? angle > LEVEL_BAND : angle < -LEVEL_BAND))
                saw_excursion = 1;
            if (sample > 30 && (angle < -LEVEL_BAND || angle > LEVEL_BAND))
                $fatal(1, "Platform failed to settle at lean %0d, sample %0d, angle %0d",
                       lean, sample, angle);
        end
        if (!saw_excursion)
            $fatal(1, "Missing platform response after lean changed to %0d", lean);
    endtask

    task test_riding;
        integer left_drive, right_drive;
        time balanced_at;

        // steering check with most of the weight on one side
        $display("Checking steering enable and both turn directions");
        @(negedge clk);
        ld_cell_lft = 12'h380;
        ld_cell_rght = 12'h050;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        #2ms; // uneven load held longer than the steering delay
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b0) begin
            $error("An unbalanced rider should be detected with steering disabled");
            $stop;
        end

        #20ms; // extra time for the roughly 18 ms low-battery tune
        @(negedge clk);
        ld_cell_lft = 12'h380;
        ld_cell_rght = 12'h3C0;
        // timer measurement after both ADC readings arrive
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        balanced_at = $time;
        wait (iDUT.en_steer === 1'b1);
        // about 655 us of steady balance in fast_sim
        if ($time - balanced_at < 650us) begin
            $error("Steering enabled too early");
            $stop;
        end
        // steering tone after the startup tune
        @(posedge piezo);
        @(negedge clk);

        // higher pot reading for stronger left drive
        steerPot = 12'hD80;
        wait (iDUT.steer_pot === 12'hD80);
        // two PWM periods for the high-pot setting
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
        end
        measure_pwm(left_drive, right_drive);
        if (left_drive <= right_drive + STEERING_DRIVE_MARGIN) begin
            $error("High steering input should drive the left wheel harder");
            $stop;
        end

        // lower pot reading for stronger right drive
        steerPot = 12'h280;
        wait (iDUT.steer_pot === 12'h280);
        // same settling time for the low-pot setting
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
        // total load inside the rider detection gap
        ld_cell_lft = 12'h100;
        ld_cell_rght = 12'h100;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b1) begin
            $error("Rider detection did not hold inside the hysteresis band");
            $stop;
        end
        @(negedge clk);
        // one-sided load with enough weight to stay detected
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
        // Check the physical tilt while leaning, then after releasing to upright.
        check_balance_step(16'sh0FFF, 1'b1);
        if ($isunknown(iDUT.lft_spd) || $signed(iDUT.lft_spd) <= 12'sd32 ||
            iDUT.lft_spd !== iDUT.rght_spd) begin
            $error("Forward lean did not drive both wheels equally");
            $stop;
        end
        check_balance_step(16'sd0, 1'b0);
        // backward lean for matching negative wheel commands
        rider_lean = -16'sd1800;
        wait ($signed(iDUT.lft_spd) < -12'sd32);
        @(negedge clk);
        if (iDUT.lft_spd !== iDUT.rght_spd) begin
            $error("Backward lean did not drive both wheels equally");
            $stop;
        end
        // lean back to zero for the next test
        rider_lean = 0;
    endtask
