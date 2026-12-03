    task test_riding;
        integer left_drive, right_drive;
        time balanced_at;

        // Steering and forward and backward balance response.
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
    endtask
