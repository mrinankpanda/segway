task test_riding;
        integer left_drive, right_drive;
        time balanced_at;

        begin : overcurrent_checks
            logic [1:0] fault_pins;

            // Startup left power authorized
                // Sends "S" to disconnect
            send_byte_uart(8'h53);
            if (iDUT.pwr_up !== 1'b0) begin
                $error("Disconnect with no rider did not turn off power");
                $stop;
            end

            for (int motor = 0; motor < 2; motor++) begin
                fault_pins = (motor == 0) ? 2'b10 : 2'b01;
                check_neutral_pwm();

                // asserts over current inside blanking window
                // Count 100 is inside the blanking window which is from 64 < cnt < 192
                repeat (10) begin
                    @(posedge iDUT.iDRV.PWM_synch);
                    repeat (100) @(negedge clk);
                    {OVR_I_lft, OVR_I_rght} = fault_pins;
                    @(negedge clk);
                    {OVR_I_lft, OVR_I_rght} = 2'b00;

                    repeat (4) @(negedge clk);
                    if (iDUT.iDRV.OVR_I_cnt !== 5'd0) begin
                        $error("Fault during blanking period affected the motor driver");
                        $stop;
                    end
                end

                // Asserts over current outside blanking window at count 256
                // Sends 33 fault pulses so the counter can reach 31 after two decrements.
                for (int pulse = 0; pulse < 33; pulse++) begin
                    @(posedge iDUT.iDRV.PWM_synch);
                    repeat (256) @(negedge clk);
                    {OVR_I_lft, OVR_I_rght} = fault_pins;
                    @(negedge clk);
                    {OVR_I_lft, OVR_I_rght} = 2'b00;

                    repeat (4) @(negedge clk);
                    if (pulse == 0 &&
                        (iDUT.iDRV.OVR_I_cnt !== 5'd1 || {PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght} !== 4'b0000)) begin
                            $error("Overcurrent during unblank didn't interrupt PWM");
                        $stop;
                    end
                end

                if (iDUT.iDRV.OVR_I_shtdwn !== 1'b1) begin
                        $error("33 repeated faults didn't cause shutdown");
                    $stop;
                end

                repeat (2 * PWM_PERIOD) begin
                    @(negedge clk);
                    if ({PWM1_lft, PWM2_lft, PWM1_rght, PWM2_rght} !== 4'b0000) begin
                        $error("PWM restarted after overcurrent shutdown");
                        $stop;
                    end
                end

                // Clear shutdown before testing the next side or starting riding.
                @(negedge clk);
                RST_n = 0;
                repeat (5) @(negedge clk);
                RST_n = 1;
                repeat (5) @(negedge clk);
            end

            check_neutral_pwm();
        
            //sends "G"
            send_byte_uart(8'h47);
            if (iDUT.pwr_up !== 1'b1) begin
                $error("Could not reauthorize balancing after overcurrent tests");
                $stop;
            end
        end

        // steering check with most of the weight on one side
        @(negedge clk);
        ld_cell_lft = 12'h380;
        ld_cell_rght = 12'h050;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        #1ms; // uneven load held longer than the steering delay
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b0) begin
            $error("An unbalanced rider should be detected with steering disabled");
            $stop;
        end

        #20ms; // waits for low-battery tune to finish
        @(negedge clk);
        //total weight is above minimum weight threshold and difference between weights is below unbalanced threshold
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
        
        // Checks if steering beep happens
        begin : steering_beep_check
            repeat (1000) begin
                @(negedge clk);
                if (piezo === 1'b1)
                    disable steering_beep_check;
            end

            $error("No steering beep within 20 us after steering enabled");
            $stop;
        end
        @(negedge clk);

        // higher pot reading for stronger left drive
        steerPot = 12'hD80;
        wait (iDUT.steer_pot === 12'hD80);
        // two PWM periods for the high-pot setting
        repeat (2 * PWM_PERIOD) begin
            @(negedge clk);
        end
        measure_pwm(left_drive, right_drive);
        if (left_drive <= right_drive) begin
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
        if (right_drive <= left_drive) begin
            $error("Low steering input should drive the right wheel harder");
            $stop;
        end

        steerPot = 12'h7FF;
        @(negedge clk);
        // total load is 512 which is inside the rider detection gap 448 to 576
        ld_cell_lft = 12'h100;
        ld_cell_rght = 12'h100;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b1) begin
                $error("Rider wasn't detected inside the hysteresis band");
            $stop;
        end
        @(negedge clk);
        // one-sided load with enough weight to stay detected
        //difference is greater than 15/16 of total load
        ld_cell_lft = 12'h600;
        ld_cell_rght = 12'h031;
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        if (iDUT.rider_off !== 1'b0 || iDUT.en_steer !== 1'b0) begin
            $error("One-sided load should disable steering");
            $stop;
        end

        // Check the motor PWM response to forward and backward lean.
        wait (iDUT.steer_pot === 12'h7FF);
        @(negedge clk);

        rider_lean = 16'sh0FFF;
        #20ms;
        measure_pwm(left_drive, right_drive);

        // Neutral measures +1, so forward drive must exceed it.
        if ((left_drive > 1 && right_drive > 1) !== 1'b1) begin
            $error("PWM wasn't forward on both wheels");
            $stop;
        end

        rider_lean = -16'sd1800;
        #20ms;
        measure_pwm(left_drive, right_drive);

        if ((left_drive < 0 && right_drive < 0) !== 1'b1) begin
            $error("Expected reverse PWM on both wheels, got left=%0d right=%0d",
                   left_drive, right_drive);
            $stop;
        end

        rider_lean = 16'sd0;
    endtask
