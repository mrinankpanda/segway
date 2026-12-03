        // Keep force and release in the same initial process as the stimulus.
        begin : safety_checks
            // Reconnect check ends here. Power is on and steering is disabled.
            begin
                time first_edge;

                $display("Checking overspeed warning");
                @(negedge clk);
                force iDUT.iBAL.ss_tmr = 8'd255;
                force iDUT.iBAL.PID_cntrl = 12'sd1374;
                @(negedge clk);

                // Exactly 1536 is still below the warning condition.
                if (iDUT.lft_spd !== 12'sd1536 || iDUT.too_fast !== 1'b0) begin
                    $error("Unexpected overspeed warning at the threshold");
                    $stop;
                end

                force iDUT.iBAL.PID_cntrl = 12'sd1375;
                @(negedge clk);

                if (iDUT.lft_spd !== 12'sd1537 || iDUT.too_fast !== 1'b1) begin
                    $error("Overspeed warning did not assert above the threshold");
                    $stop;
                end

                // The first overspeed note has a 10 us period in fast_sim.
                @(posedge piezo);
                first_edge = $time;
                @(posedge piezo);
                if ($time - first_edge != 10us || piezo_n !== 1'b0) begin
                    $error("Incorrect overspeed piezo output");
                    $stop;
                end

                @(negedge clk);
                force iDUT.iBAL.PID_cntrl = 12'sd1374;
                @(negedge clk);
                if (iDUT.too_fast !== 1'b0) begin
                    $error("Overspeed warning did not clear at the threshold");
                    $stop;
                end

                release iDUT.iBAL.PID_cntrl;
                release iDUT.iBAL.ss_tmr;
            end

            // Power down before testing the overcurrent inputs.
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
        end
