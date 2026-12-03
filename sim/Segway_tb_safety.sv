        // force and release in the same initial block as the stimuli
        begin : safety_checks
            // overspeed setup with power on and steering off
            begin
                time first_edge;

                $display("Checking overspeed warning");
                @(negedge clk);
                // soft-start held at max for exact command values
                force iDUT.iBAL.ss_tmr = 8'd255;
                force iDUT.iBAL.PID_cntrl = 12'sd1374;
                @(negedge clk);

                // 1536 at the boundary with no warning
                if (iDUT.lft_spd !== 12'sd1536 || iDUT.too_fast !== 1'b0) begin
                    $error("Unexpected overspeed warning at the threshold");
                    $stop;
                end

                // one extra PID count to cross the warning threshold
                force iDUT.iBAL.PID_cntrl = 12'sd1375;
                @(negedge clk);

                if (iDUT.lft_spd !== 12'sd1537 || iDUT.too_fast !== 1'b1) begin
                    $error("Overspeed warning did not assert above the threshold");
                    $stop;
                end

                // 10 us between rising edges of the first fast_sim tone
                @(posedge piezo);
                first_edge = $time;
                @(posedge piezo);
                // tone period and opposite piezo level checked together
                if ($time - first_edge != 10us || piezo_n !== 1'b0) begin
                    $error("Incorrect overspeed piezo output");
                    $stop;
                end

                @(negedge clk);
                // back to the boundary to check warning clear
                force iDUT.iBAL.PID_cntrl = 12'sd1374;
                @(negedge clk);
                if (iDUT.too_fast !== 1'b0) begin
                    $error("Overspeed warning did not clear at the threshold");
                    $stop;
                end

                // normal feedback restored before the fault tests
                release iDUT.iBAL.PID_cntrl;
                release iDUT.iBAL.ss_tmr;
            end

            // disconnect with the rider off for neutral PWM
            send_byte_uart(8'h53);
            if (iDUT.pwr_up !== 1'b0) begin
                $error("Disconnect with no rider did not turn off power");
                $stop;
            end

            // left trip first, then reset and right trip
            $display("Checking left and right overcurrent shutdown");
            check_overcurrent(1'b1);

            // reset of the shared shutdown latch before the right-side test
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
            // PWM back at neutral after clearing the latch
            check_neutral_pwm();

            check_overcurrent(1'b0);
        end
