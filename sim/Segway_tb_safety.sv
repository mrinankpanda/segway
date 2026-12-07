        // force and release in the same initial block as the stimuli
        begin : safety_checks
            // overspeed setup with power on and steering off
            time first_edge;

            @(negedge clk);
            // soft-start held at max for exact command values
            force iDUT.iBAL.ss_tmr = 8'd255;
            force iDUT.iBAL.PID_cntrl = 12'sd1374;
            @(negedge clk);

            // At the threshold, the overspeed warning should stay off.
            if (iDUT.too_fast !== 1'b0) begin
                $error("Unexpected overspeed warning");
                $stop;
            end

            // one extra PID count to cross the warning threshold
            force iDUT.iBAL.PID_cntrl = 12'sd1375;
            @(negedge clk);

            if (iDUT.too_fast !== 1'b1) begin
                $error("Overspeed warning didn't assert above the threshold");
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
                $error("Overspeed warning didn't clear");
                $stop;
            end

            // Releases the forced signals to restore normal feedback.
            release iDUT.iBAL.PID_cntrl;
            release iDUT.iBAL.ss_tmr;


        end