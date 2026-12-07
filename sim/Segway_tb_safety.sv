        begin : safety_checks
            // overspeed setup with power on and steering off
            time first_edge;

            @(negedge clk);
            // Threshold for too_fast is left or right torque being greater than 1368
        
            // Puts left and right torque just under too_fast threshold
            force iDUT.iBAL.ss_tmr = 8'd255;
            force iDUT.iBAL.PID_cntrl = 12'sd1374;
            @(negedge clk);

            if (iDUT.too_fast !== 1'b0) begin
                $error("Unexpected overspeed warning");
                $stop;
            end

            // Puts left and right torque just over too_fast threshold
            force iDUT.iBAL.PID_cntrl = 12'sd1375;
            @(negedge clk);

            if (iDUT.too_fast !== 1'b1) begin
                $error("Overspeed warning didn't assert above the threshold");
                $stop;
            end


                
            @(posedge piezo);
            first_edge = $time;
            @(posedge piezo);
            // Checks that there was 10 us between rising edges of the first tone to play G6 during fast_sim
            if ($time - first_edge != 10us) begin
                $error("Played the wrong tone");
                $stop;
            end

            
        // piezo_n should be low while piezo is high.
        @(negedge clk);
        if (piezo_n !== !piezo) begin
                $error("Piezo outputs weren't opposites of eachother");
                $stop;
        end

                

            @(negedge clk);
            // back below the boundary to check that the warning clears
            force iDUT.iBAL.PID_cntrl = 12'sd1374;
            @(negedge clk);
            if (iDUT.too_fast !== 1'b0) begin
                $error("Overspeed warning didn't clear");
                $stop;
            end


            release iDUT.iBAL.PID_cntrl;
            release iDUT.iBAL.ss_tmr;


        end
