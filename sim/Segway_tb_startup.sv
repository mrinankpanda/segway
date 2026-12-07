    task test_startup;
        clk = 0;
        RST_n = 0;
        cmd = 0;
        send_cmd = 0;
        rider_lean = 0;
        // startup loads below the rider-present threshold
        ld_cell_lft = 12'h090;
        ld_cell_rght = 12'h050;
        // centered steering and low battery at startup
        steerPot = 12'h7FF;
        batt = 12'h7FF;
        OVR_I_lft = 0;
        OVR_I_rght = 0;

        // first ADC scan with the low-battery input
        repeat (6) begin
            @(posedge clk);
        end
        // reset release offset from the clock edge
        #1 RST_n = 1;
        repeat (4) begin
            @(negedge clk);
        end
        #4ms;
        // checks that all four ADC channels correctly updated over SPIS
        if ({iDUT.lft_ld, iDUT.rght_ld, iDUT.steer_pot, iDUT.batt} !==
            {ld_cell_lft, ld_cell_rght, steerPot, batt}) begin
            $error("ADC registers did not match the sensor inputs");
            $stop;
        end
        
        //battery less than h800 should trigger low battery
        if (iDUT.batt_low !== 1'b1) begin
            $error("Low battery did not assert");
            $stop;
        end
        // opposite piezo level checked on a tone edge
        @(posedge piezo);
        @(negedge clk);
        if (piezo_n !== 1'b0) begin
            $error("Piezo outputs were not complementary");
            $stop;
        end

        // battery restored before either UART command
        batt = 12'h800;
        wait (iDUT.batt === 12'h800);
        @(negedge clk);
        if (iDUT.batt_low !== 1'b0 || iDUT.pwr_up !== 1'b0) begin
            $error("Bad battery or power status before authentication");
            $stop;
        end
        // sends random byte with power expected to stay off
        send_byte_uart(8'h41);
        if (iDUT.pwr_up !== 1'b0) begin
            $error("Invalid UART command enabled power");
            $stop;
        end
        // Sends 'G' connect byte with power expected on
        send_byte_uart(8'h47);
        if (iDUT.pwr_up !== 1'b1) begin
            $error("Connect command did not enable power");
            $stop;
        end
    endtask
