    task test_disconnect;
        $display("Checking disconnect and rider step-off");
        // queued disconnect with the rider still on
        send_byte_uart(8'h53);
        if (iDUT.pwr_up !== 1'b1) begin
            $error("Disconnect cut power while the rider was on");
            $stop;
        end
        @(negedge clk);
        // step-off from both load cells at zero
        ld_cell_lft = 12'h000;
        ld_cell_rght = 12'h000;
        // both ADC readings needed before checking step-off
        wait (iDUT.lft_ld === ld_cell_lft && iDUT.rght_ld === ld_cell_rght);
        @(negedge clk);
        // two clocks for the power state to update
        repeat (2) begin
            @(negedge clk);
        end
        if (iDUT.rider_off !== 1'b1 || iDUT.pwr_up !== 1'b0) begin
            $error("Rider step-off after disconnect did not turn off power");
            $stop;
        end
        // neutral drive before sending 'G' to reconnect
        check_neutral_pwm();
        send_byte_uart(8'h47);
        if (iDUT.pwr_up !== 1'b1) begin
            $error("Reconnect did not enable power");
            $stop;
        end
    endtask
