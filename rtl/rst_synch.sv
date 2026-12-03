module rst_synch (
    input logic RST_n,
    input logic clk,
    output logic rst_n
);
    logic ff1;
    // reset right away, release after two falling edges
    always_ff @(negedge clk, negedge RST_n) begin
        if (!RST_n) begin
            ff1 <= 0;
            rst_n <= 0;
        end else begin
            // half a clock of margin before the logic samples reset
            ff1 <= 1;
            rst_n <= ff1;
        end
    end

endmodule