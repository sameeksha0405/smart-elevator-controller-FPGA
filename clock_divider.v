`timescale 1ns / 1ps

/*
 * 1Hz Clock Enable Pulse Generator
 *
 * Takes in a fast clock (100MHz) and a reset.
 * Outputs a single-cycle pulse (clk_enable)
 * once per second.
 */
module my_clock_divider (
    input clk_in,   // Main board clock (100MHz)
    input rst_in,   // Active-high reset
    output clk_out  // 1Hz clock enable *pulse*
);

    // We need to count to 100,000,000
    // A 27-bit register can count up to 134,217,727
    parameter COUNT_MAX = 100_000_000 - 1;
    reg [26:0] counter_reg;

    always @(posedge clk_in or posedge rst_in) begin
        if (rst_in) begin
            counter_reg <= 0;
        end else begin
            if (counter_reg == COUNT_MAX) begin
                counter_reg <= 0;
            end else begin
                counter_reg <= counter_reg + 1;
            end
        end
    end
    
    // Assign the output to be '1' only on the
    // very last cycle of the count.
    assign clk_out = (counter_reg == COUNT_MAX);

endmodule