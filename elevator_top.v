`timescale 1ns / 1ps

/*
 * Top-Level Module for ZEDBoard
 * ... (header comments) ...
 * - MODIFIED: Added rising-edge detection for the switches
 * to create one-shot request pulses.
 * - This makes the switches act like buttons.
 * - MODIFIED: Now instantiates 'my_clock_divider'
 */
module zedboard_elevator_top (
    input clk,          // Board clock (100MHz)
    input rst_btn,      // Reset button (active-high)
    input [7:0] switches, // 8 slide switches
    output [7:0] leds   // 8 user LEDs
);

    // --- Clock Enable Wire ---
    // This wire will be driven by your clock divider submodule
    wire fsm_clk_enable;

    // --- Instantiate Your Clock Divider Here ---
    my_clock_divider clk_div_inst (
        .clk_in(clk),       // 100MHz clock in
        .rst_in(rst_btn),   // Reset
        .clk_out(fsm_clk_enable) // 1Hz clock enable pulse out
    );

    
    // --- Edge Detection Logic ---
    reg [7:0] switches_prev; // Stores the previous state of the switches
    wire [7:0] floor_request_pulse; // Will be high for one tick
    
    always @(posedge clk or posedge rst_btn) begin
        if (rst_btn) begin
            switches_prev <= 8'b0;
        end else if (fsm_clk_enable) begin
            // On each 1Hz tick, store the current switch state
            switches_prev <= switches;
        end
    end
    
    // Combinational logic:
    // A request is only sent if the switch is ON now
    // AND it was OFF in the previous tick.
    assign floor_request_pulse = (switches & ~switches_prev);
    

    // --- Internal Wires ---
    wire [3:0] current_floor;
    wire [1:0] direction;
    wire door_open;
    wire Overload_LED;

    // --- Instantiate the Elevator FSM ---
    // The FSM logic is kept in its own file
    elevator_fsm uut (
        .clk(clk),              // Still runs on the main 100MHz clock
        .clk_enable(fsm_clk_enable), // Clock enable pulse (from your module)
        .rst(rst_btn),          // Connect the push button to the FSM's reset
        
        // ** MODIFIED: Pass the new one-shot pulse to the FSM **
        .floor_request(floor_request_pulse), 
        
        // --- Outputs ---
        .current_floor(current_floor),
        .direction(direction),
        .door_open(door_open),
        .Overload_LED(Overload_LED)
    );

    // --- Output Mapping to LEDs ---
    // We map the FSM's outputs to the 8 LEDs on the ZEDBoard
    
    assign leds[3:0] = current_floor; // LD0-LD3 show current floor (0000-0111)
    assign leds[5:4] = direction;     // LD4-LD5 show direction
    assign leds[6]   = door_open;     // LD6 shows door status
    assign leds[7]   = Overload_LED;  // LD7 shows overload

endmodule