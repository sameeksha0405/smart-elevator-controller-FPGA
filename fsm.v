`timescale 1ns / 1ps

/*
 * 8-Floor Elevator FSM (FIFO Algorithm)
 * ... (header comments) ...
 * - MODIFIED: Latch logic now accepts requests at *any* time,
 * not just when IDLE. This allows queueing requests while moving
 * and is safe because the top module now sends 1-tick pulses.
 */
module elevator_fsm (
    input clk,
    input clk_enable, // *** NEW ***
    input rst,
    input [7:0] floor_request, // This is now a one-tick pulse
    output reg [3:0] current_floor,
    output reg [1:0] direction,
    output reg door_open,
    output reg Overload_LED
);

    // --- Parameters ---
    parameter FLOOR_0 = 4'd0; 
    parameter FLOOR_7 = 4'd7; 

    // State parameters
    parameter S_IDLE       = 2'b00;
    parameter S_MOVING_UP  = 2'b01;
    parameter S_MOVING_DOWN = 2'b10;
    parameter S_DOOR_OPEN  = 2'b11;

    // Direction parameters
    parameter D_IDLE = 2'b00;
    parameter D_UP   = 2'b01;
    parameter D_DOWN = 2'b10;
    
    // Door timer
    // *** NOTE: These are now 1Hz cycles (seconds) ***
    parameter DOOR_OPEN_CYCLES = 10; // 10 seconds
    parameter MOVE_CYCLES_PER_FLOOR = 2; // 2 seconds per floor
    parameter QUEUE_DEPTH = 8;      
    
    parameter IDLE_TIMEOUT_CYCLES = 20; // 20 seconds
    parameter OVERload_led_cycles = 10; // 10 seconds

    // --- Internal Registers ---
    reg [1:0] state, next_state;
    reg [3:0] door_timer; 
    reg [1:0] move_timer; 
    
    reg [4:0] idle_timer; 
    reg [3:0] overload_timer; 
    
    // --- FIFO Queue Registers ---
    reg [3:0] queue [0:QUEUE_DEPTH-1]; 
    reg [3:0] head;                    
    reg [3:0] tail;                    
    reg [3:0] count;                   
    reg [7:0] requests_to_enqueue;     
    reg [3:0] current_target_floor;    
    reg target_valid;                  

    // --- Wires for Queue & Encoder ---
    wire queue_empty = (count == 0);
    wire queue_full = (count == QUEUE_DEPTH); 
    
    // --- Priority Encoder (finds lowest requested floor to add to queue) ---
    wire [2:0] pe_index; // The floor number (0-7)
    wire       pe_valid; // 1 if any request is pending
    
    // This is a simple 8:3 priority encoder
    assign pe_index = (requests_to_enqueue[0]) ? 3'd0 :
                      (requests_to_enqueue[1]) ? 3'd1 :
                      (requests_to_enqueue[2]) ? 3'd2 :
                      (requests_to_enqueue[3]) ? 3'd3 :
                      (requests_to_enqueue[4]) ? 3'd4 :
                      (requests_to_enqueue[5]) ? 3'd5 :
                      (requests_to_enqueue[6]) ? 3'd6 :
                      (requests_to_enqueue[7]) ? 3'd7 :
                      3'd0; // Default
                      
    assign pe_valid = |requests_to_enqueue; // 'or' reduction
    
    // *** Combinational logic for the request latch ***
    reg [7:0] next_requests_to_enqueue;
    

    // --- Combinational Logic (Next State & Latch) ---
    always @(*) begin
        // Default assignments for FSM
        next_state = state; 
        direction = D_IDLE; 
        door_open = 0;      

        case (state)
            S_IDLE: begin
                direction = D_IDLE;
                if (target_valid) begin
                    if (current_floor < current_target_floor) begin
                        next_state = S_MOVING_UP;
                    end else if (current_floor > current_target_floor) begin
                        next_state = S_MOVING_DOWN;
                    end else begin
                        next_state = S_DOOR_OPEN;
                    end
                end
            end

            S_MOVING_UP: begin
                direction = D_UP;
                if (move_timer == MOVE_CYCLES_PER_FLOOR) begin
                    if (current_floor == current_target_floor) begin
                        next_state = S_DOOR_OPEN;
                    end
                end
            end

            S_MOVING_DOWN: begin
                direction = D_DOWN;
                if (move_timer == MOVE_CYCLES_PER_FLOOR) begin
                    if (current_floor == current_target_floor) begin
                        next_state = S_DOOR_OPEN;
                    end
                end
            end

            S_DOOR_OPEN: begin
                direction = D_IDLE;
                door_open = 1;
                if (door_timer == DOOR_OPEN_CYCLES) begin
                    next_state = S_IDLE; // Door is now closed
                end
            end
            
            default: begin
                next_state = S_IDLE;
                direction = D_IDLE;
                door_open = 0;
            end
        endcase
        
        
        // --- Latch & Clear Logic (Combinational) ---
        // This is the new, correct logic for the request latch
        
        // 1. Default: Hold the current latched requests
        next_requests_to_enqueue = requests_to_enqueue;
        
        // 2. Latch new external requests
        // *** MODIFIED: Removed state check. ***
        // We now latch any new request pulse, *regardless of state*.
        // This is safe because floor_request is a one-tick pulse.
        next_requests_to_enqueue = requests_to_enqueue | floor_request;

        
        // 3. Clear the request that is being processed *this cycle*
        if (pe_valid && overload_timer == 0) begin
            // We are processing a valid request (pe_index)
            // Clear that bit from the *next* state of the latch
            next_requests_to_enqueue = next_requests_to_enqueue & ~(1'b1 << pe_index);
        
        end else if (pe_valid && overload_timer > 0) begin
            // Overload timer is active, reject the request by clearing it
            next_requests_to_enqueue = next_requests_to_enqueue & ~(1'b1 << pe_index);
        end
    end

    // --- Sequential Logic (State, Floor, Timers, Queue) ---
    // *** MODIFIED: This entire block is now wrapped in 'if (clk_enable)' ***
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            // Reset all registers
            state <= S_IDLE;
            current_floor <= FLOOR_0; 
            door_timer <= 0;
            move_timer <= 0; 
            idle_timer <= 0; 
            overload_timer <= 0; 
            Overload_LED <= 0;   
            
            // Reset queue
            head <= 0;
            tail <= 0;
            count <= 0;
            requests_to_enqueue <= 8'b0;
            target_valid <= 0;
            current_target_floor <= 0;

        // *** NEW CLOCK ENABLE WRAPPER ***
        end else if (clk_enable) begin 
            // --- FSM State Update ---
            state <= next_state;
            
            // --- Latch Update ---
            // This is now simple and correct
            requests_to_enqueue <= next_requests_to_enqueue;
            
            // --- Overload Timer Update ---
            if (overload_timer > 0) begin
                overload_timer <= overload_timer - 1;
                Overload_LED <= 1; // Keep LED on
            end else begin
                Overload_LED <= 0; // Turn LED off
            end

            // --- Queue Enqueue Logic ---
            // This logic *acts* on the latched requests
            if (pe_valid && overload_timer == 0) begin
                if (pe_index == current_floor) begin
                    // Request is for the current floor. Just open/reset the door.
                    if (state == S_IDLE) begin
                        state <= S_DOOR_OPEN; // Open the door
                    end else if (state == S_DOOR_OPEN) begin
                        door_timer <= 0; // Reset the door timer
                    end
                
                end else if (count < 5) begin 
                    // This is fine (requests 1-5), add to queue
                    queue[tail] <= pe_index;
                    tail <= tail + 1;
                    count <= count + 1;
                
                end else begin 
                    // *** OVERLOAD ***
                    // count is 5 (this is the 6th request)
                    overload_timer <= OVERload_led_cycles; // Start overload timer
                    Overload_LED <= 1;                     // Turn on LED immediately
                end
            end

            // --- Target & Queue Dequeue Logic ---
            // 1. If we are IDLE with no target, check if we have work
            if (state == S_IDLE && !target_valid) begin
                if (!queue_empty) begin
                    // 1a. Service the queue first
                    current_target_floor <= queue[head];
                    target_valid <= 1;
                
                end else if (idle_timer == IDLE_TIMEOUT_CYCLES && current_floor != FLOOR_0) begin
                    // 1b. Queue is empty and idle timer expired. Go to ground.
                    current_target_floor <= FLOOR_0;
                    target_valid <= 1;
                end
            end
            
            // 2. If we are *just arriving* at a floor (transitioning to DOOR_OPEN),
            //    clear the job we just finished.
            if (next_state == S_DOOR_OPEN && state != S_DOOR_OPEN) begin
                // Just arrived at target_floor. Dequeue this request.
                if (count > 0) begin
                    head <= head + 1;
                    count <= count - 1;
                end
                
                target_valid <= 0; // Always clear the target
            end
            
            // 3. This handles requests added *while* the door is open
            if (state == S_DOOR_OPEN) begin
                if (!target_valid && !queue_empty) begin
                    current_target_floor <= queue[head];
                    target_valid <= 1;
                end
            end

            // --- Move Timer Update ---
            if (next_state == S_MOVING_UP || next_state == S_MOVING_DOWN) begin
                if (move_timer < MOVE_CYCLES_PER_FLOOR) begin
                    move_timer <= move_timer + 1;
                end else begin
                    move_timer <= 0; // Reset timer for next floor/check
                end
            end else begin
                move_timer <= 0; // Reset if not moving
            end
            
            // --- Floor Position Update ---
            if ((state == S_MOVING_UP) && (next_state == S_MOVING_UP) && (move_timer == MOVE_CYCLES_PER_FLOOR)) begin
                if (current_floor < FLOOR_7) begin
                    current_floor <= current_floor + 1;
                end
            end 
            else if ((state == S_MOVING_DOWN) && (next_state == S_MOVING_DOWN) && (move_timer == MOVE_CYCLES_PER_FLOOR)) begin
                if (current_floor > FLOOR_0) begin 
                    current_floor <= current_floor - 1;
                end
            end

            // --- Door Timer Update ---
            if (next_state == S_DOOR_OPEN) begin
                if (door_timer < DOOR_OPEN_CYCLES) begin
                    door_timer <= door_timer + 1;
                end
            end else begin
                door_timer <= 0; // Reset timer if not in DOOR_OPEN
            end
            
            // --- Idle Timer Update ---
            if (state == S_IDLE && !target_valid && queue_empty) begin
                if (current_floor != FLOOR_0) begin
                    if (idle_timer < IDLE_TIMEOUT_CYCLES) begin
                        idle_timer <= idle_timer + 1;
                    end
                end else begin
                    idle_timer <= 0;
                end
            end else begin
                idle_timer <= 0;
            end
            
        end // *** END of clk_enable wrapper ***
    end

endmodule