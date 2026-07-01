// Project: CS203 Elevator Controller (FSM + Datapath)

`timescale 1ns / 1ps
// TOP LEVEL MODULE: Elevator_Controller

// Instantiates and connects the FSM and Datapath modules.


module Elevator_Controller
#(
        parameter FLOOR_BITS = 2,
    parameter NUM_FLOORS = 2**FLOOR_BITS,  // log2(4) = 2 bits
    parameter DOOR_TIME  = 3,      // Door open/wait duration in clock cycles
    parameter TRAVEL_TIME = 1      // Time to travel between floors in clock cycles
)
(
    // here inputs are being defined
    input clk,
    input reset,
    input [NUM_FLOORS-1:0] req,   // this is for Floor request buttons

    // here outputs are being defined
    
    output wire [FLOOR_BITS-1:0] current_floor,  // this is for current floor of elevator
    output wire direction,        // 1: UP, 0: DOWN
    output wire door_open,
    output wire busy              // this indicates elevator is moving
);

    // --- Signals connecting FSM and Datapath ---

    wire fsm_start_move;      
    wire fsm_stop_at_floor;   
    wire fsm_start_door_timer; 
    wire fsm_clear_req_only;  
    
    // Datapath Status Signals to FSM

    wire dp_request_pending;     
    wire dp_served_request;      
    wire dp_next_up_req;         
    wire dp_next_down_req;       
    wire dp_timer_done;          

    // --- Instantiate Datapath ---
    Elevator_Datapath #(
        .NUM_FLOORS(NUM_FLOORS),
        .FLOOR_BITS(FLOOR_BITS),
        .DOOR_TIME(DOOR_TIME)
    ) DP (
        .clk(clk),
        .reset(reset),
        .req_in(req),
        
        .fsm_start_move(fsm_start_move),
        .fsm_stop_at_floor(fsm_stop_at_floor),
        .fsm_start_door_timer(fsm_start_door_timer),
        .fsm_clear_req_only(fsm_clear_req_only),

        .current_floor(current_floor),
        .direction(direction),
        .dp_request_pending(dp_request_pending),
        .dp_served_request(dp_served_request),
        .dp_next_up_req(dp_next_up_req),
        .dp_next_down_req(dp_next_down_req),
        .dp_timer_done(dp_timer_done),
        .busy(busy)
    );

    // --- Instantiate FSM (Controller) ---
    Elevator_FSM #(
        .NUM_FLOORS(NUM_FLOORS),
        .FLOOR_BITS(FLOOR_BITS),
        .TRAVEL_TIME(TRAVEL_TIME)
    ) FSM (
        .clk(clk),
        .reset(reset),
        .current_floor(current_floor),
        .direction(direction),
        .dp_request_pending(dp_request_pending),
        .dp_served_request(dp_served_request),
        .dp_next_up_req(dp_next_up_req),
        .dp_next_down_req(dp_next_down_req),
        .dp_timer_done(dp_timer_done),
        
        .fsm_start_move(fsm_start_move),
        .fsm_stop_at_floor(fsm_stop_at_floor),
        .fsm_start_door_timer(fsm_start_door_timer),
        .fsm_clear_req_only(fsm_clear_req_only),
        
        .door_open(door_open),
        .busy(busy)
    );

endmodule


//next module implements FSM
// FSM MODULE: Elevator_FSM
// Implements the state transitions and generates control signals.

module Elevator_FSM
#(
    
    parameter FLOOR_BITS = 2,
    parameter NUM_FLOORS = 2**FLOOR_BITS,
    parameter TRAVEL_TIME = 1
)
(
    input clk,
    input reset,
    
    // Status from Datapath
    input [FLOOR_BITS-1:0] current_floor,
    input direction,
    input dp_request_pending,
    input dp_served_request,
    input dp_next_up_req,
    input dp_next_down_req,
    input dp_timer_done,

    // Control to Datapath (outputs)

    output reg fsm_start_move,
    output reg fsm_stop_at_floor,
    output reg fsm_start_door_timer,
    output reg fsm_clear_req_only,
    
    // Outputs
    output reg door_open,
    output wire busy
);
    
    // --- State Definitions ---
    localparam [2:0] 
        IDLE        = 3'b000, // this indicates elevator is idle
        MOVE_UP     = 3'b001, // this indicates elevator is moving up
        MOVE_DOWN   = 3'b010, //   this indicates elevator is moving down
        DOOR_OPEN   = 3'b011, // this indicates door is open
        WAIT        = 3'b100; // this indicates elevator is waiting with door open
        
    reg [2:0] current_state, next_state;
    
    // Sequential Logic: State Register
    always @(posedge clk or posedge reset) begin
        if (reset)
            current_state <= IDLE; 
        else
            current_state <= next_state;
    end
    
    // Combinational Logic: Next State and Outputs
    always @(*) begin
        // Default Outputs 
        next_state           = current_state;
        fsm_start_move       = 0;
        fsm_stop_at_floor    = 0;
        fsm_start_door_timer = 0;
        fsm_clear_req_only   = 0;
        door_open            = 0;
        
        case (current_state)
            IDLE: begin
                if (dp_served_request) begin 
                    next_state = DOOR_OPEN;
                end else if (dp_request_pending) begin
                    // Direction is set by Datapath's priority logic
                    if (direction == 1) 
                        next_state = MOVE_UP;
                    else 
                        next_state = MOVE_DOWN;
                end else
                    next_state = IDLE;
            end
            
            MOVE_UP: begin
                if (dp_served_request) begin 
                    fsm_stop_at_floor = 1; 
                    next_state = DOOR_OPEN;
                end
                else begin
                    fsm_start_move = 1;
                    next_state = MOVE_UP;
                end
            end
            
            MOVE_DOWN: begin
                if (dp_served_request) begin 
                    fsm_stop_at_floor = 1; 
                    next_state = DOOR_OPEN;
                end
                else begin
                    fsm_start_move = 1; 
                    next_state = MOVE_DOWN;
                end
            end
            
            DOOR_OPEN: begin
                door_open = 1; 
                fsm_start_door_timer = 1;
                next_state = WAIT;
            end
            
            WAIT: begin
                door_open = 1; 
                if (dp_timer_done) begin
                    fsm_clear_req_only = 1;
                    
                    // Check if elevator should continue in the current direction 
                    if (direction == 1 && (dp_next_up_req || dp_next_down_req)) 
                        next_state = MOVE_UP; 
                    else if (direction == 0 && (dp_next_up_req || dp_next_down_req)) 
                        next_state = MOVE_DOWN; 
                    else
                        next_state = IDLE;
                end else
                    next_state = WAIT;
            end
            
            default: next_state = IDLE;
        endcase
    end
    
    assign busy = (current_state == MOVE_UP || current_state == MOVE_DOWN); 

endmodule



// DATAPATH MODULE: Elevator_Datapath
// Uses bit-shifting and masking to handle dynamic floor slicing.

module Elevator_Datapath
#(
    parameter NUM_FLOORS = 4,
    parameter FLOOR_BITS = 2,
    parameter DOOR_TIME  = 3
)
(
    input clk,
    input reset,
    input [NUM_FLOORS-1:0] req_in,
    
    // Control from FSM (inputs)
    input fsm_start_move,
    input fsm_stop_at_floor,
    input fsm_start_door_timer,
    input fsm_clear_req_only,

    // Outputs
    output reg [FLOOR_BITS-1:0] current_floor,
    output reg direction,         // 1: UP, 0: DOWN
    output wire dp_request_pending,
    output wire dp_served_request,
    output wire dp_next_up_req,
    output wire dp_next_down_req,
    output wire dp_timer_done,
    output reg busy
);
    
    // --- Internal Registers ---
    reg [NUM_FLOORS-1:0] request_queue; // this holds the pending requests //this is register
    reg [DOOR_TIME-1:0] door_timer;     // Door timer register
    
    // --- Wires for Dynamic Indexing (The Fix for Icarus Verilog) ---
    // Use combinational logic with bit-shifting/masking instead of variable-width part-selects.
    
    wire [NUM_FLOORS-1:0] req_upward_slice;
    wire [NUM_FLOORS-1:0] req_downward_slice;
    
    // --- Door Timer Logic ---
    always @(posedge clk or posedge reset) begin
        if (reset)
            door_timer <= 0;
        else if (fsm_start_door_timer)
            door_timer <= DOOR_TIME; 
        else if (door_timer > 0)
            door_timer <= door_timer - 1; 
    end
    assign dp_timer_done = (door_timer == 1 && !fsm_start_door_timer); 

    // --- Request Queue Logic (Latching + Clearing) ---

    always @(posedge clk or posedge reset) begin
        if (reset)
            request_queue <= 0;
        else if (fsm_stop_at_floor || fsm_clear_req_only)
            // Clear the served request at the current floor
            request_queue <= request_queue & ~(1'b1 << current_floor);
        else
            // Latch new requests (requests are ORed with current queue)
            request_queue <= request_queue | req_in;
    end
    
    assign dp_request_pending = |request_queue;                 
    assign dp_served_request  = request_queue[current_floor];   

    // --- Directional Request Slicing Logic (The Fix) ---

    
    // Mask to check floors > current_floor (i.e., req_upward_slice)
    // Example: F0 (00). Mask: 1110. F1 (01). Mask: 1100. F2 (10). Mask: 1000.
    assign req_upward_slice = request_queue & ~({NUM_FLOORS{(1'b1)}} >> (NUM_FLOORS - 1 - current_floor));

    // Mask to check floors < current_floor (i.e., req_downward_slice)
    // Example: F1 (01). Mask: 0001. F2 (10). Mask: 0011. F3 (11). Mask: 0111.
    assign req_downward_slice = request_queue & ~({NUM_FLOORS{(1'b1)}} << current_floor);
    
    // --- Directional Request Status Check ---

    assign dp_next_up_req   = |req_upward_slice;
    assign dp_next_down_req = |req_downward_slice;


    // --- Movement, Floor Counter, and Direction Logic (Core Priority) ---
    always @(posedge clk or posedge reset) begin
        if (reset) begin
            current_floor <= 0; 
            busy <= 0;
            direction <= 1; // Default direction: UP
        end else if (fsm_start_move) begin
            busy <= 1; // Moving state
            
            // Move only if not at a boundary in the current direction
            if (direction == 1 && current_floor < NUM_FLOORS - 1)
                current_floor <= current_floor + 1; // Move UP
            else if (direction == 0 && current_floor > 0)
                current_floor <= current_floor - 1; // Move DOWN
        end else if (fsm_stop_at_floor) begin
            busy <= 0; // Stop
        end else if (!busy && dp_request_pending) begin
            
            // **Direction Scheduling Priority Logic**
            // If requests exist, maintain current direction until all are serviced.
            
            if (direction == 1) begin 
                // Check for UP requests (high priority)
                if (dp_next_up_req) 
                    direction <= 1; // Keep UP
                // Check for DOWN requests (low priority, only reverse if no UP requests remain)
                else if (dp_next_down_req) 
                    direction <= 0; // Reverse to DOWN 
            end else begin // direction == 0

                // Check for DOWN requests (high priority)
                if (dp_next_down_req) 
                    direction <= 0; // Keep DOWN 

                // Check for UP requests (low priority)
                else if (dp_next_up_req) 
                    direction <= 1; // Reverse to UP 
            end
        end
    end
    
endmodule