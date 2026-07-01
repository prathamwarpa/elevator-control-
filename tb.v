
// Project: CS203 Elevator Controller Testbench

`timescale 1ns / 1ps

module Elevator_Testbench;

    // --- Parameters (Match Controller) ---

    parameter FLOOR_BITS = 2;
    parameter NUM_FLOORS = 2**FLOOR_BITS; // 4 floors (0 to 3)
    parameter DOOR_TIME  = 3; // Door open for 3 cycles (WAIT state)
    
    // --- Testbench Signals ---
    reg clk;
    reg reset;
    reg [NUM_FLOORS-1:0] req;

    wire [FLOOR_BITS-1:0] current_floor;
    wire direction;
    wire door_open;
    wire busy;
    
    // --- State String Definition ---
    reg [7*3:1] state_string; // Storage for the current state name string

   
    // --- FIX: Wires for $monitor (Required by Icarus Verilog) ---
   
    // 7*4 is enough for "DOWN" + null termination
    wire [7*4:1] dir_string; 
    // Format the request queue as a binary string (NUM_FLOORS bits)
    wire [NUM_FLOORS:1] req_queue_string; 

    // Continuous Assignments for $monitor inputs
    assign dir_string = direction ? "UP" : "DOWN";
    assign req_queue_string = DUT.DP.request_queue; 
    // -----------------------------------------------------------------
    
    // --- Instantiate DUT (Device Under Test) ---

    Elevator_Controller #(
        .NUM_FLOORS(NUM_FLOORS),
        .FLOOR_BITS(FLOOR_BITS),
        .DOOR_TIME(DOOR_TIME),
        .TRAVEL_TIME(1) 
    ) DUT (
        .clk(clk),
        .reset(reset),
        .req(req),
        .current_floor(current_floor),
        .direction(direction),
        .door_open(door_open),
        .busy(busy)
    );

    // --- State String Update Logic ---
    always @(*) begin
        case(DUT.FSM.current_state)
            DUT.FSM.IDLE:      state_string = "IDLE";
            DUT.FSM.MOVE_UP:   state_string = "MOVE_UP";
            DUT.FSM.MOVE_DOWN: state_string = "MOVE_DOWN";
            DUT.FSM.DOOR_OPEN: state_string = "DOOR_OPEN";
            DUT.FSM.WAIT:      state_string = "WAIT";
            default:           state_string = "UNKNOWN";
        endcase
    end
    
    // --- Clock Generation ---
    
    initial begin
        clk = 0;
        forever #5 clk = ~clk; // 10ns clock period
    end
    
    // --- Monitor for Waveform/Text Output ---
    initial begin
        $dumpfile("elevator.vcd");
        $dumpvars(0, Elevator_Testbench);
        
        // Pass the pre-calculated simple wires to $monitor
        $monitor("Time=%0t | State=%s | Floor=%d | Dir=%s | Door=%b | Busy=%b | Requests=%b",
                 $time, 
                 state_string, 
                 current_floor,
                 dir_string, // <-- FIXED: Use simple wire
                 door_open,
                 busy,
                 req_queue_string); // <-- FIXED: Use simple wire
    end
    
    // --- Simulation Scenario (Stimulus) ---
    initial begin
        
        // 1. Initial Reset: Starts at floor 0
        $display("\n[TEST 1] Initial Reset.");
        reset = 1;
        req = 0;
        #10;
        reset = 0; 
        #10;

        // 2. Single Request Test: Floor 0 -> Floor 2
        $display("\n[TEST 2] Single Request: 0 -> 2. Verify Door Timing.");
        req = 4'b0100; // Request floor 2 (req[2])
        #10 req = 0; 
        
        #100;

        // 3. Multiple Simultaneous Requests (Direction Scheduling)
        $display("\n[TEST 3] Simultaneous Requests (1, 3). Current Floor: 2. Priority: UP then DOWN.");
        req = 4'b1110; // Request F3 (req[3]) and F1 (req[1])
        #10 req = 0; 
        #200; 

        // 4. Back-to-back requests arriving while busy
        $display("\n[TEST 4] Back-to-back requests while busy.");
        req = 4'b1000; // Request F3 
        #10 req = 0;
        
        #10; // Elevator starts moving UP (F1 -> F2)
        req = 4'b0001; // Request F0 while moving to F3
        #10 req = 0;

       
        #250; 
        
        // 5. Final check
        $display("\n[TEST 5] All requests served. Should be IDLE.");
        #20;
        
        $finish;
    end
    
endmodule