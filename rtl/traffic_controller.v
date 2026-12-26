// Adaptive Traffic Light Controller with Emergency Override
// Six-state controller with adaptive green time, pedestrian walk
// and emergency vehicle override.
//
// One clock cycle represents one second.

`timescale 1ns/1ps

module traffic_controller #(
    parameter ADAPTIVE    = 1,
    parameter GREEN_FIXED = 20,
    parameter GREEN_LOW   = 10,
    parameter GREEN_MED   = 20,
    parameter GREEN_HIGH  = 30,
    parameter YELLOW_TIME = 3,
    parameter ALLRED_TIME = 2,
    parameter PED_TIME    = 8
)(
    input  wire       clk,
    input  wire       rst,
    input  wire [1:0] traffic_ns,   // 00 low, 01 medium, 10 or 11 high
    input  wire [1:0] traffic_ew,
    input  wire       ped_req,      // button, may be a one-cycle pulse
    input  wire       emg_ns,       // held high while emergency vehicle is present
    input  wire       emg_ew,
    output reg  [2:0] ns_light,     // {red, yellow, green}
    output reg  [2:0] ew_light,
    output reg        walk
);

    // Six states (three-bit encoding)
    localparam [2:0] S_NS_GREEN  = 3'd0,
                     S_NS_YELLOW = 3'd1,
                     S_EW_GREEN  = 3'd2,
                     S_EW_YELLOW = 3'd3,
                     S_ALL_RED   = 3'd4,
                     S_PED_WALK  = 3'd5;

    // Direction remembered for the next green
    localparam DIR_NS = 1'b0,
               DIR_EW = 1'b1;

    // Lamp patterns: {red, yellow, green}
    localparam [2:0] RED    = 3'b100,
                     YELLOW = 3'b010,
                     GREEN  = 3'b001;

    reg [2:0] state;
    reg [2:0] next_state;
    reg [7:0] cnt;          // counts cycles spent in the current state
    reg [7:0] state_time;   // duration of the current state
    reg [7:0] green_time;   // green duration chosen for the current green
    reg       next_dir;     // road that gets the green after all red
    reg       ped_pending;  // a pedestrian request is waiting
    reg       ped_served;   // a walk was already given since the last green

    // Emergency request: NS wins if both inputs are high
    wire emg_want_ns = emg_ns;
    wire emg_want_ew = (~emg_ns) & emg_ew;

    // Turn a road's traffic level into a green duration.
    // ADAPTIVE is a constant parameter, so this logic is fixed per instance.
    function [7:0] green_for_level;
        input [1:0] level;
        begin
            if (ADAPTIVE == 0) begin
                green_for_level = GREEN_FIXED;
            end else begin
                case (level)
                    2'b00:   green_for_level = GREEN_LOW;
                    2'b01:   green_for_level = GREEN_MED;
                    2'b10:   green_for_level = GREEN_HIGH;
                    2'b11:   green_for_level = GREEN_HIGH;
                    default: green_for_level = GREEN_FIXED;
                endcase
            end
        end
    endfunction

    // Next state logic, including emergency and pedestrian priority
    always @* begin
        next_state = S_ALL_RED;
        case (state)
            S_NS_GREEN:  next_state = S_NS_YELLOW;
            S_NS_YELLOW: next_state = S_ALL_RED;
            S_EW_GREEN:  next_state = S_EW_YELLOW;
            S_EW_YELLOW: next_state = S_ALL_RED;
            S_ALL_RED: begin
                if (emg_want_ns)
                    next_state = S_NS_GREEN;
                else if (emg_want_ew)
                    next_state = S_EW_GREEN;
                else if (ped_pending && !ped_served)
                    next_state = S_PED_WALK;
                else if (next_dir == DIR_EW)
                    next_state = S_EW_GREEN;
                else
                    next_state = S_NS_GREEN;
            end
            S_PED_WALK:  next_state = S_ALL_RED;
            default:     next_state = S_ALL_RED;
        endcase
    end

    // Duration of the current state
    always @* begin
        state_time = ALLRED_TIME;
        case (state)
            S_NS_GREEN, S_EW_GREEN:   state_time = green_time;
            S_NS_YELLOW, S_EW_YELLOW: state_time = YELLOW_TIME;
            S_ALL_RED:                state_time = ALLRED_TIME;
            S_PED_WALK:               state_time = PED_TIME;
            default:                  state_time = ALLRED_TIME;
        endcase
    end

    // Conditions that depend on the current state and inputs
    wire state_done  = (cnt == (state_time - 8'd1));
    wire enter_walk  = (state == S_ALL_RED) && state_done &&
                       (next_state == S_PED_WALK);
    wire enter_green = (state == S_ALL_RED) && state_done &&
                       ((next_state == S_NS_GREEN) ||
                        (next_state == S_EW_GREEN));

    // Emergency actions in a green state:
    // - wanted road: hold the timer at 0 and stay green
    // - other road: go to yellow immediately
    wire hold_ns_green = (state == S_NS_GREEN) && emg_want_ns;
    wire hold_ew_green = (state == S_EW_GREEN) && emg_want_ew;
    wire cut_ns_green  = (state == S_NS_GREEN) && emg_want_ew;
    wire cut_ew_green  = (state == S_EW_GREEN) && emg_want_ns;

    // State register, timer, next-direction and green-time registers
    always @(posedge clk) begin
        if (rst) begin
            state      <= S_ALL_RED;
            cnt        <= 8'd0;
            next_dir   <= DIR_NS;
            green_time <= GREEN_FIXED;
        end else if (cut_ns_green || cut_ew_green) begin
            // Emergency on the other road: start this road's yellow now
            state <= next_state;
            cnt   <= 8'd0;
            if (state == S_NS_GREEN)
                next_dir <= DIR_EW;
            else
                next_dir <= DIR_NS;
        end else if (hold_ns_green || hold_ew_green) begin
            // Emergency on the green road: stay and hold the timer at 0
            cnt <= 8'd0;
        end else if (state_done) begin
            // Current state has lasted its full duration
            state <= next_state;
            cnt   <= 8'd0;

            // Sample the traffic level once, when a green state is entered
            if (next_state == S_NS_GREEN)
                green_time <= green_for_level(traffic_ns);
            else if (next_state == S_EW_GREEN)
                green_time <= green_for_level(traffic_ew);

            // Remember the opposite road when a yellow starts
            if (state == S_NS_GREEN)
                next_dir <= DIR_EW;
            else if (state == S_EW_GREEN)
                next_dir <= DIR_NS;
        end else begin
            cnt <= cnt + 8'd1;
        end
    end

    // Pedestrian pending and served registers
    always @(posedge clk) begin
        if (rst) begin
            ped_pending <= 1'b0;
            ped_served  <= 1'b0;
        end else if (enter_walk) begin
            // Clearing on entering walk wins over a new ped_req on this edge
            ped_pending <= 1'b0;
            ped_served  <= 1'b1;
        end else begin
            if (ped_req)
                ped_pending <= 1'b1;
            if (enter_green)
                ped_served <= 1'b0;
        end
    end

    // Moore outputs: lamps depend only on the current state
    always @* begin
        ns_light = RED;
        ew_light = RED;
        walk     = 1'b0;

        case (state)
            S_NS_GREEN: begin
                ns_light = GREEN;
                ew_light = RED;
            end
            S_NS_YELLOW: begin
                ns_light = YELLOW;
                ew_light = RED;
            end
            S_EW_GREEN: begin
                ns_light = RED;
                ew_light = GREEN;
            end
            S_EW_YELLOW: begin
                ns_light = RED;
                ew_light = YELLOW;
            end
            S_ALL_RED: begin
                ns_light = RED;
                ew_light = RED;
            end
            S_PED_WALK: begin
                ns_light = RED;
                ew_light = RED;
                walk     = 1'b1;
            end
            default: begin
                ns_light = RED;
                ew_light = RED;
            end
        endcase
    end

endmodule
