// Self-checking testbench for the traffic controller.
// Implements the five always-on cycle checks and all eleven directed tests
// from section 6 of the project brief, plus an extra fixed-mode test.

`timescale 1ns/1ps

module tb_traffic_controller;

    // Lamp patterns: {red, yellow, green}
    localparam [2:0] RED    = 3'b100,
                     YELLOW = 3'b010,
                     GREEN  = 3'b001;

    // Expected durations for the default parameters
    localparam integer YELLOW_TIME = 3;
    localparam integer PED_TIME    = 8;

    // State and direction encodings (must match the RTL)
    localparam [2:0] TB_S_ALL_RED  = 3'd4,
                     TB_S_PED_WALK = 3'd5;
    localparam       TB_DIR_NS     = 1'b0,
                     TB_DIR_EW     = 1'b1;

    reg        clk;
    reg        rst;

    // Adaptive controller inputs and outputs
    reg  [1:0] traffic_ns;
    reg  [1:0] traffic_ew;
    reg        ped_req;
    reg        emg_ns;
    reg        emg_ew;
    wire [2:0] ns_light;
    wire [2:0] ew_light;
    wire       walk;

    // Fixed-timer controller inputs and outputs (ADAPTIVE = 0)
    reg  [1:0] fix_traffic_ns;
    reg  [1:0] fix_traffic_ew;
    reg        fix_ped_req;
    reg        fix_emg_ns;
    reg        fix_emg_ew;
    wire [2:0] fix_ns_light;
    wire [2:0] fix_ew_light;
    wire       fix_walk;

    integer errors;
    integer checks;

    // Variables for the every-cycle checks
    reg       prev_valid;
    reg [2:0] prev_ns;
    reg [2:0] prev_ew;
    reg       yellow_ns_active;
    reg       yellow_ew_active;
    integer   yellow_ns_len;
    integer   yellow_ew_len;

    // Adaptive controller under test
    traffic_controller #(
        .ADAPTIVE(1)
    ) dut (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (traffic_ns),
        .traffic_ew (traffic_ew),
        .ped_req    (ped_req),
        .emg_ns     (emg_ns),
        .emg_ew     (emg_ew),
        .ns_light   (ns_light),
        .ew_light   (ew_light),
        .walk       (walk)
    );

    // Fixed-timer controller under test
    traffic_controller #(
        .ADAPTIVE(0)
    ) dut_fixed (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (fix_traffic_ns),
        .traffic_ew (fix_traffic_ew),
        .ped_req    (fix_ped_req),
        .emg_ns     (fix_emg_ns),
        .emg_ew     (fix_emg_ew),
        .ns_light   (fix_ns_light),
        .ew_light   (fix_ew_light),
        .walk       (fix_walk)
    );

    // 10 ns clock period: one cycle = 10 ns in simulation
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Safety timeout so the simulation can never hang
    initial begin
        #200000;
        $display("FAIL: simulation timeout");
        $finish;
    end

    // ------------------------------------------------------------------
    // Always-on checks, sampled 1 ns after every rising clock edge.
    // This is away from the testbench input changes, so there are no races.
    // ------------------------------------------------------------------
    always @(posedge clk) begin
        #1;
        checks = checks + 1;

        // Check 1: NS and EW are never both non-red
        if ((ns_light !== RED) && (ew_light !== RED)) begin
            errors = errors + 1;
            $display("FAIL [cycle %0t]: both roads non-red: NS=%b EW=%b",
                     $time, ns_light, ew_light);
        end

        // Check 2: each road has exactly one lamp on
        if (!((ns_light === RED) || (ns_light === YELLOW) || (ns_light === GREEN))) begin
            errors = errors + 1;
            $display("FAIL [cycle %0t]: NS lamps not one-hot: %b", $time, ns_light);
        end
        if (!((ew_light === RED) || (ew_light === YELLOW) || (ew_light === GREEN))) begin
            errors = errors + 1;
            $display("FAIL [cycle %0t]: EW lamps not one-hot: %b", $time, ew_light);
        end

        // Check 3: walk is high only when both roads are red
        if ((walk === 1'b1) && !((ns_light === RED) && (ew_light === RED))) begin
            errors = errors + 1;
            $display("FAIL [cycle %0t]: walk high while NS=%b EW=%b",
                     $time, ns_light, ew_light);
        end
        if ((walk !== 1'b0) && (walk !== 1'b1)) begin
            errors = errors + 1;
            $display("FAIL [cycle %0t]: walk is unknown: %b", $time, walk);
        end

        if (rst === 1'b1) begin
            // Reset may legally interrupt a green or yellow, so restart history
            prev_valid       = 1'b0;
            yellow_ns_active = 1'b0;
            yellow_ew_active = 1'b0;
            yellow_ns_len    = 0;
            yellow_ew_len    = 0;
        end else begin
            // Check 4: a green may only stay green or go to yellow
            if (prev_valid) begin
                if ((prev_ns === GREEN) && (ns_light !== GREEN) && (ns_light !== YELLOW)) begin
                    errors = errors + 1;
                    $display("FAIL [cycle %0t]: NS jumped from green to %b", $time, ns_light);
                end
                if ((prev_ew === GREEN) && (ew_light !== GREEN) && (ew_light !== YELLOW)) begin
                    errors = errors + 1;
                    $display("FAIL [cycle %0t]: EW jumped from green to %b", $time, ew_light);
                end
            end

            // Check 5: every yellow run lasts exactly YELLOW_TIME cycles
            if (ns_light === YELLOW) begin
                if (prev_valid && (prev_ns === YELLOW))
                    yellow_ns_len = yellow_ns_len + 1;
                else
                    yellow_ns_len = 1;
                yellow_ns_active = 1'b1;
                if (yellow_ns_len > YELLOW_TIME) begin
                    errors = errors + 1;
                    $display("FAIL [cycle %0t]: NS yellow longer than %0d cycles",
                             $time, YELLOW_TIME);
                end
            end else if (yellow_ns_active) begin
                if (yellow_ns_len != YELLOW_TIME) begin
                    errors = errors + 1;
                    $display("FAIL [cycle %0t]: NS yellow lasted %0d cycles (expected %0d)",
                             $time, yellow_ns_len, YELLOW_TIME);
                end
                yellow_ns_active = 1'b0;
                yellow_ns_len    = 0;
            end

            if (ew_light === YELLOW) begin
                if (prev_valid && (prev_ew === YELLOW))
                    yellow_ew_len = yellow_ew_len + 1;
                else
                    yellow_ew_len = 1;
                yellow_ew_active = 1'b1;
                if (yellow_ew_len > YELLOW_TIME) begin
                    errors = errors + 1;
                    $display("FAIL [cycle %0t]: EW yellow longer than %0d cycles",
                             $time, YELLOW_TIME);
                end
            end else if (yellow_ew_active) begin
                if (yellow_ew_len != YELLOW_TIME) begin
                    errors = errors + 1;
                    $display("FAIL [cycle %0t]: EW yellow lasted %0d cycles (expected %0d)",
                             $time, yellow_ew_len, YELLOW_TIME);
                end
                yellow_ew_active = 1'b0;
                yellow_ew_len    = 0;
            end

            prev_valid = 1'b1;
        end

        prev_ns = ns_light;
        prev_ew = ew_light;
    end

    // ------------------------------------------------------------------
    // Helper: reset both controllers and check all reset values.
    // Must be called at a falling clock edge; returns at a falling edge
    // with reset released and both controllers waiting in S_ALL_RED.
    // ------------------------------------------------------------------
    task apply_reset;
        begin
            rst = 1'b1;
            @(posedge clk);
            @(negedge clk);

            checks = checks + 1;
            if ((ns_light === RED) && (ew_light === RED) && (walk === 1'b0) &&
                (dut.state === TB_S_ALL_RED) && (dut.cnt === 8'd0) &&
                (dut.next_dir === TB_DIR_NS) &&
                (dut.ped_pending === 1'b0) && (dut.ped_served === 1'b0) &&
                (fix_ns_light === RED) && (fix_ew_light === RED) &&
                (fix_walk === 1'b0) &&
                (dut_fixed.state === TB_S_ALL_RED) && (dut_fixed.cnt === 8'd0) &&
                (dut_fixed.next_dir === TB_DIR_NS) &&
                (dut_fixed.ped_pending === 1'b0) &&
                (dut_fixed.ped_served === 1'b0)) begin
                $display("PASS: reset values (ALL_RED, cnt=0, next_dir=NS, pending=0, served=0, lights red, walk=0)");
            end else begin
                errors = errors + 1;
                $display("FAIL: reset values: state=%0d cnt=%0d next_dir=%b pending=%b served=%b NS=%b EW=%b walk=%b",
                         dut.state, dut.cnt, dut.next_dir, dut.ped_pending,
                         dut.ped_served, ns_light, ew_light, walk);
            end
            rst = 1'b0;
        end
    endtask

    // Check the adaptive controller's lights and walk for a number of cycles.
    // Called at a falling clock edge; returns at the falling edge after the
    // last checked cycle.
    task check_seg;
        input [2:0] exp_ns;
        input [2:0] exp_ew;
        input       exp_walk;
        input integer cycles;
        input [8*64-1:0] name;
        integer k;
        integer seg_errors;
        begin
            seg_errors = 0;
            for (k = 0; k < cycles; k = k + 1) begin
                if ((ns_light !== exp_ns) ||
                    (ew_light !== exp_ew) ||
                    (walk !== exp_walk)) begin
                    if (seg_errors < 4) begin
                        $display("  mismatch at %0t ns during %0s: expected NS=%b EW=%b walk=%b, got NS=%b EW=%b walk=%b",
                                 $time, name, exp_ns, exp_ew, exp_walk,
                                 ns_light, ew_light, walk);
                    end
                    seg_errors = seg_errors + 1;
                    errors = errors + 1;
                end
                checks = checks + 1;
                @(negedge clk);
            end
            if (seg_errors == 0)
                $display("PASS: %0s (%0d cycles)", name, cycles);
            else
                $display("FAIL: %0s (%0d mismatches in %0d cycles)",
                         name, seg_errors, cycles);
        end
    endtask

    // Same check for the fixed-timer controller
    task check_fixed_seg;
        input [2:0] exp_ns;
        input [2:0] exp_ew;
        input       exp_walk;
        input integer cycles;
        input [8*64-1:0] name;
        integer k;
        integer seg_errors;
        begin
            seg_errors = 0;
            for (k = 0; k < cycles; k = k + 1) begin
                if ((fix_ns_light !== exp_ns) ||
                    (fix_ew_light !== exp_ew) ||
                    (fix_walk !== exp_walk)) begin
                    if (seg_errors < 4) begin
                        $display("  mismatch at %0t ns during %0s: expected NS=%b EW=%b walk=%b, got NS=%b EW=%b walk=%b",
                                 $time, name, exp_ns, exp_ew, exp_walk,
                                 fix_ns_light, fix_ew_light, fix_walk);
                    end
                    seg_errors = seg_errors + 1;
                    errors = errors + 1;
                end
                checks = checks + 1;
                @(negedge clk);
            end
            if (seg_errors == 0)
                $display("PASS: %0s (%0d cycles)", name, cycles);
            else
                $display("FAIL: %0s (%0d mismatches in %0d cycles)",
                         name, seg_errors, cycles);
        end
    endtask

    // Check one complete adaptive NS/EW cycle starting just after reset
    task check_adaptive_cycle;
        input integer ns_green_len;
        input integer ew_green_len;
        input [8*64-1:0] test_name;
        begin
            $display("TEST: %0s", test_name);
            check_seg(RED,    RED,    1'b0, 2,            "all red after reset");
            check_seg(GREEN,  RED,    1'b0, ns_green_len, "NS green");
            check_seg(YELLOW, RED,    1'b0, 3,            "NS yellow");
            check_seg(RED,    RED,    1'b0, 2,            "all red before EW green");
            check_seg(RED,    GREEN,  1'b0, ew_green_len, "EW green");
            check_seg(RED,    YELLOW, 1'b0, 3,            "EW yellow");
            check_seg(RED,    RED,    1'b0, 2,            "all red before next NS green");
        end
    endtask

    initial begin
        $dumpfile("results/traffic.vcd");
        $dumpvars(0, tb_traffic_controller);

        errors = 0;
        checks = 0;
        prev_valid       = 1'b0;
        prev_ns          = RED;
        prev_ew          = RED;
        yellow_ns_active = 1'b0;
        yellow_ew_active = 1'b0;
        yellow_ns_len    = 0;
        yellow_ew_len    = 0;

        // Keep all inputs quiet at the start
        rst            = 1'b1;
        traffic_ns     = 2'b00;
        traffic_ew     = 2'b00;
        ped_req        = 1'b0;
        emg_ns         = 1'b0;
        emg_ew         = 1'b0;
        fix_traffic_ns = 2'b00;
        fix_traffic_ew = 2'b00;
        fix_ped_req    = 1'b0;
        fix_emg_ns     = 1'b0;
        fix_emg_ew     = 1'b0;

        // Align to a falling clock edge before starting the tests
        @(negedge clk);

        // ------------------------------------------------------------
        // Test 1: reset values
        // ------------------------------------------------------------
        $display("TEST 1: reset values");
        apply_reset;

        // ------------------------------------------------------------
        // Test 2: normal sequence over two full cycles (medium traffic)
        // ------------------------------------------------------------
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        $display("TEST 2: normal sequence over two full cycles");
        check_seg(RED,    RED,    1'b0, 2,  "cycle 0: all red after reset");
        check_seg(GREEN,  RED,    1'b0, 20, "cycle 1: NS green");
        check_seg(YELLOW, RED,    1'b0, 3,  "cycle 1: NS yellow");
        check_seg(RED,    RED,    1'b0, 2,  "cycle 1: all red before EW");
        check_seg(RED,    GREEN,  1'b0, 20, "cycle 1: EW green");
        check_seg(RED,    YELLOW, 1'b0, 3,  "cycle 1: EW yellow");
        check_seg(RED,    RED,    1'b0, 2,  "cycle 1: all red before NS");
        check_seg(GREEN,  RED,    1'b0, 20, "cycle 2: NS green");
        check_seg(YELLOW, RED,    1'b0, 3,  "cycle 2: NS yellow");
        check_seg(RED,    RED,    1'b0, 2,  "cycle 2: all red before EW");
        check_seg(RED,    GREEN,  1'b0, 20, "cycle 2: EW green");
        check_seg(RED,    YELLOW, 1'b0, 3,  "cycle 2: EW yellow");
        check_seg(RED,    RED,    1'b0, 2,  "cycle 2: all red before NS");
        check_seg(GREEN,  RED,    1'b0, 1,  "sequence wraps to NS green");

        // ------------------------------------------------------------
        // Test 3: low, medium, high (10) and 11 give 10, 20, 30, 30
        // cycles on each road.
        // ------------------------------------------------------------
        $display("TEST 3: adaptive green times");
        apply_reset;
        traffic_ns = 2'b00;
        traffic_ew = 2'b00;
        check_adaptive_cycle(10, 10, "low (00) gives 10 cycles on each road");

        apply_reset;
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        check_adaptive_cycle(20, 20, "medium (01) gives 20 cycles on each road");

        apply_reset;
        traffic_ns = 2'b10;
        traffic_ew = 2'b10;
        check_adaptive_cycle(30, 30, "high (10) gives 30 cycles on each road");

        apply_reset;
        traffic_ns = 2'b11;
        traffic_ew = 2'b11;
        check_adaptive_cycle(30, 30, "high (11) gives 30 cycles on each road");

        // ------------------------------------------------------------
        // Test 4: traffic change during green does not alter that green
        // ------------------------------------------------------------
        $display("TEST 4: traffic change during green is ignored until next green");
        traffic_ns = 2'b00;   // NS low -> 10
        traffic_ew = 2'b01;   // EW medium -> 20
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t4: all red after reset");

        check_seg(GREEN, RED, 1'b0, 3, "t4: NS green before traffic change");
        traffic_ns = 2'b10;
        check_seg(GREEN, RED, 1'b0, 7, "t4: NS green after change (still 10 total)");
        check_seg(YELLOW, RED, 1'b0, 3, "t4: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t4: all red before EW green");

        check_seg(RED, GREEN, 1'b0, 4, "t4: EW green before traffic change");
        traffic_ew = 2'b11;
        check_seg(RED, GREEN, 1'b0, 16, "t4: EW green after change (still 20 total)");
        check_seg(RED, YELLOW, 1'b0, 3, "t4: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t4: all red before NS green");

        check_seg(GREEN, RED, 1'b0, 30, "t4: next NS green uses new high level");
        check_seg(YELLOW, RED, 1'b0, 3, "t4: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t4: all red before EW green");
        check_seg(RED, GREEN, 1'b0, 30, "t4: next EW green uses new high level");
        check_seg(RED, YELLOW, 1'b0, 3, "t4: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t4: all red before NS green");

        // ------------------------------------------------------------
        // Test 5: one-cycle pedestrian pulse is remembered and served once
        // ------------------------------------------------------------
        $display("TEST 5: one-cycle pedestrian pulse is remembered and served once");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t5: all red after reset");
        check_seg(GREEN, RED, 1'b0, 2, "t5: NS green before pulse");
        ped_req = 1'b1;
        check_seg(GREEN, RED, 1'b0, 1, "t5: NS green during one-cycle pulse");
        ped_req = 1'b0;
        check_seg(GREEN, RED, 1'b0, 17, "t5: NS green after pulse (20 total)");
        check_seg(YELLOW, RED, 1'b0, 3, "t5: NS yellow");
        check_seg(RED, RED, 1'b0, 1, "t5: all red before walk (cycle 1)");
        // A new ped_req on the walk-entry edge must be cleared, not remembered
        ped_req = 1'b1;
        check_seg(RED, RED, 1'b0, 1, "t5: ped_req high on walk-entry edge");
        ped_req = 1'b0;
        check_seg(RED, RED, 1'b1, PED_TIME, "t5: walk is served once for 8 cycles");
        check_seg(RED, RED, 1'b0, 2, "t5: all red after walk");
        check_seg(RED, GREEN, 1'b0, 20, "t5: EW green follows (no second walk)");
        check_seg(RED, YELLOW, 1'b0, 3, "t5: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t5: all red after EW");
        check_seg(GREEN, RED, 1'b0, 1, "t5: NS green follows (no second walk)");

        // ------------------------------------------------------------
        // Test 6: button held high gives at most one walk between greens
        // ------------------------------------------------------------
        $display("TEST 6: button held high (at most one walk between greens)");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t6: all red after reset");
        ped_req = 1'b1;   // keep the button high from now on
        check_seg(GREEN, RED, 1'b0, 20, "t6: NS green (vehicles still move)");
        check_seg(YELLOW, RED, 1'b0, 3, "t6: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t6: all red before walk");
        check_seg(RED, RED, 1'b1, 8, "t6: one walk");
        check_seg(RED, RED, 1'b0, 2, "t6: all red after walk");
        check_seg(RED, GREEN, 1'b0, 20, "t6: EW green (no second walk)");
        check_seg(RED, YELLOW, 1'b0, 3, "t6: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t6: all red before walk");
        check_seg(RED, RED, 1'b1, 8, "t6: one walk after EW green");
        check_seg(RED, RED, 1'b0, 2, "t6: all red after walk");
        check_seg(GREEN, RED, 1'b0, 20, "t6: NS green (vehicles still move)");
        check_seg(YELLOW, RED, 1'b0, 3, "t6: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t6: all red before walk");
        check_seg(RED, RED, 1'b1, 8, "t6: one walk after NS green");
        check_seg(RED, RED, 1'b0, 2, "t6: all red after walk");
        check_seg(RED, GREEN, 1'b0, 1, "t6: EW green begins again");
        ped_req = 1'b0;

        // ------------------------------------------------------------
        // Test 7: emergency on the red road during a green
        // ------------------------------------------------------------
        $display("TEST 7: emergency on the red road during a green");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t7: all red after reset");
        check_seg(GREEN, RED, 1'b0, 4, "t7: NS green before EW emergency");
        emg_ew = 1'b1;
        check_seg(GREEN, RED, 1'b0, 1, "t7: last NS green cycle before preemption");
        check_seg(YELLOW, RED, 1'b0, 3, "t7: NS yellow starts at once, full 3");
        check_seg(RED, RED, 1'b0, 2, "t7: full all red");
        check_seg(RED, GREEN, 1'b0, 3, "t7: EW green held while emergency active");
        emg_ew = 1'b0;
        check_seg(RED, GREEN, 1'b0, 20, "t7: full EW green after emergency ends");
        check_seg(RED, YELLOW, 1'b0, 3, "t7: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t7: all red before NS green");
        check_seg(GREEN, RED, 1'b0, 1, "t7: normal NS green resumes");

        // ------------------------------------------------------------
        // Test 8: emergency on the green road holds it, then a full
        // green duration follows release
        // ------------------------------------------------------------
        $display("TEST 8: emergency on the green road holds it, then full green");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t8: all red after reset");
        check_seg(GREEN, RED, 1'b0, 5, "t8: NS green before NS emergency");
        emg_ns = 1'b1;
        check_seg(GREEN, RED, 1'b0, 6, "t8: NS green held while emergency active");
        emg_ns = 1'b0;
        check_seg(GREEN, RED, 1'b0, 20, "t8: full NS green after release");
        check_seg(YELLOW, RED, 1'b0, 3, "t8: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t8: all red");
        check_seg(RED, GREEN, 1'b0, 20, "t8: EW green");
        check_seg(RED, YELLOW, 1'b0, 3, "t8: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t8: all red before NS");

        // ------------------------------------------------------------
        // Test 9: both emergencies, NS wins
        // ------------------------------------------------------------
        $display("TEST 9: both emergencies, NS wins");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t9: all red after reset");
        check_seg(GREEN, RED, 1'b0, 20, "t9: NS green");
        check_seg(YELLOW, RED, 1'b0, 3, "t9: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t9: all red before EW");
        check_seg(RED, GREEN, 1'b0, 3, "t9: EW green before both emergencies");
        emg_ns = 1'b1;
        emg_ew = 1'b1;
        check_seg(RED, GREEN, 1'b0, 1, "t9: last EW green cycle before preemption");
        check_seg(RED, YELLOW, 1'b0, 3, "t9: EW yellow (NS wins)");
        check_seg(RED, RED, 1'b0, 2, "t9: full all red");
        check_seg(GREEN, RED, 1'b0, 5, "t9: NS green held while both active");
        emg_ns = 1'b0;
        emg_ew = 1'b0;
        check_seg(GREEN, RED, 1'b0, 20, "t9: full NS green after release");
        check_seg(YELLOW, RED, 1'b0, 3, "t9: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t9: all red before EW");
        check_seg(RED, GREEN, 1'b0, 20, "t9: EW green resumes");
        check_seg(RED, YELLOW, 1'b0, 3, "t9: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t9: all red before NS");

        // ------------------------------------------------------------
        // Test 10a: emergency during yellow does not shorten yellow
        // ------------------------------------------------------------
        $display("TEST 10a: emergency during yellow");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t10a: all red after reset");
        check_seg(GREEN, RED, 1'b0, 20, "t10a: NS green");
        check_seg(YELLOW, RED, 1'b0, 1, "t10a: NS yellow first cycle");
        emg_ew = 1'b1;
        check_seg(YELLOW, RED, 1'b0, 2, "t10a: NS yellow finishes full 3 cycles");
        check_seg(RED, RED, 1'b0, 2, "t10a: full all red with EW emergency");
        check_seg(RED, GREEN, 1'b0, 2, "t10a: EW green held while active");
        emg_ew = 1'b0;
        check_seg(RED, GREEN, 1'b0, 20, "t10a: full EW green after release");
        check_seg(RED, YELLOW, 1'b0, 3, "t10a: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t10a: all red before NS");

        // ------------------------------------------------------------
        // Test 10b: emergency during all red does not shorten all red
        // ------------------------------------------------------------
        $display("TEST 10b: emergency during all red");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t10b: all red after reset");
        // Create a pending pedestrian request during NS green. The emergency
        // at the end of all red must still win over this request.
        ped_req = 1'b1;
        check_seg(GREEN, RED, 1'b0, 1, "t10b: NS green with ped pulse");
        ped_req = 1'b0;
        check_seg(GREEN, RED, 1'b0, 19, "t10b: rest of NS green");
        check_seg(YELLOW, RED, 1'b0, 3, "t10b: NS yellow");
        emg_ns = 1'b1;
        check_seg(RED, RED, 1'b0, 2, "t10b: full all red, emergency before ped");
        check_seg(GREEN, RED, 1'b0, 3, "t10b: NS green before next_dir, held");
        emg_ns = 1'b0;
        check_seg(GREEN, RED, 1'b0, 20, "t10b: full NS green after release");
        check_seg(YELLOW, RED, 1'b0, 3, "t10b: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t10b: all red before pending walk");
        check_seg(RED, RED, 1'b1, 8, "t10b: pending walk served after NS green");
        check_seg(RED, RED, 1'b0, 2, "t10b: all red after walk");
        check_seg(RED, GREEN, 1'b0, 20, "t10b: EW green");
        check_seg(RED, YELLOW, 1'b0, 3, "t10b: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t10b: all red before NS");

        // ------------------------------------------------------------
        // Test 10c: emergency during walk does not shorten walk
        // ------------------------------------------------------------
        $display("TEST 10c: emergency during walk");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t10c: all red after reset");
        ped_req = 1'b1;
        check_seg(GREEN, RED, 1'b0, 1, "t10c: NS green with ped pulse");
        ped_req = 1'b0;
        check_seg(GREEN, RED, 1'b0, 19, "t10c: rest of NS green");
        check_seg(YELLOW, RED, 1'b0, 3, "t10c: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t10c: all red before walk");
        check_seg(RED, RED, 1'b1, 2, "t10c: walk first 2 cycles");
        emg_ns = 1'b1;
        check_seg(RED, RED, 1'b1, 6, "t10c: walk finishes full 8 cycles");
        check_seg(RED, RED, 1'b0, 2, "t10c: full all red after walk");
        check_seg(GREEN, RED, 1'b0, 3, "t10c: NS green before next_dir, held");
        emg_ns = 1'b0;
        check_seg(GREEN, RED, 1'b0, 20, "t10c: full NS green after release");
        check_seg(YELLOW, RED, 1'b0, 3, "t10c: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t10c: all red before EW");

        // ------------------------------------------------------------
        // Test 11: reset in the middle of operation (during a walk)
        // ------------------------------------------------------------
        $display("TEST 11: reset in the middle of operation");
        traffic_ns = 2'b01;
        traffic_ew = 2'b01;
        ped_req    = 1'b0;
        emg_ns     = 1'b0;
        emg_ew     = 1'b0;
        apply_reset;
        check_seg(RED, RED, 1'b0, 2, "t11: all red after reset");
        ped_req = 1'b1;
        check_seg(GREEN, RED, 1'b0, 1, "t11: NS green with ped request");
        ped_req = 1'b0;
        check_seg(GREEN, RED, 1'b0, 19, "t11: rest of NS green");
        check_seg(YELLOW, RED, 1'b0, 3, "t11: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t11: all red before walk");
        ped_req = 1'b1;
        check_seg(RED, RED, 1'b1, 2, "t11: walk cycles before reset");
        ped_req = 1'b0;

        // Confirm the registers have non-reset values before reset
        checks = checks + 1;
        if ((dut.state === TB_S_PED_WALK) && (dut.cnt === 8'd2) &&
            (dut.next_dir === TB_DIR_EW) &&
            (dut.ped_pending === 1'b1) && (dut.ped_served === 1'b1)) begin
            $display("PASS: before reset: mid-walk, cnt=2, next_dir=EW, pending=1, served=1");
        end else begin
            errors = errors + 1;
            $display("FAIL: before reset: state=%0d cnt=%0d next_dir=%b pending=%b served=%b",
                     dut.state, dut.cnt, dut.next_dir,
                     dut.ped_pending, dut.ped_served);
        end

        // Reset now, in the middle of the walk
        apply_reset;

        check_seg(RED, RED, 1'b0, 2, "t11: restart all red after reset");
        check_seg(GREEN, RED, 1'b0, 20, "t11: restart with NS green (next_dir=NS)");
        check_seg(YELLOW, RED, 1'b0, 3, "t11: NS yellow");
        check_seg(RED, RED, 1'b0, 2, "t11: all red before EW");
        check_seg(RED, GREEN, 1'b0, 20, "t11: EW green");
        check_seg(RED, YELLOW, 1'b0, 3, "t11: EW yellow");
        check_seg(RED, RED, 1'b0, 2, "t11: all red before NS");
        check_seg(GREEN, RED, 1'b0, 1, "t11: NS green resumes");

        // ------------------------------------------------------------
        // Extra check: ADAPTIVE=0 always uses GREEN_FIXED (20 cycles)
        // ------------------------------------------------------------
        $display("TEST 12: ADAPTIVE=0 always uses GREEN_FIXED (20 cycles)");
        traffic_ns     = 2'b00;
        traffic_ew     = 2'b00;
        ped_req        = 1'b0;
        emg_ns         = 1'b0;
        emg_ew         = 1'b0;
        fix_traffic_ns = 2'b10;   // high on NS
        fix_traffic_ew = 2'b00;   // low on EW
        fix_ped_req    = 1'b0;
        fix_emg_ns     = 1'b0;
        fix_emg_ew     = 1'b0;
        apply_reset;
        check_fixed_seg(RED,    RED,    1'b0, 2,  "fixed: all red after reset");
        check_fixed_seg(GREEN,  RED,    1'b0, 20, "fixed: NS green with high traffic");
        check_fixed_seg(YELLOW, RED,    1'b0, 3,  "fixed: NS yellow");
        check_fixed_seg(RED,    RED,    1'b0, 2,  "fixed: all red before EW green");
        check_fixed_seg(RED,    GREEN,  1'b0, 20, "fixed: EW green with low traffic");
        check_fixed_seg(RED,    YELLOW, 1'b0, 3,  "fixed: EW yellow");
        check_fixed_seg(RED,    RED,    1'b0, 2,  "fixed: all red before NS green");

        // Final summary
        if (errors == 0)
            $display("SUMMARY: PASS (%0d checks, 0 errors)", checks);
        else
            $display("SUMMARY: FAIL (%0d checks, %0d errors)", checks, errors);

        $finish;
    end

endmodule
