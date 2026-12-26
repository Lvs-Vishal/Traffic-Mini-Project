// Comparison testbench: adaptive controller vs fixed-timer controller.
// No pedestrians and no emergencies are used.
//
// Cycle convention (one clock cycle = one second):
//   - At each falling clock edge, outputs for the current cycle are stable.
//   - If a road is green, one queued vehicle leaves that controller's queue.
//   - Then any scheduled arrivals for this cycle are added to the queues.
//   - Total waiting adds both queue lengths at the end of this cycle.
//   - Traffic inputs for the next rising edge come from the updated queues:
//       0-4 low, 5-9 medium, 10 or more high.
//   - Arrivals happen every P cycles starting at cycle 0.
//   - In "Changing", cycles 0-999 use the first P values and cycles
//     1000-1999 use the second P values, restarting the modulo count at 1000.

`timescale 1ns/1ps

module tb_compare;

    localparam [2:0] GREEN = 3'b001;
    localparam integer CYCLES = 2000;

    reg clk;
    reg rst;

    // Adaptive controller signals
    reg  [1:0] ad_traffic_ns;
    reg  [1:0] ad_traffic_ew;
    wire [2:0] ad_ns_light;
    wire [2:0] ad_ew_light;
    wire       ad_walk;

    // Fixed-timer controller signals
    reg  [1:0] fx_traffic_ns;
    reg  [1:0] fx_traffic_ew;
    wire [2:0] fx_ns_light;
    wire [2:0] fx_ew_light;
    wire       fx_walk;

    integer csv_fd;
    integer sanity_errors;

    traffic_controller #(
        .ADAPTIVE(1)
    ) dut_adaptive (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (ad_traffic_ns),
        .traffic_ew (ad_traffic_ew),
        .ped_req    (1'b0),
        .emg_ns     (1'b0),
        .emg_ew     (1'b0),
        .ns_light   (ad_ns_light),
        .ew_light   (ad_ew_light),
        .walk       (ad_walk)
    );

    traffic_controller #(
        .ADAPTIVE(0)
    ) dut_fixed (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (fx_traffic_ns),
        .traffic_ew (fx_traffic_ew),
        .ped_req    (1'b0),
        .emg_ns     (1'b0),
        .emg_ew     (1'b0),
        .ns_light   (fx_ns_light),
        .ew_light   (fx_ew_light),
        .walk       (fx_walk)
    );

    // 10 ns clock period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Safety timeout: all four scenarios need about 800 us
    initial begin
        #2000000;
        $display("FAIL: comparison simulation timeout");
        $finish;
    end

    // Convert a queue length into the 2-bit traffic level input
    function [1:0] level_from_queue;
        input integer q;
        begin
            if (q >= 10)
                level_from_queue = 2'b10;   // high
            else if (q >= 5)
                level_from_queue = 2'b01;   // medium
            else
                level_from_queue = 2'b00;   // low
        end
    endfunction

    // Run one scenario for 2000 cycles and write/print two result rows.
    // Must be called at a falling clock edge.
    task run_scenario;
        input [8*16-1:0] scenario_name;
        input integer p_ns_a;
        input integer p_ew_a;
        input integer p_ns_b;
        input integer p_ew_b;
        input integer is_changing;

        integer k;
        integer q_ns_ad, q_ew_ad, q_ns_fx, q_ew_fx;
        integer arr_ad, srv_ad, wait_ad, queued_ad;
        integer arr_fx, srv_fx, wait_fx, queued_fx;
        real avg_ad, avg_fx;
        reg ns_due, ew_due;
        begin
            // Reset queues and counters for this scenario
            q_ns_ad = 0;
            q_ew_ad = 0;
            q_ns_fx = 0;
            q_ew_fx = 0;
            arr_ad  = 0;
            srv_ad  = 0;
            wait_ad = 0;
            arr_fx  = 0;
            srv_fx  = 0;
            wait_fx = 0;

            ad_traffic_ns = 2'b00;
            ad_traffic_ew = 2'b00;
            fx_traffic_ns = 2'b00;
            fx_traffic_ew = 2'b00;

            // Reset both controllers, then start at a falling edge in S_ALL_RED
            rst = 1'b1;
            @(posedge clk);
            @(negedge clk);
            rst = 1'b0;

            for (k = 0; k < CYCLES; k = k + 1) begin
                // 1. One queued vehicle leaves on each green road (per controller)
                if ((ad_ns_light === GREEN) && (q_ns_ad > 0)) begin
                    q_ns_ad = q_ns_ad - 1;
                    srv_ad  = srv_ad + 1;
                end
                if ((ad_ew_light === GREEN) && (q_ew_ad > 0)) begin
                    q_ew_ad = q_ew_ad - 1;
                    srv_ad  = srv_ad + 1;
                end
                if ((fx_ns_light === GREEN) && (q_ns_fx > 0)) begin
                    q_ns_fx = q_ns_fx - 1;
                    srv_fx  = srv_fx + 1;
                end
                if ((fx_ew_light === GREEN) && (q_ew_fx > 0)) begin
                    q_ew_fx = q_ew_fx - 1;
                    srv_fx  = srv_fx + 1;
                end

                // 2. Identical deterministic arrivals for both controllers
                if (is_changing == 0) begin
                    ns_due = ((k % p_ns_a) == 0);
                    ew_due = ((k % p_ew_a) == 0);
                end else if (k < 1000) begin
                    ns_due = ((k % p_ns_a) == 0);
                    ew_due = ((k % p_ew_a) == 0);
                end else begin
                    ns_due = (((k - 1000) % p_ns_b) == 0);
                    ew_due = (((k - 1000) % p_ew_b) == 0);
                end

                if (ns_due) begin
                    q_ns_ad = q_ns_ad + 1;
                    arr_ad  = arr_ad + 1;
                    q_ns_fx = q_ns_fx + 1;
                    arr_fx  = arr_fx + 1;
                end
                if (ew_due) begin
                    q_ew_ad = q_ew_ad + 1;
                    arr_ad  = arr_ad + 1;
                    q_ew_fx = q_ew_fx + 1;
                    arr_fx  = arr_fx + 1;
                end

                // 3. Add this cycle's total queue lengths to total waiting
                wait_ad = wait_ad + q_ns_ad + q_ew_ad;
                wait_fx = wait_fx + q_ns_fx + q_ew_fx;

                // 4. Traffic levels for the next rising edge come from each
                //    controller's own queue
                ad_traffic_ns = level_from_queue(q_ns_ad);
                ad_traffic_ew = level_from_queue(q_ew_ad);
                fx_traffic_ns = level_from_queue(q_ns_fx);
                fx_traffic_ew = level_from_queue(q_ew_fx);

                // 5. Advance to the next cycle (not needed after the last one)
                if (k < (CYCLES - 1))
                    @(negedge clk);
            end

            queued_ad = q_ns_ad + q_ew_ad;
            queued_fx = q_ns_fx + q_ew_fx;
            avg_ad = (wait_ad * 1.0) / arr_ad;
            avg_fx = (wait_fx * 1.0) / arr_fx;

            // Sanity checks: queue accounting and identical arrival counts
            if ((arr_ad - srv_ad) != queued_ad) begin
                sanity_errors = sanity_errors + 1;
                $display("FAIL: adaptive queue accounting mismatch in %0s", scenario_name);
            end
            if ((arr_fx - srv_fx) != queued_fx) begin
                sanity_errors = sanity_errors + 1;
                $display("FAIL: fixed queue accounting mismatch in %0s", scenario_name);
            end
            if (arr_ad != arr_fx) begin
                sanity_errors = sanity_errors + 1;
                $display("FAIL: arrival counts differ in %0s (adaptive=%0d fixed=%0d)",
                         scenario_name, arr_ad, arr_fx);
            end

            // Print and save the two result rows
            $display("%0s,Adaptive,%0d,%0d,%0d,%0d,%0.4f",
                     scenario_name, arr_ad, srv_ad, queued_ad, wait_ad, avg_ad);
            $fdisplay(csv_fd, "%0s,Adaptive,%0d,%0d,%0d,%0d,%0.4f",
                      scenario_name, arr_ad, srv_ad, queued_ad, wait_ad, avg_ad);
            $display("%0s,Fixed,%0d,%0d,%0d,%0d,%0.4f",
                     scenario_name, arr_fx, srv_fx, queued_fx, wait_fx, avg_fx);
            $fdisplay(csv_fd, "%0s,Fixed,%0d,%0d,%0d,%0d,%0.4f",
                      scenario_name, arr_fx, srv_fx, queued_fx, wait_fx, avg_fx);
        end
    endtask

    initial begin
        rst = 1'b1;
        ad_traffic_ns = 2'b00;
        ad_traffic_ew = 2'b00;
        fx_traffic_ns = 2'b00;
        fx_traffic_ew = 2'b00;
        sanity_errors = 0;

        csv_fd = $fopen("results/comparison.csv", "w");
        if (csv_fd == 0) begin
            $display("FAIL: could not open results/comparison.csv for writing");
            $finish;
        end

        $display("scenario,controller,vehicles_arrived,vehicles_served,vehicles_queued,total_waiting,average_wait");
        $fdisplay(csv_fd, "scenario,controller,vehicles_arrived,vehicles_served,vehicles_queued,total_waiting,average_wait");

        // Align to a falling clock edge before the first scenario
        @(negedge clk);

        run_scenario("Balanced", 6, 6, 6, 6, 0);
        run_scenario("NS heavy", 2, 10, 2, 10, 0);
        run_scenario("EW heavy", 10, 2, 10, 2, 0);
        run_scenario("Changing", 2, 10, 10, 2, 1);

        $fclose(csv_fd);

        if (sanity_errors == 0)
            $display("SUMMARY: PASS (all queue and arrival checks passed)");
        else
            $display("SUMMARY: FAIL (%0d sanity errors)", sanity_errors);

        $finish;
    end

endmodule
