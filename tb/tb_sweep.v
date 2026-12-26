// Fixed-timer sweep testbench.
// Runs the fixed controller (ADAPTIVE = 0) with GREEN_FIXED = 10, 20 and 30
// on the same arrivals and queue model as tb_compare.v.
// No pedestrians and no emergencies are used.
//
// Cycle convention (one clock cycle = one second):
//   - At each falling clock edge, outputs for the current cycle are stable.
//   - If a road is green, one queued vehicle leaves that controller's queue.
//   - Then any scheduled arrivals for this cycle are added to each queue.
//   - Total waiting adds both queue lengths at the end of this cycle.
//   - Traffic inputs for the next rising edge come from the updated queues:
//       0-4 low, 5-9 medium, 10 or more high.
//   - Arrivals happen every P cycles starting at cycle 0.
//   - In "Changing", cycles 0-999 use the first P values and cycles
//     1000-1999 use the second P values, restarting the modulo count at 1000.

`timescale 1ns/1ps

module tb_sweep;

    localparam [2:0] GREEN = 3'b001;
    localparam integer CYCLES = 2000;

    reg clk;
    reg rst;

    // Fixed 10-cycle controller signals
    reg  [1:0] f10_traffic_ns;
    reg  [1:0] f10_traffic_ew;
    wire [2:0] f10_ns_light;
    wire [2:0] f10_ew_light;
    wire       f10_walk;

    // Fixed 20-cycle controller signals
    reg  [1:0] f20_traffic_ns;
    reg  [1:0] f20_traffic_ew;
    wire [2:0] f20_ns_light;
    wire [2:0] f20_ew_light;
    wire       f20_walk;

    // Fixed 30-cycle controller signals
    reg  [1:0] f30_traffic_ns;
    reg  [1:0] f30_traffic_ew;
    wire [2:0] f30_ns_light;
    wire [2:0] f30_ew_light;
    wire       f30_walk;

    integer csv_fd;
    integer sanity_errors;

    traffic_controller #(
        .ADAPTIVE(0),
        .GREEN_FIXED(10)
    ) dut_fixed10 (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (f10_traffic_ns),
        .traffic_ew (f10_traffic_ew),
        .ped_req    (1'b0),
        .emg_ns     (1'b0),
        .emg_ew     (1'b0),
        .ns_light   (f10_ns_light),
        .ew_light   (f10_ew_light),
        .walk       (f10_walk)
    );

    traffic_controller #(
        .ADAPTIVE(0),
        .GREEN_FIXED(20)
    ) dut_fixed20 (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (f20_traffic_ns),
        .traffic_ew (f20_traffic_ew),
        .ped_req    (1'b0),
        .emg_ns     (1'b0),
        .emg_ew     (1'b0),
        .ns_light   (f20_ns_light),
        .ew_light   (f20_ew_light),
        .walk       (f20_walk)
    );

    traffic_controller #(
        .ADAPTIVE(0),
        .GREEN_FIXED(30)
    ) dut_fixed30 (
        .clk        (clk),
        .rst        (rst),
        .traffic_ns (f30_traffic_ns),
        .traffic_ew (f30_traffic_ew),
        .ped_req    (1'b0),
        .emg_ns     (1'b0),
        .emg_ew     (1'b0),
        .ns_light   (f30_ns_light),
        .ew_light   (f30_ew_light),
        .walk       (f30_walk)
    );

    // 10 ns clock period
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Safety timeout: all four scenarios need about 800 us
    initial begin
        #2000000;
        $display("FAIL: fixed sweep simulation timeout");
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

    // Run one scenario for 2000 cycles and write/print three result rows.
    // Must be called at a falling clock edge.
    task run_scenario;
        input [8*16-1:0] scenario_name;
        input integer p_ns_a;
        input integer p_ew_a;
        input integer p_ns_b;
        input integer p_ew_b;
        input integer is_changing;

        integer k;
        integer arr;
        integer q_ns_10, q_ew_10, q_ns_20, q_ew_20, q_ns_30, q_ew_30;
        integer srv_10, srv_20, srv_30;
        integer wait_10, wait_20, wait_30;
        integer queued_10, queued_20, queued_30;
        real avg_10, avg_20, avg_30;
        reg ns_due, ew_due;
        begin
            // Reset queues and counters for this scenario
            q_ns_10 = 0;  q_ew_10 = 0;
            q_ns_20 = 0;  q_ew_20 = 0;
            q_ns_30 = 0;  q_ew_30 = 0;
            arr     = 0;
            srv_10  = 0;  srv_20  = 0;  srv_30  = 0;
            wait_10 = 0;  wait_20 = 0;  wait_30 = 0;

            f10_traffic_ns = 2'b00;  f10_traffic_ew = 2'b00;
            f20_traffic_ns = 2'b00;  f20_traffic_ew = 2'b00;
            f30_traffic_ns = 2'b00;  f30_traffic_ew = 2'b00;

            // Reset all controllers, then start at a falling edge in S_ALL_RED
            rst = 1'b1;
            @(posedge clk);
            @(negedge clk);
            rst = 1'b0;

            for (k = 0; k < CYCLES; k = k + 1) begin
                // 1. One queued vehicle leaves on each green road
                if ((f10_ns_light === GREEN) && (q_ns_10 > 0)) begin
                    q_ns_10 = q_ns_10 - 1;
                    srv_10  = srv_10 + 1;
                end
                if ((f10_ew_light === GREEN) && (q_ew_10 > 0)) begin
                    q_ew_10 = q_ew_10 - 1;
                    srv_10  = srv_10 + 1;
                end
                if ((f20_ns_light === GREEN) && (q_ns_20 > 0)) begin
                    q_ns_20 = q_ns_20 - 1;
                    srv_20  = srv_20 + 1;
                end
                if ((f20_ew_light === GREEN) && (q_ew_20 > 0)) begin
                    q_ew_20 = q_ew_20 - 1;
                    srv_20  = srv_20 + 1;
                end
                if ((f30_ns_light === GREEN) && (q_ns_30 > 0)) begin
                    q_ns_30 = q_ns_30 - 1;
                    srv_30  = srv_30 + 1;
                end
                if ((f30_ew_light === GREEN) && (q_ew_30 > 0)) begin
                    q_ew_30 = q_ew_30 - 1;
                    srv_30  = srv_30 + 1;
                end

                // 2. Identical deterministic arrivals for all three controllers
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
                    q_ns_10 = q_ns_10 + 1;
                    q_ns_20 = q_ns_20 + 1;
                    q_ns_30 = q_ns_30 + 1;
                    arr     = arr + 1;
                end
                if (ew_due) begin
                    q_ew_10 = q_ew_10 + 1;
                    q_ew_20 = q_ew_20 + 1;
                    q_ew_30 = q_ew_30 + 1;
                    arr     = arr + 1;
                end

                // 3. Add this cycle's total queue lengths to total waiting
                wait_10 = wait_10 + q_ns_10 + q_ew_10;
                wait_20 = wait_20 + q_ns_20 + q_ew_20;
                wait_30 = wait_30 + q_ns_30 + q_ew_30;

                // 4. Traffic levels for the next rising edge come from each
                //    controller's own queue (ignored when ADAPTIVE = 0)
                f10_traffic_ns = level_from_queue(q_ns_10);
                f10_traffic_ew = level_from_queue(q_ew_10);
                f20_traffic_ns = level_from_queue(q_ns_20);
                f20_traffic_ew = level_from_queue(q_ew_20);
                f30_traffic_ns = level_from_queue(q_ns_30);
                f30_traffic_ew = level_from_queue(q_ew_30);

                // 5. Advance to the next cycle (not needed after the last one)
                if (k < (CYCLES - 1))
                    @(negedge clk);
            end

            queued_10 = q_ns_10 + q_ew_10;
            queued_20 = q_ns_20 + q_ew_20;
            queued_30 = q_ns_30 + q_ew_30;
            avg_10 = (wait_10 * 1.0) / arr;
            avg_20 = (wait_20 * 1.0) / arr;
            avg_30 = (wait_30 * 1.0) / arr;

            // Sanity checks: queue accounting for every fixed setting
            if ((arr - srv_10) != queued_10) begin
                sanity_errors = sanity_errors + 1;
                $display("FAIL: fixed 10 queue accounting mismatch in %0s", scenario_name);
            end
            if ((arr - srv_20) != queued_20) begin
                sanity_errors = sanity_errors + 1;
                $display("FAIL: fixed 20 queue accounting mismatch in %0s", scenario_name);
            end
            if ((arr - srv_30) != queued_30) begin
                sanity_errors = sanity_errors + 1;
                $display("FAIL: fixed 30 queue accounting mismatch in %0s", scenario_name);
            end

            // Print and save the three result rows
            $display("%0s,10,%0d,%0d,%0d,%0d,%0.4f",
                     scenario_name, arr, srv_10, queued_10, wait_10, avg_10);
            $fdisplay(csv_fd, "%0s,10,%0d,%0d,%0d,%0d,%0.4f",
                      scenario_name, arr, srv_10, queued_10, wait_10, avg_10);
            $display("%0s,20,%0d,%0d,%0d,%0d,%0.4f",
                     scenario_name, arr, srv_20, queued_20, wait_20, avg_20);
            $fdisplay(csv_fd, "%0s,20,%0d,%0d,%0d,%0d,%0.4f",
                      scenario_name, arr, srv_20, queued_20, wait_20, avg_20);
            $display("%0s,30,%0d,%0d,%0d,%0d,%0.4f",
                     scenario_name, arr, srv_30, queued_30, wait_30, avg_30);
            $fdisplay(csv_fd, "%0s,30,%0d,%0d,%0d,%0d,%0.4f",
                      scenario_name, arr, srv_30, queued_30, wait_30, avg_30);
        end
    endtask

    initial begin
        rst = 1'b1;
        f10_traffic_ns = 2'b00;  f10_traffic_ew = 2'b00;
        f20_traffic_ns = 2'b00;  f20_traffic_ew = 2'b00;
        f30_traffic_ns = 2'b00;  f30_traffic_ew = 2'b00;
        sanity_errors = 0;

        csv_fd = $fopen("results/fixed_sweep.csv", "w");
        if (csv_fd == 0) begin
            $display("FAIL: could not open results/fixed_sweep.csv for writing");
            $finish;
        end

        $display("scenario,fixed_green,vehicles_arrived,vehicles_served,vehicles_queued,total_waiting,average_wait");
        $fdisplay(csv_fd, "scenario,fixed_green,vehicles_arrived,vehicles_served,vehicles_queued,total_waiting,average_wait");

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
