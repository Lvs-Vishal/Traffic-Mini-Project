# Viva Questions and Answers

These 26 questions are based on the actual code in `rtl/traffic_controller.v`,
`tb/tb_traffic_controller.v`, `tb/tb_compare.v` and `tb/tb_sweep.v`.

## 1. What does this project do?
It is a simulation-only Verilog-2001 controller for a crossing of two roads,
NS and EW. One clock cycle represents one second. It controls red, yellow and
green lights, gives adaptive or fixed green times, serves pedestrian walk
requests, and lets emergency vehicles override the normal sequence.

## 2. Why is this a Moore machine?
In the output `always @*` block, `ns_light`, `ew_light` and `walk` are decoded
only from the current `state`. They do not depend directly on `traffic_ns`,
`traffic_ew`, `ped_req`, `emg_ns` or `emg_ew`. Inputs only affect the next
state and registers.

## 3. What are the six states and their outputs?
| State | `ns_light` | `ew_light` | `walk` | Duration |
|---|---|---|---|---|
| `S_NS_GREEN` | `001` | `100` | 0 | stored green time |
| `S_NS_YELLOW` | `010` | `100` | 0 | `YELLOW_TIME` = 3 |
| `S_EW_GREEN` | `100` | `001` | 0 | stored green time |
| `S_EW_YELLOW` | `100` | `010` | 0 | `YELLOW_TIME` = 3 |
| `S_ALL_RED` | `100` | `100` | 0 | `ALLRED_TIME` = 2 |
| `S_PED_WALK` | `100` | `100` | 1 | `PED_TIME` = 8 |

The lamp bits are `{red, yellow, green}`.

## 4. Why is all red needed?
All red gives a gap between one road's yellow and the other road's green. Both
roads are red for `ALLRED_TIME = 2` cycles, so vehicles have time to clear the
crossing and the two roads are never green together. The cycle-check monitor
also verifies on every cycle that NS and EW are never both non-red.

## 5. Why is yellow never skipped or shortened?
Yellow is a safety interval. In `next_state`, `S_NS_YELLOW` and `S_EW_YELLOW`
always go to `S_ALL_RED`. The emergency `hold_*` and `cut_*` signals are active
only in green states, so emergency inputs cannot change yellow. The timer also
continues normally in yellow, and the always-on check confirms every yellow
run lasts exactly `YELLOW_TIME = 3` cycles.

## 6. What is the difference between blocking `=` and non-blocking `<=`?
Blocking `=` is used in combinational `always @*` blocks: each statement takes
effect immediately, so temporary/default values and the final result are built
in order. Non-blocking `<=` is used in clocked `always @(posedge clk)` blocks:
all right-hand sides are read first, and register updates happen at the end of
the time step. This matches real flip-flops and prevents ordering bugs such as
one register reading the new value of another register too early.

## 7. What does "synthesizable" mean?
It means an RTL description can be translated by a synthesis tool into actual
hardware such as flip-flops and logic gates. Our RTL has no `#` delays and no
`initial` blocks; it uses clocked registers, combinational logic, parameters
and synthesizable constructs. The testbench may use `#` delays, `initial`
blocks, `$display` and `$dumpfile` because the testbench is not synthesized.

## 8. How does the timer make a state last exactly N cycles?
`cnt` starts at 0 when a state is entered. The combinational block chooses
`state_time` for the current state. The controller leaves the state when
`cnt == state_time - 1`, then resets `cnt` to 0. Counting 0 through `N-1` gives
exactly `N` clock cycles. For example, yellow has `state_time = 3`, so it is
left when `cnt == 2` after cycles with `cnt = 0, 1, 2`.

## 9. What is `green_time` and when is it loaded?
`green_time` is the 8-bit register that stores the green duration for the
current green. When `next_state` is `S_NS_GREEN`, the controller loads
`green_for_level(traffic_ns)`; when it is `S_EW_GREEN`, it loads
`green_for_level(traffic_ew)`. It is loaded only on entry to green, so later
traffic changes during that green are ignored until that road's next green.

## 10. How are traffic levels converted to green times?
In `green_for_level`:

| `traffic_ns` or `traffic_ew` | Level | Green cycles (`ADAPTIVE = 1`) |
|---|---|---:|
| `00` | low | `GREEN_LOW` = 10 |
| `01` | medium | `GREEN_MED` = 20 |
| `10` | high | `GREEN_HIGH` = 30 |
| `11` | high | `GREEN_HIGH` = 30 |

If `ADAPTIVE == 0`, the function returns `GREEN_FIXED`, whose default is 20,
for every level; it can be overridden per instance. `ADAPTIVE` is a constant
parameter, so each instance has fixed behaviour.

## 11. What is `next_dir` used for?
`next_dir` remembers which road gets the normal green after all red. Reset sets
it to `DIR_NS`. When NS yellow starts, it is set to `DIR_EW`; when EW yellow
starts, it is set to `DIR_NS`. This update also happens when a green is cut
short by an emergency and yellow starts immediately. At the end of all red,
`next_dir` is used only if there is no emergency and no pedestrian walk.

## 12. How is the wanted emergency road chosen?
`emg_want_ns = emg_ns` and `emg_want_ew = (~emg_ns) & emg_ew`. Therefore NS is
wanted whenever `emg_ns` is high, even if `emg_ew` is also high. EW is wanted
only when `emg_ew` is high and `emg_ns` is low. If neither is high, there is no
emergency request.

## 13. What happens when an emergency is on the green road?
`hold_ns_green` or `hold_ew_green` becomes true. The state stays green and the
timer is held at `cnt = 0` on each emergency cycle. When the emergency ends,
the normal timer runs for one full stored `green_time`. `green_time` itself is
not changed during the hold.

## 14. What happens when an emergency is on the red road during a green?
For example, during `S_NS_GREEN` with `emg_ew = 1` and `emg_ns = 0`, the
`cut_ns_green` path runs. On the next rising edge, NS goes to `S_NS_YELLOW`
immediately, `cnt` becomes 0, and `next_dir` becomes `DIR_EW`. Yellow and all
red then finish their full times before the emergency road gets green.

## 15. What happens if an emergency arrives during yellow or all red?
During yellow, the emergency logic does nothing because the hold and cut
signals require a green state. Yellow finishes for the full `YELLOW_TIME`, then
all red runs for the full `ALLRED_TIME`. At the end of all red, the wanted
emergency road gets green ahead of pedestrians and `next_dir`, if the emergency
is still active at that edge. Neither yellow nor all red is shortened.

## 16. What happens if an emergency arrives during a pedestrian walk?
`S_PED_WALK` always goes to `S_ALL_RED` only when its full `PED_TIME = 8`
cycles have finished. Emergency inputs do not shorten the walk. Then all red
runs for its full 2 cycles, and at its end the emergency road is chosen ahead of
the normal `next_dir` sequence if the emergency is still active.

## 17. What is the priority order at the end of all red?
From the `S_ALL_RED` branch of `next_state`:

1. `emg_want_ns` -> `S_NS_GREEN`
2. `emg_want_ew` -> `S_EW_GREEN`
3. `ped_pending && !ped_served` -> `S_PED_WALK`
4. Otherwise `next_dir == DIR_EW` -> `S_EW_GREEN`, else `S_NS_GREEN`

So NS emergency has priority over EW emergency, emergency has priority over a
pedestrian walk, and a walk has priority over the normal next direction.

## 18. How are pedestrian requests remembered, and what is the clearing priority?
A high `ped_req` sets `ped_pending` on a clock edge, so even a one-cycle pulse
is remembered. `ped_pending` is cleared when `S_PED_WALK` is entered. In the
pedestrian `always @(posedge clk)` block, `if (enter_walk)` comes before the
`if (ped_req)` branch, so clearing wins if `ped_req` is also high on that edge.

## 19. What is `ped_served` for, and what happens if the button is held high?
`ped_served` is set when walk is entered and cleared when any green is entered.
It prevents a second walk before another vehicle green. If `ped_req` is held
high, it can set `ped_pending` again during the walk, but `ped_served = 1`
blocks another walk immediately after that walk. The controller goes to green
and clears `ped_served`, so at most one walk is served between two greens while
vehicles still get greens. The testbench checks this over several green/walk
cycles.

## 20. Why are defaults assigned first and why does every `case` have a `default`?
Assigning defaults first in every combinational block makes sure every output
or variable gets a value on every path, which prevents inferred latches and
unknown (`X`) results. The six states use codes 0-5 of a 3-bit state register,
so codes 6 and 7 are unused. The `default` branches send the controller safely
to `S_ALL_RED` or all-red outputs instead of leaving an undefined behaviour.

## 21. What does the synchronous reset do?
Synchronous means reset is checked only inside `always @(posedge clk)`, so it
takes effect on a rising clock edge. When `rst` is high, the controller sets
`state = S_ALL_RED`, `cnt = 0`, `next_dir = DIR_NS`, `green_time = GREEN_FIXED`,
`ped_pending = 0` and `ped_served = 0`. The testbench verifies these reset
values at the start and again when reset is applied in the middle of a walk.

## 22. Why are parameters used in the module?
Parameters make the controller reusable without editing the logic. `ADAPTIVE`
selects adaptive or fixed green time for a whole instance. `GREEN_FIXED`,
`GREEN_LOW`, `GREEN_MED`, `GREEN_HIGH`, `YELLOW_TIME`, `ALLRED_TIME` and
`PED_TIME` set the timing values. The main testbench uses the defaults, the
comparison testbench creates one `ADAPTIVE = 1` instance and one `ADAPTIVE = 0`
instance with `GREEN_FIXED = 20`, and the sweep testbench creates three fixed
instances with `GREEN_FIXED = 10`, 20 and 30.

## 23. What does the main testbench check on every cycle, and what was the result?
After each rising edge it checks: (1) NS and EW are never both non-red,
(2) each road has exactly one lamp on, (3) `walk` is high only when both roads
are red, (4) a green stays green or goes to yellow, never directly to red, and
(5) every yellow lasts exactly 3 cycles. Reset is allowed to interrupt a green
or yellow, so the history is restarted during reset. The full testbench,
including directed tests 1-11 and an extra fixed-mode test, produced:

```text
SUMMARY: PASS (2340 checks, 0 errors)
```

## 24. How does the comparison testbench work, and what did it show?
It runs an `ADAPTIVE = 1` controller and an `ADAPTIVE = 0` controller with the
default `GREEN_FIXED = 20` on identical deterministic arrivals with separate
queues for each controller. A green road serves one queued vehicle per cycle,
and each controller's traffic level comes from its own queue. Four scenarios
(Balanced, NS heavy, EW heavy, Changing) run for 2000 cycles each. Compared
with the 20-cycle fixed timer, adaptive had lower total waiting and fewer
queued vehicles in all four scenarios. For example, average wait was 10.3017
vs 175.2767 in NS heavy and 8.9686 vs 11.7305 in Balanced. The full table is in
`results/comparison.csv`. Average wait is defined here as
`total_waiting / vehicles_arrived`. The fixed-timer sweep in Question 26 shows
that the 20-cycle baseline is not the only possible fixed setting; in Balanced,
adaptive ties a 10-cycle fixed timer.

## 25. What are the main limitations of this project?
- It is simulation-only: no FPGA synthesis, place-and-route, timing, power or
  hardware validation was done.
- The traffic model is idealised: deterministic arrivals, aggregate queues,
  one vehicle served per green cycle, and no turning lanes, vehicle types,
  speeds or sensor errors. The comparison and sweep testbenches track an exact
  integer queue and derive the adaptive controller's 2-bit traffic level from
  it, so real sensing noise and delay are absent.
- There are no physical sensors or real pedestrian/emergency hardware; the
  inputs are testbench signals. There are no input synchronizers, no `ped_req`
  button debouncing, and no detector latency or fault handling.
- `emg_ns` and `emg_ew` are assumed to be held high for the whole emergency
  presence.
- Only one isolated intersection is modelled, with fixed parameter defaults
  and a simple 0-4 / 5-9 / 10+ queue threshold scheme.
- The comparison numbers are for four deterministic 2000-cycle scenarios. For
  overloaded fixed settings, the queue keeps growing, so both the queued count
  and average wait depend on the simulation length.

## 26. Why did you choose 20 cycles for the fixed timer, and what happens with other values?
Twenty cycles is the middle of the adaptive range (10, 20 and 30 cycles) and
gives a symmetric round of `20 + 3 + 2 + 20 + 3 + 2 = 50` cycles. Each road can
then serve at most `20 / 50 = 0.4` vehicles per cycle. It is a reasonable
baseline, not an optimised value: it is above the balanced demand (about
0.167 vehicles per cycle) but below the heavy-road demand (0.5).

`tb/tb_sweep.v` runs `GREEN_FIXED = 10`, 20 and 30 on the same four scenarios
and writes `results/fixed_sweep.csv`. The average waits are:

| Scenario | Adaptive | Fixed 10 | Fixed 20 | Fixed 30 |
|---|---:|---:|---:|---:|
| Balanced | 8.9686 | 8.9686 | 11.7305 | 14.6332 |
| NS heavy | 10.3017 | 281.9733 | 175.2767 | 132.1058 |
| EW heavy | 10.2850 | 283.1192 | 176.5275 | 133.5125 |
| Changing | 10.2908 | 192.8250 | 107.3467 | 79.2783 |

- **Fixed 10:** round length 30 cycles, maximum service `10/30 = 0.333`
  vehicles per cycle. In Balanced, adaptive ties Fixed 10 exactly (8.9686)
  because the queues stay low and adaptive also chooses 10-cycle greens every
  time. Fixed 10 is worst in the heavy and changing scenarios.
- **Fixed 20:** round length 50 cycles, maximum service 0.4 vehicles per
  cycle. It improves on Fixed 10 in heavy/changing traffic but is still below
  the 0.5 heavy demand.
- **Fixed 30:** round length 70 cycles, maximum service `30/70 = 0.4286`
  vehicles per cycle. It is the best fixed setting in heavy/changing traffic
  because the long green serves more vehicles, but it is worst in Balanced
  (14.6332) because it wastes green time on a quiet road. It is still below
  the 0.5 heavy demand, so a fixed queue keeps growing and its wait depends on
  the simulation length.

Adaptive does better in the heavy and changing cases by giving 30 cycles to
the busy road and 10 cycles to the quiet road, which raises the busy road's
service rate to `30/50 = 0.6` vehicles per cycle. In Balanced it only ties
Fixed 10, so no single fixed value is best everywhere.
