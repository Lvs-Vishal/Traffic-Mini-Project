# Adaptive Traffic Light Controller with Emergency Override

**Mini project report — simulation-only Verilog-2001 design**

## Abstract

This project presents a simulation-only traffic light controller for a crossing
of two roads, North-South (NS) and East-West (EW), written in Verilog-2001.
One clock cycle represents one second. The controller is a six-state Moore
finite state machine with adaptive green times, pedestrian walk requests and
emergency vehicle override. With `ADAPTIVE = 1`, the traffic level of a road is
read once when that road enters green and selects a green time of 10, 20 or 30
cycles; with `ADAPTIVE = 0`, every green uses a fixed 20 cycles. Yellow lasts
3 cycles, all red lasts 2 cycles and a pedestrian walk lasts 8 cycles. Yellow,
all red and walk are never shortened, including during an emergency.

A self-checking testbench checks five safety rules on every cycle and runs
eleven directed tests plus an extra fixed-mode check. The final run reported
`SUMMARY: PASS (2340 checks, 0 errors)`. A comparison testbench then ran the
adaptive controller and a 20-cycle fixed-timer controller with identical
vehicle arrivals on separate queues for 2000 cycles in each of four scenarios.
Compared with that 20-cycle fixed timer, the adaptive controller had lower
total waiting and fewer queued vehicles in all four scenarios. A fixed-timer
sweep with `GREEN_FIXED = 10`, 20 and 30 showed that adaptive tied the 10-cycle
fixed timer exactly in the Balanced scenario, and was better than all three
fixed settings in the other three scenarios. The design is verified in
simulation only and is not a hardware implementation.

## 1. Introduction

Traffic lights at a two-road crossing must share one right-of-way safely. A
fixed-time controller uses the same green duration regardless of how many
vehicles are waiting, so a quiet road can receive green time that a busy road
needs. This project studies a small controller that keeps the safety rules of
a fixed sequence but changes the green duration according to the number of
vehicles waiting.

The project has five main parts:

1. A six-state controller in `rtl/traffic_controller.v`.
2. A self-checking testbench in `tb/tb_traffic_controller.v`.
3. A comparison testbench in `tb/tb_compare.v`.
4. A fixed-timer sweep testbench in `tb/tb_sweep.v`.
5. This report, a viva question sheet and the README.

The model is idealised. The traffic inputs are 2-bit level codes rather than
real sensors, and vehicles are counted as integer queues in the testbench. The
aim is to demonstrate digital design and verification of the control logic, not
to control a real road.

The normal sequence is:

```text
NS green -> NS yellow -> all red -> EW green -> EW yellow -> all red -> NS green
```

A pedestrian walk is inserted at the end of all red when a request is pending
and no emergency is active. An emergency can preempt a green, hold a wanted
green, and take priority when all red finishes.

## 2. Related Work

Two references are listed for background. **The student has not read these
papers for this report.**

- Reference [2] (2025) is summarised as using a six-state FSM with traffic,
  pedestrian and emergency inputs. No other method or result from that paper
  is described here. The states, transition rules, parameters and
  implementation in this project are our own design.
- Reference [1] (2018) is listed by title only. No method or result from it is
  described here.

**TODO (student):** Read references [1] and [2], verify their bibliographic
details, and replace this section with a proper summary of their methods,
results, limitations and how they differ from this project. Do not copy claims
that have not been checked.

## 3. Objectives

- Design a six-state Moore traffic controller in synthesizable Verilog-2001.
- Support adaptive green time from a 2-bit traffic level, plus a fixed-time
  mode selected by the `ADAPTIVE` parameter.
- Remember pedestrian requests and allow at most one walk between two greens.
- Give emergency vehicles priority without shortening yellow, all red or walk.
- Verify the design with always-on safety checks and directed tests.
- Compare adaptive and fixed-timer controllers under identical arrivals.
- Document the design, test results and limitations honestly.

## 4. Block Diagram

```mermaid
flowchart LR
    subgraph IN["Inputs"]
        CLK["clk, rst"]
        TR["traffic_ns[1:0], traffic_ew[1:0]"]
        PED["ped_req"]
        EMG["emg_ns, emg_ew"]
    end

    subgraph DUT["traffic_controller"]
        NEXT["Next-state logic<br/>state, next_dir,<br/>ped_pending, ped_served, emergency"]
        GT["green_for_level()<br/>traffic level to green_time"]
        REG["Registers<br/>state, cnt, next_dir, green_time,<br/>ped_pending, ped_served"]
        TIMER["state_time selector<br/>and cnt timer"]
        PEDLOG["Pedestrian logic<br/>pending and served"]
        DEC["Moore output decode"]
    end

    subgraph OUT["Outputs"]
        LIGHTS["ns_light[2:0], ew_light[2:0]"]
        WALK["walk"]
    end

    TR --> GT
    GT --> REG
    EMG --> NEXT
    PED --> PEDLOG
    PEDLOG --> NEXT
    NEXT --> REG
    REG --> TIMER
    TIMER --> REG
    REG --> NEXT
    REG --> PEDLOG
    REG --> DEC
    CLK --> REG
    CLK --> PEDLOG
    DEC --> LIGHTS
    DEC --> WALK
```

The next-state logic decides which state should follow. The registers hold the
current state, timer, direction to use next, stored green duration and the two
pedestrian flags. The timer selects how long the current state lasts. The
Moore output decoder turns the state into lamp patterns and `walk`.

## 5. State Diagram (Mermaid)

```mermaid
stateDiagram-v2
    [*] --> S_ALL_RED : reset

    S_NS_GREEN --> S_NS_GREEN : emg_ns = 1 / hold cnt at 0
    S_NS_GREEN --> S_NS_YELLOW : emg_ns = 0 and emg_ew = 1 / immediate
    S_NS_GREEN --> S_NS_YELLOW : no emergency and cnt = green_time - 1
    S_NS_YELLOW --> S_ALL_RED : cnt = YELLOW_TIME - 1
    S_EW_GREEN --> S_EW_GREEN : emg_ns = 0 and emg_ew = 1 / hold cnt at 0
    S_EW_GREEN --> S_EW_YELLOW : emg_ns = 1 / immediate, NS wins if both
    S_EW_GREEN --> S_EW_YELLOW : no emergency and cnt = green_time - 1
    S_EW_YELLOW --> S_ALL_RED : cnt = YELLOW_TIME - 1
    S_ALL_RED --> S_NS_GREEN : cnt = ALLRED_TIME - 1 and emg_ns = 1
    S_ALL_RED --> S_EW_GREEN : cnt = ALLRED_TIME - 1 and emg_ns = 0 and emg_ew = 1
    S_ALL_RED --> S_PED_WALK : cnt = ALLRED_TIME - 1, no emergency, ped_pending = 1, ped_served = 0
    S_ALL_RED --> S_NS_GREEN : cnt = ALLRED_TIME - 1, no emergency, no walk, next_dir = NS
    S_ALL_RED --> S_EW_GREEN : cnt = ALLRED_TIME - 1, no emergency, no walk, next_dir = EW
    S_PED_WALK --> S_ALL_RED : cnt = PED_TIME - 1

    note right of S_ALL_RED
      Synchronous rst = 1 forces S_ALL_RED, cnt = 0, next_dir = NS,
      ped_pending = 0 and ped_served = 0 from any state.
      Entering NS or EW green samples that road's traffic level.
      Entering walk clears ped_pending and sets ped_served.
      Starting any yellow sets next_dir to the opposite road.
    end note
```

The emergency hold path keeps the state green and holds the counter at 0. When
the emergency ends, the state still has a full stored green duration to run.
Yellow, all red and walk have no emergency shortcut, so they always finish
their full durations.

## 6. State Table

Lamp patterns use the bit order `{red, yellow, green}`.

| State | Encoding | `ns_light` | `ew_light` | `walk` | Duration (cycles) | Normal next state |
|---|---:|---:|---:|---:|---|---|
| `S_NS_GREEN` | `3'd0` (`000`) | `001` | `100` | 0 | `green_time` (10, 20, 30, or `GREEN_FIXED` 20) | `S_NS_YELLOW` |
| `S_NS_YELLOW` | `3'd1` (`001`) | `010` | `100` | 0 | `YELLOW_TIME` = 3 | `S_ALL_RED` |
| `S_EW_GREEN` | `3'd2` (`010`) | `100` | `001` | 0 | `green_time` (10, 20, 30, or `GREEN_FIXED` 20) | `S_EW_YELLOW` |
| `S_EW_YELLOW` | `3'd3` (`011`) | `100` | `010` | 0 | `YELLOW_TIME` = 3 | `S_ALL_RED` |
| `S_ALL_RED` | `3'd4` (`100`) | `100` | `100` | 0 | `ALLRED_TIME` = 2 | `S_NS_GREEN`, `S_EW_GREEN`, or `S_PED_WALK` |
| `S_PED_WALK` | `3'd5` (`101`) | `100` | `100` | 1 | `PED_TIME` = 8 | `S_ALL_RED` |

State encodings `3'd6` and `3'd7` are unused. Every `case` has a `default`
branch, and the default state/output choice is safe all-red behaviour.

## 7. Design Explanation

### 7.1 Module interface and parameters

`traffic_controller` has inputs `clk`, `rst`, `traffic_ns[1:0]`,
`traffic_ew[1:0]`, `ped_req`, `emg_ns` and `emg_ew`. The outputs
`ns_light[2:0]`, `ew_light[2:0]` and `walk` are declared `reg` because they are
assigned in a combinational `always @*` block, but they are not clocked
registers. They are combinational Moore outputs decoded only from the current
`state`.

| Parameter | Default | Purpose |
|---|---:|---|
| `ADAPTIVE` | 1 | 1 selects green time from traffic level; 0 always uses `GREEN_FIXED` |
| `GREEN_FIXED` | 20 | Fixed green time |
| `GREEN_LOW` | 10 | Green time for level `00` |
| `GREEN_MED` | 20 | Green time for level `01` |
| `GREEN_HIGH` | 30 | Green time for levels `10` and `11` |
| `YELLOW_TIME` | 3 | Yellow duration |
| `ALLRED_TIME` | 2 | All-red duration |
| `PED_TIME` | 8 | Pedestrian walk duration |

### 7.2 Registers

| Register | Width | Meaning |
|---|---:|---|
| `state` | 3 | Current state |
| `cnt` | 8 | Cycles spent in the current state |
| `green_time` | 8 | Stored green duration for the current green |
| `next_dir` | 1 | Road for the next normal green (`DIR_NS` = 0, `DIR_EW` = 1) |
| `ped_pending` | 1 | A pedestrian request is waiting |
| `ped_served` | 1 | A walk has already been given since the last green |

`next_state` and `state_time` are combinational (`reg` variables assigned in
`always @*` blocks). `state_time` is the duration selected for the current
state: `green_time` in green, `YELLOW_TIME` in yellow, `ALLRED_TIME` in all
red and `PED_TIME` in walk.

### 7.3 Timer and green-time selection

The timer advances in the main `always @(posedge clk)` block. When
`cnt == state_time - 1`, the current state ends, `cnt` becomes 0 and `state`
takes `next_state`. A state with duration `N` is therefore occupied for
exactly `N` cycles because `cnt` visits `0, 1, ..., N-1`. The counter is
cleared on every state change.

When `next_state` is `S_NS_GREEN` or `S_EW_GREEN`, the same clock edge loads
`green_time` from `green_for_level(traffic_ns)` or
`green_for_level(traffic_ew)`. The function maps `00 -> 10`, `01 -> 20` and
`10` or `11 -> 30` when `ADAPTIVE = 1`; when `ADAPTIVE = 0` it always returns
`GREEN_FIXED` (20). Because only `green_time` is used by `state_time`, later
changes on the traffic inputs have no effect until that road enters green
again.

### 7.4 Normal sequence and `next_dir`

In the normal sequence, NS green leads to NS yellow, then all red, then EW
green, EW yellow, all red, and back to NS green. `next_dir` is reset to
`DIR_NS`. When NS yellow starts, `next_dir` is set to `DIR_EW`; when EW yellow
starts, it is set to `DIR_NS`. At the end of all red, if no emergency or walk
takes priority, `next_dir` chooses the next green. The update also happens
when an emergency cuts a green and starts that road's yellow on the next edge.

### 7.5 Emergency override

The wanted road is NS if `emg_ns` is high, otherwise EW if `emg_ew` is high,
otherwise none. In code:

```verilog
wire emg_want_ns = emg_ns;
wire emg_want_ew = (~emg_ns) & emg_ew;
```

This makes NS win when both inputs are high.

- **Green for the wanted road:** `hold_ns_green` or `hold_ew_green` keeps the
  state green and sets `cnt <= 0` on each emergency cycle. When the emergency
  ends, the timer runs for the full stored `green_time`.
- **Green for the other road:** `cut_ns_green` or `cut_ew_green` changes the
  state to that road's yellow on the next rising edge, clears `cnt`, and
  updates `next_dir` because a yellow is starting.
- **Yellow:** the hold and cut signals only apply in green states, so yellow
  finishes for its full `YELLOW_TIME`.
- **All red:** the full `ALLRED_TIME` is always counted. At the end, an active
  emergency selects the wanted road's green ahead of pedestrian and normal
  `next_dir` choices.
- **Walk:** the full `PED_TIME` is always counted. After walk the controller
  goes to all red, and after that all-red period the emergency road can be
  selected ahead of `next_dir`.

### 7.6 Pedestrian logic

A high `ped_req` sets `ped_pending`. The flag is cleared when `S_PED_WALK` is
entered, and clearing has priority over a `ped_req` high on that same edge.
`ped_served` is set on entering walk and cleared on entering any green.

At the end of all red, if there is no emergency and
`ped_pending && !ped_served`, the next state is `S_PED_WALK`. After the walk
the controller goes to all red for its full time, then continues with the
normal sequence or an emergency request. Because `ped_served` blocks another
walk until a green is entered, there is at most one walk between two greens.
A held button may set `ped_pending` again during the walk, but the next
vehicle green still occurs first.

### 7.7 Reset and coding rules

Reset is synchronous and active high. On a rising clock edge with `rst = 1`,
the controller sets:

```text
state      = S_ALL_RED
cnt        = 0
next_dir   = DIR_NS
green_time = GREEN_FIXED
ped_pending = 0
ped_served  = 0
```

The RTL follows Verilog-2001 rules: localparams for states, non-blocking
assignments in clocked blocks, blocking assignments and defaults first in
combinational blocks, and a `default` in every `case`. There are no `#` delays
and no `initial` blocks in the RTL. Those constructs appear only in the
testbenches.

## 8. Test Plan and Actual Results

### 8.1 Commands

```bash
iverilog -g2001 -Wall -o results/tb.out rtl/traffic_controller.v tb/tb_traffic_controller.v
vvp results/tb.out
```

Both commands were run from the project root. Compilation produced no
warnings. The simulation writes `results/traffic.vcd` and printed:

```text
SUMMARY: PASS (2340 checks, 0 errors)
tb/tb_traffic_controller.v:731: $finish called at 11700000 (1ps)
```

### 8.2 Always-on cycle checks

These checks run after every rising clock edge during the whole main
testbench. The testbench drives inputs at falling clock edges, away from the
active rising edge, and samples the outputs 1 ns after the rising edge.

| Check | Rule | Result |
|---|---|---|
| 1 | NS and EW are never both non-red | PASS |
| 2 | Each road has exactly one lamp on (one-hot) | PASS |
| 3 | `walk` is high only when both roads are red | PASS |
| 4 | A green stays green or goes to yellow; it never jumps to red | PASS |
| 5 | Every yellow run lasts exactly `YELLOW_TIME` = 3 cycles | PASS |

Reset is allowed to interrupt a green or yellow, so the monitor restarts its
history while `rst` is high. The fourth check treats emergency preemption
green -> yellow as legal.

### 8.3 Directed tests and actual results

| Test | What was checked | Result |
|---|---|---|
| 1. Reset values | Outputs are both red and `walk = 0`; internal `state = S_ALL_RED`, `cnt = 0`, `next_dir = DIR_NS`, `ped_pending = 0`, `ped_served = 0` (adaptive and fixed instances) | PASS |
| 2. Normal order, two full cycles | All-red after reset, NS green/yellow/all-red, EW green/yellow/all-red, repeated for two cycles at medium traffic (20-cycle greens) | PASS |
| 3. Adaptive green times | Low `00` -> 10 cycles, medium `01` -> 20, high `10` -> 30, high `11` -> 30 on both NS and EW | PASS |
| 4. Traffic change during green | Changing NS from low to high after 3 cycles left that green at 10 total; changing EW from medium to high after 4 cycles left that green at 20 total; next greens used the new high level (30 cycles) | PASS |
| 5. One-cycle pedestrian pulse | Pulse during NS green was remembered and served once for 8 cycles after all red; a `ped_req` high on the walk-entry edge was cleared (priority); after walk, EW green and then NS green followed with no second walk | PASS |
| 6. Button held high | Button held high across three walks; each green/walk sequence served only one walk, and NS and EW greens of 20 cycles still occurred between walks | PASS |
| 7. Emergency on the red road during green | EW emergency during NS green cut NS green to NS yellow on the next edge; full 3-cycle yellow and 2-cycle all red followed; EW green was held 3 cycles while emergency stayed high, then a full 20-cycle EW green followed after release | PASS |
| 8. Emergency on the green road | NS emergency after 5 NS green cycles held NS green for 6 cycles; after release a full 20-cycle NS green followed, then normal yellow, all red and EW green | PASS |
| 9. Both emergencies | Both high during EW green preempted EW (NS wins) to full EW yellow and all red; NS green was then held 5 cycles; after release a full 20-cycle NS green followed and normal EW green resumed | PASS |
| 10a. Emergency during yellow | EW emergency after the first NS yellow cycle; NS yellow finished all 3 cycles and all red finished all 2 cycles; EW green was then held and ran a full 20 cycles after release | PASS |
| 10b. Emergency during all red | With a pending pedestrian request from NS green and NS emergency asserted for all red, all red still lasted 2 cycles; emergency NS green came ahead of both `next_dir = EW` and the pedestrian; after the held NS green and full release green, the pending walk was served for 8 cycles, then EW green ran | PASS |
| 10c. Emergency during walk | Walk finished all 8 cycles after NS emergency arrived during it; all red lasted 2 cycles; NS green (emergency) came ahead of `next_dir = EW`, was held 3 cycles, then ran a full 20-cycle green after release | PASS |
| 11. Reset in the middle of operation | Confirmed mid-walk state with `state = S_PED_WALK`, `cnt = 2`, `next_dir = EW`, `ped_pending = 1`, `ped_served = 1`; reset cleared all values and outputs; operation restarted with 2-cycle all red and NS green (proving `next_dir = NS`), then continued normally through EW green | PASS |
| Extra: `ADAPTIVE = 0` | Fixed instance with high NS traffic and low EW traffic used 20-cycle greens on both roads and normal 3-cycle yellow / 2-cycle all red | PASS |

The testbench also verifies that a green is followed only by green or yellow
and that all outputs are one-hot / safe on every cycle through the monitor.
The final summary was `PASS (2340 checks, 0 errors)`.

## 9. Comparison with the Fixed-Timer Controller

### 9.1 Comparison model

`tb/tb_compare.v` instantiates two controllers: `ADAPTIVE = 1` and
`ADAPTIVE = 0` with the default `GREEN_FIXED = 20`. Both receive the same
arrival events on each road, but each controller has its own integer queue, so
its traffic level comes from its own queue length: 0-4 low, 5-9 medium, 10 or
more high. `tb/tb_sweep.v` uses the same arrivals, cycle convention and queue
model with three fixed controllers (`ADAPTIVE = 0`) at `GREEN_FIXED = 10`, 20
and 30. There are no pedestrian or emergency inputs in these tests.

The cycle convention in both testbenches is:

1. At a falling edge, if a road is green, one queued vehicle leaves that
   controller's queue for that road.
2. Scheduled arrivals for the cycle are then added to each controller's queue
   (identical arrival cycles).
3. Both queue lengths are added to that controller's total waiting for the
   cycle.
4. Traffic level inputs for the next rising edge are set from the updated
   queues.
5. One vehicle arrives every `P` cycles starting at cycle 0. In `Changing`,
   cycles 0-999 use the first `P` values; cycles 1000-1999 use the second
   values and restart the modulo count at 1000.

Each scenario runs for 2000 cycles. Total waiting is the sum of both queue
lengths over all 2000 cycles. Average wait is, as specified in the brief,
`total_waiting / vehicles_arrived`. When a road is overloaded, queues keep
growing during the run, so these totals and averages depend on the simulation
length (see Section 9.4).

Comparison run commands:

```bash
iverilog -g2001 -Wall -o results/cmp.out rtl/traffic_controller.v tb/tb_compare.v
vvp results/cmp.out
```

The testbench checks that `arrived - served = queued` for every row and that
both controllers received the same number of arrivals. It reported:

```text
SUMMARY: PASS (all queue and arrival checks passed)
```

### 9.2 Actual results (adaptive vs 20-cycle fixed)

The table below is the content of `results/comparison.csv`. The rows labelled
`Fixed` are the default fixed controller with `GREEN_FIXED = 20`.

| Scenario | Controller | Vehicles arrived | Vehicles served | Still queued | Total waiting | Average wait |
|---|---|---:|---:|---:|---:|---:|
| Balanced | Adaptive | 668 | 665 | 3 | 5991 | 8.9686 |
| Balanced | Fixed | 668 | 662 | 6 | 7836 | 11.7305 |
| NS heavy | Adaptive | 1200 | 1197 | 3 | 12362 | 10.3017 |
| NS heavy | Fixed | 1200 | 991 | 209 | 210332 | 175.2767 |
| EW heavy | Adaptive | 1200 | 1193 | 7 | 12342 | 10.2850 |
| EW heavy | Fixed | 1200 | 998 | 202 | 211833 | 176.5275 |
| Changing | Adaptive | 1200 | 1195 | 5 | 12349 | 10.2908 |
| Changing | Fixed | 1200 | 1098 | 102 | 128816 | 107.3467 |

These numbers are reported exactly as produced by the simulation. No traffic
pattern, threshold or timing was tuned to favour the adaptive controller.

### 9.3 Fixed-timer sweep (GREEN_FIXED = 10, 20 and 30)

`tb/tb_sweep.v` runs three fixed controllers with `GREEN_FIXED = 10`, 20 and 30
side by side on the same arrivals and queue model. It writes
`results/fixed_sweep.csv`; `results/comparison.csv` is left unchanged.

Run commands:

```bash
iverilog -g2001 -Wall -o results/sweep.out rtl/traffic_controller.v tb/tb_sweep.v
vvp results/sweep.out
```

The testbench checks queue accounting for all three fixed settings and reported:

```text
SUMMARY: PASS (all queue and arrival checks passed)
```

The table below is the content of `results/fixed_sweep.csv`.

| Scenario | Fixed green | Vehicles arrived | Vehicles served | Still queued | Total waiting | Average wait |
|---|---:|---:|---:|---:|---:|---:|
| Balanced | 10 | 668 | 665 | 3 | 5991 | 8.9686 |
| Balanced | 20 | 668 | 662 | 6 | 7836 | 11.7305 |
| Balanced | 30 | 668 | 661 | 7 | 9775 | 14.6332 |
| NS heavy | 10 | 1200 | 866 | 334 | 338368 | 281.9733 |
| NS heavy | 20 | 1200 | 991 | 209 | 210332 | 175.2767 |
| NS heavy | 30 | 1200 | 1055 | 145 | 158527 | 132.1058 |
| EW heavy | 10 | 1200 | 863 | 337 | 339743 | 283.1192 |
| EW heavy | 20 | 1200 | 998 | 202 | 211833 | 176.5275 |
| EW heavy | 30 | 1200 | 1043 | 157 | 160215 | 133.5125 |
| Changing | 10 | 1200 | 1031 | 169 | 231390 | 192.8250 |
| Changing | 20 | 1200 | 1098 | 102 | 128816 | 107.3467 |
| Changing | 30 | 1200 | 1116 | 84 | 95134 | 79.2783 |

The `Fixed green = 20` rows match the `Fixed` rows of `results/comparison.csv`
exactly, confirming that both testbenches use the same model.

For a direct average-wait comparison (adaptive values from
`results/comparison.csv`):

| Scenario | Adaptive | Fixed 10 | Fixed 20 | Fixed 30 |
|---|---:|---:|---:|---:|
| Balanced | 8.9686 | 8.9686 | 11.7305 | 14.6332 |
| NS heavy | 10.3017 | 281.9733 | 175.2767 | 132.1058 |
| EW heavy | 10.2850 | 283.1192 | 176.5275 | 133.5125 |
| Changing | 10.2908 | 192.8250 | 107.3467 | 79.2783 |

The adaptive controller **ties** the 10-cycle fixed timer exactly in the
Balanced scenario (same arrived, served, queued, total waiting and average
wait). It ties no other fixed setting.

### 9.4 Analysis

- **Balanced (P = 6 for both roads):** each road receives about 1/6 vehicle per
  cycle, which is below the capacity of all three fixed settings, so queues
  stay small. The adaptive controller's queues stayed below the medium
  threshold of 5, so it selected a 10-cycle green every time. That made its
  light sequence identical to the Fixed 10 controller: both ended with 665
  served, 3 queued, total waiting 5991 and average wait 8.9686. Thus adaptive
  **only ties** Fixed 10 in Balanced; it is better than Fixed 20 (11.7305) and
  Fixed 30 (14.6332) there. Longer fixed greens waste green time on a road
  whose queue is already cleared.
- **NS heavy (P = 2 NS, P = 10 EW):** NS receives 0.5 vehicle per cycle and EW
  receives 0.1. For a fixed green of `G` cycles, one full NS + EW round lasts
  `G + 3 + 2 + G + 3 + 2 = 2G + 10` cycles, so each road can serve at most
  `G / (2G + 10)` vehicles per cycle: 0.3333 for `G = 10`, 0.4 for `G = 20` and
  about 0.4286 for `G = 30`. All three are below the 0.5 NS arrival rate, so
  the NS queue grows under every fixed setting. The sweep shows this directly:
  Fixed 10, 20 and 30 leave 334, 209 and 145 vehicles queued, with average
  waits 281.9733, 175.2767 and 132.1058. In contrast, the adaptive controller
  gives the busy NS road 30 cycles and the quiet EW road 10 cycles when their
  queues are high and low, which gives NS up to `30 / 50 = 0.6` vehicles per
  cycle. It serves 1197 of 1200 arrivals and leaves only 3 queued (average
  wait 10.3017).
- **EW heavy (P = 10 NS, P = 2 EW):** this is the mirror case with the same
  fixed-capacity problem. Fixed 10, 20 and 30 leave 337, 202 and 157 queued
  (average waits 283.1192, 176.5275 and 133.5125); adaptive leaves 7 queued
  (average wait 10.2850). The small difference from NS heavy (3 vs 7 queued)
  comes from the deterministic start with NS green, reset values and where the
  2000-cycle window ends; the schedules are not mirror-symmetric around the
  start.
- **Changing (NS P = 2 then 10; EW P = 10 then 2):** in the first 1000 cycles
  NS is overloaded while EW is light; in the second 1000 cycles the roles
  reverse. A fixed timer gives the same green to both roads in both halves, so
  the currently heavy road builds a backlog. Fixed 10, 20 and 30 end with 169,
  102 and 84 queued (average waits 192.8250, 107.3467 and 79.2783); adaptive
  shifts its green times with the queues and ends with 5 queued (average wait
  10.2908).
- **Why the large fixed-timer waits depend on simulation length:** the very
  large fixed-timer averages in NS heavy, EW heavy and Changing come from
  overload, where a road receives vehicles faster than its fixed green share
  can serve them. For example, with demand `lambda = 0.5` and service rate
  `mu = G / (2G + 10) < 0.5`, the queue grows by roughly `lambda - mu` vehicles
  per cycle. Over a window of `T` cycles, total waiting (the sum of queue
  lengths over the window) grows roughly like `0.5 * (lambda - mu) * T^2`,
  while the number of arrivals grows like `lambda * T`; their ratio, the
  average wait, therefore grows roughly linearly with `T` (up to start-up and
  phase effects). So the reported queues and averages are not steady-state
  values: they are for this 2000-cycle simulation, and a longer run would make
  them larger. The balanced scenario is stable, so its waits stay bounded.

Compared with the **20-cycle** fixed timer, the adaptive controller was better
in all four scenarios. The sweep qualifies that statement: adaptive tied
Fixed 10 exactly in Balanced, and it was better than all three fixed settings
(10, 20 and 30) in NS heavy, EW heavy and Changing. This is a result for this
idealised queue model and these four deterministic scenarios, not a general
proof for real traffic.

## 10. Limitations

- **Simulation only:** the design was checked with Icarus Verilog and GTKWave
  only. No FPGA synthesis, place-and-route, static timing, power analysis or
  hardware test was performed.
- **Idealised traffic model:** arrivals are deterministic and periodic, a road
  serves at most one vehicle per green cycle, and vehicles are just integer
  queue entries. There are no turning lanes, vehicle types, speeds, platoons,
  sensor noise or stochastic arrivals. Average wait is defined as
  `total_waiting / vehicles_arrived` from queue lengths, not measured per
  vehicle in seconds.
- **No physical sensors:** `traffic_ns`, `traffic_ew`, `ped_req`, `emg_ns` and
  `emg_ew` are testbench signals. There are no inductive loops, cameras,
  pedestrian buttons, emergency detectors or detector latency models.
- **No input synchronizers or button debouncing:** all inputs are generated
  synchronously with `clk` by the testbenches. In real hardware, asynchronous
  sensor, emergency and pedestrian-button inputs would need synchronizers to
  avoid metastability, and `ped_req` would need a debouncing circuit so one
  physical button press is not seen as several requests.
- **Exact queue count from the testbench:** the comparison and sweep
  testbenches keep an exact integer queue for each road and derive the
  controller's 2-bit traffic level from that queue (0-4 low, 5-9 medium, 10 or
  more high). The RTL itself receives only the 2-bit level, but the level is
  computed from an exact queue count with no sensor noise, missed vehicles or
  detection delay. Real sensors would not provide such a clean queue count.
- **Single intersection and fixed parameters:** only one isolated NS/EW
  crossing is modelled, with default timing values. Multi-intersection
  coordination, night/flash modes and manual control are absent.
- **Emergency assumptions:** emergency inputs are held high while the vehicle
  is present. There is no fault detection, timeout or validation of the
  external emergency signal.
- **Finite comparison:** the comparison uses four deterministic scenarios of
  2000 cycles each. Different arrival phases, longer runs, warm-up exclusions
  or a different service/arrival ordering could change the exact numbers. For
  overloaded fixed settings, a longer run increases both the queue and the
  average wait (Section 9.4).

## 11. Future Work

- Synthesize the RTL for an FPGA, check timing and resource use, and run it on
  real hardware with switches/LEDs or a small display.
- Add physical sensors (inductive loops, cameras or radar) with debouncing,
  filtering and fail-safe defaults for the traffic and pedestrian inputs.
- Use a richer traffic model with turning lanes, vehicle classes, platoons,
  stochastic arrivals, multiple scenarios and longer measurement windows.
- Add more adaptive policies (minimum/maximum green, hysteresis, queue
  prediction) and evaluate them fairly against this baseline.
- Coordinate multiple intersections, add night/flash operation, pedestrian
  countdown displays, manual override and fault-detection modes.
- Add formal properties or assertions for safety invariants and improve
  coverage measurement.

## 12. References

Both references below are **to be verified by the student**. The student has
not read these papers for this report.

1. S. Kaur et al., "Adaptive Traffic Light Controller using FPGA," IEEE RTEICT 2018. *(to be verified by the student)*
2. I. Chekurov and K. Hristov, "Design and Implementation of an Adaptive FPGA-Based Traffic Light Control System Using Verilog," IEEE, 2025. *(to be verified by the student)*

As noted in Section 2, only the supplied summary of the 2025 paper was used:
it says the paper uses a six-state FSM with traffic, pedestrian and emergency
inputs. The states and rules in this project are our own design. The rest of
the related-work discussion is a marked TODO for the student.

## 13. AI Tools Statement

AI tools were used to help implement, test and document this project. The
student should review the code and report, and verify all references and
bibliographic details before submission.

