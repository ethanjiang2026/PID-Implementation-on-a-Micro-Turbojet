# PID Speed Control for a Micro Turbojet Engine ECU

As an intern at Dalian University of Technology's Energy Lab, I worked with Professor Xiaomo Jiang's team on the electronic control unit (ECU) of a micro turbojet engine. I reviewed the existing speed control code and replaced it with a fixed-rate PID controller, then built a simulation to compare the two.

In simulation, the PID settled a 10,000 RPM step in **4.1 s**, while the original controller had not settled after **24 s**. The PID has not yet been tested on hardware.

![Simulated engine speed and fuel pump pulse for the original controller and the new PID](docs/result.png)

## Results

Simulated 30,000 → 40,000 RPM step, with a 2,000 RPM load disturbance at 25 s:

| Controller | Settle time (±200 RPM) | Overshoot | Peak pump pulse | Disturbance dip |
| Original controller | not settled after 24 s | 0 RPM | 1,470 µs | 2,513 RPM |
| New PID | 4.12 s | 16 RPM | 1,555 µs | 460 RPM |

## What I found in the original controller

- Described as P-only, but each step is added to the pump level, so it **behaves as integral-only control** and responds slowly.
- Integer division by 100 creates a **±99 RPM blind spot** where errors are never corrected.
- It recalculates only every **0.31 to 3.4 s**, with a wait that depends on its last correction.
- **Out-of-range speed commands are dropped silently**, with no error flag or reply.

## PID design

- **Fixed 20.48 ms sample rate:** runs inside the ECU's timer interrupt.
- **Derivative on measurement:** avoids derivative kick when the speed command jumps.
- **Anti-windup:** the integral freezes while the output is at a limit.
- **Slew-rate limit:** the fuel pump changes by at most ~8 µs per tick, and that limit is passed to anti-windup (without this link, overshoot rose from 14 to 558 RPM).
- **Bumpless transfer:** the PID starts from the current pump level, and resets when the engine stops.

Starting gains: Kp = 2.4 counts/RPM, Ki = 3.0 counts/(RPM·s), Kd = 0.10 counts·s/RPM. These come from simulation and still need bench tuning.

## Repository layout

```
ecu/pump_pid.h     the PID controller (C89, written for the MC9S12DG256)
sim/sim.c          simulator: engine model + replica of the original controller
sim/run_sim.py     compiles and runs the simulator, prints results, draws the graph
docs/              full report (PDF) and figure
```

The rest of the ECU firmware belongs to the research team and is not included.

## Run the simulation

Requires Python 3 and a C compiler (gcc or clang).

```bash
pip install matplotlib
pip install ziglang        # only if you don't have gcc/clang
cd sim
python run_sim.py          # prints a results table and saves result.png
python run_sim.py --gain 2 # robustness check: a more responsive engine
```

Change the gains or slew limit at the top of `ecu/pump_pid.h`, or the test scenario at the top of `sim/sim.c`, then run again.

## Limitations

- The engine model (fuel-to-RPM map, 0.8 s spool lag, sensor noise) is assumed, not measured, so results show trends rather than real engine performance.
- The code has not been compiled with CodeWarrior or run on the ECU.

## Full report

See [`docs/PIDEthanJiang20261129.docx`](docs/PIDEthanJiang20261129.docx).
