> **Note:** Code developed with assistance from Claude (Anthropic); design decisions, verification and analysis by the author.

# Simulation and Control of a Bouncing Ball (EC.1)

Embedded Control Seminar and Lab, RWU - Pankaj Ukirde

A bouncing ball is a **hybrid system**: smooth flight (gravity) plus a sudden
velocity jump at every impact (v+ = -e*v-). Without control every bounce is
lower (h_next = e^2 * h). The project adds a **velocity kick u at each impact**
and keeps the peak height constant at h_ref = 10 m with three controllers:
**deadbeat, sliding mode, model predictive control (MPC)** - in Simulink,
in MATLAB code and in C.

## How to use (one click)

1. Open MATLAB and go to this folder:
   `cd('~/Documents/RWU_2026-2027/Embedded computing simulation and Lab/bouncing-ball')`
2. Open `01_project/matlab/run_all.m` and press **Run** (or type `run_all`).
3. Wait a few minutes. Results:
   - all plots: `01_project/results/plots/*.png`
   - comparison table: `01_project/results/comparison_table.csv`
   - full log: `01_project/results/run_all_log.txt`
   - Simulink models: `01_project/simulink/bb_uncontrolled.slx`, `bb_controlled.slx`

Each step can also be run alone (open the script, press Run).

## Steps and files (01_project/matlab)

| Step | Script | What it does |
|---|---|---|
| 2 | `bb_uncontrolled_sweep.m` | Simulink model without control (MathWorks sldemo_bounce), e = 0.5 / 0.8 / 0.9 |
| 3 | `bb_map_uncontrolled.m` | Bounce-to-bounce model v(k+1) = e*v(k), h = v^2/(2g) |
| 4 | `bb_deadbeat.m` | Deadbeat control: ideal, actuator limit, wrong model |
| 5 | `bb_sliding_mode.m` | Discrete sliding mode (sign vs boundary layer + disturbance estimate) |
| 6 | `bb_mpc.m` | MPC: reference step with preview, weight R, model error |
| 7 | `bb_compare.m` | All controllers: nominal, model error, reference step, Monte Carlo (300 runs), time domain |
| 7b | `bb_simulink_controlled.m` | Builds `bb_controlled.slx` (MATLAB Function "Impact law") and compares Simulink with MATLAB |
| 8 | `bb_c_verify.m` | Builds the C code as MEX, calls it from MATLAB, checks C = MATLAB, measures run time |
| all | `run_all.m` | Runs everything, writes the log |

Shared functions: `bb_params.m` (all parameters), `bb_controller.m` (controllers),
`bb_mpc_core.m` (MPC solver), `bb_impact_ctrl.m` (Simulink version),
`bb_sim_map.m` (bounce map), `bb_sim_hybrid.m` (exact continuous-time simulation),
`bb_metrics.m`, `bb_plot_cases.m`, `bb_new_fig.m`, `bb_save_fig.m`.

## C code (01_project/c_code)

| File | Content |
|---|---|
| `bb_control.h/.c` | Controllers (deadbeat, SMC, MPC with projected-gradient QP), bounce simulation |
| `bb_sim_mex.c` | MEX gateway: `out = bb_sim_mex(ctrl_id, p)` callable from MATLAB |
| `bb_sim_main.c` | Stand-alone test program, writes `results/c_results.csv` |
| `Makefile` | `make run` in a terminal builds and runs the test program (gcc) |

## Main results (h_ref = 10 m, e_model = 0.8)

| Scenario | Deadbeat | SMC sign | SMC boundary layer + est. | MPC + est. |
|---|---|---|---|---|
| Nominal, \|u\| <= 3 m/s: settled after bounce | 2 | never (chattering) | 4 | 2 |
| Model error e_real = 0.7: final error | 1.74 m (8.26 m) | ~1.2 m (chattering) | 0.00 m | 0.00 m |
| Monte Carlo 300 runs: mean error | 1.24 m | 1.31 m | 0.15 m | 0.08 m |
| Monte Carlo: runs settled within +-0.3 m | 16 % | 25 % | 89 % | 99 % |

- Deadbeat is fastest (1 bounce) but only if the model is exact.
- Sliding mode with sign() is robust but chatters; boundary layer + disturbance estimate fixes it.
- MPC handles the actuator limit best and uses the reference preview (starts earlier).
- Simulink and MATLAB code give the same peaks (difference < 0.001 m).
- C (MEX) and MATLAB give identical results (difference 0); one MPC call takes ~15 us in C vs ~116 us in MATLAB.

## Folders

```
01_project/        code, models, results
  matlab/          MATLAB scripts and functions
  simulink/        Simulink models (.slx)
  c_code/          embedded C implementation
  results/plots/   all figures (PNG)
02_documentation/  theory notes, references, report drafts, presentation
03_submission/     only the files handed in (22.01.2027 preliminary, 28.02.2027 final)
```

## Deadlines
- Fri 22.01.2027: preliminary report + colloquium (EC.1-EC.5, in person)
- Sun 28.02.2027: final report + all working code

Planning document (approach and professor questions):
https://claude.ai/artifact/Jbrgsuyi5DAg9aiRddZc8h
