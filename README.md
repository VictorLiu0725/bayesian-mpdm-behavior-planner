# Bayesian MPDM v4.6 Multi-World Behavioral Planner (C++17 + Python + MATLAB, 6 Scenes)

[![Full 3-Lang Source on Gumroad](https://img.shields.io/badge/Gumroad-3--Lang%20Source%20%2439%20Launch-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)
[![C++17 OpenMP](https://img.shields.io/badge/C%2B%2B17%20OpenMP-2.61--10.98%20ms%2Fstep-00599C?style=for-the-badge&logo=cplusplus)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)
[![Stress Benchmark](https://img.shields.io/badge/156%20Stress%20Runs-0%20Collisions-22c55e?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)
[![Free ROS 2 Debug Skill](https://img.shields.io/badge/Free%20%240%2B-ROS%202%20Autonomy%20Debug%20Skill-10b981?style=for-the-badge)](https://gumroadalbert.gumroad.com/l/autonomy-debug)

> **Architecture & Benchmark Repository:** Zero-ROS engineering implementation of **Multi-Policy Decision Making (MPDM)** with windowed Bayesian intent filtering, bounded up-to-16 joint intent-world enumeration with explicit tail-mass accounting, 10-second physically feasible brake-to-stop verification, and urban traffic signals and pedestrians across **Pure C++17 + OpenMP**, **Python Pure-NumPy**, and **Base MATLAB (0 paid toolboxes)**. Complete buildable source is available on [Gumroad (Launch price: `$39`)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang).

<p align="center">
  <img src="docs/media/mpdm_demo.gif" alt="Bayesian MPDM v4.6 6-Scene Closed-Loop Demo" width="900" />
</p>

> **Full 1080p 6-Scene Replay:** [Watch on YouTube](https://youtu.be/M-TsAj308wU) · **3-Lang Source Package:** [Gumroad (`$39` Launch Price)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)

---

## Why v4.6 Exists

Many textbook Multi-Policy Decision Making (MPDM) scripts assume single-trajectory deterministic neighbors, read ground-truth opponent speeds or driver types directly, skip urban traffic lights and crosswalk pedestrians, and fail under multi-frame observation dropouts or aggressive lane cut-ins.

**Bayesian MPDM v4.6** removes those shortcuts across three aligned implementations (all passing the same 40-column `verify_suite.py` check 6/6) with **zero ROS dependencies** and **zero third-party C++ libraries**:

- **Windowed Bayesian Intent Filter (No Ground-Truth Peeking):** Infers ring `P(Cut-in)` from radial and heading-angle inward velocity, and intersection `P(Yield)` with distance-conditioned temperature decay using only observable poses and velocities.
- **Up to 16 Joint Worlds + Conservative Tail-Mass Accounting:** Expands multi-actor intent combinations up to 99% probability coverage; any unexpanded probability mass (`omitted_intent_mass`) is conservatively added to the collision risk upper bound.
- **10 s Closed-Loop Brake-Stop + Friction Circle + 4-Corner Road Bounds:** Every candidate appends a physically feasible braking tail (`|a_lat| <= 1.5 m/s^2`, `|j_lat| <= 3.0 m/s^3`, combined friction circle `<= 6.0 m/s^2`), exact 4-axis 2D OBB SAT + mid-step swept OBB checks, and 4-corner road boundary audits.
- **Six Hardened v4.6 Fixes:** Multi-second observation dropout arc extrapolation + no-LC fallback (`obs_age > 1.2 s`), stationary curb pedestrian departure rollout, closing-speed-aware dynamic relevance gating (`130 m / 105 m`), per-frame front-bumper red-light stop-line checking, straddle-stall `4.0 m/s` recovery, and high-speed rear-approacher RSS lane-change gating.

---

## Verified 6-Scene Closed-Loop Benchmark (18/18 3-Lang Runs + 156 Stress Runs)

| Scene | Scenario Description | Horizon / Progress | Exact SAT OBB MinGap | C++17 5T Mean Step | Collisions / Red Viol |
|---|---|---|---:|---:|---:|
| **S1** | 15-Veh Heterogeneous Ring (8 m Truck + 26 m/s Pursuer + Stop-Go Wave) | `210 s` (`3.08 laps`) | **`1.44 m`** | **`10.88 ms`** | **0 / —** |
| **S2** | 13-Veh Early Pinch + Smooth 2.5 s Cut-In | `180 s` (`3.09 laps`) | **`1.44 m`** | **`6.86 ms`** | **0 / —** |
| **S3** | 23-Agent Urban Ring + 3× Red 8s / Green 5s Signals & Crosswalk Peds | `240 s` (`2.43 laps`) | **`1.16 m`** | **`10.98 ms`** | **0 / 0** |
| **S4** | Unsignalized 4-Veh Unprotected Left Turn vs. Yielding Platoon | `15.9 s` | **`2.00 m`** | **`2.61 ms`** | **0 / —** |
| **S5** | Unsignalized 4-Veh Bidirectional Cross-Straight | `14.0 s` | **`7.58 m`** | **`3.31 ms`** | **0 / —** |
| **S6** | Unsignalized 5-Veh Four-Way High-Density Game | `18.4 s` | **`2.00 m`** | **`5.38 ms`** | **0 / —** |

- **Timing ceiling:** `0` frames > 100 ms across `6,783` C++17 frames (5-thread OpenMP, GCC Release).
- **156-Run Multi-Seed Stress Harness (6 Tiers):** Across `nominal`, `init_random`, `obs_perturbed`, `independent_traffic` (Gipps + MOBIL traffic simulator), `combined_stress`, and `combined_plus_ego_delay`, recorded **0 ego collisions, 0 road violations, 0 NPC/pedestrian collisions, and 26/26 red-light-clean S3 runs**.
- **Honest Capability Boundaries:** In-model brake-stop validation (`verified_in_model` / `risk_accepted`) relies on independent Bernoulli binary intent hypotheses and deterministic simulation dynamics. Empirical 0-collision results on the 156-run benchmark do not constitute a formal safety proof for arbitrary real-world traffic or hard-RTOS deployment.

### All 6 Interactive Scenarios Overview

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="Bayesian MPDM v4.6 Six Interactive Ring and Intersection Scenarios" width="900" />
</p>

---

## Package Layout (Included in the Source ZIP)

- `01_CPP17_MPDM_6Scenes/` : Pure C++17 + OpenMP (zero third-party C++ libraries), CMake build, CTest (2/2), 156-run 6-tier stress harness, and zero-disk `--stream` live GUI (`./run_live.sh 3`).
- `02_Python_MPDM_6Scenes/` : Python Pure-NumPy (`mpdm_geometry.py`, `mpdm_models.py`, `mpdm_planner.py`, `mpdm_simulator.py`), live GUI, 6-process parallel batch runner, and 4/4 unit tests.
- `03_MATLAB_MPDM_6Scenes/` : Base MATLAB (0 paid toolboxes, audited via `requiredFilesAndProducts`), matching dark-theme `Visualizer.m` with live `P(Cut)` / `P(Yield)` bars and red/green countdowns, plus a JIT-optimized rollout kernel (`61–149 ms/step` on ring scenes).

## Get the Complete 3-Language Source Package

- **[Download Bayesian MPDM v4.6 C++17 + Python + MATLAB Source ZIP (Launch price: `$39`, Commercial Single-Seat License)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)**
- **Technical Write-Ups:** [Engineering Blog (Behavioral Planning Series: FSM/MPC -> POMDP -> MPDM -> EUDM)](https://victorliu0725.github.io/)

---

## Related Autonomous Driving & Robotics Projects

| Project | Summary | Links |
|---|---|---|
| **Bayesian EUDM v2.0 (3-Lang, 6 Scenes)** | DCP-Tree + Multi-Corridor CFB 8-World, `0.53–1.88 ms/step`, `0.000000 m` 3-lang parity | [GitHub](https://github.com/VictorLiu0725/eudm-ros-free-behavior-planner) · [Source ($39)](https://gumroadalbert.gumroad.com/l/eudm-behavior-planner-3lang) |
| **Belief-Space K-Level MCTS v2.0 (C++17)** | Zero-dep C++17 discrete game planner, `P_coll <= 1%` + CVaR, 20 CTest gates, `60/60` strict 0 coll | [GitHub](https://github.com/VictorLiu0725/belief-klevel-mcts-autonomous-driving) · [Source ($29)](https://gumroadalbert.gumroad.com/l/belief-klevel-mcts-v2-cpp17) |
| **Contingency AL-iLQGames v2.0 (C++17)** | Zero-Eigen coupled Feedback Nash + 0.5 s shared-prefix tree, `60/60` strict 0 coll | [GitHub](https://github.com/VictorLiu0725/gamecilqr-autonomous-driving) · [Source ($39)](https://gumroadalbert.gumroad.com/l/gamecilqr-cpp17) |
| **PNC-Diag MCP (OSS + Pro)** | Offline ROS 2 `.mcap`/`.db3` root-cause diagnosis & CI KPI gates (`uvx pnc-diag-mcp`) | [GitHub OSS](https://github.com/VictorLiu0725/pnc-diag-mcp) · [Pro ($39)](https://gumroadalbert.gumroad.com/l/pnc-diag-pro) |
| **Autonomy Debug (Agent Skill)** | **FREE (`$0+` PWYW)** 73-file evidence-gated ROS 2 debugging workflow for AI coding agents | [Free Download ($0+)](https://gumroadalbert.gumroad.com/l/autonomy-debug) |
| **3D Spatiotemporal DP + AL-iLQR** | 5-State RK4 (`7.71e-10`), `<= 0.5 mm` stop-line accuracy, >200 Hz 3-Lang | [GitHub](https://github.com/VictorLiu0725/spatiotemporal-dp-al-ilqr-benchmark) · [Source ($39)](https://gumroadalbert.gumroad.com/l/dp-al-ilqr-3lang) |
| **Vehicle Dynamics MPC & Tube-MPC** | Zero-OSQP `2.2 us/step` C++17, `-81.5%` wet+crosswind RMS + 12 Progressive MPC Labs | [GitHub](https://github.com/VictorLiu0725/vehicle-dynamics-tube-mpc-cpp17) · [Source ($39)](https://gumroadalbert.gumroad.com/l/vehicle-tube-mpc-cpp17) |
