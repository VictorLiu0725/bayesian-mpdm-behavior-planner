# Bayesian MPDM v4.6 Multi-World Behavioral Planner (C++17 + Python + MATLAB, 6 Scenes)

[![C++17 OpenMP](https://img.shields.io/badge/C%2B%2B17%20OpenMP-2.61--10.98%20ms%2Fstep-00599C?style=for-the-badge&logo=cplusplus)](#verified-benchmarks)
[![Stress Benchmark](https://img.shields.io/badge/156%20Stress%20Runs-0%20Collisions-22c55e?style=for-the-badge)](#verified-benchmarks)
[![3-Lang Aligned](https://img.shields.io/badge/3--Lang-C%2B%2B17%20%7C%20NumPy%20%7C%20MATLAB-475569?style=for-the-badge)](#runtime-environment)
[![Source ZIP on Gumroad](https://img.shields.io/badge/Source%20ZIP-%2439%20on%20Gumroad-FF90E8?style=for-the-badge&logo=gumroad&logoColor=black)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)

> **Architecture, Benchmark & Pre-Purchase Evaluation Repository:** Zero-ROS engineering implementation of **Multi-Policy Decision Making (MPDM)** with windowed Bayesian intent filtering, bounded up-to-16 joint intent-world enumeration with explicit tail-mass accounting, 10-second physically feasible brake-to-stop verification, and urban traffic signals and crosswalk pedestrians across **Pure C++17 + OpenMP**, **Python Pure-NumPy**, and **Base MATLAB (0 paid toolboxes)**.

<p align="center">
  <img src="docs/media/mpdm_demo.gif" alt="Bayesian MPDM v4.6 6-Scene Closed-Loop Demo" width="900" />
</p>

## Quick Evaluation Summary

| Item | Details |
|---|---|
| **Full 1080p 6-Scene Replay** | [Watch all 6 scenes on YouTube (1080p)](https://youtu.be/M-TsAj308wU) |
| **Technical Write-Up** | [From POMDP 7-tuple to real-time MPDM (Blog Part 2)](https://victorliu0725.github.io/2026/12/29/from-pomdp-to-mpdm-four-engineering-compromises/) |
| **Verified Performance** | `2.61–10.98 ms/step` (C++17 5T OpenMP), `0` frames > 100 ms (`6,783` frames), **156/156 stress runs with 0 collisions** ([full table](#verified-benchmarks)) |
| **Runtime Environment** | Zero ROS, zero third-party C++ libraries, zero paid MATLAB toolboxes ([exact requirements](#runtime-environment)) |
| **Delivery Package** | `Bayesian_MPDM_v4_6_MultiWorld_3Lang_6Scenes_EN_v1.0.zip` — C++17 + Python + MATLAB full buildable source, CTest, 156-run stress harness & live GUI ([file layout](#whats-included)) |
| **License Scope** | Commercial Single-Seat License for individual R&D, internal prototyping, and benchmarking ([full terms](#license-scope)) |
| **Full Source Package** | **[Get Bayesian MPDM v4.6 Source ZIP on Gumroad (`$39` one-time, lifetime access)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)** |

---

## Architecture Highlights (Why v4.6 Exists)

Textbook MPDM implementations often assume deterministic single-trajectory neighbors, read ground-truth driver types directly, omit traffic lights and pedestrians, and fail under sensor dropouts or sudden lane cut-ins.

**Bayesian MPDM v4.6** addresses those gaps across three aligned language ports (all passing the same 40-column `verify_suite.py` check `6/6`) with **zero ROS dependencies** and **zero external C++ libraries**:

- **Windowed Bayesian Intent Filter (No Ground-Truth Peeking):** Infers ring `P(Cut-in)` from radial and heading-angle inward velocity, and intersection `P(Yield)` with distance-conditioned temperature decay using only observable poses and velocities.
- **Up to 16 Joint Worlds + Conservative Tail-Mass Accounting:** Expands multi-actor intent combinations up to 99% probability coverage; any unexpanded probability mass (`omitted_intent_mass`) is conservatively added to the collision risk upper bound.
- **10 s Closed-Loop Brake-Stop + Friction Circle + 4-Corner Road Bounds:** Every candidate appends a physically feasible braking tail (`|a_lat| <= 1.5 m/s^2`, `|j_lat| <= 3.0 m/s^3`, combined friction circle `<= 6.0 m/s^2`), exact 4-axis 2D OBB SAT + mid-step swept OBB checks, and 4-corner road boundary audits.
- **Six Hardened v4.6 Fixes:** Multi-second observation dropout arc extrapolation + no-LC fallback (`obs_age > 1.2 s`), stationary curb pedestrian departure rollout, closing-speed-aware dynamic relevance gating (`130 m / 105 m`), per-frame front-bumper red-light stop-line checking, straddle-stall `4.0 m/s` recovery, and high-speed rear-approacher RSS lane-change gating.

---

## Verified Benchmarks

### 6-Scene Closed-Loop Benchmark (`18/18` 3-Lang Runs + `156` Stress Runs)

| Scene | Scenario Description | Horizon / Progress | Exact SAT OBB MinGap | C++17 5T Mean Step | Collisions / Red Viol |
|---|---|---|---:|---:|---:|
| **S1** | 15-Veh Heterogeneous Ring (8 m Truck + 26 m/s Pursuer + Stop-Go Wave) | `210 s` (`3.08 laps`) | **`1.44 m`** | **`10.88 ms`** | **0 / -** |
| **S2** | 13-Veh Early Pinch + Smooth 2.5 s Cut-In | `180 s` (`3.09 laps`) | **`1.44 m`** | **`6.86 ms`** | **0 / -** |
| **S3** | 23-Agent Urban Ring + 3x Red 8s / Green 5s Signals & Crosswalk Peds | `240 s` (`2.43 laps`) | **`1.16 m`** | **`10.98 ms`** | **0 / 0** |
| **S4** | Unsignalized 4-Veh Unprotected Left Turn vs. Yielding Platoon | `15.9 s` | **`2.00 m`** | **`2.61 ms`** | **0 / -** |
| **S5** | Unsignalized 4-Veh Bidirectional Cross-Straight | `14.0 s` | **`7.58 m`** | **`3.31 ms`** | **0 / -** |
| **S6** | Unsignalized 5-Veh Four-Way High-Density Game | `18.4 s` | **`2.00 m`** | **`5.38 ms`** | **0 / -** |

- **Timing ceiling:** `0` frames > 100 ms across `6,783` C++17 frames (5-thread OpenMP, GCC Release).
- **156-Run Multi-Seed Stress Harness (6 Tiers):** Across `nominal`, `init_random`, `obs_perturbed`, `independent_traffic` (Gipps + MOBIL traffic simulator), `combined_stress`, and `combined_plus_ego_delay`, recorded **0 ego collisions, 0 road violations, 0 NPC/pedestrian collisions, and 26/26 red-light-clean S3 runs**.
- **Honest Capability Boundaries:** In-model brake-stop validation (`verified_in_model` / `risk_accepted`) relies on independent Bernoulli binary intent hypotheses and deterministic simulation dynamics. Empirical 0-collision results on the 156-run benchmark do not constitute a formal safety proof for arbitrary real-world traffic or hard-RTOS deployment.

<p align="center">
  <img src="docs/media/03_6Scenes_Overview_EN.png" alt="Bayesian MPDM v4.6 Six Interactive Ring and Intersection Scenarios" width="900" />
</p>

---

## Runtime Environment

| Language Port | Required Tools | Third-Party Dependencies | Tested OS |
|---|---|---|---|
| **C++17 Engine** | C++17 compiler with OpenMP (`g++` / `clang++` / `MSVC`) + `CMake >= 3.12` | **None** (zero third-party C++ libraries, zero ROS) | Linux, macOS, Windows |
| **Python Engine & Replay** | `Python >= 3.9` | `numpy`, `matplotlib`, `Pillow` (`ffmpeg` optional for MP4 export; no SciPy or ROS) | Linux, macOS, Windows |
| **MATLAB Engine** | Base `MATLAB R2018b+` | **None** (0 paid toolboxes, audited via `requiredFilesAndProducts`) | Linux, macOS, Windows |

---

## What Is Included

This public repository holds the architecture overview, benchmark results, and demo media. The downloadable package **`Bayesian_MPDM_v4_6_MultiWorld_3Lang_6Scenes_EN_v1.0.zip`** contains:

```text
Bayesian_MPDM_v4_6_MultiWorld_3Lang_6Scenes_EN_v1.0.zip
├── README.md                          # Quick-start commands for all 3 languages
├── 01_CPP17_MPDM_6Scenes/             # Pure C++17 + OpenMP source, CMakeLists.txt, CTest (2/2),
│                                      # 156-run 6-tier stress harness, zero-disk --stream GUI (./run_live.sh 3)
├── 02_Python_MPDM_6Scenes/            # Pure-NumPy modules (mpdm_geometry/models/planner/simulator.py),
│                                      # live GUI, 6-process batch runner, 4/4 unit tests
└── 03_MATLAB_MPDM_6Scenes/            # Base MATLAB port (0 toolboxes), JIT-optimized rollout kernel
                                       # (61-149 ms/step on rings), dark-theme Visualizer.m
```

---

## License Scope

The source package is licensed under a **Commercial Single-Seat License** (one-time purchase, lifetime access, no subscription):

- **Allowed:** Study, modify, and integrate the code into your personal, academic, thesis, or single-engineer internal commercial R&D prototypes and closed-loop benchmarks.
- **Not Allowed:** Redistributing, reselling, sharing, or publishing the paid source code publicly (in whole or as a competing template/course package).
- **Direct Support:** Reply to your Gumroad receipt email for build or environment setup help.

### Get the Full 3-Language Source Package

**[Download Bayesian MPDM v4.6 Source ZIP on Gumroad (`$39` one-time purchase)](https://gumroadalbert.gumroad.com/l/bayesian-mpdm-3lang)**

*Technical notes & related write-ups: [victorliu0725.github.io](https://victorliu0725.github.io/)*
