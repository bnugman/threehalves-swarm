# `threehalves-swarm` — Architecture, Reference & Milestone Plan

> **Handoff note for the Linux CUDA session:** Read this file first to pick up seamlessly with zero re-discovery. Do not modify upstream asset files in `SatyressPublic` (`urdf/`, `*.blend`, `*.glb`, `README.md`, `LICENSE.txt`); build all code in the sibling repository `../threehalves-swarm`.

---

## 0. Context & Decisions Already Locked

- **Upstream asset repo:** `SatyressPublic` (commit `7be5524`, `https://github.com/SatyressRobotics/Public.git`, CC BY-NC-SA 4.0).
  - **Audit complete (2026-12-22):** All files—including both Zstandard-compressed `.blend` files (`threehalves_v12_beige.blend`, `threehalves_v12_black.blend`), `threehalves_v12.glb`, `urdf/threehalves_v12.urdf`, all 33 visual OBJ/MTL pairs, all 33 collision STLs, `screenshot.PNG`, `LICENSE.txt`, and `.git/`—were inspected. Zero embedded scripts (`TX`), zero scripted drivers (only 4 `DRIVER_TYPE_AVERAGE` Leg-IK influence drivers), zero hidden payloads.
- **Project spirit & PR angle:** Continue in the good-humored satirical spirit of Satyress Robotics ("satire" in the name) with a light-hearted, practical PR showcase—contrasting the viral "doomsday horned robot" panic with playful, expressive gaits (play bow, jaunty prance, tippy-taps, curious head tilts) and mundane/practical wrist-mounted props.
- **Engineering standard:** Match `../rebot` (`AGENT.md`, `CLAUDE.md`, `ARCHITECTURE.md`):
  - Single source of truth for model/config (`config.yaml` → exported `plant.urdf` + `plant.json`).
  - Strict separation between controller, safety Governor, sim plant, and read-only telemetry/viz surfaces.
  - Zero allocations in the 500 Hz control loop; lock-free telemetry reducer to 30 Hz Foxglove + full-rate MCAP.
  - Automation via `cargo xtask` (no throwaway shell glue); `z-up` visualization everywhere; tests pin real physical/safety invariants.
- **Locked stack & repo choices:**
  - **New sibling repo:** `../threehalves-swarm`
  - **Controller / Runtime:** **Rust** (edition 2024, `cargo xtask`, 500 Hz control loop, Governor, Orchestrator, Steppers, MCAP recorder, Foxglove WebSocket).
  - **Sim / Renderer:** **Python (`uv`, Python 3.12/3.13)** on a **Linux NVIDIA CUDA** machine running **Genesis** (`genesis-world` 1.6.x+) as the primary physics plant and **Genesis Nyx** (`gs-nyx`) as the GPU path-traced PR renderer.
  - **Dev vs. PR viz split:** Use **Genesis headless + MCAP + Foxglove** for fast engineering iteration and debugging; use **Nyx (`gs-nyx`)** to deterministically path-trace approved MCAP recordings into PR video.

---

## 1. Repository Layout (`../threehalves-swarm`)

```text
threehalves-swarm/
├── Cargo.toml                 # Rust crate: threehalves-swarm, xtask, ctl, log tools
├── config.yaml                # Single source of truth: actuator limits, PD gains, stance, gaits, safety
├── ARCHITECTURE.md            # Control law, frames, IPC wire contract
├── PLAN.md                    # Move/copy this plan here once repo is initialized
├── src/
│   ├── lib.rs
│   ├── main.rs                # Runtime: 500 Hz control loop, Governor, Orchestrator, MCAP, Foxglove WS
│   ├── xtask.rs               # Automation: sim-plant, sim-smoke, viz, nyx-render
│   ├── ctl.rs / ctl_client.rs # Command channel (mode/gait switch, velocity cmd, gesture trigger, e-stop)
│   ├── model/                 # Single robot model (URDF loader, FK, CoM, 3-DOF leg IK, 4-bar mimic map)
│   ├── plant/                 # Framed Unix-socket IPC client + PlantExport (plant.urdf / plant.json)
│   ├── governor/              # Non-bypassable safety gate (limits, torque, tilt/fall, mimic drift)
│   ├── gait/                  # Steppers: Stand, IdleAlive, PlayBow, PranceTrot, TippyTaps, Choreo
│   ├── telemetry/             # Lock-free 500 Hz -> 30 Hz reducer, MCAP writer, Foxglove WS (z-up)
│   └── tui.rs                 # Read-only Ratatui console + intent dispatch
├── sim/                       # Python Genesis + Nyx plant (uv, Python 3.12/3.13 + CUDA PyTorch)
│   ├── pyproject.toml
│   ├── plant_genesis.py       # Headless/viewer Genesis plant obeying exported plant.urdf + plant.json
│   └── render_nyx.py          # Deterministic Nyx (gs-nyx) path-tracer driven from MCAP replay
├── foxglove/                  # z-up Foxglove layout (3D URDF, CoM vs support polygon, torques, contacts)
└── tests/                     # Kinematics, dynamics, Governor, and sim-smoke invariant tests
```

---

## 2. System Architecture & Process Boundary

```mermaid
flowchart LR
    subgraph UX["UX & Control Surfaces (Read-Only Telemetry)"]
        TUI["Ratatui TUI"]
        CTL["CLI / Gamepad"]
        FG["Foxglove WS (30 Hz, z-up)"]
    end

    subgraph RUST["Rust Runtime (Single-Clock 500 Hz Loop)"]
        ORCH["Orchestrator (Mode/Gait State Machine)"]
        STEP["Active Stepper (Stand / PlayBow / Prance / Choreo)"]
        GOV["Governor (Non-Bypassable Safety Gate)"]
        REC["Lock-Free Ring -> MCAP Recorder & Aggregator"]
    end

    subgraph PY["Python Sim & Render (Linux CUDA, uv)"]
        GEN["Genesis Plant (500 Hz rigid-body + contacts)"]
        NYX["Nyx Renderer (gs-nyx path tracer, offline/camera)"]
    end

    TUI --> ORCH
    CTL --> ORCH
    ORCH --> STEP
    STEP --> GOV
    GOV <-->|"Framed Binary IPC (Unix socket)"| GEN
    GOV --> REC
    REC --> FG
    REC -->|"Deterministic MCAP Replay"| NYX
```

### Key Architectural Contracts
1. **Single Source of Truth (`cargo xtask sim-plant`):**
   - Reads `config.yaml` and upstream `../SatyressPublic/urdf/threehalves_v12.urdf`.
   - Writes `target/plant/plant.urdf` (absolute mesh paths, realistic actuator effort/velocity overrides, optional primitive hoof contact spheres/capsules) and `target/plant/plant.json` (gains, armature, friction, spawn height/pose, joint index order).
   - `sim/plant_genesis.py` keeps **zero hardcoded robot numbers**.
2. **Framed Binary IPC (`src/plant/` ↔ `sim/plant_genesis.py`):**
   - Lockstep (for deterministic tests/smoke) or wall-clock 500 Hz over a Unix domain socket (`/tmp/threehalves-swarm-<tag>.sock`).
   - `PlantState` (Plant → Rust): `sim_time_s`, floating-base `pos[3]`, `quat_xyzw[4]`, `lin_vel[3]`, `ang_vel[3]`, 30 actuated `q[30]`, `qd[30]`, `tau_est[30]`, 4 mimic `q_mimic[4]`, 4 foot contact flags + `grf[4][3]`.
   - `PlantCommand` (Rust → Plant): 30 actuated MIT-style commands `(q_ref, qd_ref, kp, kd, tau_ff)` + `flags` (step / reset / shutdown).
   - Keeping this interface clean lets us drop in a ~80-line MuJoCo cross-check plant if Genesis contact dynamics ever look suspect.
3. **Compile-Time Governor (`src/governor/`):**
   - Exclusively owns the plant transport handle; no stepper can bypass `Governor::evaluate()`.
   - Enforces URDF collision-sweep joint limits (with soft cushion), velocity/torque clamps, **mimic-joint drift monitor** (`|q_mimic - mult * q_torso_pitch| < threshold`), and base tilt/fall detection.
   - Zero heap allocations on the 500 Hz tick path.

---

## 3. Verified Threehalves V12 URDF Reference

All figures below were measured directly from `urdf/threehalves_v12.urdf` and `urdf/meshes/visual/*.obj`:

### Mass, Geometry & Critical Gotchas
- **Total modeled mass:** **`121.77 kg`** (`base_link`: 50.40 kg incl. 15.9 kg battery; 4 legs: 4 × 10.54 kg = 42.16 kg; torso linkage + roll/yaw: 16.70 kg; neck + head: 2.74 kg; 2 arms: 9.77 kg).
- **Rest-pose dimensions (`q = 0`):**
  - Hooves lowest point: **`z = -0.898 m`** in `base_link` frame → spawn `base_link` at **`z ≈ 0.905 m`**.
  - Horn tips highest point: `z = +1.107 m` in `base_link` frame → **2.005 m (~6'7") total standing height**.
- **Symmetry plane:** **`y = -0.240 m`** in `base_link` frame (NOT `y = 0`!).
  - Left hips at `y = -0.1405 m`, Right hips at `y = -0.3395 m`.
  - Rest hooves: `FL (+0.503, -0.069, -0.898)`, `FR (+0.503, -0.411, -0.898)`, `RL (-0.504, -0.069, -0.898)`, `RR (-0.504, -0.411, -0.898)`.
- **Stance footprint:** `1.006 m` long × **`0.342 m` wide** (~3:1 narrow track). Consider a modest outward `hip_roll` stance bias (+5°–8°) for lateral roll margin during dynamic gaits.
- **Forward CoM bias:** Whole-body CoM at `q = 0` is **`(x = +0.108, y = -0.238, z = +0.020)`** → **~61% front / 39% rear** static load (~74 kg front, ~48 kg rear). Torso/arms/head (~29.2 kg) sit directly over the front hips (`x = +0.415 m`), so upper-body gestures must couple with lower-body CoM compensation.
- **Placeholder actuator limits:** Every joint in the URDF has `effort="50" velocity="10"`. **Must override in `config.yaml` / `plant.urdf`**—front hip pitch/knee peak torques during diagonal trot need ~150–300 N·m (neck/wrists ~15–40 N·m).
- **Leg kinematics:**
  - `hip_roll` → `hip_pitch` origin: `xyz = (+0.124646, ~0, ±0.055872)` (in hip-roll frame).
  - `hip_pitch` → `knee` origin: `xyz = (±0.0147, +0.403212, ±0.117559)` → planar upper-leg length **`L1 = 0.4200 m`** (3D `0.4203 m`).
  - Lower leg (`knee` → hoof sole): `~0.50 m` (verify exact vector in `model/` FK unit tests against visual/collision mesh bottom vertex).
- **Hoof collision meshes:** `*_lower_leg_0.stl` are single ~700-triangle convex hulls. Test raw hulls in M0 first; support a `config.yaml` toggle in `sim-plant` to substitute/augment sole contact with clean sphere/capsule primitives if hull contact chatters.

### Exact DOF Table (30 Actuated + 4 Mimic + 2 Fixed = 36 Joints)

| Group | Index | Joint Name | Limits (deg) | Notes |
|---|---:|---|---|---|
| **Torso (3)** | 0 | `torso_pitch` | `[-12.0, +10.0]` | Drives 4-bar crank (+4.7°..-5.8° torso pitch) |
| | 1 | `torso_roll` | `[-35.5, +35.5]` | |
| | 2 | `torso_yaw` | `[-180.0, +180.0]` | |
| **Head (3)** | 3 | `neck_roll` | `[-22.0, +22.0]` | |
| | 4 | `neck_pitch` | `[-27.5, +28.5]` | |
| | 5 | `head_yaw` | `[-180.0, +180.0]` | |
| **FL Leg (3)** | 6 | `FL_hip_roll` | `[-21.5, +85.0]` | Outward abduction is `+` |
| | 7 | `FL_hip_pitch` | `[-142.5, +46.5]` | |
| | 8 | `FL_knee` | `[-12.5, +95.5]` | |
| **FR Leg (3)** | 9 | `FR_hip_roll` | `[-85.0, +21.5]` | Outward abduction is `-` |
| | 10 | `FR_hip_pitch` | `[-142.5, +46.5]` | |
| | 11 | `FR_knee` | `[-12.5, +95.5]` | |
| **RL Leg (3)** | 12 | `RL_hip_roll` | `[-30.5, +21.5]` | |
| | 13 | `RL_hip_pitch` | `[-112.0, +17.5]` | |
| | 14 | `RL_knee` | `[-12.5, +95.5]` | |
| **RR Leg (3)** | 15 | `RR_hip_roll` | `[-21.5, +30.5]` | |
| | 16 | `RR_hip_pitch` | `[-112.0, +17.5]` | |
| | 17 | `RR_knee` | `[-12.5, +95.5]` | |
| **L Arm (6)** | 18 | `L_shoulder_yaw` | `[-17.0, +25.5]` | |
| | 19 | `L_shoulder_pitch` | `[-134.5, +31.0]` | |
| | 20 | `L_shoulder_roll` | `[-3.0, +36.0]` | (`L_upper_arm_roll` is `fixed`) |
| | 21 | `L_elbow` | `[-98.5, +62.0]` | |
| | 22 | `L_wrist_pitch` | `[-20.0, +20.0]` | |
| | 23 | `L_wrist_yaw` | `[-20.0, +20.0]` | Quick-connect tool mount |
| **R Arm (6)** | 24 | `R_shoulder_yaw` | `[-23.0, +17.5]` | |
| | 25 | `R_shoulder_pitch` | `[-40.0, +134.5]` | |
| | 26 | `R_shoulder_roll` | `[-3.0, +36.0]` | (`R_upper_arm_roll` is `fixed`) |
| | 27 | `R_elbow` | `[-62.0, +98.5]` | |
| | 28 | `R_wrist_pitch` | `[-20.0, +20.0]` | |
| | 29 | `R_wrist_yaw` | `[-20.0, +20.0]` | Quick-connect tool mount |

- **4 Mimic Joints (driven by `torso_pitch`):**
  - `torso_coupler = -1.4509 * torso_pitch`
  - `torso_lower_link = +1.2995 * torso_pitch`
  - `torso_actuator_rod = +0.3167 * torso_pitch`
  - `torso_actuator_housing = +0.7676 * torso_pitch`
- **2 Fixed Joints:** `L_upper_arm_roll`, `R_upper_arm_roll`.

---

## 4. Playful Gait & Choreography Driver

1. **Balance, Posture & Leg IK (`src/model/`, `src/gait/`):**
   - Analytical 3-DOF leg IK + FK with round-trip unit tests (`< 0.1 mm` error across workspace, verifying all 4 legs' exact URDF axis signs).
   - Gravity-compensated / CoM-aware `Stand` posture controller (`height`, `roll`, `pitch`, `x/y` CoM shift around `y = -0.240 m`).
   - Phase-coupled CPG foot trajectory generator (cycloid/quintic lift, zero-velocity touchdown, Raibert foothold placement, lateral CoM sway timed to support phases).
   - Jerk-limited S-curve / Ruckig mode transitions so switching behaviors never spikes torque.
2. **Playful Gait Catalog:**
   - `IdleAlive`: subtle torso breathing, curious `neck_roll` + `head_yaw` camera tracking.
   - `PlayBow`: front legs crouched low, hindquarters high, inquisitive upward head tilt, springy return to stand.
   - `PranceTrot`: diagonal high-step trot with cheerful bounce, torso counter-yaw, stabilized head/horns.
   - `TippyTaps` / `HappySway`: alternating light front-hoof taps + side-to-side weight shift + arm wave.
3. **Practical / Satirical PR Props (M2):**
   - Lightweight visual props attached to `L_hand`/`R_hand` quick-connect mounts in Genesis/Nyx (e.g., watering can, tea tray, feather duster, bouquet).

---

## 5. Phased Milestones & Measurable Gates

| Milestone | Scope | Exit Gate |
|---|---|---|
| **M0: Plant Bring-Up & Sanity** | Initialize `../threehalves-swarm`, `config.yaml`, `cargo xtask sim-plant`, `sim/plant_genesis.py`, Unix-socket IPC, Governor, MCAP + Foxglove (`z-up`), FK/IK unit tests. | • `cargo test --release` passes FK/IK (`< 0.1 mm`) & CoM checks.<br>• Spawns at `z ≈ 0.905 m` and holds `Stand` for **10 s**: base drift `< 2 cm`, roll/pitch `< 2°`, mimic drift `< 1°`, zero Governor trips.<br>• MCAP opens cleanly in Foxglove with `z-up` 3D URDF + telemetry plots. |
| **M1: Playful Gaits & Upper-Body Coupling** | Analytical gait generator + CoM shift compensation + smooth mode transitions (`IdleAlive`, `PlayBow`, `TippyTaps`, `PranceTrot`). | • `cargo xtask sim-smoke` passes all 4 behaviors headless with zero falls, self-collisions, or torque saturation.<br>• `PranceTrot` travels **≥ 3 m** forward and turns cleanly.<br>• Audit reports CoM margin, peak joint torques, and contact duty factor. |
| **M2: Nyx PR Render Pipeline** | Deterministic MCAP → `gs-nyx` renderer (`cargo xtask nyx-render`), black & beige material presets, HDRI studio/outdoor lighting, camera tracking, optional wrist props. | • Single `cargo xtask nyx-render` produces a 1080p 30–60 fps MP4 of a choreographed sequence (`IdleAlive` → `PlayBow` → `PranceTrot` → wave) confirmed on NVIDIA CUDA/EGL path tracing (no Mesa/CPU fallback). |
| **M3 (Optional): Dynamic / RL Gaits** | Genesis GPU-batched RL policy (galloping, rearing, rough terrain, push recovery) or live gamepad choreography. | • Plugs into the same Governor + MCAP + Nyx pipeline. |

---

## 6. Seamless Kickoff on the Linux CUDA Machine (Session 1 Runbook)

1. **Check host prerequisites:**
   - `nvidia-smi` and verify NVIDIA EGL (`libEGL_nvidia.so.0` present, not falling back to Mesa).
   - Verify `rustc`/`cargo` (edition 2024), `uv`, Python 3.12 or 3.13, and that `../SatyressPublic` is checked out alongside where `../threehalves-swarm` will live.
2. **Create the sibling repo:**
   - `mkdir -p ../threehalves-swarm && cd ../threehalves-swarm && git init`
   - Copy this `PLAN.md` into `../threehalves-swarm/PLAN.md` (and remove/keep `SatyressPublic` clean as desired).
3. **Bootstrap Genesis + Nyx in `sim/` via `uv`:**
   - Pin Python 3.12 or 3.13 in `sim/pyproject.toml`, install CUDA PyTorch + `genesis-world` (1.6.x+) + `gs-nyx`.
   - Run a 1-second headless smoke test loading `../SatyressPublic/urdf/threehalves_v12.urdf` in Genesis (verifying `<mimic>` constraint parsing and CUDA/Nyx camera frame output) **before** building the full IPC loop.
4. **Execute M0:**
   - Build `src/model/` + unit tests → `cargo xtask sim-plant` → IPC + `Governor` + `Stand` stepper + MCAP/Foxglove → pass M0 10 s standing gate.

---

## 7. Append-Only Log

- **2026-12-22 (macOS prep):** Audited `SatyressPublic` (`7be5524`) including decompressed `.blend` files, `.glb`, URDF, OBJ/MTL/STL meshes, PNG, and git metadata—all clean. Reviewed `../rebot` engineering standards. Computed exact Threehalves V12 FK/CoM/DOF tables. Locked architecture (`../threehalves-swarm`, Rust 500 Hz controller + Governor + `cargo xtask` + MCAP/Foxglove ↔ Python `uv` Genesis/Nyx plant) and emitted this handoff `PLAN.md`. Next step: switch to Linux CUDA machine and execute Section 6 → M0.
