# `threehalves-swarm` Architecture

## 1. Single Source of Truth

All physical overrides, actuator limits, PD gains, stance targets, and Governor safety envelopes live in `config.yaml`.
Upstream assets in `../SatyressPublic` are strictly read-only.

Running `cargo xtask sim-plant` parses `config.yaml` and `../SatyressPublic/urdf/threehalves_v12.urdf` and generates:
- `target/plant/plant.urdf`: URDF with absolute mesh paths, realistic actuator effort/velocity limits, and optional hoof contact sphere geometry.
- `target/plant/plant.json`: Exact 30-joint actuated ordering, 4-joint mimic map, per-joint armature/damping/frictionloss/force limits, spawn pose, and solver step parameters.

`sim/plant_genesis.py` reads only `plant.urdf` and `plant.json` and holds zero hardcoded robot numbers.

## 2. Coordinate Frames & Canonical DOF Order

- World frame is **Z-up** (`world` → `base_link` → 34 child links).
- `base_link` symmetry plane is `y = -0.240 m` (left hips at `y = -0.1405 m`, right hips at `y = -0.3395 m`).
- Quaternions over IPC and Foxglove are **XYZW** (`[x, y, z, w]`). Genesis internally uses WXYZ and converts at the IPC boundary in `sim/plant_genesis.py`.
- Canonical actuated joint order (`NUM_ACTUATED = 30`):
  - `0..3`: `torso_pitch`, `torso_roll`, `torso_yaw`
  - `3..6`: `neck_roll`, `neck_pitch`, `head_yaw`
  - `6..9`: `FL_hip_roll`, `FL_hip_pitch`, `FL_knee`
  - `9..12`: `FR_hip_roll`, `FR_hip_pitch`, `FR_knee`
  - `12..15`: `RL_hip_roll`, `RL_hip_pitch`, `RL_knee`
  - `15..18`: `RR_hip_roll`, `RR_hip_pitch`, `RR_knee`
  - `18..24`: `L_shoulder_yaw`, `L_shoulder_pitch`, `L_shoulder_roll`, `L_elbow`, `L_wrist_pitch`, `L_wrist_yaw`
  - `24..30`: `R_shoulder_yaw`, `R_shoulder_pitch`, `R_shoulder_roll`, `R_elbow`, `R_wrist_pitch`, `R_wrist_yaw`
- Canonical mimic joint order (`NUM_MIMIC = 4`, driven by `torso_pitch`):
  - `0`: `torso_coupler = -1.4509 * torso_pitch`
  - `1`: `torso_lower_link = +1.2995 * torso_pitch`
  - `2`: `torso_actuator_rod = +0.3167 * torso_pitch`
  - `3`: `torso_actuator_housing = +0.7676 * torso_pitch`

## 3. Framed Binary IPC Contract (`src/plant/ipc.rs` ↔ `sim/plant_genesis.py`)

Transport: Unix domain stream socket (`SOCK_STREAM`), little-endian packed structs with a fixed 8-byte header:
- `magic: [u8; 4]` = `b"3H01"`
- `msg_type: u16` (`1 = PlantCommand`, `2 = PlantState`)
- `payload_len: u16`

### `PlantCommand` (Rust → Plant, `msg_type = 1`, payload = 616 bytes)
- `seq: u64` (8 B)
- `flags: u32` (4 B): bit 0 = `STEP`, bit 1 = `RESET`, bit 2 = `SHUTDOWN`
- `reserved: u32` (4 B)
- `q_ref: [f32; 30]` (120 B)
- `qd_ref: [f32; 30]` (120 B)
- `kp: [f32; 30]` (120 B)
- `kd: [f32; 30]` (120 B)
- `tau_ff: [f32; 30]` (120 B)

### `PlantState` (Plant → Rust, `msg_type = 2`, payload = 512 bytes)
- `seq: u64` (8 B)
- `sim_time_s: f64` (8 B)
- `base_pos: [f32; 3]` (12 B)
- `base_quat_xyzw: [f32; 4]` (16 B)
- `base_lin_vel: [f32; 3]` (12 B)
- `base_ang_vel: [f32; 3]` (12 B)
- `q: [f32; 30]` (120 B)
- `qd: [f32; 30]` (120 B)
- `tau_est: [f32; 30]` (120 B)
- `q_mimic: [f32; 4]` (16 B)
- `foot_contact: [u8; 4]` (4 B: FL, FR, RL, RR)
- `reserved: [u8; 4]` (4 B)
- `foot_grf: [[f32; 3]; 4]` (48 B: world-frame force vector per foot)
- `step_us: u32` (4 B: wall-clock microsecond duration of Genesis step)
- `status_flags: u32` (4 B)

Total `PlantState` payload: `8 + 8 + 12 + 16 + 12 + 12 + 120 + 120 + 120 + 16 + 4 + 4 + 48 + 4 + 4 = 508` bytes (+ 4 bytes pad = 512 bytes).

## 4. Control Law & Compile-Time Governor

- On each 500 Hz tick, the active `Stepper` produces a `StepperCommand` (30 MIT tuples).
- `Governor` exclusively owns the `PlantClient` transport handle. No stepper or caller can send to the plant directly.
- `Governor::step()` enforces:
  1. Finite-value check (NaN/Inf rejection).
  2. URDF joint position limits with soft cushion (`soft_limit_margin_rad`).
  3. Velocity, feedforward torque, and total MIT torque clamps against `config.yaml` actuator limits.
  4. Base tilt (`max_base_tilt_deg`), collapse height (`min_base_height_m`), and 4-bar mimic drift (`max_mimic_drift_deg`).
- On any safety trip, the Governor latches `SafeHold` (damped zero-velocity hold or zero-torque limp on collapse) and records the exact `TripReason` in telemetry.
- Zero heap allocations occur inside the 500 Hz control tick.

## 5. Telemetry & Visualization

- Lock-free single-producer ring/slot updates a 30 Hz telemetry snapshot (`Foxglove WS` on `:8765`, static URDF/meshes on `:8000`) and streams full-rate 500 Hz records over a bounded channel to an asynchronous MCAP disk writer thread.
- `/tf` uses standard `foxglove.FrameTransforms` protobuf (`world` → `base_link` → all 34 child links including the 4 mimic links).
- `/telemetry/state`, `/telemetry/joints`, `/telemetry/governor`, and `/telemetry/contacts` carry structured JSON telemetry.
