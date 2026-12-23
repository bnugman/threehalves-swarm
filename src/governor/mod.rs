use nalgebra::{Quaternion, UnitQuaternion};
use serde::Serialize;

use crate::config::GovernorConfig;
use crate::model::{NUM_ACTUATED, NUM_MIMIC, RobotModel, quat_to_rpy};
use crate::plant::ipc::{
    CMD_FLAG_RESET, CMD_FLAG_SHUTDOWN, CMD_FLAG_STEP, PlantClient, PlantCommand, PlantState,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum TripReason {
    None,
    NonFiniteCommand,
    BaseTiltExceeded,
    BaseHeightCollapse,
    MimicDriftExceeded,
    ManualEstop,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct GovernorReport {
    pub tripped: bool,
    pub trip_reason: TripReason,
    pub clamped_joints: u32,
    pub max_mimic_drift_deg: f32,
    pub base_tilt_deg: f32,
}

impl Default for GovernorReport {
    fn default() -> Self {
        Self {
            tripped: false,
            trip_reason: TripReason::None,
            clamped_joints: 0,
            max_mimic_drift_deg: 0.0,
            base_tilt_deg: 0.0,
        }
    }
}

/// Pure, allocation-free safety evaluator.
#[derive(Debug, Clone)]
pub struct SafetyGate {
    soft_lower: [f32; NUM_ACTUATED],
    soft_upper: [f32; NUM_ACTUATED],
    max_effort: [f32; NUM_ACTUATED],
    max_vel: [f32; NUM_ACTUATED],
    safe_kd: [f32; NUM_ACTUATED],
    mimic_mult: [f32; NUM_MIMIC],
    mimic_off: [f32; NUM_MIMIC],
    max_tilt_rad: f32,
    min_height_m: f32,
    max_mimic_drift_rad: f32,
    max_cmd_step_rad: f32,
    tripped: bool,
    trip_reason: TripReason,
}

impl SafetyGate {
    pub fn new(model: &RobotModel, cfg: &GovernorConfig) -> Self {
        let mut soft_lower = [0.0f32; NUM_ACTUATED];
        let mut soft_upper = [0.0f32; NUM_ACTUATED];
        let mut max_effort = [0.0f32; NUM_ACTUATED];
        let mut max_vel = [0.0f32; NUM_ACTUATED];
        let mut safe_kd = [0.0f32; NUM_ACTUATED];

        for i in 0..NUM_ACTUATED {
            let j = &model.actuated[i];
            let span = (j.upper - j.lower).max(0.0);
            let margin = cfg.soft_limit_margin_rad.min(0.25 * span);
            soft_lower[i] = (j.lower + margin) as f32;
            soft_upper[i] = (j.upper - margin) as f32;
            max_effort[i] = (j.actuator.effort_nm * cfg.torque_limit_scale) as f32;
            max_vel[i] = (j.actuator.velocity_rad_s * cfg.velocity_limit_scale) as f32;
            safe_kd[i] = (j.actuator.kd * 0.5).max(1.0) as f32;
        }

        let mimic_mult = std::array::from_fn(|i| model.mimic_multipliers[i] as f32);
        let mimic_off = std::array::from_fn(|i| model.mimic_offsets[i] as f32);

        Self {
            soft_lower,
            soft_upper,
            max_effort,
            max_vel,
            safe_kd,
            mimic_mult,
            mimic_off,
            max_tilt_rad: (cfg.max_base_tilt_deg as f32).to_radians(),
            min_height_m: cfg.min_base_height_m as f32,
            max_mimic_drift_rad: (cfg.max_mimic_drift_deg as f32).to_radians(),
            max_cmd_step_rad: cfg.max_command_step_rad as f32,
            tripped: false,
            trip_reason: TripReason::None,
        }
    }

    pub fn estop(&mut self) {
        self.tripped = true;
        self.trip_reason = TripReason::ManualEstop;
    }

    pub fn clear_latch(&mut self) {
        self.tripped = false;
        self.trip_reason = TripReason::None;
    }

    pub fn is_tripped(&self) -> bool {
        self.tripped
    }

    pub fn trip_reason(&self) -> TripReason {
        self.trip_reason
    }

    /// Evaluate plant state and filter/clamp outgoing command. Zero heap allocations.
    pub fn evaluate(
        &mut self,
        state: &PlantState,
        raw_cmd: &PlantCommand,
    ) -> (PlantCommand, GovernorReport) {
        // 1. Inspect base attitude and height
        let q_wxyz = Quaternion::new(
            state.base_quat_xyzw[3] as f64,
            state.base_quat_xyzw[0] as f64,
            state.base_quat_xyzw[1] as f64,
            state.base_quat_xyzw[2] as f64,
        );
        let uq = UnitQuaternion::from_quaternion(q_wxyz);
        let (roll, pitch, _yaw) = quat_to_rpy(&uq);
        let tilt_rad = (roll.abs().max(pitch.abs())) as f32;

        // 2. Inspect 4-bar mimic drift against sensed torso_pitch (q[0])
        let torso_pitch = state.q[0];
        let mut max_mimic_drift = 0.0f32;
        for m in 0..NUM_MIMIC {
            let expected = self.mimic_mult[m] * torso_pitch + self.mimic_off[m];
            let err = (state.q_mimic[m] - expected).abs();
            if err > max_mimic_drift {
                max_mimic_drift = err;
            }
        }

        // 3. Check incoming command finiteness
        let finite_ok = (0..NUM_ACTUATED).all(|i| {
            raw_cmd.q_ref[i].is_finite()
                && raw_cmd.qd_ref[i].is_finite()
                && raw_cmd.kp[i].is_finite()
                && raw_cmd.kd[i].is_finite()
                && raw_cmd.tau_ff[i].is_finite()
                && raw_cmd.kp[i] >= 0.0
                && raw_cmd.kd[i] >= 0.0
        });

        // 4. Latch trips
        if !self.tripped {
            if !finite_ok {
                self.tripped = true;
                self.trip_reason = TripReason::NonFiniteCommand;
            } else if state.base_pos[2] < self.min_height_m {
                self.tripped = true;
                self.trip_reason = TripReason::BaseHeightCollapse;
            } else if tilt_rad > self.max_tilt_rad {
                self.tripped = true;
                self.trip_reason = TripReason::BaseTiltExceeded;
            } else if max_mimic_drift > self.max_mimic_drift_rad {
                self.tripped = true;
                self.trip_reason = TripReason::MimicDriftExceeded;
            }
        }

        let mut out = PlantCommand {
            seq: raw_cmd.seq,
            flags: CMD_FLAG_STEP,
            ..PlantCommand::default()
        };
        let mut clamped_joints = 0u32;

        if self.tripped {
            // Safe damped stop: hold current position with zero kp and gentle kd
            out.q_ref = state.q;
            out.qd_ref = [0.0; NUM_ACTUATED];
            out.kp = [0.0; NUM_ACTUATED];
            out.kd = self.safe_kd;
            out.tau_ff = [0.0; NUM_ACTUATED];
        } else {
            for i in 0..NUM_ACTUATED {
                let mut clamped = false;

                // Soft limit cushion
                let mut q_des = raw_cmd.q_ref[i];
                if q_des < self.soft_lower[i] {
                    q_des = self.soft_lower[i];
                    clamped = true;
                } else if q_des > self.soft_upper[i] {
                    q_des = self.soft_upper[i];
                    clamped = true;
                }

                // Per-tick reference step clamp around sensed position
                let lo_step = state.q[i] - self.max_cmd_step_rad;
                let hi_step = state.q[i] + self.max_cmd_step_rad;
                if q_des < lo_step {
                    q_des = lo_step;
                    clamped = true;
                } else if q_des > hi_step {
                    q_des = hi_step;
                    clamped = true;
                }

                let mut qd_des = raw_cmd.qd_ref[i];
                if qd_des.abs() > self.max_vel[i] {
                    qd_des = qd_des.clamp(-self.max_vel[i], self.max_vel[i]);
                    clamped = true;
                }

                let mut tau_ff = raw_cmd.tau_ff[i];
                if tau_ff.abs() > self.max_effort[i] {
                    tau_ff = tau_ff.clamp(-self.max_effort[i], self.max_effort[i]);
                    clamped = true;
                }

                out.q_ref[i] = q_des;
                out.qd_ref[i] = qd_des;
                out.kp[i] = raw_cmd.kp[i];
                out.kd[i] = raw_cmd.kd[i];
                out.tau_ff[i] = tau_ff;

                if clamped {
                    clamped_joints += 1;
                }
            }
        }

        let report = GovernorReport {
            tripped: self.tripped,
            trip_reason: self.trip_reason,
            clamped_joints,
            max_mimic_drift_deg: max_mimic_drift.to_degrees(),
            base_tilt_deg: tilt_rad.to_degrees(),
        };
        (out, report)
    }
}

/// Non-bypassable Governor owning the exclusive `PlantClient` transport handle.
pub struct Governor {
    gate: SafetyGate,
    client: PlantClient,
    last_state: PlantState,
    seq: u64,
}

impl Governor {
    pub fn new(model: &RobotModel, cfg: &GovernorConfig, mut client: PlantClient) -> Result<Self, String> {
        let initial_state = client.recv_state()?;
        Ok(Self {
            gate: SafetyGate::new(model, cfg),
            client,
            last_state: initial_state,
            seq: 0,
        })
    }

    pub fn last_state(&self) -> &PlantState {
        &self.last_state
    }

    pub fn estop(&mut self) {
        self.gate.estop();
    }

    pub fn is_tripped(&self) -> bool {
        self.gate.is_tripped()
    }

    pub fn reset(&mut self, q_init: [f32; NUM_ACTUATED]) -> Result<PlantState, String> {
        self.seq += 1;
        let mut cmd = PlantCommand::default();
        cmd.seq = self.seq;
        cmd.flags = CMD_FLAG_RESET;
        cmd.q_ref = q_init;
        let st = self.client.exchange(&cmd)?;
        self.last_state = st;
        self.gate.clear_latch();
        Ok(st)
    }

    /// Evaluate safety gate and step the plant by one tick. Zero heap allocations.
    pub fn step(
        &mut self,
        mut raw_cmd: PlantCommand,
    ) -> Result<(PlantState, PlantCommand, GovernorReport), String> {
        self.seq += 1;
        raw_cmd.seq = self.seq;
        let (safe_cmd, report) = self.gate.evaluate(&self.last_state, &raw_cmd);
        let next_state = self.client.exchange(&safe_cmd)?;
        self.last_state = next_state;
        Ok((next_state, safe_cmd, report))
    }

    pub fn shutdown(mut self) -> Result<(), String> {
        self.seq += 1;
        let mut cmd = PlantCommand::default();
        cmd.seq = self.seq;
        cmd.flags = CMD_FLAG_SHUTDOWN;
        let _ = self.client.exchange(&cmd);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config::Config;
    use std::path::PathBuf;

    fn make_gate() -> SafetyGate {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let cfg = Config::load(root.join("config.yaml")).unwrap();
        let model = RobotModel::load(&cfg, &root).unwrap();
        SafetyGate::new(&model, &cfg.governor)
    }

    #[test]
    fn clamps_joint_limits_and_torque() {
        let mut gate = make_gate();
        let state = PlantState::default();
        let mut cmd = PlantCommand::default();
        cmd.q_ref[0] = 10.0; // way past torso_pitch upper limit
        cmd.tau_ff[7] = 9999.0; // way past leg_hip_pitch effort
        let (safe, rep) = gate.evaluate(&state, &cmd);
        assert!(!rep.tripped);
        assert!(safe.q_ref[0] < 0.175);
        assert!(safe.tau_ff[7] <= 300.0 + 1e-3);
        assert!(rep.clamped_joints >= 2);
    }

    #[test]
    fn trips_on_nan_command() {
        let mut gate = make_gate();
        let state = PlantState::default();
        let mut cmd = PlantCommand::default();
        cmd.q_ref[3] = f32::NAN;
        let (safe, rep) = gate.evaluate(&state, &cmd);
        assert!(rep.tripped);
        assert_eq!(rep.trip_reason, TripReason::NonFiniteCommand);
        assert_eq!(safe.kp, [0.0; NUM_ACTUATED]);
    }

    #[test]
    fn trips_on_tilt_and_latches() {
        let mut gate = make_gate();
        let mut state = PlantState::default();
        // 45 deg roll (> 30 deg limit)
        let q = UnitQuaternion::from_euler_angles(45.0_f64.to_radians(), 0.0, 0.0);
        state.base_quat_xyzw = [q.i as f32, q.j as f32, q.k as f32, q.w as f32];
        let cmd = PlantCommand::default();
        let (_safe, rep) = gate.evaluate(&state, &cmd);
        assert!(rep.tripped);
        assert_eq!(rep.trip_reason, TripReason::BaseTiltExceeded);

        // Even when state recovers, latch stays tripped until explicit clear_latch
        let healthy = PlantState::default();
        let (_safe2, rep2) = gate.evaluate(&healthy, &cmd);
        assert!(rep2.tripped);
        gate.clear_latch();
        let (_safe3, rep3) = gate.evaluate(&healthy, &cmd);
        assert!(!rep3.tripped);
    }

    #[test]
    fn trips_on_mimic_drift() {
        let mut gate = make_gate();
        let mut state = PlantState::default();
        state.q[0] = 0.0;
        state.q_mimic[0] = 0.2; // ~11.5 deg drift (> 2.5 deg limit)
        let (_safe, rep) = gate.evaluate(&state, &PlantCommand::default());
        assert!(rep.tripped);
        assert_eq!(rep.trip_reason, TripReason::MimicDriftExceeded);
    }

    #[test]
    fn trips_on_height_collapse() {
        let mut gate = make_gate();
        let mut state = PlantState::default();
        state.base_pos[2] = 0.20;
        let (_safe, rep) = gate.evaluate(&state, &PlantCommand::default());
        assert!(rep.tripped);
        assert_eq!(rep.trip_reason, TripReason::BaseHeightCollapse);
    }
}
