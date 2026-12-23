use nalgebra::{Isometry3, Quaternion, UnitQuaternion, Vector3};
use serde::Serialize;

use crate::config::Config;
use crate::model::{LegId, NUM_ACTUATED, RobotModel, quat_to_rpy};
use crate::plant::ipc::{PlantCommand, PlantState};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub enum StepperMode {
    Stand,
    // M1 slots: IdleAlive, PlayBow, TippyTaps, PranceTrot
}

pub trait Stepper {
    fn mode(&self) -> StepperMode;
    fn initial_q(&self) -> [f32; NUM_ACTUATED];
    /// Compute next tick command + base-frame CoM (zero heap allocations).
    fn tick(&mut self, state: &PlantState, dt_s: f64) -> (PlantCommand, Vector3<f64>);
}

/// Gravity-compensated, CoM-aware analytical standing posture controller.
pub struct StandStepper {
    model: RobotModel,
    nominal_q: [f64; NUM_ACTUATED],
    nominal_feet: [Vector3<f64>; 4],
    kp: [f32; NUM_ACTUATED],
    kd: [f32; NUM_ACTUATED],
    att_kp_roll: f64,
    att_kd_roll: f64,
    att_kp_pitch: f64,
    att_kd_pitch: f64,
    tfs_buf: Vec<Isometry3<f64>>,
}

impl StandStepper {
    pub fn new(model: &RobotModel, cfg: &Config) -> Result<Self, String> {
        let mut nominal_q = [0.0f64; NUM_ACTUATED];
        let mut nominal_feet = [Vector3::zeros(); 4];

        let target_z = -cfg.stand.body_height_m;
        let lat_bias = cfg.stand.hip_roll_outward_deg.to_radians().tan() * cfg.stand.body_height_m;

        for leg in LegId::ALL {
            let rest = model.legs[leg as usize].rest_foot_base;
            let lat_sign = match leg {
                LegId::FL | LegId::RL => 1.0,  // +y is outward left
                LegId::FR | LegId::RR => -1.0, // -y is outward right
            };
            // Shifting feet by (-com_x_shift, -com_y_shift) shifts base CoM by (+com_x_shift, +com_y_shift)
            let foot_des = Vector3::new(
                rest.x - cfg.stand.com_x_shift_m,
                rest.y + lat_sign * lat_bias - cfg.stand.com_y_shift_m,
                target_z,
            );
            let q_leg = model.leg_ik(leg, foot_des, Some([0.0, -0.15, 0.25]))?;
            let [i0, i1, i2] = leg.joint_indices();
            nominal_q[i0] = q_leg[0];
            nominal_q[i1] = q_leg[1];
            nominal_q[i2] = q_leg[2];
            nominal_feet[leg as usize] = foot_des;
        }

        let kp: [f32; NUM_ACTUATED] =
            std::array::from_fn(|i| model.actuated[i].actuator.kp as f32);
        let kd: [f32; NUM_ACTUATED] =
            std::array::from_fn(|i| model.actuated[i].actuator.kd as f32);

        Ok(Self {
            tfs_buf: vec![Isometry3::identity(); model.links.len()],
            model: model.clone(),
            nominal_q,
            nominal_feet,
            kp,
            kd,
            att_kp_roll: cfg.stand.attitude_kp_roll,
            att_kd_roll: cfg.stand.attitude_kd_roll,
            att_kp_pitch: cfg.stand.attitude_kp_pitch,
            att_kd_pitch: cfg.stand.attitude_kd_pitch,
        })
    }
}

impl Stepper for StandStepper {
    fn mode(&self) -> StepperMode {
        StepperMode::Stand
    }

    fn initial_q(&self) -> [f32; NUM_ACTUATED] {
        std::array::from_fn(|i| self.nominal_q[i] as f32)
    }

    fn tick(&mut self, state: &PlantState, _dt_s: f64) -> (PlantCommand, Vector3<f64>) {
        let uq = UnitQuaternion::from_quaternion(Quaternion::new(
            state.base_quat_xyzw[3] as f64,
            state.base_quat_xyzw[0] as f64,
            state.base_quat_xyzw[1] as f64,
            state.base_quat_xyzw[2] as f64,
        ));
        let (roll, pitch, _yaw) = quat_to_rpy(&uq);
        let wx = state.base_ang_vel[0] as f64;
        let wy = state.base_ang_vel[1] as f64;

        // Attitude correction: if pitching nose-down (+pitch), extend front legs (more negative z)
        // and shorten rear legs slightly; if rolling right (+roll), extend right legs.
        let dz_pitch = (self.att_kp_pitch * pitch + self.att_kd_pitch * wy).clamp(-0.03, 0.03);
        let dz_roll = (self.att_kp_roll * roll + self.att_kd_roll * wx).clamp(-0.025, 0.025);

        let mut q_des = self.nominal_q;
        for leg in LegId::ALL {
            let x_sign = match leg {
                LegId::FL | LegId::FR => 1.0,
                LegId::RL | LegId::RR => -1.0,
            };
            let y_sign = match leg {
                LegId::FL | LegId::RL => 1.0,
                LegId::FR | LegId::RR => -1.0,
            };
            // Positive pitch tilts +X down, so front legs need more downward reach (-z).
            // Positive roll tilts +Y up / -Y down, so right legs (-y) need more downward reach (-z).
            let dz = -x_sign * dz_pitch + y_sign * dz_roll;
            let mut foot = self.nominal_feet[leg as usize];
            foot.z += dz;
            let [i0, i1, i2] = leg.joint_indices();
            let hint = [self.nominal_q[i0], self.nominal_q[i1], self.nominal_q[i2]];
            if let Ok(q_leg) = self.model.leg_ik(leg, foot, Some(hint)) {
                q_des[i0] = q_leg[0];
                q_des[i1] = q_leg[1];
                q_des[i2] = q_leg[2];
            }
        }

        // Static gravity-compensated leg feedforward using zero-alloc scratch buffer
        let q_sensed: [f64; NUM_ACTUATED] = std::array::from_fn(|i| state.q[i] as f64);
        let (tau_ff, com_base) =
            self.model
                .static_stand_leg_feedforward_with_buf(&q_sensed, &uq, &mut self.tfs_buf);

        let mut cmd = PlantCommand::default();
        for i in 0..NUM_ACTUATED {
            cmd.q_ref[i] = q_des[i] as f32;
            cmd.qd_ref[i] = 0.0;
            cmd.kp[i] = self.kp[i];
            cmd.kd[i] = self.kd[i];
            cmd.tau_ff[i] = tau_ff[i] as f32;
        }
        (cmd, com_base)
    }
}
