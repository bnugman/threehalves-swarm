use serde::{Deserialize, Serialize};
use std::path::{Path, PathBuf};

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct Config {
    pub robot: RobotConfig,
    pub sim: SimConfig,
    pub actuators: ActuatorGroupsConfig,
    pub stand: StandConfig,
    pub governor: GovernorConfig,
    pub runtime: RuntimeConfig,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct RobotConfig {
    pub urdf_path: String,
    pub symmetry_y: f64,
    pub hoof_sole_local: HoofSoleConfig,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct HoofSoleConfig {
    #[serde(rename = "FL")]
    pub fl: [f64; 3],
    #[serde(rename = "FR")]
    pub fr: [f64; 3],
    #[serde(rename = "RL")]
    pub rl: [f64; 3],
    #[serde(rename = "RR")]
    pub rr: [f64; 3],
}

impl HoofSoleConfig {
    pub fn as_array(&self) -> [[f64; 3]; 4] {
        [self.fl, self.fr, self.rl, self.rr]
    }
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct SimConfig {
    pub dt_s: f64,
    pub substeps: u32,
    pub spawn_pos: [f64; 3],
    pub ground_friction: f64,
    pub hoof_contact_sphere_radius: f64,
    pub default_armature: f64,
    pub default_damping: f64,
    pub default_frictionloss: f64,
}

#[derive(Debug, Clone, Copy, Deserialize, Serialize)]
pub struct ActuatorGroup {
    pub effort_nm: f64,
    pub velocity_rad_s: f64,
    pub kp: f64,
    pub kd: f64,
    pub armature: f64,
    pub damping: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct ActuatorGroupsConfig {
    pub torso_pitch: ActuatorGroup,
    pub torso_roll_yaw: ActuatorGroup,
    pub head: ActuatorGroup,
    pub leg_hip_roll: ActuatorGroup,
    pub leg_hip_pitch: ActuatorGroup,
    pub leg_knee: ActuatorGroup,
    pub arm_shoulder: ActuatorGroup,
    pub arm_elbow: ActuatorGroup,
    pub arm_wrist: ActuatorGroup,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct StandConfig {
    pub body_height_m: f64,
    pub hip_roll_outward_deg: f64,
    pub com_x_shift_m: f64,
    pub com_y_shift_m: f64,
    pub attitude_kp_roll: f64,
    pub attitude_kd_roll: f64,
    pub attitude_kp_pitch: f64,
    pub attitude_kd_pitch: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct GovernorConfig {
    pub soft_limit_margin_rad: f64,
    pub max_base_tilt_deg: f64,
    pub min_base_height_m: f64,
    pub max_mimic_drift_deg: f64,
    pub velocity_limit_scale: f64,
    pub torque_limit_scale: f64,
    pub max_command_step_rad: f64,
}

#[derive(Debug, Clone, Deserialize, Serialize)]
pub struct RuntimeConfig {
    pub control_hz: u32,
    pub foxglove_hz: u32,
    pub foxglove_ws_port: u16,
    pub asset_http_port: u16,
    pub ctl_socket: String,
    pub plant_socket: String,
    pub recordings_dir: String,
}

impl Config {
    pub fn load(path: impl AsRef<Path>) -> Result<Self, String> {
        let p = path.as_ref();
        let text = std::fs::read_to_string(p)
            .map_err(|e| format!("failed to read config {}: {e}", p.display()))?;
        serde_yaml::from_str(&text)
            .map_err(|e| format!("failed to parse config {}: {e}", p.display()))
    }

    pub fn resolved_urdf_path(&self, config_dir: &Path) -> PathBuf {
        let p = Path::new(&self.robot.urdf_path);
        if p.is_absolute() {
            p.to_path_buf()
        } else {
            config_dir.join(p)
        }
    }

    /// Map canonical actuated joint index (0..30) to its actuator group parameters.
    pub fn actuator_for_joint(&self, idx: usize) -> ActuatorGroup {
        match idx {
            0 => self.actuators.torso_pitch,
            1 | 2 => self.actuators.torso_roll_yaw,
            3..=5 => self.actuators.head,
            6 | 9 | 12 | 15 => self.actuators.leg_hip_roll,
            7 | 10 | 13 | 16 => self.actuators.leg_hip_pitch,
            8 | 11 | 14 | 17 => self.actuators.leg_knee,
            18..=20 | 24..=26 => self.actuators.arm_shoulder,
            21 | 27 => self.actuators.arm_elbow,
            22 | 23 | 28 | 29 => self.actuators.arm_wrist,
            _ => panic!("invalid actuated joint index {idx}"),
        }
    }
}
