use nalgebra::{Isometry3, Matrix3, Point3, Rotation3, Translation3, UnitQuaternion, Vector3};
use std::collections::HashMap;
use std::path::Path;

use crate::config::{ActuatorGroup, Config};

pub const NUM_ACTUATED: usize = 30;
pub const NUM_MIMIC: usize = 4;
pub const NUM_LEGS: usize = 4;

/// Canonical order of all 30 actuated joints (matches PLAN.md & ARCHITECTURE.md).
pub const ACTUATED_JOINT_NAMES: [&str; NUM_ACTUATED] = [
    // Torso (0..3)
    "torso_pitch",
    "torso_roll",
    "torso_yaw",
    // Head (3..6)
    "neck_roll",
    "neck_pitch",
    "head_yaw",
    // FL leg (6..9)
    "FL_hip_roll",
    "FL_hip_pitch",
    "FL_knee",
    // FR leg (9..12)
    "FR_hip_roll",
    "FR_hip_pitch",
    "FR_knee",
    // RL leg (12..15)
    "RL_hip_roll",
    "RL_hip_pitch",
    "RL_knee",
    // RR leg (15..18)
    "RR_hip_roll",
    "RR_hip_pitch",
    "RR_knee",
    // Left arm (18..24)
    "L_shoulder_yaw",
    "L_shoulder_pitch",
    "L_shoulder_roll",
    "L_elbow",
    "L_wrist_pitch",
    "L_wrist_yaw",
    // Right arm (24..30)
    "R_shoulder_yaw",
    "R_shoulder_pitch",
    "R_shoulder_roll",
    "R_elbow",
    "R_wrist_pitch",
    "R_wrist_yaw",
];

/// Canonical order of the 4 mimic joints driven by `torso_pitch` (index 0).
pub const MIMIC_JOINT_SPECS: [(&str, f64, f64); NUM_MIMIC] = [
    ("torso_coupler", -1.4509, 0.0),
    ("torso_lower_link", 1.2995, 0.0),
    ("torso_actuator_rod", 0.3167, 0.0),
    ("torso_actuator_housing", 0.7676, 0.0),
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LegId {
    FL = 0,
    FR = 1,
    RL = 2,
    RR = 3,
}

impl LegId {
    pub const ALL: [LegId; 4] = [LegId::FL, LegId::FR, LegId::RL, LegId::RR];

    pub fn name(self) -> &'static str {
        match self {
            LegId::FL => "FL",
            LegId::FR => "FR",
            LegId::RL => "RL",
            LegId::RR => "RR",
        }
    }

    pub fn lower_leg_link(self) -> &'static str {
        match self {
            LegId::FL => "FL_lower_leg",
            LegId::FR => "FR_lower_leg",
            LegId::RL => "RL_lower_leg",
            LegId::RR => "RR_lower_leg",
        }
    }

    /// Actuated indices `[hip_roll, hip_pitch, knee]` for this leg.
    pub fn joint_indices(self) -> [usize; 3] {
        let base = 6 + (self as usize) * 3;
        [base, base + 1, base + 2]
    }
}

#[derive(Debug, Clone)]
pub struct LinkSpec {
    pub name: String,
    pub mass: f64,
    pub com_local: Vector3<f64>,
    pub parent_joint: Option<usize>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JointDrive {
    Actuated(usize),
    Mimic { driver: usize, mimic_idx: usize },
    Fixed,
}

#[derive(Debug, Clone)]
pub struct TreeJoint {
    pub name: String,
    pub parent_link: usize,
    pub child_link: usize,
    pub origin: Isometry3<f64>,
    pub axis: Vector3<f64>,
    pub lower: f64,
    pub upper: f64,
    pub drive: JointDrive,
    pub mimic_multiplier: f64,
    pub mimic_offset: f64,
}

#[derive(Debug, Clone)]
pub struct ActuatedJointSpec {
    pub index: usize,
    pub name: String,
    pub lower: f64,
    pub upper: f64,
    pub actuator: ActuatorGroup,
    pub tree_joint_idx: usize,
}

#[derive(Debug, Clone)]
pub struct LegKinematics {
    pub id: LegId,
    pub joint_indices: [usize; 3],
    pub t_base_to_hip_roll0: Isometry3<f64>,
    pub t_hip_roll_to_hip_pitch0: Isometry3<f64>,
    pub t_hip_pitch_to_knee0: Isometry3<f64>,
    pub foot_in_lower_leg: Vector3<f64>,
    /// Sign of knee +X axis relative to hip_pitch +X axis (+1.0 or -1.0).
    pub knee_axis_sign: f64,
    /// Constant lateral offset along hip_roll_assembly +Z independent of (q_pitch, q_knee).
    pub d_lat: f64,
    pub limits: [(f64, f64); 3],
    /// Rest (q=0) hoof position in base_link frame.
    pub rest_foot_base: Vector3<f64>,
}

#[derive(Debug, Clone)]
pub struct RobotModel {
    pub name: String,
    pub links: Vec<LinkSpec>,
    pub link_index: HashMap<String, usize>,
    /// Topologically sorted tree joints (parent always precedes child).
    pub joints: Vec<TreeJoint>,
    pub actuated: [ActuatedJointSpec; NUM_ACTUATED],
    pub mimic_multipliers: [f64; NUM_MIMIC],
    pub mimic_offsets: [f64; NUM_MIMIC],
    pub legs: [LegKinematics; NUM_LEGS],
    pub total_mass: f64,
    pub symmetry_y: f64,
}

fn urdf_origin_to_iso(origin: &urdf_rs::Pose) -> Isometry3<f64> {
    let t = Translation3::new(origin.xyz[0], origin.xyz[1], origin.xyz[2]);
    let r = UnitQuaternion::from_euler_angles(origin.rpy[0], origin.rpy[1], origin.rpy[2]);
    Isometry3::from_parts(t, r)
}

impl RobotModel {
    pub fn load(config: &Config, config_dir: &Path) -> Result<Self, String> {
        let urdf_path = config.resolved_urdf_path(config_dir);
        let urdf = urdf_rs::read_file(&urdf_path)
            .map_err(|e| format!("failed to parse URDF {}: {e}", urdf_path.display()))?;

        // Build links map
        let mut links = Vec::with_capacity(urdf.links.len());
        let mut link_index = HashMap::with_capacity(urdf.links.len());
        let mut total_mass = 0.0;
        for (i, l) in urdf.links.iter().enumerate() {
            let mass = l.inertial.mass.value;
            let com = l.inertial.origin.xyz;
            total_mass += mass;
            links.push(LinkSpec {
                name: l.name.clone(),
                mass,
                com_local: Vector3::new(com[0], com[1], com[2]),
                parent_joint: None,
            });
            link_index.insert(l.name.clone(), i);
        }

        // Lookup tables for canonical actuated & mimic joints
        let actuated_map: HashMap<&str, usize> = ACTUATED_JOINT_NAMES
            .iter()
            .enumerate()
            .map(|(i, &n)| (n, i))
            .collect();
        let mimic_map: HashMap<&str, (usize, f64, f64)> = MIMIC_JOINT_SPECS
            .iter()
            .enumerate()
            .map(|(i, &(n, m, o))| (n, (i, m, o)))
            .collect();

        // Parse joints in raw URDF order first
        let mut raw_joints = Vec::with_capacity(urdf.joints.len());
        for j in &urdf.joints {
            let parent_link = *link_index
                .get(&j.parent.link)
                .ok_or_else(|| format!("unknown parent link {}", j.parent.link))?;
            let child_link = *link_index
                .get(&j.child.link)
                .ok_or_else(|| format!("unknown child link {}", j.child.link))?;
            let origin = urdf_origin_to_iso(&j.origin);
            let axis_raw = Vector3::new(j.axis.xyz[0], j.axis.xyz[1], j.axis.xyz[2]);
            let axis = if axis_raw.norm() > 1e-9 {
                axis_raw.normalize()
            } else {
                Vector3::x()
            };

            let (drive, mimic_multiplier, mimic_offset) =
                if let Some(&act_idx) = actuated_map.get(j.name.as_str()) {
                    (JointDrive::Actuated(act_idx), 0.0, 0.0)
                } else if let Some(&(mimic_idx, mult, off)) = mimic_map.get(j.name.as_str()) {
                    // Cross-check against URDF mimic tag if present
                    let (m, o) = if let Some(ref mim) = j.mimic {
                        (mim.multiplier.unwrap_or(mult), mim.offset.unwrap_or(off))
                    } else {
                        (mult, off)
                    };
                    (
                        JointDrive::Mimic {
                            driver: 0, // torso_pitch
                            mimic_idx,
                        },
                        m,
                        o,
                    )
                } else if matches!(j.joint_type, urdf_rs::JointType::Fixed) {
                    (JointDrive::Fixed, 0.0, 0.0)
                } else {
                    return Err(format!("unexpected non-fixed joint '{}' in URDF", j.name));
                };

            raw_joints.push(TreeJoint {
                name: j.name.clone(),
                parent_link,
                child_link,
                origin,
                axis,
                lower: j.limit.lower,
                upper: j.limit.upper,
                drive,
                mimic_multiplier,
                mimic_offset,
            });
        }

        // Topologically sort joints from base_link
        let base_idx = *link_index
            .get("base_link")
            .ok_or_else(|| "URDF missing base_link".to_string())?;
        let mut visited = vec![false; links.len()];
        visited[base_idx] = true;
        let mut joints = Vec::with_capacity(raw_joints.len());
        let mut used = vec![false; raw_joints.len()];
        while joints.len() < raw_joints.len() {
            let mut progressed = false;
            for (i, rj) in raw_joints.iter().enumerate() {
                if !used[i] && visited[rj.parent_link] {
                    used[i] = true;
                    visited[rj.child_link] = true;
                    let tj_idx = joints.len();
                    links[rj.child_link].parent_joint = Some(tj_idx);
                    joints.push(rj.clone());
                    progressed = true;
                }
            }
            if !progressed {
                return Err("URDF kinematic tree is disconnected or cyclic".to_string());
            }
        }

        // Populate canonical actuated specs
        let mut act_opt: [Option<ActuatedJointSpec>; NUM_ACTUATED] = std::array::from_fn(|_| None);
        let mut mimic_multipliers = [0.0; NUM_MIMIC];
        let mut mimic_offsets = [0.0; NUM_MIMIC];
        for (tj_idx, tj) in joints.iter().enumerate() {
            match tj.drive {
                JointDrive::Actuated(idx) => {
                    act_opt[idx] = Some(ActuatedJointSpec {
                        index: idx,
                        name: tj.name.clone(),
                        lower: tj.lower,
                        upper: tj.upper,
                        actuator: config.actuator_for_joint(idx),
                        tree_joint_idx: tj_idx,
                    });
                }
                JointDrive::Mimic { mimic_idx, .. } => {
                    mimic_multipliers[mimic_idx] = tj.mimic_multiplier;
                    mimic_offsets[mimic_idx] = tj.mimic_offset;
                }
                JointDrive::Fixed => {}
            }
        }
        let actuated: [ActuatedJointSpec; NUM_ACTUATED] = std::array::from_fn(|i| {
            act_opt[i]
                .take()
                .unwrap_or_else(|| panic!("missing actuated joint {}", ACTUATED_JOINT_NAMES[i]))
        });

        // Build per-leg analytical kinematics
        let hoof_soles = config.robot.hoof_sole_local.as_array();
        let legs: [LegKinematics; NUM_LEGS] = std::array::from_fn(|li| {
            let id = LegId::ALL[li];
            let [i_roll, i_pitch, i_knee] = id.joint_indices();
            let j_roll = &joints[actuated[i_roll].tree_joint_idx];
            let j_pitch = &joints[actuated[i_pitch].tree_joint_idx];
            let j_knee = &joints[actuated[i_knee].tree_joint_idx];

            let foot_in_lower_leg = Vector3::from(hoof_soles[li]);

            // Check knee +X axis direction in hip_pitch frame (expected +1 or -1)
            let knee_x_in_upper = j_knee.origin.rotation * Vector3::x();
            let knee_axis_sign = if knee_x_in_upper.x >= 0.0 { 1.0 } else { -1.0 };

            // Exact lateral offset along hip_roll_assembly +Z:
            // Since hip_pitch has rpy=(0, -pi/2, 0), upper_leg +X aligns with hip_roll_assembly +Z.
            // Let's compute directly via rotations to be invariant to small numerical rpy noise!
            let p_upper_x_in_h = j_pitch.origin.rotation * Vector3::x();
            let p_lower_x_in_h =
                j_pitch.origin.rotation * j_knee.origin.rotation * Vector3::x();
            // Foot position in hip_roll_assembly frame at q_pitch=0, q_knee=0:
            let foot_in_h0 = j_pitch.origin
                * (j_knee.origin * Point3::from(foot_in_lower_leg));
            // Verify p_upper_x_in_h is aligned with +Z of hip_roll_assembly
            debug_assert!(
                p_upper_x_in_h.z.abs() > 0.9999 && p_lower_x_in_h.z.abs() > 0.9999,
                "unexpected leg axis orientation for {:?}: {:?} {:?}",
                id,
                p_upper_x_in_h,
                p_lower_x_in_h
            );
            let d_lat = foot_in_h0.z;

            let rest_foot_base = (j_roll.origin * foot_in_h0).coords;

            LegKinematics {
                id,
                joint_indices: [i_roll, i_pitch, i_knee],
                t_base_to_hip_roll0: j_roll.origin,
                t_hip_roll_to_hip_pitch0: j_pitch.origin,
                t_hip_pitch_to_knee0: j_knee.origin,
                foot_in_lower_leg,
                knee_axis_sign,
                d_lat,
                limits: [
                    (actuated[i_roll].lower, actuated[i_roll].upper),
                    (actuated[i_pitch].lower, actuated[i_pitch].upper),
                    (actuated[i_knee].lower, actuated[i_knee].upper),
                ],
                rest_foot_base,
            }
        });

        Ok(Self {
            name: urdf.name,
            links,
            link_index,
            joints,
            actuated,
            mimic_multipliers,
            mimic_offsets,
            legs,
            total_mass,
            symmetry_y: config.robot.symmetry_y,
        })
    }

    /// Compute expected mimic joint positions from `torso_pitch` (`q_act[0]`).
    #[inline]
    pub fn expected_mimics(&self, torso_pitch: f64) -> [f64; NUM_MIMIC] {
        std::array::from_fn(|i| self.mimic_multipliers[i] * torso_pitch + self.mimic_offsets[i])
    }

    /// Compute transforms of every link in `base_link` frame.
    /// Writes into caller-provided `out` slice (length == `self.links.len()`) for zero-alloc use.
    pub fn link_transforms_in_base(
        &self,
        q_act: &[f64; NUM_ACTUATED],
        out: &mut [Isometry3<f64>],
    ) {
        assert_eq!(out.len(), self.links.len());
        let base_idx = self.link_index["base_link"];
        out[base_idx] = Isometry3::identity();

        for j in &self.joints {
            let q = match j.drive {
                JointDrive::Actuated(idx) => q_act[idx],
                JointDrive::Mimic { driver, .. } => {
                    j.mimic_multiplier * q_act[driver] + j.mimic_offset
                }
                JointDrive::Fixed => 0.0,
            };
            let rot = if q == 0.0 {
                UnitQuaternion::identity()
            } else {
                UnitQuaternion::from_axis_angle(&nalgebra::Unit::new_unchecked(j.axis), q)
            };
            let local_tf = j.origin * Isometry3::from_parts(Translation3::identity(), rot);
            out[j.child_link] = out[j.parent_link] * local_tf;
        }
    }

    /// Compute local parent->child transform for every tree joint (used by Foxglove `/tf`).
    pub fn joint_local_transforms(
        &self,
        q_act: &[f64; NUM_ACTUATED],
        q_mimic_override: Option<&[f64; NUM_MIMIC]>,
        out: &mut [Isometry3<f64>],
    ) {
        assert_eq!(out.len(), self.joints.len());
        for (i, j) in self.joints.iter().enumerate() {
            let q = match j.drive {
                JointDrive::Actuated(idx) => q_act[idx],
                JointDrive::Mimic { driver, mimic_idx } => {
                    if let Some(m) = q_mimic_override {
                        m[mimic_idx]
                    } else {
                        j.mimic_multiplier * q_act[driver] + j.mimic_offset
                    }
                }
                JointDrive::Fixed => 0.0,
            };
            let rot = if q == 0.0 {
                UnitQuaternion::identity()
            } else {
                UnitQuaternion::from_axis_angle(&nalgebra::Unit::new_unchecked(j.axis), q)
            };
            out[i] = j.origin * Isometry3::from_parts(Translation3::identity(), rot);
        }
    }

    /// Zero-allocation whole-body Center of Mass in `base_link` frame using caller-provided scratch buffer.
    pub fn whole_body_com_in_base_with_buf(
        &self,
        q_act: &[f64; NUM_ACTUATED],
        tfs_buf: &mut [Isometry3<f64>],
    ) -> Vector3<f64> {
        self.link_transforms_in_base(q_act, tfs_buf);
        let mut weighted = Vector3::zeros();
        for (i, l) in self.links.iter().enumerate() {
            let com_b = tfs_buf[i] * Point3::from(l.com_local);
            weighted += com_b.coords * l.mass;
        }
        weighted / self.total_mass
    }

    /// Compute whole-body Center of Mass in `base_link` frame.
    pub fn whole_body_com_in_base(&self, q_act: &[f64; NUM_ACTUATED]) -> Vector3<f64> {
        let mut tfs = vec![Isometry3::identity(); self.links.len()];
        self.whole_body_com_in_base_with_buf(q_act, &mut tfs)
    }

    /// Exact forward kinematics for one leg: returns hoof sole position in `base_link` frame.
    #[inline]
    pub fn leg_fk(&self, leg: LegId, q_leg: [f64; 3]) -> Vector3<f64> {
        let lk = &self.legs[leg as usize];
        let r_roll = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), q_leg[0]);
        let r_pitch = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), q_leg[1]);
        let r_knee = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), q_leg[2]);

        let t_roll = lk.t_base_to_hip_roll0
            * Isometry3::from_parts(Translation3::identity(), r_roll);
        let t_pitch = t_roll
            * lk.t_hip_roll_to_hip_pitch0
            * Isometry3::from_parts(Translation3::identity(), r_pitch);
        let t_knee = t_pitch
            * lk.t_hip_pitch_to_knee0
            * Isometry3::from_parts(Translation3::identity(), r_knee);

        (t_knee * Point3::from(lk.foot_in_lower_leg)).coords
    }

    /// Exact closed-form analytical 3-DOF leg IK: maps desired hoof sole position in `base_link`
    /// frame to `[q_hip_roll, q_hip_pitch, q_knee]`.
    ///
    /// Uses `q_hint` (if provided) to pick the closest branch when both knee-bend branches lie
    /// within URDF limits; otherwise picks the in-limits branch closest to `[0, 0, 0]`.
    pub fn leg_ik(
        &self,
        leg: LegId,
        foot_base: Vector3<f64>,
        q_hint: Option<[f64; 3]>,
    ) -> Result<[f64; 3], String> {
        let lk = &self.legs[leg as usize];

        // Step 1: Transform target into hip_roll zero-frame H0 (before q_roll rotation about +X).
        let p_h0 = (lk.t_base_to_hip_roll0.inverse() * Point3::from(foot_base)).coords;
        let r_yz = p_h0.y.hypot(p_h0.z);
        if r_yz < lk.d_lat.abs() + 1e-9 {
            return Err(format!(
                "{} IK unreachable: r_yz={:.4} < |d_lat|={:.4}",
                leg.name(),
                r_yz,
                lk.d_lat.abs()
            ));
        }

        // Solve -sin(q_roll)*p_h0.y + cos(q_roll)*p_h0.z = d_lat with p_H.y > 0 (foot below hip)
        let phi = p_h0.z.atan2(p_h0.y);
        let alpha = (lk.d_lat / r_yz).clamp(-1.0, 1.0).asin();
        let q_roll = wrap_angle(phi - alpha);

        // Rotate p_h0 into hip_roll_assembly frame H
        let r_roll_inv = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), -q_roll);
        let p_h = r_roll_inv * p_h0;

        // Step 2: Transform p_h into hip_pitch zero-frame P0 (before q_pitch about +X).
        let p_p0 = (lk.t_hip_roll_to_hip_pitch0.inverse() * Point3::from(p_h)).coords;

        // Planar 2-link vectors in P0's (y, z) plane:
        // Link 1: knee origin in upper_leg frame
        let u_y = lk.t_hip_pitch_to_knee0.translation.y;
        let u_z = lk.t_hip_pitch_to_knee0.translation.z;
        let l1 = u_y.hypot(u_z);
        let a1 = u_z.atan2(u_y);

        // Link 2: foot_in_lower_leg rotated by knee fixed origin (at q_knee = 0) into upper_leg frame
        let v0_3d = lk.t_hip_pitch_to_knee0.rotation * lk.foot_in_lower_leg;
        let v_y = v0_3d.y;
        let v_z = v0_3d.z;
        let l2 = v_y.hypot(v_z);
        let a2 = v_z.atan2(v_y);

        let target_r2 = p_p0.y * p_p0.y + p_p0.z * p_p0.z;
        let target_r = target_r2.sqrt();
        let cos_delta_raw = (target_r2 - l1 * l1 - l2 * l2) / (2.0 * l1 * l2);
        if cos_delta_raw < -1.0 - 1e-6 || cos_delta_raw > 1.0 + 1e-6 {
            return Err(format!(
                "{} IK unreachable: r={:.4} outside [{:.4}, {:.4}]",
                leg.name(),
                target_r,
                (l1 - l2).abs(),
                l1 + l2
            ));
        }
        let cos_delta = cos_delta_raw.clamp(-1.0, 1.0);
        let abs_delta = cos_delta.acos();

        // Evaluate both branches: delta = +abs_delta and delta = -abs_delta
        // Recall: delta = (knee_axis_sign * q_knee + a2) - a1
        let target_theta = p_p0.z.atan2(p_p0.y);
        let hint = q_hint.unwrap_or([0.0, 0.0, 0.0]);

        let mut best_in_limits: Option<([f64; 3], f64)> = None;
        let mut best_any: Option<([f64; 3], f64)> = None;

        for sign in [1.0_f64, -1.0_f64] {
            let delta = sign * abs_delta;
            let q_knee = wrap_angle((delta + a1 - a2) * lk.knee_axis_sign);

            // Resultant vector in upper_leg frame at (q_pitch=0, q_knee)
            let wy = l1 * a1.cos() + l2 * (a1 + delta).cos();
            let wz = l1 * a1.sin() + l2 * (a1 + delta).sin();
            let q_pitch = wrap_angle(target_theta - wz.atan2(wy));

            let cand = [q_roll, q_pitch, q_knee];
            let cost = (cand[0] - hint[0]).powi(2)
                + (cand[1] - hint[1]).powi(2)
                + (cand[2] - hint[2]).powi(2);

            let in_limits = (0..3).all(|k| {
                let (lo, hi) = lk.limits[k];
                cand[k] >= lo - 1e-6 && cand[k] <= hi + 1e-6
            });

            if in_limits {
                if best_in_limits.is_none_or(|(_, c)| cost < c) {
                    best_in_limits = Some((cand, cost));
                }
            }
            if best_any.is_none_or(|(_, c)| cost < c) {
                best_any = Some((cand, cost));
            }
        }

        if let Some((sol, _)) = best_in_limits {
            Ok(sol)
        } else if let Some((sol, _)) = best_any {
            Err(format!(
                "{} IK violates joint limits: q={:?} limits={:?}",
                leg.name(),
                sol,
                lk.limits
            ))
        } else {
            Err(format!("{} IK failed to find branch", leg.name()))
        }
    }

    /// Compute the 3x3 analytical geometric Jacobian J_leg = d(p_foot_base) / d(q_leg)
    /// for a single leg (used for gravity-compensated stance feedforward torques `tau = -J^T * F_foot`).
    pub fn leg_jacobian(&self, leg: LegId, q_leg: [f64; 3]) -> Matrix3<f64> {
        let lk = &self.legs[leg as usize];
        let r_roll = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), q_leg[0]);
        let r_pitch = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), q_leg[1]);
        let r_knee = UnitQuaternion::from_axis_angle(&Vector3::x_axis(), q_leg[2]);

        let t0 = lk.t_base_to_hip_roll0 * Isometry3::from_parts(Translation3::identity(), r_roll);
        let t1 = t0
            * lk.t_hip_roll_to_hip_pitch0
            * Isometry3::from_parts(Translation3::identity(), r_pitch);
        let t2 = t1
            * lk.t_hip_pitch_to_knee0
            * Isometry3::from_parts(Translation3::identity(), r_knee);

        let p_foot = (t2 * Point3::from(lk.foot_in_lower_leg)).coords;
        let p0 = t0.translation.vector;
        let p1 = t1.translation.vector;
        let p2 = t2.translation.vector;

        let a0 = t0.rotation * Vector3::x();
        let a1 = t1.rotation * Vector3::x();
        let a2 = t2.rotation * Vector3::x();

        let c0 = a0.cross(&(p_foot - p0));
        let c1 = a1.cross(&(p_foot - p1));
        let c2 = a2.cross(&(p_foot - p2));

        Matrix3::from_columns(&[c0, c1, c2])
    }

    /// Zero-allocation static leg feedforward torques using caller-provided FK scratch buffer.
    pub fn static_stand_leg_feedforward_with_buf(
        &self,
        q_act: &[f64; NUM_ACTUATED],
        base_rot_world: &UnitQuaternion<f64>,
        tfs_buf: &mut [Isometry3<f64>],
    ) -> ([f64; NUM_ACTUATED], Vector3<f64>) {
        let mut tau = [0.0; NUM_ACTUATED];
        let com = self.whole_body_com_in_base_with_buf(q_act, tfs_buf);
        let mut feet = [Vector3::zeros(); 4];
        for leg in LegId::ALL {
            let [i0, i1, i2] = leg.joint_indices();
            feet[leg as usize] = self.leg_fk(leg, [q_act[i0], q_act[i1], q_act[i2]]);
        }

        // Front/rear weight split from CoM x relative to front/rear foot average x
        let x_front = 0.5 * (feet[0].x + feet[1].x);
        let x_rear = 0.5 * (feet[2].x + feet[3].x);
        let frac_front = ((com.x - x_rear) / (x_front - x_rear)).clamp(0.15, 0.85);
        let frac_rear = 1.0 - frac_front;

        // Left/right weight split from CoM y relative to left/right foot average y
        let y_left = 0.5 * (feet[0].y + feet[2].y);
        let y_right = 0.5 * (feet[1].y + feet[3].y);
        let frac_left = ((com.y - y_right) / (y_left - y_right)).clamp(0.15, 0.85);
        let frac_right = 1.0 - frac_left;

        let weights = [
            frac_front * frac_left,  // FL
            frac_front * frac_right, // FR
            frac_rear * frac_left,   // RL
            frac_rear * frac_right,  // RR
        ];

        // Gravity force on robot in world is (0, 0, -m*g); ground exerts +m*g upward (+Z world).
        // Foot pushes DOWN on ground with F_push_world = (0, 0, -w_i * m * g).
        let g = 9.81;
        let down_in_base = base_rot_world.inverse() * Vector3::new(0.0, 0.0, -1.0);
        for leg in LegId::ALL {
            let [i0, i1, i2] = leg.joint_indices();
            let q_leg = [q_act[i0], q_act[i1], q_act[i2]];
            let j = self.leg_jacobian(leg, q_leg);
            let f_push_base = down_in_base * (weights[leg as usize] * self.total_mass * g);
            // Virtual work: tau^T dq = F_push^T dp = F_push^T J dq  =>  tau = J^T F_push
            let t_leg = j.transpose() * f_push_base;
            tau[i0] = t_leg[0];
            tau[i1] = t_leg[1];
            tau[i2] = t_leg[2];
        }
        (tau, com)
    }

    /// Compute static leg feedforward torques to support whole-body gravity in a 4-leg stance.
    pub fn static_stand_leg_feedforward(
        &self,
        q_act: &[f64; NUM_ACTUATED],
        base_rot_world: &UnitQuaternion<f64>,
    ) -> [f64; NUM_ACTUATED] {
        let mut tfs = vec![Isometry3::identity(); self.links.len()];
        self.static_stand_leg_feedforward_with_buf(q_act, base_rot_world, &mut tfs).0
    }
}

#[inline]
fn wrap_angle(mut a: f64) -> f64 {
    while a > std::f64::consts::PI {
        a -= std::f64::consts::TAU;
    }
    while a < -std::f64::consts::PI {
        a += std::f64::consts::TAU;
    }
    a
}

/// Helper to extract Euler roll, pitch, yaw (ZYX intrinsic / XYZ extrinsic) from a quaternion.
#[inline]
pub fn quat_to_rpy(q: &UnitQuaternion<f64>) -> (f64, f64, f64) {
    let r = Rotation3::from(*q);
    r.euler_angles()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn load_test_model() -> RobotModel {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        let cfg = Config::load(root.join("config.yaml")).expect("load config.yaml");
        RobotModel::load(&cfg, &root).expect("load RobotModel")
    }

    #[test]
    fn mass_and_rest_com_match_urdf() {
        let model = load_test_model();
        assert!((model.total_mass - 121.77).abs() < 0.15, "mass={}", model.total_mass);
        let q0 = [0.0; NUM_ACTUATED];
        let com = model.whole_body_com_in_base(&q0);
        assert!((com.x - 0.108).abs() < 0.005, "com.x={}", com.x);
        assert!((com.y - (-0.238)).abs() < 0.005, "com.y={}", com.y);
        assert!((com.z - 0.020).abs() < 0.005, "com.z={}", com.z);
    }

    #[test]
    fn rest_hoof_positions_and_symmetry() {
        let model = load_test_model();
        let mut feet = [Vector3::zeros(); 4];
        for leg in LegId::ALL {
            let p = model.leg_fk(leg, [0.0, 0.0, 0.0]);
            feet[leg as usize] = p;
            assert!(
                (p.z - (-0.8968)).abs() < 0.002,
                "{} rest z = {}",
                leg.name(),
                p.z
            );
        }
        // Symmetry about y = -0.240
        let y_mid_front = 0.5 * (feet[0].y + feet[1].y);
        let y_mid_rear = 0.5 * (feet[2].y + feet[3].y);
        assert!((y_mid_front - (-0.240)).abs() < 1e-3, "y_mid_front={y_mid_front}");
        assert!((y_mid_rear - (-0.240)).abs() < 1e-3, "y_mid_rear={y_mid_rear}");
    }

    #[test]
    fn analytical_fk_ik_roundtrip_sub_tenth_millimeter() {
        let model = load_test_model();
        let mut max_err_m = 0.0_f64;
        let mut tested = 0usize;

        for leg in LegId::ALL {
            let lk = &model.legs[leg as usize];
            // Dense workspace grid across realistic standing/prancing/play-bow ranges
            for ir in -3..=3 {
                let q_r = (ir as f64) * 0.08;
                if q_r < lk.limits[0].0 + 0.02 || q_r > lk.limits[0].1 - 0.02 {
                    continue;
                }
                for ip in -6..=2 {
                    let q_p = (ip as f64) * 0.14;
                    if q_p < lk.limits[1].0 + 0.02 || q_p > lk.limits[1].1 - 0.02 {
                        continue;
                    }
                    for ik in 0..=7 {
                        let q_k = (ik as f64) * 0.16;
                        if q_k < lk.limits[2].0 + 0.02 || q_k > lk.limits[2].1 - 0.02 {
                            continue;
                        }
                        let q_true = [q_r, q_p, q_k];
                        let p_true = model.leg_fk(leg, q_true);
                        let q_sol = model
                            .leg_ik(leg, p_true, Some(q_true))
                            .unwrap_or_else(|e| panic!("{} failed at {:?}: {e}", leg.name(), q_true));
                        let p_rec = model.leg_fk(leg, q_sol);
                        let err = (p_rec - p_true).norm();
                        if err > max_err_m {
                            max_err_m = err;
                        }
                        assert!(
                            err < 1e-4,
                            "{} FK/IK err={:.6}m (>0.1mm) at q={:?} -> sol={:?}",
                            leg.name(),
                            err,
                            q_true,
                            q_sol
                        );
                        tested += 1;
                    }
                }
            }
        }
        assert!(tested > 400, "too few workspace points tested: {tested}");
        assert!(max_err_m < 1e-4, "max FK/IK error {max_err_m:.6}m");
    }

    #[test]
    fn leg_jacobian_matches_finite_differences() {
        let model = load_test_model();
        let eps = 1e-6;
        for leg in LegId::ALL {
            let q = [0.05, -0.25, 0.45];
            let j_ana = model.leg_jacobian(leg, q);
            for k in 0..3 {
                let mut qp = q;
                let mut qm = q;
                qp[k] += eps;
                qm[k] -= eps;
                let col_fd = (model.leg_fk(leg, qp) - model.leg_fk(leg, qm)) / (2.0 * eps);
                let diff = (j_ana.column(k) - col_fd).norm();
                assert!(diff < 1e-6, "{} J col {k} diff={diff}", leg.name());
            }
        }
    }

    #[test]
    fn mimic_map_matches_plan() {
        let model = load_test_model();
        let tp = 0.15;
        let m = model.expected_mimics(tp);
        assert!((m[0] - (-1.4509 * tp)).abs() < 1e-9);
        assert!((m[1] - (1.2995 * tp)).abs() < 1e-9);
        assert!((m[2] - (0.3167 * tp)).abs() < 1e-9);
        assert!((m[3] - (0.7676 * tp)).abs() < 1e-9);
    }
}
