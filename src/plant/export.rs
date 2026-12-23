use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};

use crate::config::Config;
use crate::model::{LegId, MIMIC_JOINT_SPECS, RobotModel};

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExportedActuatedJoint {
    pub index: usize,
    pub name: String,
    pub effort_nm: f64,
    pub velocity_rad_s: f64,
    pub kp: f64,
    pub kd: f64,
    pub armature: f64,
    pub damping: f64,
    pub frictionloss: f64,
    pub lower: f64,
    pub upper: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExportedMimicJoint {
    pub index: usize,
    pub name: String,
    pub driver: String,
    pub multiplier: f64,
    pub offset: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlantManifest {
    pub robot_name: String,
    pub urdf_path: String,
    pub foxglove_urdf_path: String,
    pub asset_root_dir: String,
    pub dt_s: f64,
    pub substeps: u32,
    pub spawn_pos: [f64; 3],
    pub ground_friction: f64,
    pub actuated_joints: Vec<ExportedActuatedJoint>,
    pub mimic_joints: Vec<ExportedMimicJoint>,
    pub foot_links: Vec<String>,
}

pub struct PlantExportPaths {
    pub plant_urdf: PathBuf,
    pub foxglove_urdf: PathBuf,
    pub plant_json: PathBuf,
}

/// Export `target/plant/plant.urdf`, `target/plant/foxglove.urdf`, and `target/plant/plant.json`
/// from `config.yaml` and the read-only upstream URDF.
pub fn export_plant(
    config: &Config,
    model: &RobotModel,
    config_dir: &Path,
    out_dir: &Path,
) -> Result<PlantExportPaths, String> {
    fs::create_dir_all(out_dir)
        .map_err(|e| format!("failed to create {}: {e}", out_dir.display()))?;

    let src_urdf = fs::canonicalize(config.resolved_urdf_path(config_dir))
        .map_err(|e| format!("failed to canonicalize upstream URDF: {e}"))?;
    let urdf_dir = src_urdf
        .parent()
        .ok_or_else(|| "upstream URDF has no parent directory".to_string())?;
    let raw_xml = fs::read_to_string(&src_urdf)
        .map_err(|e| format!("failed to read {}: {e}", src_urdf.display()))?;

    // Build joint name -> (effort, velocity) lookup for rewriting placeholder URDF limits
    let act_lookup: HashMap<&str, (f64, f64)> = model
        .actuated
        .iter()
        .map(|j| {
            (
                j.name.as_str(),
                (j.actuator.effort_nm, j.actuator.velocity_rad_s),
            )
        })
        .collect();

    let hoof_soles = config.robot.hoof_sole_local.as_array();
    let hoof_map: HashMap<&str, [f64; 3]> = LegId::ALL
        .iter()
        .map(|&leg| (leg.lower_leg_link(), hoof_soles[leg as usize]))
        .collect();

    let plant_xml = rewrite_urdf(
        &raw_xml,
        &format!("filename=\"{}/meshes/", urdf_dir.display()),
        &act_lookup,
        config.sim.hoof_contact_sphere_radius,
        &hoof_map,
    );

    let foxglove_xml = rewrite_urdf(
        &raw_xml,
        &format!(
            "filename=\"http://localhost:{}/meshes/",
            config.runtime.asset_http_port
        ),
        &act_lookup,
        0.0,
        &hoof_map,
    );

    let plant_urdf = out_dir.join("plant.urdf");
    let foxglove_urdf = out_dir.join("foxglove.urdf");
    let plant_json = out_dir.join("plant.json");

    fs::write(&plant_urdf, plant_xml)
        .map_err(|e| format!("failed to write {}: {e}", plant_urdf.display()))?;
    fs::write(&foxglove_urdf, foxglove_xml)
        .map_err(|e| format!("failed to write {}: {e}", foxglove_urdf.display()))?;

    let plant_urdf_abs = fs::canonicalize(&plant_urdf).unwrap_or_else(|_| plant_urdf.clone());
    let foxglove_urdf_abs =
        fs::canonicalize(&foxglove_urdf).unwrap_or_else(|_| foxglove_urdf.clone());

    let actuated_joints = model
        .actuated
        .iter()
        .map(|j| ExportedActuatedJoint {
            index: j.index,
            name: j.name.clone(),
            effort_nm: j.actuator.effort_nm,
            velocity_rad_s: j.actuator.velocity_rad_s,
            kp: j.actuator.kp,
            kd: j.actuator.kd,
            armature: j.actuator.armature,
            damping: j.actuator.damping,
            frictionloss: config.sim.default_frictionloss,
            lower: j.lower,
            upper: j.upper,
        })
        .collect();

    let mimic_joints = MIMIC_JOINT_SPECS
        .iter()
        .enumerate()
        .map(|(i, &(name, mult, off))| ExportedMimicJoint {
            index: i,
            name: name.to_string(),
            driver: "torso_pitch".to_string(),
            multiplier: mult,
            offset: off,
        })
        .collect();

    let manifest = PlantManifest {
        robot_name: model.name.clone(),
        urdf_path: plant_urdf_abs.display().to_string(),
        foxglove_urdf_path: foxglove_urdf_abs.display().to_string(),
        asset_root_dir: urdf_dir.display().to_string(),
        dt_s: config.sim.dt_s,
        substeps: config.sim.substeps,
        spawn_pos: config.sim.spawn_pos,
        ground_friction: config.sim.ground_friction,
        actuated_joints,
        mimic_joints,
        foot_links: LegId::ALL
            .iter()
            .map(|l| l.lower_leg_link().to_string())
            .collect(),
    };

    let json_text = serde_json::to_string_pretty(&manifest)
        .map_err(|e| format!("failed to serialize plant.json: {e}"))?;
    fs::write(&plant_json, json_text)
        .map_err(|e| format!("failed to write {}: {e}", plant_json.display()))?;

    Ok(PlantExportPaths {
        plant_urdf: plant_urdf_abs,
        foxglove_urdf: foxglove_urdf_abs,
        plant_json,
    })
}

fn rewrite_urdf(
    raw_xml: &str,
    mesh_prefix_replacement: &str,
    act_limits: &HashMap<&str, (f64, f64)>,
    sphere_radius: f64,
    hoof_map: &HashMap<&str, [f64; 3]>,
) -> String {
    let mut out = String::with_capacity(raw_xml.len() + 4096);
    let mut current_joint: Option<String> = None;
    let mut current_link: Option<String> = None;

    for line in raw_xml.lines() {
        let trimmed = line.trim();
        if let Some(name) = extract_tag_name(trimmed, "<joint ") {
            current_joint = Some(name);
        } else if trimmed.starts_with("</joint>") {
            current_joint = None;
        }
        if let Some(name) = extract_tag_name(trimmed, "<link ") {
            current_link = Some(name);
        } else if trimmed.starts_with("</link>") {
            current_link = None;
        }

        // Optional hoof sphere substitution for lower_leg collision
        if sphere_radius > 0.0
            && trimmed.starts_with("<collision>")
            && let Some(ref link_name) = current_link
            && let Some(&sole) = hoof_map.get(link_name.as_str())
        {
            // Shift sphere center slightly up (-y in lower_leg frame) by sphere_radius so bottom touches sole
            let cx = sole[0];
            let cy = sole[1] - sphere_radius;
            let cz = sole[2];
            out.push_str(&format!(
                "    <collision><origin xyz=\"{cx:.6} {cy:.6} {cz:.6}\" rpy=\"0 0 0\"/><geometry><sphere radius=\"{sphere_radius:.4}\"/></geometry></collision>\n"
            ));
            continue;
        }

        let mut modified = line.replace("filename=\"meshes/", mesh_prefix_replacement);

        if trimmed.starts_with("<limit ")
            && let Some(ref jname) = current_joint
            && let Some(&(eff, vel)) = act_limits.get(jname.as_str())
        {
            modified = replace_attr(&modified, "effort", &format!("{eff:.3}"));
            modified = replace_attr(&modified, "velocity", &format!("{vel:.3}"));
        }

        out.push_str(&modified);
        out.push('\n');
    }
    out
}

fn extract_tag_name(trimmed: &str, prefix: &str) -> Option<String> {
    if !trimmed.starts_with(prefix) {
        return None;
    }
    let marker = "name=\"";
    let start = trimmed.find(marker)? + marker.len();
    let end = start + trimmed[start..].find('"')?;
    Some(trimmed[start..end].to_string())
}

fn replace_attr(line: &str, attr: &str, new_val: &str) -> String {
    let needle = format!("{attr}=\"");
    if let Some(start) = line.find(&needle) {
        let val_start = start + needle.len();
        if let Some(rel_end) = line[val_start..].find('"') {
            let mut s = String::with_capacity(line.len() + 16);
            s.push_str(&line[..val_start]);
            s.push_str(new_val);
            s.push_str(&line[val_start + rel_end..]);
            return s;
        }
    }
    line.to_string()
}
