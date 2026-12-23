use base64::{Engine as _, engine::general_purpose};
use mcap::{Channel, Message, Schema, Writer};
use nalgebra::Isometry3;
use prost::Message as ProstMessage;
use serde_json::json;
use std::borrow::Cow;
use std::collections::BTreeMap;
use std::fs::File;
use std::io::BufWriter;
use std::path::{Path, PathBuf};
use std::sync::mpsc::{Receiver, SyncSender, sync_channel};
use std::sync::{Arc, RwLock};
use std::thread::{self, JoinHandle};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use warp::Filter;

use crate::gait::StepperMode;
use crate::governor::GovernorReport;
use crate::model::{ACTUATED_JOINT_NAMES, MIMIC_JOINT_SPECS, NUM_ACTUATED, NUM_MIMIC, RobotModel};
use crate::plant::ipc::{PlantCommand, PlantState};

pub mod proto {
    include!(concat!(env!("OUT_DIR"), "/foxglove.rs"));
}

const DESCRIPTOR_SET: &[u8] = include_bytes!(concat!(env!("OUT_DIR"), "/foxglove_descriptor.bin"));
const ANY_JSON_SCHEMA: &[u8] = b"{\"type\":\"object\"}";

/// Copyable 500 Hz telemetry frame (zero heap allocations on producer tick).
#[derive(Debug, Clone, Copy)]
pub struct TelemetryFrame {
    pub tick: u64,
    pub wall_time_ns: u64,
    pub state: PlantState,
    pub cmd: PlantCommand,
    pub gov: GovernorReport,
    pub mode: StepperMode,
    pub com_base: [f32; 3],
    pub rpy_rad: [f32; 3],
}

impl Default for TelemetryFrame {
    fn default() -> Self {
        Self {
            tick: 0,
            wall_time_ns: 0,
            state: PlantState::default(),
            cmd: PlantCommand::default(),
            gov: GovernorReport::default(),
            mode: StepperMode::Stand,
            com_base: [0.0; 3],
            rpy_rad: [0.0; 3],
        }
    }
}

/// Shared latest frame for read-only 30 Hz Foxglove streaming.
#[derive(Clone)]
pub struct TelemetryHandle {
    inner: Arc<RwLock<TelemetryFrame>>,
}

impl TelemetryHandle {
    pub fn new() -> Self {
        Self {
            inner: Arc::new(RwLock::new(TelemetryFrame::default())),
        }
    }

    /// Non-blocking publish from the 500 Hz loop (drops snapshot update if reader holds lock).
    #[inline]
    pub fn publish_nonblocking(&self, frame: TelemetryFrame) {
        if let Ok(mut guard) = self.inner.try_write() {
            *guard = frame;
        }
    }

    pub fn snapshot(&self) -> TelemetryFrame {
        *self.inner.read().unwrap()
    }
}

impl Default for TelemetryHandle {
    fn default() -> Self {
        Self::new()
    }
}

pub fn now_unix_ns() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos() as u64
}

pub fn encode_tf_proto(
    model: &RobotModel,
    frame: &TelemetryFrame,
    local_buf: &mut [Isometry3<f64>],
) -> Vec<u8> {
    let secs = (frame.wall_time_ns / 1_000_000_000) as i64;
    let nanos = (frame.wall_time_ns % 1_000_000_000) as i32;
    let stamp = prost_types::Timestamp {
        seconds: secs,
        nanos,
    };

    let q_act: [f64; NUM_ACTUATED] = std::array::from_fn(|i| frame.state.q[i] as f64);
    let q_mimic: [f64; NUM_MIMIC] = std::array::from_fn(|i| frame.state.q_mimic[i] as f64);
    model.joint_local_transforms(&q_act, Some(&q_mimic), local_buf);

    let mut transforms = Vec::with_capacity(1 + model.joints.len());
    transforms.push(proto::FrameTransform {
        timestamp: Some(stamp.clone()),
        parent_frame_id: "world".to_string(),
        child_frame_id: "base_link".to_string(),
        translation: Some(proto::Vector3 {
            x: frame.state.base_pos[0] as f64,
            y: frame.state.base_pos[1] as f64,
            z: frame.state.base_pos[2] as f64,
        }),
        rotation: Some(proto::Quaternion {
            x: frame.state.base_quat_xyzw[0] as f64,
            y: frame.state.base_quat_xyzw[1] as f64,
            z: frame.state.base_quat_xyzw[2] as f64,
            w: frame.state.base_quat_xyzw[3] as f64,
        }),
    });

    for (i, j) in model.joints.iter().enumerate() {
        let tf = local_buf[i];
        let q = tf.rotation.quaternion();
        transforms.push(proto::FrameTransform {
            timestamp: Some(stamp.clone()),
            parent_frame_id: model.links[j.parent_link].name.clone(),
            child_frame_id: model.links[j.child_link].name.clone(),
            translation: Some(proto::Vector3 {
                x: tf.translation.x,
                y: tf.translation.y,
                z: tf.translation.z,
            }),
            rotation: Some(proto::Quaternion {
                x: q.i,
                y: q.j,
                z: q.k,
                w: q.w,
            }),
        });
    }

    let msg = proto::FrameTransforms { transforms };
    msg.encode_to_vec()
}

pub fn encode_state_json(frame: &TelemetryFrame) -> Vec<u8> {
    serde_json::to_vec(&json!({
        "tick": frame.tick,
        "sim_time_s": frame.state.sim_time_s,
        "mode": frame.mode,
        "base_pos": frame.state.base_pos,
        "base_quat_xyzw": frame.state.base_quat_xyzw,
        "base_lin_vel": frame.state.base_lin_vel,
        "base_ang_vel": frame.state.base_ang_vel,
        "rpy_deg": [
            frame.rpy_rad[0].to_degrees(),
            frame.rpy_rad[1].to_degrees(),
            frame.rpy_rad[2].to_degrees(),
        ],
        "com_base": frame.com_base,
        "step_us": frame.state.step_us,
    }))
    .unwrap_or_default()
}

pub fn encode_joints_json(model: &RobotModel, frame: &TelemetryFrame) -> Vec<u8> {
    let mut joints = serde_json::Map::with_capacity(NUM_ACTUATED);
    for i in 0..NUM_ACTUATED {
        joints.insert(
            ACTUATED_JOINT_NAMES[i].to_string(),
            json!({
                "q": frame.state.q[i],
                "qd": frame.state.qd[i],
                "q_ref": frame.cmd.q_ref[i],
                "tau_est": frame.state.tau_est[i],
                "tau_ff": frame.cmd.tau_ff[i],
            }),
        );
    }
    let torso_pitch = frame.state.q[0] as f64;
    let expected = model.expected_mimics(torso_pitch);
    let mut mimics = serde_json::Map::with_capacity(NUM_MIMIC);
    for m in 0..NUM_MIMIC {
        let drift_deg = ((frame.state.q_mimic[m] as f64) - expected[m]).to_degrees();
        mimics.insert(
            MIMIC_JOINT_SPECS[m].0.to_string(),
            json!({
                "q": frame.state.q_mimic[m],
                "expected": expected[m],
                "drift_deg": drift_deg,
            }),
        );
    }
    serde_json::to_vec(&json!({
        "sim_time_s": frame.state.sim_time_s,
        "joints": joints,
        "mimics": mimics,
    }))
    .unwrap_or_default()
}

pub fn encode_governor_json(frame: &TelemetryFrame) -> Vec<u8> {
    serde_json::to_vec(&json!({
        "sim_time_s": frame.state.sim_time_s,
        "tripped": frame.gov.tripped,
        "trip_reason": frame.gov.trip_reason,
        "clamped_joints": frame.gov.clamped_joints,
        "max_mimic_drift_deg": frame.gov.max_mimic_drift_deg,
        "base_tilt_deg": frame.gov.base_tilt_deg,
    }))
    .unwrap_or_default()
}

pub fn encode_contacts_json(frame: &TelemetryFrame) -> Vec<u8> {
    serde_json::to_vec(&json!({
        "sim_time_s": frame.state.sim_time_s,
        "FL": { "contact": frame.state.foot_contact[0] != 0, "grf": frame.state.foot_grf[0] },
        "FR": { "contact": frame.state.foot_contact[1] != 0, "grf": frame.state.foot_grf[1] },
        "RL": { "contact": frame.state.foot_contact[2] != 0, "grf": frame.state.foot_grf[2] },
        "RR": { "contact": frame.state.foot_contact[3] != 0, "grf": frame.state.foot_grf[3] },
    }))
    .unwrap_or_default()
}

/// Asynchronous MCAP recorder driven by a bounded channel from the 500 Hz control loop.
pub struct McapRecorder {
    tx: Option<SyncSender<TelemetryFrame>>,
    handle: Option<JoinHandle<Result<usize, String>>>,
    path: PathBuf,
    dropped: u64,
}

impl McapRecorder {
    pub fn start(path: impl AsRef<Path>, model: RobotModel) -> Result<Self, String> {
        let path = path.as_ref().to_path_buf();
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent)
                .map_err(|e| format!("failed to create MCAP dir {}: {e}", parent.display()))?;
        }
        let file = File::create(&path)
            .map_err(|e| format!("failed to create MCAP {}: {e}", path.display()))?;
        let (tx, rx) = sync_channel::<TelemetryFrame>(4096);
        let handle = thread::Builder::new()
            .name("mcap-writer".to_string())
            .spawn(move || writer_thread(file, model, rx))
            .map_err(|e| format!("failed to spawn mcap-writer: {e}"))?;

        Ok(Self {
            tx: Some(tx),
            handle: Some(handle),
            path,
            dropped: 0,
        })
    }

    /// Non-blocking, zero-alloc submit from 500 Hz loop.
    #[inline]
    pub fn record(&mut self, frame: TelemetryFrame) {
        if let Some(ref tx) = self.tx
            && tx.try_send(frame).is_err()
        {
            self.dropped += 1;
        }
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    pub fn finish(mut self) -> Result<usize, String> {
        self.tx.take();
        if let Some(h) = self.handle.take() {
            h.join()
                .map_err(|_| "mcap-writer thread panicked".to_string())?
        } else {
            Ok(0)
        }
    }
}

fn writer_thread(
    file: File,
    model: RobotModel,
    rx: Receiver<TelemetryFrame>,
) -> Result<usize, String> {
    let mut writer = Writer::new(BufWriter::with_capacity(2 * 1024 * 1024, file))
        .map_err(|e| format!("mcap Writer::new failed: {e}"))?;

    let add_ch = |w: &mut Writer<'static, BufWriter<File>>,
                  topic: &str,
                  encoding: &str,
                  schema: Schema<'static>|
     -> Result<Arc<Channel<'static>>, String> {
        let ch = Arc::new(Channel {
            topic: topic.to_string(),
            message_encoding: encoding.to_string(),
            schema: Some(Arc::new(schema)),
            metadata: BTreeMap::new(),
        });
        w.add_channel(&ch)
            .map_err(|e| format!("mcap add_channel({topic}) failed: {e}"))?;
        Ok(ch)
    };

    let ch_tf = add_ch(
        &mut writer,
        "/tf",
        "protobuf",
        Schema {
            name: "foxglove.FrameTransforms".to_string(),
            encoding: "protobuf".to_string(),
            data: Cow::Borrowed(DESCRIPTOR_SET),
        },
    )?;
    let ch_state = add_ch(
        &mut writer,
        "/telemetry/state",
        "json",
        Schema {
            name: "RobotState".to_string(),
            encoding: "jsonschema".to_string(),
            data: Cow::Borrowed(ANY_JSON_SCHEMA),
        },
    )?;
    let ch_joints = add_ch(
        &mut writer,
        "/telemetry/joints",
        "json",
        Schema {
            name: "JointsTelemetry".to_string(),
            encoding: "jsonschema".to_string(),
            data: Cow::Borrowed(ANY_JSON_SCHEMA),
        },
    )?;
    let ch_gov = add_ch(
        &mut writer,
        "/telemetry/governor",
        "json",
        Schema {
            name: "GovernorTelemetry".to_string(),
            encoding: "jsonschema".to_string(),
            data: Cow::Borrowed(ANY_JSON_SCHEMA),
        },
    )?;
    let ch_contacts = add_ch(
        &mut writer,
        "/telemetry/contacts",
        "json",
        Schema {
            name: "ContactsTelemetry".to_string(),
            encoding: "jsonschema".to_string(),
            data: Cow::Borrowed(ANY_JSON_SCHEMA),
        },
    )?;

    let mut local_buf = vec![Isometry3::identity(); model.joints.len()];
    let mut frames_written = 0usize;

    while let Ok(frame) = rx.recv() {
        let ts = frame.wall_time_ns;
        let tf_bytes = encode_tf_proto(&model, &frame, &mut local_buf);
        let state_bytes = encode_state_json(&frame);
        let joints_bytes = encode_joints_json(&model, &frame);
        let gov_bytes = encode_governor_json(&frame);
        let contacts_bytes = encode_contacts_json(&frame);

        for (ch, data) in [
            (&ch_tf, tf_bytes),
            (&ch_state, state_bytes),
            (&ch_joints, joints_bytes),
            (&ch_gov, gov_bytes),
            (&ch_contacts, contacts_bytes),
        ] {
            let _ = writer.write(&Message {
                channel: ch.clone(),
                sequence: frame.tick as u32,
                log_time: ts,
                publish_time: ts,
                data: Cow::Owned(data),
            });
        }
        frames_written += 1;
    }

    writer
        .finish()
        .map_err(|e| format!("mcap finish failed: {e}"))?;
    Ok(frames_written)
}

/// Start Foxglove WebSocket server (`ws_port`, 30 Hz, z-up) and HTTP URDF/mesh server (`http_port`).
pub fn spawn_foxglove_server(
    handle: TelemetryHandle,
    model: RobotModel,
    ws_port: u16,
    http_port: u16,
    foxglove_hz: u32,
    urdf_meshes_dir: PathBuf,
    foxglove_urdf_path: PathBuf,
) {
    thread::Builder::new()
        .name("foxglove-rt".to_string())
        .spawn(move || {
            let rt = tokio::runtime::Builder::new_multi_thread()
                .worker_threads(2)
                .enable_all()
                .build()
                .expect("failed to build foxglove tokio runtime");

            rt.block_on(async move {
                // Static HTTP server for Foxglove 3D URDF & meshes
                let cors = warp::cors().allow_any_origin().allow_methods(vec!["GET"]);
                let urdf_file = warp::path("foxglove.urdf")
                    .and(warp::fs::file(foxglove_urdf_path))
                    .with(cors.clone());
                let meshes_route = warp::path("meshes")
                    .and(warp::fs::dir(urdf_meshes_dir.join("meshes")))
                    .with(cors);
                let routes = urdf_file.or(meshes_route);

                tokio::spawn(async move {
                    log::info!("Serving Foxglove URDF/meshes on http://0.0.0.0:{http_port}");
                    warp::serve(routes).run(([0, 0, 0, 0], http_port)).await;
                });

                // Foxglove WebSocket server
                let ws_server = foxglove_ws::FoxgloveWebSocket::new();
                let ws_clone = ws_server.clone();
                tokio::spawn(async move {
                    log::info!("Serving Foxglove WebSocket on ws://0.0.0.0:{ws_port}");
                    ws_clone.serve(([0, 0, 0, 0], ws_port)).await;
                });

                let tf_ch = ws_server
                    .publish(
                        "/tf".to_string(),
                        "protobuf".to_string(),
                        "foxglove.FrameTransforms".to_string(),
                        general_purpose::STANDARD.encode(DESCRIPTOR_SET),
                        "protobuf".to_string(),
                        false,
                    )
                    .await
                    .ok();

                let json_ch = |ws: foxglove_ws::FoxgloveWebSocket, topic: &'static str, schema: &'static str| async move {
                    ws.publish(
                        topic.to_string(),
                        "json".to_string(),
                        schema.to_string(),
                        "{\"type\":\"object\"}".to_string(),
                        "jsonschema".to_string(),
                        false,
                    )
                    .await
                    .ok()
                };

                let state_ch = json_ch(ws_server.clone(), "/telemetry/state", "RobotState").await;
                let joints_ch = json_ch(ws_server.clone(), "/telemetry/joints", "JointsTelemetry").await;
                let gov_ch = json_ch(ws_server.clone(), "/telemetry/governor", "GovernorTelemetry").await;
                let contacts_ch =
                    json_ch(ws_server.clone(), "/telemetry/contacts", "ContactsTelemetry").await;

                let period_ms = (1000 / foxglove_hz.max(1)) as u64;
                let mut ticker = tokio::time::interval(Duration::from_millis(period_ms));
                let mut local_buf = vec![Isometry3::identity(); model.joints.len()];

                loop {
                    ticker.tick().await;
                    let mut frame = handle.snapshot();
                    let ts = now_unix_ns();
                    frame.wall_time_ns = ts;

                    if let Some(ref ch) = tf_ch {
                        let bytes = encode_tf_proto(&model, &frame, &mut local_buf);
                        let _ = ch.send(ts, &bytes).await;
                    }
                    if let Some(ref ch) = state_ch {
                        let bytes = encode_state_json(&frame);
                        let _ = ch.send(ts, &bytes).await;
                    }
                    if let Some(ref ch) = joints_ch {
                        let bytes = encode_joints_json(&model, &frame);
                        let _ = ch.send(ts, &bytes).await;
                    }
                    if let Some(ref ch) = gov_ch {
                        let bytes = encode_governor_json(&frame);
                        let _ = ch.send(ts, &bytes).await;
                    }
                    if let Some(ref ch) = contacts_ch {
                        let bytes = encode_contacts_json(&frame);
                        let _ = ch.send(ts, &bytes).await;
                    }
                }
            });
        })
        .expect("failed to spawn foxglove thread");
}
