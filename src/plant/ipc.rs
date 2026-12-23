use std::io::{Read, Write};
use std::os::unix::net::UnixStream;
use std::path::Path;
use std::time::{Duration, Instant};

use crate::model::{NUM_ACTUATED, NUM_MIMIC};

pub const IPC_MAGIC: [u8; 4] = *b"3H01";
pub const HEADER_LEN: usize = 8;

pub const MSG_COMMAND: u16 = 1;
pub const MSG_STATE: u16 = 2;

pub const CMD_PAYLOAD_LEN: usize = 616;
pub const STATE_PAYLOAD_LEN: usize = 512;

pub const CMD_FRAME_LEN: usize = HEADER_LEN + CMD_PAYLOAD_LEN;
pub const STATE_FRAME_LEN: usize = HEADER_LEN + STATE_PAYLOAD_LEN;

pub const CMD_FLAG_STEP: u32 = 1 << 0;
pub const CMD_FLAG_RESET: u32 = 1 << 1;
pub const CMD_FLAG_SHUTDOWN: u32 = 1 << 2;

#[derive(Debug, Clone, Copy)]
pub struct PlantCommand {
    pub seq: u64,
    pub flags: u32,
    pub q_ref: [f32; NUM_ACTUATED],
    pub qd_ref: [f32; NUM_ACTUATED],
    pub kp: [f32; NUM_ACTUATED],
    pub kd: [f32; NUM_ACTUATED],
    pub tau_ff: [f32; NUM_ACTUATED],
}

impl Default for PlantCommand {
    fn default() -> Self {
        Self {
            seq: 0,
            flags: CMD_FLAG_STEP,
            q_ref: [0.0; NUM_ACTUATED],
            qd_ref: [0.0; NUM_ACTUATED],
            kp: [0.0; NUM_ACTUATED],
            kd: [0.0; NUM_ACTUATED],
            tau_ff: [0.0; NUM_ACTUATED],
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct PlantState {
    pub seq: u64,
    pub sim_time_s: f64,
    pub base_pos: [f32; 3],
    pub base_quat_xyzw: [f32; 4],
    pub base_lin_vel: [f32; 3],
    pub base_ang_vel: [f32; 3],
    pub q: [f32; NUM_ACTUATED],
    pub qd: [f32; NUM_ACTUATED],
    pub tau_est: [f32; NUM_ACTUATED],
    pub q_mimic: [f32; NUM_MIMIC],
    pub foot_contact: [u8; 4],
    pub foot_grf: [[f32; 3]; 4],
    pub step_us: u32,
    pub status_flags: u32,
}

impl Default for PlantState {
    fn default() -> Self {
        Self {
            seq: 0,
            sim_time_s: 0.0,
            base_pos: [0.0, 0.0, 0.902],
            base_quat_xyzw: [0.0, 0.0, 0.0, 1.0],
            base_lin_vel: [0.0; 3],
            base_ang_vel: [0.0; 3],
            q: [0.0; NUM_ACTUATED],
            qd: [0.0; NUM_ACTUATED],
            tau_est: [0.0; NUM_ACTUATED],
            q_mimic: [0.0; NUM_MIMIC],
            foot_contact: [0; 4],
            foot_grf: [[0.0; 3]; 4],
            step_us: 0,
            status_flags: 0,
        }
    }
}

/// Zero-allocation command frame encoder.
pub fn encode_command(cmd: &PlantCommand, buf: &mut [u8; CMD_FRAME_LEN]) {
    let mut off = 0usize;
    let put = |b: &mut [u8], o: &mut usize, src: &[u8]| {
        b[*o..*o + src.len()].copy_from_slice(src);
        *o += src.len();
    };
    put(buf, &mut off, &IPC_MAGIC);
    put(buf, &mut off, &MSG_COMMAND.to_le_bytes());
    put(buf, &mut off, &(CMD_PAYLOAD_LEN as u16).to_le_bytes());

    put(buf, &mut off, &cmd.seq.to_le_bytes());
    put(buf, &mut off, &cmd.flags.to_le_bytes());
    put(buf, &mut off, &0u32.to_le_bytes());
    for v in cmd.q_ref {
        put(buf, &mut off, &v.to_le_bytes());
    }
    for v in cmd.qd_ref {
        put(buf, &mut off, &v.to_le_bytes());
    }
    for v in cmd.kp {
        put(buf, &mut off, &v.to_le_bytes());
    }
    for v in cmd.kd {
        put(buf, &mut off, &v.to_le_bytes());
    }
    for v in cmd.tau_ff {
        put(buf, &mut off, &v.to_le_bytes());
    }
    debug_assert_eq!(off, CMD_FRAME_LEN);
}

/// Zero-allocation state frame decoder.
pub fn decode_state(buf: &[u8; STATE_FRAME_LEN]) -> Result<PlantState, String> {
    if buf[0..4] != IPC_MAGIC {
        return Err(format!("invalid IPC magic: {:?}", &buf[0..4]));
    }
    let msg_type = u16::from_le_bytes([buf[4], buf[5]]);
    let payload_len = u16::from_le_bytes([buf[6], buf[7]]) as usize;
    if msg_type != MSG_STATE || payload_len != STATE_PAYLOAD_LEN {
        return Err(format!(
            "unexpected state header: type={msg_type} len={payload_len}"
        ));
    }

    let mut off = HEADER_LEN;
    let rd_u64 = |o: &mut usize| -> u64 {
        let v = u64::from_le_bytes(buf[*o..*o + 8].try_into().unwrap());
        *o += 8;
        v
    };
    let rd_f64 = |o: &mut usize| -> f64 {
        let v = f64::from_le_bytes(buf[*o..*o + 8].try_into().unwrap());
        *o += 8;
        v
    };
    let rd_f32 = |o: &mut usize| -> f32 {
        let v = f32::from_le_bytes(buf[*o..*o + 4].try_into().unwrap());
        *o += 4;
        v
    };
    let rd_u32 = |o: &mut usize| -> u32 {
        let v = u32::from_le_bytes(buf[*o..*o + 4].try_into().unwrap());
        *o += 4;
        v
    };

    let seq = rd_u64(&mut off);
    let sim_time_s = rd_f64(&mut off);
    let base_pos = [rd_f32(&mut off), rd_f32(&mut off), rd_f32(&mut off)];
    let base_quat_xyzw = [
        rd_f32(&mut off),
        rd_f32(&mut off),
        rd_f32(&mut off),
        rd_f32(&mut off),
    ];
    let base_lin_vel = [rd_f32(&mut off), rd_f32(&mut off), rd_f32(&mut off)];
    let base_ang_vel = [rd_f32(&mut off), rd_f32(&mut off), rd_f32(&mut off)];
    let q: [f32; NUM_ACTUATED] = std::array::from_fn(|_| rd_f32(&mut off));
    let qd: [f32; NUM_ACTUATED] = std::array::from_fn(|_| rd_f32(&mut off));
    let tau_est: [f32; NUM_ACTUATED] = std::array::from_fn(|_| rd_f32(&mut off));
    let q_mimic: [f32; NUM_MIMIC] = std::array::from_fn(|_| rd_f32(&mut off));
    let foot_contact = [buf[off], buf[off + 1], buf[off + 2], buf[off + 3]];
    off += 8; // 4 bytes foot_contact + 4 bytes reserved
    let foot_grf: [[f32; 3]; 4] =
        std::array::from_fn(|_| [rd_f32(&mut off), rd_f32(&mut off), rd_f32(&mut off)]);
    let step_us = rd_u32(&mut off);
    let status_flags = rd_u32(&mut off);
    let _pad = rd_u32(&mut off);
    debug_assert_eq!(off, STATE_FRAME_LEN);

    Ok(PlantState {
        seq,
        sim_time_s,
        base_pos,
        base_quat_xyzw,
        base_lin_vel,
        base_ang_vel,
        q,
        qd,
        tau_est,
        q_mimic,
        foot_contact,
        foot_grf,
        step_us,
        status_flags,
    })
}

/// Framed Unix-socket transport handle. Owned exclusively by `Governor`.
pub struct PlantClient {
    stream: UnixStream,
    tx_buf: [u8; CMD_FRAME_LEN],
    rx_buf: [u8; STATE_FRAME_LEN],
}

impl PlantClient {
    pub fn connect_with_timeout(path: impl AsRef<Path>, timeout: Duration) -> Result<Self, String> {
        let p = path.as_ref();
        let deadline = Instant::now() + timeout;
        loop {
            match UnixStream::connect(p) {
                Ok(stream) => {
                    stream
                        .set_read_timeout(Some(Duration::from_secs(30)))
                        .map_err(|e| format!("set_read_timeout failed: {e}"))?;
                    stream
                        .set_write_timeout(Some(Duration::from_secs(10)))
                        .map_err(|e| format!("set_write_timeout failed: {e}"))?;
                    return Ok(Self {
                        stream,
                        tx_buf: [0u8; CMD_FRAME_LEN],
                        rx_buf: [0u8; STATE_FRAME_LEN],
                    });
                }
                Err(e) => {
                    if Instant::now() >= deadline {
                        return Err(format!(
                            "timed out connecting to plant socket {}: {e}",
                            p.display()
                        ));
                    }
                    std::thread::sleep(Duration::from_millis(100));
                }
            }
        }
    }

    pub fn recv_state(&mut self) -> Result<PlantState, String> {
        self.stream
            .read_exact(&mut self.rx_buf)
            .map_err(|e| format!("plant IPC read failed: {e}"))?;
        decode_state(&self.rx_buf)
    }

    pub fn send_command(&mut self, cmd: &PlantCommand) -> Result<(), String> {
        encode_command(cmd, &mut self.tx_buf);
        self.stream
            .write_all(&self.tx_buf)
            .map_err(|e| format!("plant IPC write failed: {e}"))
    }

    pub fn exchange(&mut self, cmd: &PlantCommand) -> Result<PlantState, String> {
        self.send_command(cmd)?;
        self.recv_state()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn command_and_state_frame_sizes_match_contract() {
        assert_eq!(CMD_FRAME_LEN, 8 + 616);
        assert_eq!(STATE_FRAME_LEN, 8 + 512);

        let mut cmd = PlantCommand::default();
        cmd.seq = 42;
        cmd.q_ref[7] = -0.35;
        cmd.tau_ff[29] = 12.5;
        let mut buf = [0u8; CMD_FRAME_LEN];
        encode_command(&cmd, &mut buf);
        assert_eq!(&buf[0..4], b"3H01");
        assert_eq!(u16::from_le_bytes([buf[4], buf[5]]), MSG_COMMAND);
        assert_eq!(u16::from_le_bytes([buf[6], buf[7]]) as usize, CMD_PAYLOAD_LEN);
        assert_eq!(u64::from_le_bytes(buf[8..16].try_into().unwrap()), 42);
    }
}
