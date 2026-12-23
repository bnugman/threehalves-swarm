#!/usr/bin/env python3
"""Genesis rigid-body plant sidecar for threehalves-swarm.

Zero hardcoded robot parameters: reads all URDF paths, joint ordering, effort limits,
armature, damping, frictionloss, spawn pose, and solver dt from `plant.json` exported by
`cargo xtask sim-plant`.

Communicates with the Rust runtime over a framed binary Unix domain stream socket.
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import socket
import struct
import sys
import time
from pathlib import Path

import numpy as np

IPC_MAGIC = b"3H01"
MSG_COMMAND = 1
MSG_STATE = 2

CMD_FLAG_STEP = 1 << 0
CMD_FLAG_RESET = 1 << 1
CMD_FLAG_SHUTDOWN = 1 << 2

HEADER_STRUCT = struct.Struct("<4sHH")
# seq(Q), flags(I), reserved(I), q_ref(30f), qd_ref(30f), kp(30f), kd(30f), tau_ff(30f) = 616 bytes
CMD_STRUCT = struct.Struct("<QII30f30f30f30f30f")
# seq(Q), sim_time_s(d), pos(3f), quat_xyzw(4f), lin_vel(3f), ang_vel(3f),
# q(30f), qd(30f), tau_est(30f), q_mimic(4f), foot_contact(4B), reserved(4B),
# foot_grf(12f), step_us(I), status_flags(I), pad(I) = 512 bytes
STATE_STRUCT = struct.Struct("<Qd3f4f3f3f30f30f30f4f4B4B12fIII")

assert CMD_STRUCT.size == 616, f"unexpected CMD size {CMD_STRUCT.size}"
assert STATE_STRUCT.size == 512, f"unexpected STATE size {STATE_STRUCT.size}"


def recv_exact(conn: socket.socket, n: int) -> bytes | None:
    buf = bytearray(n)
    view = memoryview(buf)
    got = 0
    while got < n:
        chunk = conn.recv_into(view[got:], n - got)
        if chunk == 0:
            return None
        got += chunk
    return bytes(buf)


class GenesisPlant:
    def __init__(self, manifest: dict, show_viewer: bool = False):
        import genesis as gs

        self.gs = gs
        self.manifest = manifest
        self.dt = float(manifest["dt_s"])
        self.substeps = int(manifest["substeps"])
        self.spawn_pos = np.array(manifest["spawn_pos"], dtype=np.float32)

        gs.init(backend=gs.gpu, logging_level="warning")

        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=self.dt, substeps=self.substeps),
            rigid_options=gs.options.RigidOptions(
                enable_collision=True,
                enable_joint_limit=True,
                enable_self_collision=False,
            ),
            show_viewer=show_viewer,
        )
        self.plane = self.scene.add_entity(
            gs.morphs.Plane(),
            material=gs.materials.Rigid(friction=float(manifest["ground_friction"])),
        )
        self.robot = self.scene.add_entity(
            gs.morphs.URDF(
                file=manifest["urdf_path"],
                pos=tuple(float(x) for x in self.spawn_pos),
                fixed=False,
                convexify=True,
            ),
            material=gs.materials.Rigid(friction=float(manifest["ground_friction"])),
        )
        self.scene.build()

        # Resolve DOF indices by exact joint name from plant.json
        joint_by_name = {j.name: j for j in self.robot.joints}
        self.act_dofs: list[int] = []
        self.effort_limits = np.zeros(30, dtype=np.float32)
        armatures = np.zeros(30, dtype=np.float32)
        dampings = np.zeros(30, dtype=np.float32)
        frictionlosses = np.zeros(30, dtype=np.float32)

        for i, spec in enumerate(manifest["actuated_joints"]):
            j = joint_by_name[spec["name"]]
            assert len(j.dofs_idx_local) == 1, f"expected 1-dof joint {spec['name']}"
            self.act_dofs.append(int(j.dofs_idx_local[0]))
            self.effort_limits[i] = float(spec["effort_nm"])
            armatures[i] = float(spec["armature"])
            dampings[i] = float(spec["damping"])
            frictionlosses[i] = float(spec["frictionloss"])

        self.mimic_dofs: list[int] = []
        self.mimic_mults = np.zeros(4, dtype=np.float32)
        self.mimic_offs = np.zeros(4, dtype=np.float32)
        for i, spec in enumerate(manifest["mimic_joints"]):
            j = joint_by_name[spec["name"]]
            assert len(j.dofs_idx_local) == 1
            self.mimic_dofs.append(int(j.dofs_idx_local[0]))
            self.mimic_mults[i] = float(spec["multiplier"])
            self.mimic_offs[i] = float(spec["offset"])

        # Apply physical passive parameters from plant.json
        self.robot.set_dofs_armature(armatures, self.act_dofs)
        self.robot.set_dofs_damping(dampings, self.act_dofs)
        self.robot.set_dofs_frictionloss(frictionlosses, self.act_dofs)
        self.robot.set_dofs_force_range(-self.effort_limits, self.effort_limits, self.act_dofs)

        # Resolve foot link global indices for contact extraction
        link_by_name = {l.name: l for l in self.robot.links}
        self.foot_link_indices = [int(link_by_name[name].idx) for name in manifest["foot_links"]]
        self.foot_idx_to_slot = {idx: slot for slot, idx in enumerate(self.foot_link_indices)}

        self.sim_time = 0.0
        self.last_tau = np.zeros(30, dtype=np.float32)

    def reset(self, q_init: np.ndarray | None = None):
        self.scene.reset()
        self.robot.set_pos(self.spawn_pos)
        self.robot.set_quat(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float32))
        if q_init is not None:
            self.robot.set_dofs_position(q_init.astype(np.float32), self.act_dofs)
            q_mimic = self.mimic_mults * q_init[0] + self.mimic_offs
            self.robot.set_dofs_position(q_mimic.astype(np.float32), self.mimic_dofs)
        self.robot.zero_all_dofs_velocity()
        self.sim_time = 0.0
        self.last_tau.fill(0.0)

    def step_mit(
        self,
        q_ref: np.ndarray,
        qd_ref: np.ndarray,
        kp: np.ndarray,
        kd: np.ndarray,
        tau_ff: np.ndarray,
    ) -> int:
        t0 = time.perf_counter_ns()
        q = self.robot.get_dofs_position(self.act_dofs).cpu().numpy()
        qd = self.robot.get_dofs_velocity(self.act_dofs).cpu().numpy()
        tau = tau_ff + kp * (q_ref - q) + kd * (qd_ref - qd)
        tau = np.clip(tau, -self.effort_limits, self.effort_limits).astype(np.float32)
        self.last_tau = tau
        self.robot.control_dofs_force(tau, self.act_dofs)
        self.scene.step()
        self.sim_time += self.dt
        return (time.perf_counter_ns() - t0) // 1000

    def pack_state(self, seq: int, step_us: int) -> bytes:
        pos = self.robot.get_pos().cpu().numpy().astype(np.float32)
        quat_wxyz = self.robot.get_quat().cpu().numpy().astype(np.float32)
        # Convert Genesis WXYZ -> IPC XYZW
        quat_xyzw = (
            float(quat_wxyz[1]),
            float(quat_wxyz[2]),
            float(quat_wxyz[3]),
            float(quat_wxyz[0]),
        )
        lin_vel = self.robot.get_vel().cpu().numpy().astype(np.float32)
        ang_vel = self.robot.get_ang().cpu().numpy().astype(np.float32)
        q = self.robot.get_dofs_position(self.act_dofs).cpu().numpy().astype(np.float32)
        qd = self.robot.get_dofs_velocity(self.act_dofs).cpu().numpy().astype(np.float32)
        q_mimic = self.robot.get_dofs_position(self.mimic_dofs).cpu().numpy().astype(np.float32)

        foot_contact = [0, 0, 0, 0]
        foot_grf = np.zeros((4, 3), dtype=np.float32)
        contacts = self.robot.get_contacts()
        if isinstance(contacts, dict) and len(contacts.get("link_a", [])) > 0:
            link_a = np.asarray(contacts["link_a"])
            link_b = np.asarray(contacts["link_b"])
            force_a = np.asarray(contacts["force_a"], dtype=np.float32)
            force_b = np.asarray(contacts["force_b"], dtype=np.float32)
            for k in range(len(link_a)):
                la = int(link_a[k])
                lb = int(link_b[k])
                if la in self.foot_idx_to_slot:
                    slot = self.foot_idx_to_slot[la]
                    foot_contact[slot] = 1
                    foot_grf[slot] += force_a[k]
                elif lb in self.foot_idx_to_slot:
                    slot = self.foot_idx_to_slot[lb]
                    foot_contact[slot] = 1
                    foot_grf[slot] += force_b[k]

        payload = STATE_STRUCT.pack(
            seq,
            self.sim_time,
            float(pos[0]), float(pos[1]), float(pos[2]),
            quat_xyzw[0], quat_xyzw[1], quat_xyzw[2], quat_xyzw[3],
            float(lin_vel[0]), float(lin_vel[1]), float(lin_vel[2]),
            float(ang_vel[0]), float(ang_vel[1]), float(ang_vel[2]),
            *q.tolist(),
            *qd.tolist(),
            *self.last_tau.tolist(),
            *q_mimic.tolist(),
            foot_contact[0], foot_contact[1], foot_contact[2], foot_contact[3],
            0, 0, 0, 0,
            *foot_grf.reshape(-1).tolist(),
            int(step_us),
            0,
            0,
        )
        return HEADER_STRUCT.pack(IPC_MAGIC, MSG_STATE, STATE_STRUCT.size) + payload


def serve(plant_json: Path, sock_path: Path, show_viewer: bool):
    with open(plant_json, "r", encoding="utf-8") as f:
        manifest = json.load(f)

    if sock_path.exists():
        sock_path.unlink()

    plant = GenesisPlant(manifest, show_viewer=show_viewer)
    print(f"[plant_genesis] scene ready, listening on {sock_path}", flush=True)

    srv = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    srv.bind(str(sock_path))
    srv.listen(1)

    stop = False

    def handle_sig(_sig, _frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        conn, _ = srv.accept()
        with conn:
            # Send initial state immediately upon connection
            conn.sendall(plant.pack_state(seq=0, step_us=0))
            while not stop:
                hdr = recv_exact(conn, HEADER_STRUCT.size)
                if hdr is None:
                    break
                magic, msg_type, payload_len = HEADER_STRUCT.unpack(hdr)
                if magic != IPC_MAGIC or msg_type != MSG_COMMAND or payload_len != CMD_STRUCT.size:
                    raise RuntimeError(f"bad IPC header: magic={magic!r} type={msg_type} len={payload_len}")
                raw = recv_exact(conn, payload_len)
                if raw is None:
                    break
                fields = CMD_STRUCT.unpack(raw)
                seq = fields[0]
                flags = fields[1]
                q_ref = np.array(fields[3:33], dtype=np.float32)
                qd_ref = np.array(fields[33:63], dtype=np.float32)
                kp = np.array(fields[63:93], dtype=np.float32)
                kd = np.array(fields[93:123], dtype=np.float32)
                tau_ff = np.array(fields[123:153], dtype=np.float32)

                if flags & CMD_FLAG_SHUTDOWN:
                    conn.sendall(plant.pack_state(seq=seq, step_us=0))
                    break
                if flags & CMD_FLAG_RESET:
                    plant.reset(q_ref)
                    conn.sendall(plant.pack_state(seq=seq, step_us=0))
                    continue

                step_us = plant.step_mit(q_ref, qd_ref, kp, kd, tau_ff)
                conn.sendall(plant.pack_state(seq=seq, step_us=step_us))
    finally:
        srv.close()
        if sock_path.exists():
            sock_path.unlink()
        print("[plant_genesis] shutdown clean", flush=True)


def main():
    parser = argparse.ArgumentParser(description="Genesis rigid-body plant for threehalves-swarm")
    parser.add_argument("--plant", type=Path, required=True, help="Path to exported plant.json")
    parser.add_argument("--socket", type=Path, required=True, help="Unix socket path")
    parser.add_argument("--viewer", action="store_true", help="Enable interactive Genesis viewer")
    args = parser.parse_args()
    serve(args.plant, args.socket, args.viewer)


if __name__ == "__main__":
    main()
