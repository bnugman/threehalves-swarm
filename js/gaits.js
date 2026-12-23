import * as THREE from 'three';
import { LEG_IDS } from './robot.js';

/**
 * Gait catalog: traditional equestrian gaits + Monty Python Ministry of Silly Walks
 * (Centaur Edition) + playful Threehalves Play Bow & Prance.
 *
 * Each gait outputs:
 *  - bodyHeight (m above ground), bodyHeave (m), bodyPitch (rad), bodyRoll (rad), bodyYawTwist (rad)
 *  - feet: per-leg target position in base_link frame (Vector3) + optional jointOverrides
 *  - contacts: per-leg boolean (true when hoof is on ground)
 *  - upperBody: joint angle map for torso, neck, head, L_arm, R_arm
 */

export const GAIT_CATALOG = [
  {
    id: 'walk',
    group: 'Traditional Horse Gaits',
    name: 'Walk (4-Beat Lateral)',
    beats: '4-beat: RL → FL → RR → FR',
    cruiseSpeed: 1.65,
    maxSpeed: 2.6,
    cycleHz: 0.92,
    description:
      'Classic 4-beat lateral horse walk. Always 2–3 hooves planted with a relaxed rhythmic head nod.',
  },
  {
    id: 'trot',
    group: 'Traditional Horse Gaits',
    name: 'Trot (2-Beat Diagonal)',
    beats: '2-beat: (FL+RR) ↔ (FR+RL)',
    cruiseSpeed: 3.4,
    maxSpeed: 5.2,
    cycleHz: 1.55,
    description:
      'Crisp 2-beat diagonal pairs moving together with energetic springy heave and counter-rotating torso.',
  },
  {
    id: 'pace',
    group: 'Traditional Horse Gaits',
    name: 'Pace (2-Beat Lateral)',
    beats: '2-beat: (FL+RL) ↔ (FR+RR)',
    cruiseSpeed: 3.8,
    maxSpeed: 5.8,
    cycleHz: 1.62,
    description:
      'Standardbred lateral 2-beat gait — same-side legs swing together with an unmistakable side-to-side rolling sway.',
  },
  {
    id: 'canter',
    group: 'Traditional Horse Gaits',
    name: 'Canter (3-Beat Right Lead)',
    beats: '3-beat: RL → (RR+FL) → FR → Air',
    cruiseSpeed: 5.4,
    maxSpeed: 7.8,
    cycleHz: 1.75,
    description:
      'Asymmetric 3-beat rocking-horse lope on the right lead with a graceful gathered moment of suspension.',
  },
  {
    id: 'gallop',
    group: 'Traditional Horse Gaits',
    name: 'Gallop (4-Beat Transverse + Flight)',
    beats: '4-beat: RL → RR → FL → FR → Flight',
    cruiseSpeed: 8.6,
    maxSpeed: 12.0,
    cycleHz: 2.15,
    description:
      'Full-speed 4-beat asymmetric gallop with dramatic airborne flight phase, extended reach, and flying turf.',
  },
  {
    id: 'tolt',
    group: 'Traditional Horse Gaits',
    name: 'Tölt (Icelandic 4-Beat Amble)',
    beats: '4-beat: RL → FL → RR → FR (no bounce)',
    cruiseSpeed: 4.5,
    maxSpeed: 6.8,
    cycleHz: 2.05,
    description:
      'Iconic Icelandic running walk: flashy high-knee front action with a glass-smooth, zero-bounce tea-tray torso.',
  },
  {
    id: 'passage',
    group: 'Traditional Horse Gaits',
    name: 'Passage (Dressage High-Step)',
    beats: '2-beat: Hovering elevated diagonal',
    cruiseSpeed: 1.9,
    maxSpeed: 3.2,
    cycleHz: 1.05,
    description:
      'Regal dressage trot in slow-motion suspension: lingering high-knee dwell, arched neck, and proud posture.',
  },
  {
    id: 'silly_walk',
    group: 'Satirical & Comedy Gaits',
    name: 'Ministry of Silly Walks (Centaur Ed.)',
    beats: 'Asymmetric 2-bar Cleese sky-kick + flamingo flick',
    cruiseSpeed: 2.15,
    maxSpeed: 4.2,
    cycleHz: 0.56,
    description:
      'Adopted from John Cleese for a 6\'7" horned centaur: deadpan British upper body, absurd sky-high FL kick with mid-air pause, crouched FR scoot, sassy RL flamingo flick & springy RR hop!',
  },
  {
    id: 'play_bow',
    group: 'Satirical & Comedy Gaits',
    name: 'Play Bow & Tippy-Taps (Excited Puppy)',
    beats: 'Idle Play Bow → Bouncy Jaunty Prance',
    cruiseSpeed: 2.9,
    maxSpeed: 4.8,
    cycleHz: 1.65,
    description:
      'Drops into an adorable front-low play bow with excited tippy-taps & head tilts when paused; springs into a happy prance on the move!',
  },
];

export function getGaitInfo(id) {
  return GAIT_CATALOG.find((g) => g.id === id) || GAIT_CATALOG[0];
}

function frac(x) {
  return x - Math.floor(x);
}

function smoothstep(edge0, edge1, x) {
  const t = THREE.MathUtils.clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

/**
 * Standard quadruped foot trajectory in stance/swing phase p in [0, 1).
 * Stance: p in [0, duty), foot sweeps smoothly backward from +stride/2 to -stride/2.
 * Swing:  p in [duty, 1), foot lifts in a crisp cycloid/bell arc back to +stride/2.
 */
function standardFootOffset(p, duty, strideX, liftZ, { dwell = 0, frontBiasX = 0, tuckZ = 0 } = {}) {
  const inStance = p < duty;
  if (inStance) {
    const s = p / duty; // 0 -> 1
    const dx = (0.5 - s) * strideX + frontBiasX;
    // Slight compliant push-down at mid-stance
    const dz = -Math.sin(s * Math.PI) * 0.012;
    return { dx, dy: 0, dz, contact: true, swingPhase: 0 };
  } else {
    let s = (p - duty) / (1 - duty); // 0 -> 1
    // Optional dressage dwell near apex
    const sApex = dwell > 0 ? s + dwell * Math.sin(s * Math.PI * 2) * -0.14 : s;
    const sc = THREE.MathUtils.clamp(sApex, 0, 1);
    // Quintic smoothstep horizontal swing
    const sx = sc * sc * sc * (sc * (sc * 6 - 15) + 10);
    const dx = (-0.5 + sx) * strideX + frontBiasX;
    // Asymmetric crisp lift arc (lifts fast, places cleanly)
    const liftShape = Math.pow(Math.sin(sc * Math.PI), dwell > 0 ? 0.65 : 1.0);
    const dz = liftZ * liftShape + tuckZ * Math.sin(sc * Math.PI);
    return { dx, dy: 0, dz, contact: false, swingPhase: sc };
  }
}

export class GaitController {
  constructor(robot) {
    this.robot = robot;
    this.gaitId = 'trot';
    this.phase = 0;
    this.idleTime = 0;
    this.smoothedQ = {};
    this.smoothedBody = {
      height: 0.85,
      pitch: 0,
      roll: 0,
      yawTwist: 0,
    };
    this.contacts = { FL: true, FR: true, RL: true, RR: true };
    this.prevContacts = { FL: true, FR: true, RL: true, RR: true };
    this.justStruck = { FL: false, FR: false, RL: false, RR: false };

    for (const name of this.robot.joints.keys()) {
      this.smoothedQ[name] = 0;
    }
  }

  setGait(id) {
    this.gaitId = id;
  }

  /**
   * Evaluate target joint pose + body rig offsets for the current frame.
   * @param {number} dt seconds
   * @param {number} speed signed forward speed (m/s)
   * @param {number} turnRate angular turn rate (rad/s, +left / -right)
   * @param {number} speedMul user stride/cadence scale
   */
  update(dt, speed, turnRate, speedMul = 1.0) {
    const info = getGaitInfo(this.gaitId);
    const absSpeed = Math.abs(speed);
    const dir = speed >= -0.05 ? 1 : -1;
    const moveBlend = smoothstep(0.05, 0.55, absSpeed);

    // Advance gait phase proportionally to speed (plus idle clock)
    this.idleTime += dt;
    const speedRatio = THREE.MathUtils.clamp(absSpeed / Math.max(0.8, info.cruiseSpeed), 0.25, 1.65);
    const effectiveHz = info.cycleHz * (0.45 + 0.55 * speedRatio) * speedMul;
    if (moveBlend > 0.01) {
      this.phase = frac(this.phase + dt * effectiveHz * dir);
    }

    const out = this._evaluateGait(this.gaitId, this.phase, this.idleTime, moveBlend, speedRatio, dir, turnRate);

    // Smooth cross-fade between gaits so dropdown switches never snap!
    const alpha = 1 - Math.exp(-dt * 14.0);
    this.smoothedBody.height = THREE.MathUtils.lerp(this.smoothedBody.height, out.bodyHeight, alpha);
    this.smoothedBody.pitch = THREE.MathUtils.lerp(this.smoothedBody.pitch, out.bodyPitch, alpha);
    this.smoothedBody.roll = THREE.MathUtils.lerp(this.smoothedBody.roll, out.bodyRoll, alpha);
    this.smoothedBody.yawTwist = THREE.MathUtils.lerp(this.smoothedBody.yawTwist, out.bodyYawTwist, alpha);

    // Solve analytical 3-DOF IK for each leg + apply optional joint overrides (e.g. Silly Walk sky-kick)
    const targetQ = { ...out.upperBody };
    for (const leg of LEG_IDS) {
      const lk = this.robot.legKin[leg];
      const foot = out.feet[leg];
      const hint = [
        this.smoothedQ[`${leg}_hip_roll`] ?? 0,
        this.smoothedQ[`${leg}_hip_pitch`] ?? -0.15,
        this.smoothedQ[`${leg}_knee`] ?? 0.25,
      ];
      let [qr, qp, qk] = this.robot.solveLegIK(leg, foot, hint);

      const ov = out.legOverrides?.[leg];
      if (ov) {
        const w = ov.weight ?? 1.0;
        if (ov.hip_roll !== undefined) qr = THREE.MathUtils.lerp(qr, ov.hip_roll, w);
        if (ov.hip_pitch !== undefined) qp = THREE.MathUtils.lerp(qp, ov.hip_pitch, w);
        if (ov.knee !== undefined) qk = THREE.MathUtils.lerp(qk, ov.knee, w);
        if (ov.hip_roll_add) qr += ov.hip_roll_add;
        if (ov.hip_pitch_add) qp += ov.hip_pitch_add;
        if (ov.knee_add) qk += ov.knee_add;
      }

      targetQ[`${leg}_hip_roll`] = qr;
      targetQ[`${leg}_hip_pitch`] = qp;
      targetQ[`${leg}_knee`] = qk;

      // Track foot strike transitions for dust/grass puffs
      const nowContact = moveBlend < 0.08 ? (out.contacts[leg] ?? true) : (out.contacts[leg] ?? true);
      this.justStruck[leg] = !this.prevContacts[leg] && nowContact;
      this.prevContacts[leg] = nowContact;
      this.contacts[leg] = nowContact;
    }

    // Smooth all actuated joints
    const jAlpha = 1 - Math.exp(-dt * 20.0);
    for (const name of Object.keys(targetQ)) {
      const prev = this.smoothedQ[name] ?? 0;
      this.smoothedQ[name] = THREE.MathUtils.lerp(prev, targetQ[name], jAlpha);
    }

    // Apply to Threehalves URDF rig
    this.robot.setJoints(this.smoothedQ);
    this.robot.baseOffset.position.z = this.smoothedBody.height;
    this.robot.bodyRig.rotation.set(
      this.smoothedBody.roll,
      this.smoothedBody.yawTwist,
      this.smoothedBody.pitch,
      'YXZ'
    );

    return {
      contacts: this.contacts,
      justStruck: this.justStruck,
      phase: this.phase,
    };
  }

  _idleUpperBody(t, turnRate) {
    const breath = Math.sin(t * 1.8);
    const look = Math.sin(t * 0.65) * 0.18 + turnRate * 0.25;
    return {
      torso_pitch: breath * 0.02,
      torso_roll: Math.sin(t * 0.9) * 0.025 - turnRate * 0.08,
      torso_yaw: turnRate * 0.14,
      neck_roll: Math.sin(t * 0.85 + 0.5) * 0.08,
      neck_pitch: 0.04 + breath * 0.025,
      head_yaw: look,
      L_shoulder_yaw: 0.04,
      L_shoulder_pitch: -0.18 + breath * 0.03,
      L_shoulder_roll: 0.08,
      L_elbow: -0.25,
      L_wrist_pitch: 0.0,
      L_wrist_yaw: 0.0,
      R_shoulder_yaw: -0.04,
      R_shoulder_pitch: 0.18 - breath * 0.03,
      R_shoulder_roll: 0.08,
      R_elbow: 0.25,
      R_wrist_pitch: 0.0,
      R_wrist_yaw: 0.0,
    };
  }

  _evaluateGait(id, p, t, move, speedRatio, dir, turnRate) {
    // Base neutral feet (slightly crouched to 0.855m so IK always has comfortable upward/downward margin)
    const baseFeet = {};
    for (const leg of LEG_IDS) {
      baseFeet[leg] = this.robot.legKin[leg].restFootBase.clone();
      baseFeet[leg].z = -0.855;
    }

    if (id === 'silly_walk') {
      return this._gaitSillyWalk(baseFeet, p, t, move, speedRatio, turnRate);
    }
    if (id === 'play_bow') {
      return this._gaitPlayBow(baseFeet, p, t, move, speedRatio, turnRate);
    }

    // Traditional horse gaits share clean biomechanical phase parameterization
    let phases, duty, stride, liftFront, liftRear, baseH, heaveAmp, heaveFreq, pitchAmp, pitchPhase, rollAmp, rollPhase;
    let dwell = 0;
    let frontBias = 0;
    let rearBias = 0;
    let leanFwd = 0;
    let armPump = 0.22;
    let teaTrayMode = false;
    let dressageArch = false;

    switch (id) {
      case 'walk':
        // 4-beat lateral: RL(0.00) -> FL(0.25) -> RR(0.50) -> FR(0.75)
        phases = { RL: 0.0, FL: 0.25, RR: 0.5, FR: 0.75 };
        duty = 0.70;
        stride = 0.34 * speedRatio;
        liftFront = 0.11;
        liftRear = 0.10;
        baseH = 0.855;
        heaveAmp = 0.018;
        heaveFreq = 2;
        pitchAmp = 0.025;
        pitchPhase = 0;
        rollAmp = 0.032;
        rollPhase = 0;
        armPump = 0.18;
        break;

      case 'trot':
        // 2-beat diagonal: (FL+RR)=0.0, (FR+RL)=0.5
        phases = { FL: 0.0, RR: 0.0, FR: 0.5, RL: 0.5 };
        duty = 0.48;
        stride = 0.48 * speedRatio;
        liftFront = 0.18;
        liftRear = 0.16;
        baseH = 0.845;
        heaveAmp = 0.055;
        heaveFreq = 2;
        pitchAmp = 0.03;
        pitchPhase = 0.2;
        rollAmp = 0.02;
        rollPhase = 0;
        armPump = 0.34;
        break;

      case 'pace':
        // 2-beat lateral: (FL+RL)=0.0, (FR+RR)=0.5
        phases = { FL: 0.0, RL: 0.0, FR: 0.5, RR: 0.5 };
        duty = 0.48;
        stride = 0.50 * speedRatio;
        liftFront = 0.16;
        liftRear = 0.16;
        baseH = 0.845;
        heaveAmp = 0.038;
        heaveFreq = 2;
        pitchAmp = 0.02;
        pitchPhase = 0;
        rollAmp = 0.105; // Iconic pacing roll sway!
        rollPhase = 0.0;
        armPump = 0.32;
        break;

      case 'canter':
        // 3-beat right lead: RL(0.00) -> RR+FL(0.28) -> FR lead(0.56) -> suspension
        phases = { RL: 0.0, RR: 0.28, FL: 0.28, FR: 0.56 };
        duty = 0.40;
        stride = 0.58 * speedRatio;
        liftFront = 0.22;
        liftRear = 0.19;
        baseH = 0.855;
        heaveAmp = 0.085;
        heaveFreq = 1;
        pitchAmp = 0.125; // Classic rocking-horse canter pitch!
        pitchPhase = -0.35;
        rollAmp = 0.04;
        rollPhase = 0.25;
        frontBias = 0.05;
        rearBias = -0.03;
        leanFwd = 0.06;
        armPump = 0.38;
        break;

      case 'gallop':
        // 4-beat transverse gallop + dramatic airborne flight phase!
        phases = { RL: 0.0, RR: 0.14, FL: 0.36, FR: 0.50 };
        duty = 0.30;
        stride = 0.72 * Math.min(speedRatio, 1.35);
        liftFront = 0.27;
        liftRear = 0.25;
        baseH = 0.865;
        heaveAmp = 0.135;
        heaveFreq = 1;
        pitchAmp = 0.185;
        pitchPhase = -0.55;
        rollAmp = 0.045;
        rollPhase = 0.2;
        frontBias = 0.08;
        rearBias = -0.06;
        leanFwd = 0.11;
        armPump = 0.52;
        break;

      case 'tolt':
        // Icelandic 4-beat running amble: flashy high front knees, glass-smooth flat torso!
        phases = { RL: 0.0, FL: 0.25, RR: 0.50, FR: 0.75 };
        duty = 0.54;
        stride = 0.44 * speedRatio;
        liftFront = 0.26; // Flashy Icelandic front lift!
        liftRear = 0.13;
        baseH = 0.855;
        heaveAmp = 0.006; // Nearly ZERO vertical bounce!
        heaveFreq = 4;
        pitchAmp = 0.008;
        pitchPhase = 0;
        rollAmp = 0.012;
        rollPhase = 0;
        frontBias = 0.06;
        teaTrayMode = true;
        break;

      case 'passage':
      default:
        // Dressage Passage: hovering slow-motion elevated diagonal trot!
        phases = { FL: 0.0, RR: 0.0, FR: 0.5, RL: 0.5 };
        duty = 0.42;
        stride = 0.26 * speedRatio;
        liftFront = 0.30;
        liftRear = 0.24;
        baseH = 0.865;
        heaveAmp = 0.068;
        heaveFreq = 2;
        pitchAmp = 0.045;
        pitchPhase = 0.0;
        rollAmp = 0.025;
        rollPhase = 0.0;
        dwell = 0.85;
        frontBias = 0.06;
        dressageArch = true;
        armPump = 0.14;
        break;
    }

    const feet = {};
    const contacts = {};
    const legOverrides = {};

    for (const leg of LEG_IDS) {
      const isFront = leg === 'FL' || leg === 'FR';
      const legP = frac(p - phases[leg]);
      const off = standardFootOffset(
        legP,
        duty,
        stride * move,
        (isFront ? liftFront : liftRear) * move,
        {
          dwell,
          frontBiasX: (isFront ? frontBias : rearBias) * move,
        }
      );

      // Slight lateral widening when turning so hooves look planted & athletic
      const latSign = leg === 'FL' || leg === 'RL' ? 1 : -1;
      const turnSpread = Math.abs(turnRate) * 0.03 * latSign;

      const f = baseFeet[leg].clone();
      f.x += off.dx;
      f.y += turnSpread;
      f.z = -baseH + off.dz;
      feet[leg] = f;
      contacts[leg] = move < 0.08 ? true : off.contact;
    }

    // Body heave/pitch/roll synced to footfall beats
    const tau2pi = p * Math.PI * 2;
    const heave = Math.sin(tau2pi * heaveFreq - Math.PI * 0.35) * heaveAmp * move;
    const bodyPitch = Math.sin(tau2pi + pitchPhase) * pitchAmp * move - leanFwd * move;
    const bodyRoll =
      Math.sin(tau2pi + rollPhase) * rollAmp * move +
      THREE.MathUtils.clamp(-turnRate * 0.14 * move, -0.18, 0.18);
    const bodyYawTwist = Math.sin(tau2pi) * (id === 'trot' || id === 'passage' ? 0.04 : 0.02) * move;

    // Expressive upper body coupled to gait biomechanics
    const idleU = this._idleUpperBody(t, turnRate);
    const upperBody = { ...idleU };

    if (teaTrayMode) {
      // Icelandic Tölt: dead-level proud torso & hands holding an imaginary pint/tea tray!
      upperBody.torso_pitch = THREE.MathUtils.lerp(idleU.torso_pitch, -0.05, move);
      upperBody.torso_roll = THREE.MathUtils.lerp(idleU.torso_roll, -bodyRoll * 0.7, move);
      upperBody.torso_yaw = turnRate * 0.22;
      upperBody.neck_pitch = 0.08;
      upperBody.neck_roll = 0.0;
      upperBody.head_yaw = turnRate * 0.32;
      upperBody.L_shoulder_pitch = -0.32;
      upperBody.L_shoulder_roll = 0.08;
      upperBody.L_elbow = -0.95;
      upperBody.L_wrist_pitch = 0.20;
      upperBody.R_shoulder_pitch = 0.32;
      upperBody.R_shoulder_roll = 0.08;
      upperBody.R_elbow = 0.95;
      upperBody.R_wrist_pitch = -0.20;
    } else if (dressageArch) {
      // Passage: proud chest, arched neck, composed dressage arms
      upperBody.torso_pitch = THREE.MathUtils.lerp(idleU.torso_pitch, -0.10, move);
      upperBody.torso_roll = Math.sin(tau2pi) * 0.05 * move;
      upperBody.torso_yaw = -Math.sin(tau2pi) * 0.10 * move + turnRate * 0.2;
      upperBody.neck_pitch = THREE.MathUtils.lerp(idleU.neck_pitch, 0.26, move);
      upperBody.neck_roll = Math.sin(tau2pi) * 0.05 * move;
      upperBody.head_yaw = turnRate * 0.35;
      upperBody.L_shoulder_pitch = -0.25 + Math.sin(tau2pi) * 0.12 * move;
      upperBody.L_elbow = -0.75;
      upperBody.R_shoulder_pitch = 0.25 + Math.sin(tau2pi) * 0.12 * move;
      upperBody.R_elbow = 0.75;
    } else {
      // Dynamic athletic upper-body counter-motion
      const swing = Math.sin(tau2pi) * move;
      const swing2 = Math.sin(tau2pi * 2) * move;
      upperBody.torso_pitch = THREE.MathUtils.lerp(
        idleU.torso_pitch,
        (leanFwd * 1.1) + Math.sin(tau2pi + pitchPhase) * (id === 'gallop' ? 0.12 : 0.05) * move,
        move
      );
      upperBody.torso_roll = THREE.MathUtils.lerp(
        idleU.torso_roll,
        -bodyRoll * (id === 'pace' ? 1.15 : 0.55) + (id === 'pace' ? swing * 0.12 : 0),
        move
      );
      upperBody.torso_yaw = THREE.MathUtils.lerp(
        idleU.torso_yaw,
        (id === 'trot' ? -swing * 0.16 : -swing * 0.08) + turnRate * 0.22,
        move
      );
      // Horse-like rhythmic head nod
      upperBody.neck_pitch = THREE.MathUtils.lerp(
        idleU.neck_pitch,
        (id === 'walk' ? swing2 * 0.10 : -Math.sin(tau2pi + pitchPhase) * (id === 'gallop' ? 0.24 : 0.12) * move),
        move
      );
      upperBody.neck_roll = THREE.MathUtils.lerp(idleU.neck_roll, -bodyRoll * 0.65, move);
      upperBody.head_yaw = THREE.MathUtils.lerp(idleU.head_yaw, turnRate * 0.42, move);

      // Left & right arm swing (remember L_shoulder_pitch negative=forward, R_shoulder_pitch positive=forward!)
      const armPhaseL = id === 'gallop' || id === 'canter' ? Math.sin(tau2pi + 0.5) : Math.sin(tau2pi);
      const armPhaseR = id === 'gallop' || id === 'canter' ? Math.sin(tau2pi + 0.3) : -Math.sin(tau2pi);
      upperBody.L_shoulder_pitch = THREE.MathUtils.lerp(
        idleU.L_shoulder_pitch,
        -0.28 - armPhaseL * armPump * move,
        move
      );
      upperBody.L_elbow = THREE.MathUtils.lerp(idleU.L_elbow, -0.55 - Math.abs(armPhaseL) * 0.35 * move, move);
      upperBody.R_shoulder_pitch = THREE.MathUtils.lerp(
        idleU.R_shoulder_pitch,
        0.28 + armPhaseR * armPump * move,
        move
      );
      upperBody.R_elbow = THREE.MathUtils.lerp(idleU.R_elbow, 0.55 + Math.abs(armPhaseR) * 0.35 * move, move);
    }

    return {
      bodyHeight: baseH + heave,
      bodyPitch,
      bodyRoll,
      bodyYawTwist,
      feet,
      contacts,
      legOverrides,
      upperBody,
    };
  }

  /**
   * THE MINISTRY OF SILLY WALKS (Centaur Edition)!
   * Asymmetric 2-bar comedy choreography built around Threehalves's exact URDF limits:
   *  - FL ("The Cleese Sky-Kick"): Winds up, launches absurdly high & straight forward
   *    (hip_pitch -> -1.95 rad, knee -> -0.15 rad), PAUSES in mid-air with a sassy hip-roll flourish,
   *    then STOMPS down crisply!
   *  - FR ("The Double Stutter-Scoot"): Rapid tiny crouched hops while the chassis dips low!
   *  - RL ("The Sassy Flamingo Flick"): Kicks way out behind the cargo rack with hip abduction flare!
   *  - RR ("The Springy Pogo"): Bouncy double-hop on the off-beat!
   *  - Upper Body: Peak deadpan British civil servant! Stiff upright torso tilting rakishly,
   *    left arm clutching an imaginary briefcase, right arm saluting/flourishing on the sky-kick,
   *    and stern deadpan head with snooty eyebrow-tilt (`neck_roll`)!
   */
  _gaitSillyWalk(baseFeet, p, t, move, speedRatio, turnRate) {
    const feet = {};
    const contacts = { FL: true, FR: true, RL: true, RR: true };
    const legOverrides = {};

    // Even when paused at idle, Threehalves strikes a snooty deadpan Ministry stance with occasional hoof-tap!
    const idleTap = Math.max(0, Math.sin(t * 4.5)) ** 6 * (Math.sin(t * 0.7) > 0.2 ? 1 : 0);

    // 1) FL: The Cleese Sky-Kick (p in [0.00, 0.50] = dramatic sky-kick + pause + stomp, [0.50, 1.00] = stance)
    let flContact = true;
    const flFoot = baseFeet.FL.clone();
    let flKickWeight = 0;
    let flHipPitch = 0;
    let flKnee = 0;
    let flHipRoll = 0;

    if (move > 0.05) {
      if (p < 0.46) {
        flContact = false;
        const s = p / 0.46; // 0..1 across sky-kick
        // Fast launch (0..0.30), dramatic mid-air PAUSE & flourish (0.30..0.76), crisp STOMP (0.76..1.0)
        let kickEnv;
        if (s < 0.30) {
          kickEnv = smoothstep(0.0, 0.30, s);
        } else if (s < 0.76) {
          // Dramatic pause with a tiny sassy mid-air wiggle!
          kickEnv = 1.0 + Math.sin((s - 0.30) * 24.0) * 0.06;
        } else {
          kickEnv = 1.0 - smoothstep(0.76, 1.0, s);
        }
        flKickWeight = THREE.MathUtils.clamp(kickEnv, 0, 1) * move;
        // Straight-leg absurdly high forward kick (inside FL_hip_pitch [-2.48, +0.81] and FL_knee [-0.21, 1.66])
        flHipPitch = -1.85 * Math.min(kickEnv, 1.08);
        flKnee = -0.14 + (1 - Math.min(kickEnv, 1.0)) * 0.35;
        flHipRoll = 0.26 * Math.sin(s * Math.PI); // Cheeky outward flourish!
        flFoot.x += 0.25 * move;
        flFoot.z = -0.60;
      } else {
        // Stance sweep from +stride to -stride with a little bounce on stomp
        const s = (p - 0.46) / 0.54;
        flFoot.x += (0.5 - s) * 0.48 * speedRatio * move;
        flFoot.z = -0.85;
      }
    } else {
      flFoot.z = -0.85 + idleTap * 0.07;
      flContact = idleTap < 0.25;
    }
    feet.FL = flFoot;
    contacts.FL = flContact;
    if (flKickWeight > 0.01) {
      legOverrides.FL = {
        weight: flKickWeight,
        hip_roll: flHipRoll,
        hip_pitch: flHipPitch,
        knee: flKnee,
      };
    }

    // 2) FR: Crouched Double Stutter-Scoot (two quick little shuffles during FL's stance!)
    const frFoot = baseFeet.FR.clone();
    let frContact = true;
    if (move > 0.05) {
      if (p >= 0.48 && p < 0.70) {
        const s = (p - 0.48) / 0.22;
        frContact = false;
        frFoot.x += (-0.20 + s * 0.36) * move;
        frFoot.z = -0.82 + Math.sin(s * Math.PI) * 0.14 * move;
      } else if (p >= 0.76 && p < 0.96) {
        // Second cheeky mini-hop!
        const s = (p - 0.76) / 0.20;
        frContact = false;
        frFoot.x += (0.04 + s * 0.22) * move;
        frFoot.z = -0.80 + Math.sin(s * Math.PI) * 0.22 * move;
      } else {
        // Deep crouch support while FL sky-kicks!
        const crouchDepth = p < 0.46 ? Math.sin((p / 0.46) * Math.PI) * 0.14 : 0;
        frFoot.x += (0.20 - p * 0.42) * move;
        frFoot.z = -0.85 + crouchDepth * move;
      }
    }
    feet.FR = frFoot;
    contacts.FR = frContact;

    // 3) RL: Sassy High Backward Flamingo Flick (p in [0.50, 0.92])
    const rlFoot = baseFeet.RL.clone();
    let rlContact = true;
    let rlOverride = null;
    if (move > 0.05) {
      if (p >= 0.50 && p < 0.92) {
        const s = (p - 0.50) / 0.42;
        rlContact = false;
        const flickEnv = Math.sin(s * Math.PI);
        // Kick way back & out with hip abduction flare! (RL_hip_roll [-0.53, +0.37], RL_hip_pitch [-1.95, +0.30])
        rlFoot.x += (-0.18 + s * 0.44) * move;
        rlFoot.z = -0.78 + flickEnv * 0.24 * move;
        rlOverride = {
          weight: flickEnv * move * 0.90,
          hip_roll: -0.38 * flickEnv,
          hip_pitch: -1.35 * flickEnv, // Dramatic high backward flamingo kick!
          knee: 1.25 * flickEnv,       // Folded-up sassy heel flourish!
        };
      } else {
        const s = frac(p - 0.92) / 0.58;
        rlFoot.x += (0.24 - s * 0.44) * move;
        rlFoot.z = -0.85;
      }
    }
    feet.RL = rlFoot;
    contacts.RL = rlContact;
    if (rlOverride) legOverrides.RL = rlOverride;

    // 4) RR: Springy Pogo Double-Hop (p in [0.16, 0.48])
    const rrFoot = baseFeet.RR.clone();
    let rrContact = true;
    if (move > 0.05) {
      if (p >= 0.16 && p < 0.46) {
        const s = (p - 0.16) / 0.30;
        rrContact = false;
        // Double-peak springy hop
        const hop = Math.abs(Math.sin(s * Math.PI * 2));
        rrFoot.x += (-0.22 + s * 0.46) * move;
        rrFoot.z = -0.84 + hop * 0.20 * move;
      } else {
        const s = frac(p - 0.46) / 0.70;
        rrFoot.x += (0.24 - s * 0.46) * move;
        rrFoot.z = -0.85;
      }
    }
    feet.RR = rrFoot;
    contacts.RR = rrContact;

    // Dramatic asymmetric chassis crouch/dip on FL sky-kick + jaunty bounce on stomp!
    const dip = p < 0.46 ? Math.sin((p / 0.46) * Math.PI) : 0;
    const bounce = p >= 0.46 ? Math.sin(((p - 0.46) / 0.54) * Math.PI * 2) : 0;
    const bodyHeight = 0.84 - dip * 0.12 * move + bounce * 0.065 * move;
    const bodyPitch = (dip * 0.14 - bounce * 0.08) * move; // Rears nose UP proudly during sky-kick!
    const bodyRoll = (dip * 0.17 - bounce * 0.11) * move - turnRate * 0.12;
    const bodyYawTwist = Math.sin(p * Math.PI * 2) * 0.14 * move;

    // PEAK BRITISH DEADPAN UPPER BODY!
    const kickWave = p < 0.46 ? Math.sin((p / 0.46) * Math.PI) : 0;
    const snootyTilt = Math.sin(p * Math.PI * 2) * 0.24 * move + Math.sin(t * 1.1) * 0.12 * (1 - move);

    const upperBody = {
      // Stiff upright gentleman torso, rakish tilt
      torso_pitch: -0.12 * kickWave * move + 0.04,
      torso_roll: -0.28 * kickWave * move + 0.18 * bounce * move,
      torso_yaw: -0.35 * kickWave * move + 0.22 * bounce * move + turnRate * 0.2,

      // Deadpan stare straight forward, snooty eyebrow tilt on neck_roll, brisk polite nod on stomp
      neck_roll: -snootyTilt,
      neck_pitch: -0.14 * kickWave * move + 0.18 * smoothstep(0.42, 0.52, p) * (1 - smoothstep(0.52, 0.68, p)) * move,
      head_yaw: 0.30 * kickWave * move + turnRate * 0.35,

      // Left arm: stiffly gripping an imaginary British leather briefcase at the side!
      L_shoulder_yaw: 0.15,
      L_shoulder_pitch: -0.08 + 0.06 * bounce * move,
      L_shoulder_roll: 0.12,
      L_elbow: -0.18,
      L_wrist_pitch: 0.12,
      L_wrist_yaw: 0.0,

      // Right arm: flamboyant counter-swing / dramatic bowler-hat flourish during the Cleese sky-kick!
      R_shoulder_yaw: -0.22 * kickWave * move,
      R_shoulder_pitch: 0.25 + 1.45 * kickWave * move - 0.35 * bounce * move,
      R_shoulder_roll: 0.18 + 0.35 * kickWave * move,
      R_elbow: 0.40 + 0.85 * kickWave * move,
      R_wrist_pitch: 0.25 * Math.sin(p * Math.PI * 4) * move,
      R_wrist_yaw: 0.25 * kickWave * move,
    };

    return {
      bodyHeight,
      bodyPitch,
      bodyRoll,
      bodyYawTwist,
      feet,
      contacts,
      legOverrides,
      upperBody,
    };
  }

  /**
   * PLAY BOW & TIPPY-TAPS:
   * When stationary/slow: adorable front-crouched Play Bow (chest low, hindquarters high,
   * alternating front-hoof tippy-taps, curious tilted head, happy waving arms).
   * When moving: springs upright into an exuberant high-stepping prance!
   */
  _gaitPlayBow(baseFeet, p, t, move, speedRatio, turnRate) {
    const bowFactor = 1.0 - move;
    const feet = {};
    const contacts = {};

    // Idle tippy-taps in play bow!
    const tapL = Math.max(0, Math.sin(t * 9.0)) ** 3 * bowFactor;
    const tapR = Math.max(0, Math.sin(t * 9.0 + Math.PI)) ** 3 * bowFactor;

    const phases = { FL: 0.0, RR: 0.0, FR: 0.5, RL: 0.5 };
    for (const leg of LEG_IDS) {
      const isFront = leg === 'FL' || leg === 'FR';
      const legP = frac(p - phases[leg]);
      const prance = standardFootOffset(
        legP,
        0.44,
        0.46 * speedRatio * move,
        (isFront ? 0.26 : 0.20) * move,
        { frontBiasX: isFront ? 0.06 * move : 0 }
      );
      const f = baseFeet[leg].clone();
      f.x += prance.dx + (isFront ? 0.12 * bowFactor : -0.05 * bowFactor);
      const bowZ = isFront ? -0.58 : -0.88;
      const tapLift = leg === 'FL' ? tapL * 0.09 : leg === 'FR' ? tapR * 0.09 : 0;
      f.z = THREE.MathUtils.lerp(bowZ + tapLift, -0.84 + prance.dz, move);
      feet[leg] = f;
      contacts[leg] = move > 0.15 ? prance.contact : tapLift < 0.025;
    }

    const pranceHeave = Math.sin(p * Math.PI * 4 - 0.8) * 0.075 * move;
    const bodyHeight = THREE.MathUtils.lerp(0.74, 0.855, move) + pranceHeave;
    const bodyPitch = THREE.MathUtils.lerp(-0.24, 0.04 * Math.sin(p * Math.PI * 2), move);
    const bodyRoll =
      Math.sin(t * 4.5) * 0.05 * bowFactor +
      Math.sin(p * Math.PI * 2) * 0.06 * move -
      turnRate * 0.14 * move;
    const bodyYawTwist = Math.sin(t * 4.5) * 0.06 * bowFactor;

    const wave = Math.sin(t * 6.5);
    const upperBody = {
      torso_pitch: THREE.MathUtils.lerp(-0.14, 0.02, move),
      torso_roll: Math.sin(t * 4.5) * 0.14 * bowFactor + Math.sin(p * Math.PI * 2) * 0.08 * move,
      torso_yaw: Math.sin(t * 2.2) * 0.18 * bowFactor + turnRate * 0.25,
      neck_roll: Math.sin(t * 1.9) * 0.28 * bowFactor + Math.sin(p * Math.PI * 2) * 0.10 * move,
      neck_pitch: THREE.MathUtils.lerp(-0.28, 0.05, move), // Looking playfully up at you during play bow!
      head_yaw: Math.sin(t * 1.5) * 0.26 * bowFactor + turnRate * 0.4,
      L_shoulder_yaw: 0.12,
      L_shoulder_pitch: THREE.MathUtils.lerp(-0.65 + wave * 0.18, -0.35 - Math.sin(p * Math.PI * 2) * 0.4, move),
      L_shoulder_roll: 0.22,
      L_elbow: -0.75 + wave * 0.25 * bowFactor,
      L_wrist_pitch: wave * 0.22 * bowFactor,
      L_wrist_yaw: 0.0,
      R_shoulder_yaw: -0.12,
      R_shoulder_pitch: THREE.MathUtils.lerp(1.35 + wave * 0.25, 0.35 + Math.sin(p * Math.PI * 2) * 0.4, move),
      R_shoulder_roll: 0.28,
      R_elbow: THREE.MathUtils.lerp(0.95 + wave * 0.32, 0.65, move),
      R_wrist_pitch: -wave * 0.25 * bowFactor,
      R_wrist_yaw: wave * 0.22 * bowFactor,
    };

    return {
      bodyHeight,
      bodyPitch,
      bodyRoll,
      bodyYawTwist,
      feet,
      contacts,
      legOverrides: {},
      upperBody,
    };
  }
}
