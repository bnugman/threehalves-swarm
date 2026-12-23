import * as THREE from 'three';
import { ThreehalvesRobot, LEG_IDS } from './robot.js';
import { GaitController, getGaitInfo } from './gaits.js';

function wrapAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

const MIXED_PATTERN = ['black', 'black', 'beige', 'black', 'beige', 'black', 'crimson', 'beige', 'black', 'black'];

/**
 * Manages a configurable swarm of 1..30 Threehalves V12 robots.
 * Agent 0 is the player/auto-cruise leader; Agents 1..N-1 flock with classic
 * Craig Reynolds boids rules (separation, alignment, cohesion) + gentle shepherd
 * attraction toward the leader over the rolling grassy hills.
 */
export class ThreehalvesSwarm {
  constructor(scene, assets, world, particles) {
    this.scene = scene;
    this.assets = assets;
    this.world = world;
    this.particles = particles;

    this.agents = []; // pool of created agents
    this.activeCount = 0;
    this.gaitId = 'trot';
    this.liveryMode = 'mixed'; // 'mixed' | 'black' | 'beige' | 'crimson'
    this.syncCadence = false;

    // Reusable math temporaries
    this._tmpNormal = new THREE.Vector3();
    this._fwdFlat = new THREE.Vector3();
    this._xAxis = new THREE.Vector3();
    this._zAxis = new THREE.Vector3();
    this._basisMat = new THREE.Matrix4();
    this._hoofPos = new THREE.Vector3();
  }

  get leader() {
    return this.agents[0];
  }

  _createAgent(index) {
    const robot = new ThreehalvesRobot(this.assets);
    const gaitCtrl = new GaitController(robot);
    gaitCtrl.setGait(this.gaitId);

    // Organic per-boid phase desync & subtle stride personality
    const phaseOffset = index === 0 ? 0.0 : ((index * 0.6180339887) % 1.0);
    gaitCtrl.phase = phaseOffset;
    gaitCtrl.idleTime = phaseOffset * 6.28;

    const mixedLivery = index === 0 ? 'black' : MIXED_PATTERN[index % MIXED_PATTERN.length];
    const agent = {
      index,
      robot,
      gaitCtrl,
      mixedLivery,
      x: 0,
      z: 0,
      vx: 0,
      vz: 0,
      heading: 0.35,
      speed: 0,
      turnRate: 0,
      smoothNormal: new THREE.Vector3(0, 1, 0),
      speedBias: index === 0 ? 1.0 : 0.90 + ((index * 37) % 21) * 0.01,
      wanderSeed: index * 2.39996,
      lastResult: null,
    };

    this._applyAgentLivery(agent);
    this.scene.add(robot.root);
    this.agents.push(agent);
    return agent;
  }

  _spawnPositionNearLeader(index) {
    const lead = this.agents[0];
    const lx = lead ? lead.x : 0;
    const lz = lead ? lead.z : 0;
    const lh = lead ? lead.heading : 0.35;

    if (index === 0) {
      return { x: 0, z: 0, heading: 0.35 };
    }
    // Golden-angle spiral formation loosely behind & beside the leader (minimum 3.2m spacing)
    const ring = Math.sqrt(index);
    const radius = 3.2 + ring * 2.6;
    const angle = lh + Math.PI + (index * 2.399963);
    const x = lx + Math.cos(angle) * radius;
    const z = lz - Math.sin(angle) * radius;
    return { x, z, heading: lh + ((index % 5) - 2) * 0.12 };
  }

  setCount(count) {
    const target = Math.max(1, Math.min(30, Math.round(count)));
    while (this.agents.length < target) {
      const idx = this.agents.length;
      const a = this._createAgent(idx);
      const sp = this._spawnPositionNearLeader(idx);
      a.x = sp.x;
      a.z = sp.z;
      a.heading = sp.heading;
      a.speed = this.agents[0]?.speed ?? 0;
      a.vx = Math.cos(a.heading) * a.speed;
      a.vz = -Math.sin(a.heading) * a.speed;
      this._placeAgentOnTerrain(a, 1.0);
    }

    for (let i = 0; i < this.agents.length; i++) {
      const a = this.agents[i];
      const wasHidden = !a.robot.root.visible;
      const shouldShow = i < target;
      a.robot.root.visible = shouldShow;
      if (shouldShow && wasHidden && i > 0) {
        // Re-spawn cleanly near the flock when count is turned back up
        const sp = this._spawnPositionNearLeader(i);
        a.x = sp.x;
        a.z = sp.z;
        a.heading = sp.heading;
        a.speed = this.agents[0].speed * 0.85;
        a.vx = Math.cos(a.heading) * a.speed;
        a.vz = -Math.sin(a.heading) * a.speed;
        this._placeAgentOnTerrain(a, 1.0);
      }
    }
    this.activeCount = target;
  }

  setGait(id) {
    this.gaitId = id;
    for (const a of this.agents) {
      a.gaitCtrl.setGait(id);
    }
  }

  setLiveryMode(mode) {
    this.liveryMode = mode;
    for (const a of this.agents) {
      this._applyAgentLivery(a);
    }
  }

  _applyAgentLivery(agent) {
    const style = this.liveryMode === 'mixed' ? agent.mixedLivery : this.liveryMode;
    agent.robot.setLivery(style);
  }

  resetFormation() {
    for (let i = 0; i < this.agents.length; i++) {
      const a = this.agents[i];
      if (i === 0) {
        a.x = 0;
        a.z = 0;
        a.heading = 0.35;
      } else {
        const sp = this._spawnPositionNearLeader(i);
        a.x = sp.x;
        a.z = sp.z;
        a.heading = sp.heading;
      }
      a.speed = 0;
      a.turnRate = 0;
      a.vx = 0;
      a.vz = 0;
      a.smoothNormal.set(0, 1, 0);
      this._placeAgentOnTerrain(a, 1.0);
    }
  }

  _placeAgentOnTerrain(a, normalBlend) {
    const groundY = this.world.getHeight(a.x, a.z);
    this.world.getNormal(a.x, a.z, this._tmpNormal);
    a.smoothNormal.lerp(this._tmpNormal, normalBlend).normalize();

    this._fwdFlat.set(Math.cos(a.heading), 0, -Math.sin(a.heading));
    this._xAxis
      .copy(this._fwdFlat)
      .addScaledVector(a.smoothNormal, -this._fwdFlat.dot(a.smoothNormal))
      .normalize();
    this._zAxis.crossVectors(this._xAxis, a.smoothNormal).normalize();
    this._basisMat.makeBasis(this._xAxis, a.smoothNormal, this._zAxis);

    a.robot.root.position.set(a.x, groundY, a.z);
    a.robot.root.quaternion.setFromRotationMatrix(this._basisMat);
    return groundY;
  }

  /**
   * Step the Leader (agent 0) and all Boids (agents 1..activeCount-1).
   */
  update(dt, leaderTargetSpeed, leaderTargetTurn, cadenceMul, timeSec) {
    const info = getGaitInfo(this.gaitId);
    const n = this.activeCount;
    if (n === 0) return null;

    // 1. Update Leader (Agent 0)
    const lead = this.agents[0];
    const accelLead = 1 - Math.exp(-dt * 4.5);
    lead.speed = THREE.MathUtils.lerp(lead.speed, leaderTargetSpeed, accelLead);
    lead.turnRate = THREE.MathUtils.lerp(lead.turnRate, leaderTargetTurn, 1 - Math.exp(-dt * 8.0));
    const leadTurnScale = Math.abs(lead.speed) > 0.15 ? 1.0 : 0.75;
    lead.heading = wrapAngle(lead.heading + lead.turnRate * leadTurnScale * dt);
    lead.vx = Math.cos(lead.heading) * lead.speed;
    lead.vz = -Math.sin(lead.heading) * lead.speed;
    lead.x += lead.vx * dt;
    lead.z += lead.vz * dt;

    const leadDist = Math.hypot(lead.x, lead.z);
    if (leadDist > 125) {
      lead.x *= 125 / leadDist;
      lead.z *= 125 / leadDist;
    }

    // 2. Update Boids (Agents 1..n-1) with Craig Reynolds separation + alignment + cohesion + shepherd follow
    const sepRadius = 3.25;
    const alignRadius = 12.0;
    const cohRadius = 16.0;
    const baseCruise = info.cruiseSpeed * cadenceMul;
    const maxBoidSpeed = info.maxSpeed * cadenceMul * 1.05;
    const leadMoving = Math.abs(lead.speed) > 0.30;

    // Target flank point slightly behind leader so the herd fans out cinematically around the player
    const leadBackX = lead.x - Math.cos(lead.heading) * 3.5;
    const leadBackZ = lead.z + Math.sin(lead.heading) * 3.5;

    for (let i = 1; i < n; i++) {
      const b = this.agents[i];
      let sepX = 0, sepZ = 0;
      let aliX = 0, aliZ = 0, aliN = 0;
      let cohX = 0, cohZ = 0, cohN = 0;

      for (let j = 0; j < n; j++) {
        if (i === j) continue;
        const o = this.agents[j];
        const dx = b.x - o.x;
        const dz = b.z - o.z;
        const d2 = dx * dx + dz * dz;
        if (d2 < 1e-6) continue;
        const d = Math.sqrt(d2);

        // Separation (stronger push away from leader & close neighbors to prevent clipping)
        if (d < sepRadius) {
          const w = ((sepRadius - d) / sepRadius) ** 2 * (j === 0 ? 1.55 : 1.25);
          sepX += (dx / d) * w;
          sepZ += (dz / d) * w;
        }
        // Alignment
        if (d < alignRadius) {
          const w = j === 0 ? 1.8 : 1.0;
          aliX += o.vx * w;
          aliZ += o.vz * w;
          aliN += w;
        }
        // Cohesion
        if (d < cohRadius) {
          cohX += o.x;
          cohZ += o.z;
          cohN += 1;
        }
      }

      let steerX = sepX * 9.5;
      let steerZ = sepZ * 9.5;

      if (aliN > 0) {
        const avgVx = aliX / aliN;
        const avgVz = aliZ / aliN;
        steerX += (avgVx - b.vx) * 1.15;
        steerZ += (avgVz - b.vz) * 1.15;
      }

      if (cohN > 0) {
        const cx = cohX / cohN - b.x;
        const cz = cohZ / cohN - b.z;
        steerX += cx * 0.28;
        steerZ += cz * 0.28;
      }

      // Shepherd attraction toward the leader's moving pasture zone
      const toLeadX = leadBackX - b.x;
      const toLeadZ = leadBackZ - b.z;
      const distLead = Math.hypot(toLeadX, toLeadZ);
      const comfortRadius = 4.5 + Math.sqrt(n) * 1.9;
      if (distLead > comfortRadius) {
        const pull = Math.min((distLead - comfortRadius) * 0.55, 6.0);
        steerX += (toLeadX / distLead) * pull;
        steerZ += (toLeadZ / distLead) * pull;
      } else if (leadMoving) {
        // Gentle flanking alignment with leader forward flow
        steerX += Math.cos(lead.heading) * 1.1;
        steerZ += -Math.sin(lead.heading) * 1.1;
      }

      // Organic micro-wander so boids gently weave rather than locking into rigid triangles
      const wanderA = Math.sin(timeSec * 0.65 + b.wanderSeed) * 0.9;
      steerX += Math.cos(b.heading + wanderA) * 0.45;
      steerZ += -Math.sin(b.heading + wanderA) * 0.45;

      // Soft meadow perimeter boundary turn-back
      const bDist = Math.hypot(b.x, b.z);
      if (bDist > 118) {
        const push = (bDist - 118) * 0.9;
        steerX -= (b.x / bDist) * push;
        steerZ -= (b.z / bDist) * push;
      }

      // Integrate desired velocity
      let desVx = b.vx + steerX * dt * 2.2;
      let desVz = b.vz + steerZ * dt * 2.2;
      let desSpd = Math.hypot(desVx, desVz);

      // Speed regulation: match active gait's cruise speed when flock is moving;
      // settle down gracefully into idle/play-bow when player stops and boid is near herd!
      const sepUrgency = Math.hypot(sepX, sepZ);
      let targetSpd;
      if (!leadMoving && distLead < comfortRadius + 3.5 && sepUrgency < 0.25) {
        targetSpd = 0.0;
      } else {
        const catchup = distLead > comfortRadius + 4.0 ? Math.min(1.45, 1.0 + (distLead - comfortRadius) * 0.04) : 1.0;
        const leadRef = leadMoving ? Math.max(Math.abs(lead.speed), baseCruise * 0.75) : baseCruise * 0.65;
        targetSpd = Math.min(maxBoidSpeed, leadRef * b.speedBias * catchup);
      }

      if (desSpd > 0.08 && (targetSpd > 0.05 || sepUrgency > 0.25)) {
        const desiredHeading = Math.atan2(-desVz, desVx);
        const hErr = wrapAngle(desiredHeading - b.heading);
        const maxTurn = 2.35;
        const desiredTurn = THREE.MathUtils.clamp(hErr * 3.0, -maxTurn, maxTurn);
        b.turnRate = THREE.MathUtils.lerp(b.turnRate, desiredTurn, 1 - Math.exp(-dt * 8.0));
        b.heading = wrapAngle(b.heading + b.turnRate * dt);

        // Slow slightly during sharp turns
        const turnSlow = 1.0 - Math.min(0.35, Math.abs(hErr) * 0.28);
        const finalTarget = Math.max(targetSpd * turnSlow, sepUrgency > 0.25 ? 1.2 : 0.0);
        b.speed = THREE.MathUtils.lerp(b.speed, finalTarget, 1 - Math.exp(-dt * 3.8));
      } else {
        b.turnRate = THREE.MathUtils.lerp(b.turnRate, 0, 1 - Math.exp(-dt * 6.0));
        b.speed = THREE.MathUtils.lerp(b.speed, 0, 1 - Math.exp(-dt * 3.5));
      }

      b.vx = Math.cos(b.heading) * b.speed;
      b.vz = -Math.sin(b.heading) * b.speed;
      b.x += b.vx * dt;
      b.z += b.vz * dt;
    }

    // 3. Place all active agents on terrain & animate their full URDF IK gaits + hoof dust!
    const normAlpha = 1 - Math.exp(-dt * 8.5);
    const puffBudget = n > 12 ? 0.5 : 1.0;
    for (let i = 0; i < n; i++) {
      const a = this.agents[i];
      this._placeAgentOnTerrain(a, normAlpha);

      if (this.syncCadence && i > 0) {
        a.gaitCtrl.phase = lead.gaitCtrl.phase;
      }

      const res = a.gaitCtrl.update(dt, a.speed, a.turnRate, cadenceMul);
      a.lastResult = res;
      a.robot.root.updateMatrixWorld(true);

      // Hoof dust/turf puffs (all legs for leader; sampled cleanly for large herds)
      if (Math.abs(a.speed) > 0.4 || this.gaitId === 'silly_walk') {
        const intensity = THREE.MathUtils.clamp(Math.abs(a.speed) / 4.5, 0.45, 1.7) * puffBudget;
        for (const leg of LEG_IDS) {
          if (res.justStruck[leg] && (i === 0 || n <= 14 || Math.random() < 0.6)) {
            a.robot.getHoofWorldPosition(leg, this._hoofPos);
            this._hoofPos.y = this.world.getHeight(this._hoofPos.x, this._hoofPos.z);
            const extra = this.gaitId === 'silly_walk' && leg === 'FL' ? 1.55 : 1.0;
            this.particles.burst(this._hoofPos, intensity * extra);
          }
        }
      }
    }

    return lead.lastResult;
  }

  /**
   * Compute centroid of the active swarm (for Wide Herd camera framing & sun shadow centering).
   */
  getCentroid(target = new THREE.Vector3()) {
    let sx = 0, sz = 0;
    const n = Math.max(1, this.activeCount);
    for (let i = 0; i < n; i++) {
      sx += this.agents[i].x;
      sz += this.agents[i].z;
    }
    const cx = sx / n;
    const cz = sz / n;
    return target.set(cx, this.world.getHeight(cx, cz), cz);
  }
}
