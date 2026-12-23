import * as THREE from 'three';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import { MTLLoader } from 'three/addons/loaders/MTLLoader.js';

export const LEG_IDS = ['FL', 'FR', 'RL', 'RR'];

// Measured exact sole contact centroids in each *_lower_leg link frame (meters)
export const HOOF_SOLE_LOCAL = {
  FL: new THREE.Vector3(-0.025690, 0.461029, 0.113037),
  FR: new THREE.Vector3( 0.025690, 0.461029, 0.113037),
  RL: new THREE.Vector3(-0.025690, 0.461029, 0.113037),
  RR: new THREE.Vector3( 0.025690, 0.461029, 0.113037),
};

export const SYMMETRY_Y = -0.240;

const LIVERY_STYLES = {
  black:   { color: 0x242830, roughness: 0.34, metalness: 0.28 },
  beige:   { color: 0xd6c7ae, roughness: 0.44, metalness: 0.14 },
  crimson: { color: 0x7c1d26, roughness: 0.32, metalness: 0.42 },
};

function parseVec3(str, fallback = [0, 0, 0]) {
  if (!str) return fallback;
  const parts = str.trim().split(/\s+/).map(Number);
  return parts.length === 3 ? parts : fallback;
}

function makeOriginMatrix(xyz, rpy) {
  const m = new THREE.Matrix4();
  const q = new THREE.Quaternion().setFromEuler(new THREE.Euler(rpy[0], rpy[1], rpy[2], 'ZYX'));
  m.compose(new THREE.Vector3(xyz[0], xyz[1], xyz[2]), q, new THREE.Vector3(1, 1, 1));
  return m;
}

function wrapAngle(a) {
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

/**
 * Shared immutable URDF + 33-mesh asset bundle loaded ONCE,
 * enabling instant zero-VRAM-duplication instantiation of an entire Threehalves swarm.
 */
export class ThreehalvesAssets {
  constructor() {
    this.linkDefs = [];
    this.jointDefs = [];
    this.linkMeshes = new Map(); // linkName -> prototype THREE.Group
    this.sharedMaterials = {
      shellByLivery: {
        black: new THREE.MeshStandardMaterial({ ...LIVERY_STYLES.black }),
        beige: new THREE.MeshStandardMaterial({ ...LIVERY_STYLES.beige }),
        crimson: new THREE.MeshStandardMaterial({ ...LIVERY_STYLES.crimson }),
      },
      gunmetal: new THREE.MeshStandardMaterial({ color: 0x3a404a, roughness: 0.36, metalness: 0.65 }),
      red: new THREE.MeshStandardMaterial({ color: 0xc62828, roughness: 0.32, metalness: 0.55 }),
      aluminum: new THREE.MeshStandardMaterial({ color: 0xcfd4dc, roughness: 0.28, metalness: 0.72 }),
      other: new Map(),
    };
  }

  _classifyMaterial(mat) {
    if (Array.isArray(mat)) {
      return mat.map((m) => this._classifyMaterial(m));
    }
    const name = (mat?.name || '').toLowerCase();
    const baseCol = mat?.color ? mat.color.clone() : new THREE.Color(0x222428);

    if (name.includes('black') || (baseCol.r < 0.08 && baseCol.g < 0.08 && baseCol.b < 0.08)) {
      return { isShell: true, material: this.sharedMaterials.shellByLivery.black };
    }
    if (name.includes('gunmetal')) {
      return { isShell: false, material: this.sharedMaterials.gunmetal };
    }
    if (name.includes('red')) {
      return { isShell: false, material: this.sharedMaterials.red };
    }
    if (name.includes('silver') || name.includes('alu') || baseCol.r > 0.65) {
      return { isShell: false, material: this.sharedMaterials.aluminum };
    }

    const key = baseCol.getHexString();
    if (!this.sharedMaterials.other.has(key)) {
      this.sharedMaterials.other.set(
        key,
        new THREE.MeshStandardMaterial({ color: baseCol, roughness: 0.45, metalness: 0.25 })
      );
    }
    return { isShell: false, material: this.sharedMaterials.other.get(key) };
  }

  async load(urdfUrl = '/urdf/threehalves_v12.urdf', onProgress = null) {
    const resp = await fetch(urdfUrl);
    if (!resp.ok) throw new Error(`Failed to fetch URDF ${urdfUrl}: ${resp.status}`);
    const xmlText = await resp.text();
    const doc = new DOMParser().parseFromString(xmlText, 'application/xml');
    const baseDir = urdfUrl.slice(0, urdfUrl.lastIndexOf('/') + 1);

    const meshTasks = [];
    for (const el of doc.querySelectorAll('robot > link')) {
      const name = el.getAttribute('name');
      this.linkDefs.push({ name });
      const meshEl = el.querySelector('visual > geometry > mesh');
      if (meshEl) {
        meshTasks.push({ name, relFile: meshEl.getAttribute('filename') });
      }
    }

    for (const el of doc.querySelectorAll('robot > joint')) {
      const name = el.getAttribute('name');
      const type = el.getAttribute('type') || 'fixed';
      const parentName = el.querySelector('parent')?.getAttribute('link');
      const childName = el.querySelector('child')?.getAttribute('link');
      const originEl = el.querySelector('origin');
      const axisEl = el.querySelector('axis');
      const limitEl = el.querySelector('limit');
      const mimicEl = el.querySelector('mimic');

      const xyz = parseVec3(originEl?.getAttribute('xyz'));
      const rpy = parseVec3(originEl?.getAttribute('rpy'));
      const axisVec = parseVec3(axisEl?.getAttribute('xyz'), [1, 0, 0]);
      const axis = new THREE.Vector3(...axisVec).normalize();
      const lower = limitEl ? parseFloat(limitEl.getAttribute('lower') ?? '-3.14159') : -Math.PI;
      const upper = limitEl ? parseFloat(limitEl.getAttribute('upper') ?? '3.14159') : Math.PI;

      this.jointDefs.push({
        name,
        type,
        parentName,
        childName,
        xyz,
        rpy,
        originMat: makeOriginMatrix(xyz, rpy),
        axis,
        lower,
        upper,
        mimic: mimicEl
          ? {
              joint: mimicEl.getAttribute('joint'),
              multiplier: parseFloat(mimicEl.getAttribute('multiplier') ?? '1'),
              offset: parseFloat(mimicEl.getAttribute('offset') ?? '0'),
            }
          : null,
      });
    }

    let loaded = 0;
    const total = meshTasks.length;
    await Promise.all(
      meshTasks.map(async ({ name, relFile }) => {
        const objUrl = baseDir + relFile;
        const mtlUrl = objUrl.replace(/\.obj$/i, '.mtl');
        const dirUrl = objUrl.slice(0, objUrl.lastIndexOf('/') + 1);
        const objFile = objUrl.slice(objUrl.lastIndexOf('/') + 1);
        const mtlFile = mtlUrl.slice(mtlUrl.lastIndexOf('/') + 1);

        const mtlLoader = new MTLLoader();
        mtlLoader.setPath(dirUrl);
        let materials = null;
        try {
          materials = await mtlLoader.loadAsync(mtlFile);
          materials.preload();
        } catch {
          // Optional MTL
        }

        const objLoader = new OBJLoader();
        objLoader.setPath(dirUrl);
        if (materials) objLoader.setMaterials(materials);
        const obj = await objLoader.loadAsync(objFile);

        obj.traverse((child) => {
          if (child.isMesh) {
            child.castShadow = true;
            child.receiveShadow = true;
            if (Array.isArray(child.material)) {
              const classified = child.material.map((m) => this._classifyMaterial(m));
              child.userData.shellSlotIndices = classified
                .map((c, idx) => (c.isShell ? idx : -1))
                .filter((idx) => idx >= 0);
              child.material = classified.map((c) => c.material);
            } else {
              const c = this._classifyMaterial(child.material);
              child.userData.isShell = c.isShell;
              child.material = c.material;
            }
          }
        });

        this.linkMeshes.set(name, obj);
        loaded++;
        if (onProgress) onProgress(loaded, total);
      })
    );
  }
}

/**
 * Lightweight articulated Threehalves V12 instance cloned from shared `ThreehalvesAssets`.
 * Shares GPU BufferGeometries & PBR Materials across the entire swarm!
 */
export class ThreehalvesRobot {
  constructor(assets) {
    this.assets = assets;

    // World-space Y-up root positioned on terrain; +X is forward, +Y is up, -Z is left
    this.root = new THREE.Group();
    this.root.name = 'threehalves_world_root';

    // Pitch/roll/heave body rig in Y-up
    this.bodyRig = new THREE.Group();
    this.root.add(this.bodyRig);

    // Coordinate adapter: URDF Z-up (+X fwd, +Y left, +Z up) -> Three.js Y-up (+X fwd, -Z left, +Y up)
    this.urdfRoot = new THREE.Group();
    this.urdfRoot.rotation.x = -Math.PI / 2;
    this.bodyRig.add(this.urdfRoot);

    // Offset base_link so symmetry plane y = -0.240 sits cleanly at centerline (0)
    this.baseOffset = new THREE.Group();
    this.baseOffset.position.set(0, -SYMMETRY_Y, 0.898);
    this.urdfRoot.add(this.baseOffset);

    this.links = new Map();
    this.joints = new Map();
    this.mimicJoints = [];
    this.legKin = {};
    this.hoofMarkers = {};
    this.shellMeshes = [];
    this.currentQ = {};

    this._buildFromAssets();
  }

  _buildFromAssets() {
    for (const def of this.assets.linkDefs) {
      const group = new THREE.Group();
      group.name = `link_${def.name}`;
      const proto = this.assets.linkMeshes.get(def.name);
      if (proto) {
        const clone = proto.clone(true);
        clone.traverse((child) => {
          if (child.isMesh) {
            // Keep material array shallow-cloned only if it contains shell slots so per-boid livery works!
            if (Array.isArray(child.material) && child.userData.shellSlotIndices?.length) {
              child.material = child.material.slice();
              this.shellMeshes.push(child);
            } else if (child.userData.isShell) {
              this.shellMeshes.push(child);
            }
          }
        });
        group.add(clone);
      }
      this.links.set(def.name, group);
    }

    for (const def of this.assets.jointDefs) {
      const originGroup = new THREE.Group();
      originGroup.position.set(def.xyz[0], def.xyz[1], def.xyz[2]);
      originGroup.rotation.set(def.rpy[0], def.rpy[1], def.rpy[2], 'ZYX');

      const pivotGroup = new THREE.Group();
      originGroup.add(pivotGroup);

      const parentGroup = this.links.get(def.parentName);
      const childGroup = this.links.get(def.childName);
      if (parentGroup && childGroup) {
        parentGroup.add(originGroup);
        pivotGroup.add(childGroup);
      }

      const jointInfo = {
        ...def,
        originGroup,
        pivotGroup,
      };
      this.joints.set(def.name, jointInfo);
      if (jointInfo.mimic) {
        this.mimicJoints.push(jointInfo);
      }
      this.currentQ[def.name] = 0;
    }

    const baseLink = this.links.get('base_link');
    this.baseOffset.add(baseLink);

    for (const leg of LEG_IDS) {
      const ll = this.links.get(`${leg}_lower_leg`);
      if (ll) {
        const marker = new THREE.Object3D();
        marker.position.copy(HOOF_SOLE_LOCAL[leg]);
        ll.add(marker);
        this.hoofMarkers[leg] = marker;
      }
    }

    this._buildLegKinematics();
  }

  setLivery(style) {
    const mat =
      this.assets.sharedMaterials.shellByLivery[style] ||
      this.assets.sharedMaterials.shellByLivery.black;
    for (const mesh of this.shellMeshes) {
      if (Array.isArray(mesh.material) && mesh.userData.shellSlotIndices) {
        for (const slot of mesh.userData.shellSlotIndices) {
          mesh.material[slot] = mat;
        }
      } else {
        mesh.material = mat;
      }
    }
  }

  _buildLegKinematics() {
    for (const leg of LEG_IDS) {
      const jRoll = this.joints.get(`${leg}_hip_roll`);
      const jPitch = this.joints.get(`${leg}_hip_pitch`);
      const jKnee = this.joints.get(`${leg}_knee`);
      const footLocal = HOOF_SOLE_LOCAL[leg].clone();

      const tRoll = jRoll.originMat.clone();
      const tRollInv = tRoll.clone().invert();
      const tPitch = jPitch.originMat.clone();
      const tPitchInv = tPitch.clone().invert();
      const tKnee = jKnee.originMat.clone();

      const qKnee = new THREE.Quaternion().setFromRotationMatrix(tKnee);
      const kneeXInUpper = new THREE.Vector3(1, 0, 0).applyQuaternion(qKnee);
      const kneeAxisSign = kneeXInUpper.x >= 0 ? 1.0 : -1.0;

      const footInH0 = footLocal.clone().applyMatrix4(tKnee).applyMatrix4(tPitch);
      const dLat = footInH0.z;
      const restFootBase = footInH0.clone().applyMatrix4(tRoll);

      const uY = jKnee.xyz[1];
      const uZ = jKnee.xyz[2];
      const l1 = Math.hypot(uY, uZ);
      const a1 = Math.atan2(uZ, uY);

      const v0 = footLocal.clone().applyQuaternion(qKnee);
      const l2 = Math.hypot(v0.y, v0.z);
      const a2 = Math.atan2(v0.z, v0.y);

      this.legKin[leg] = {
        leg,
        joints: [jRoll, jPitch, jKnee],
        tRoll,
        tRollInv,
        tPitch,
        tPitchInv,
        tKnee,
        footLocal,
        kneeAxisSign,
        dLat,
        restFootBase,
        l1,
        a1,
        l2,
        a2,
      };
    }
  }

  /**
   * Exact closed-form analytical 3-DOF leg IK (ported 1:1 from src/model/mod.rs).
   */
  solveLegIK(leg, footBase, qHint = [0, -0.15, 0.25]) {
    const lk = this.legKin[leg];
    const pH0 = footBase.clone().applyMatrix4(lk.tRollInv);
    const rYZ = Math.hypot(pH0.y, pH0.z);
    const safeR = Math.max(rYZ, Math.abs(lk.dLat) + 1e-4);

    const phi = Math.atan2(pH0.z, pH0.y);
    const alpha = Math.asin(THREE.MathUtils.clamp(lk.dLat / safeR, -1, 1));
    let qRoll = wrapAngle(phi - alpha);
    qRoll = THREE.MathUtils.clamp(qRoll, lk.joints[0].lower, lk.joints[0].upper);

    const qRollInv = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -qRoll);
    const pH = pH0.clone().applyQuaternion(qRollInv);
    const pP0 = pH.applyMatrix4(lk.tPitchInv);

    const targetTheta = Math.atan2(pP0.z, pP0.y);
    let targetR = Math.hypot(pP0.y, pP0.z);
    const minR = Math.abs(lk.l1 - lk.l2) + 0.02;
    const maxR = lk.l1 + lk.l2 - 0.004;
    targetR = THREE.MathUtils.clamp(targetR, minR, maxR);

    const cosDelta = THREE.MathUtils.clamp(
      (targetR * targetR - lk.l1 * lk.l1 - lk.l2 * lk.l2) / (2 * lk.l1 * lk.l2),
      -1,
      1
    );
    const absDelta = Math.acos(cosDelta);

    let bestInLimits = null;
    let bestAny = null;

    for (const sign of [1.0, -1.0]) {
      const delta = sign * absDelta;
      const qKnee = wrapAngle((delta + lk.a1 - lk.a2) * lk.kneeAxisSign);
      const wy = lk.l1 * Math.cos(lk.a1) + lk.l2 * Math.cos(lk.a1 + delta);
      const wz = lk.l1 * Math.sin(lk.a1) + lk.l2 * Math.sin(lk.a1 + delta);
      const qPitch = wrapAngle(targetTheta - Math.atan2(wz, wy));

      const cand = [qRoll, qPitch, qKnee];
      const cost =
        (cand[0] - qHint[0]) ** 2 +
        (cand[1] - qHint[1]) ** 2 +
        (cand[2] - qHint[2]) ** 2;

      const inLimits =
        cand[1] >= lk.joints[1].lower - 1e-4 &&
        cand[1] <= lk.joints[1].upper + 1e-4 &&
        cand[2] >= lk.joints[2].lower - 1e-4 &&
        cand[2] <= lk.joints[2].upper + 1e-4;

      if (inLimits && (!bestInLimits || cost < bestInLimits.cost)) {
        bestInLimits = { cand, cost };
      }
      if (!bestAny || cost < bestAny.cost) {
        bestAny = { cand, cost };
      }
    }

    const chosen = bestInLimits ? bestInLimits.cand : bestAny.cand;
    return [
      THREE.MathUtils.clamp(chosen[0], lk.joints[0].lower, lk.joints[0].upper),
      THREE.MathUtils.clamp(chosen[1], lk.joints[1].lower, lk.joints[1].upper),
      THREE.MathUtils.clamp(chosen[2], lk.joints[2].lower, lk.joints[2].upper),
    ];
  }

  setJoints(qMap) {
    for (const [name, rawVal] of Object.entries(qMap)) {
      const j = this.joints.get(name);
      if (!j || j.type === 'fixed' || j.mimic) continue;
      const val = THREE.MathUtils.clamp(rawVal, j.lower, j.upper);
      this.currentQ[name] = val;
      j.pivotGroup.quaternion.setFromAxisAngle(j.axis, val);
    }

    for (const mj of this.mimicJoints) {
      const driverQ = this.currentQ[mj.mimic.joint] ?? 0;
      const val = driverQ * mj.mimic.multiplier + mj.mimic.offset;
      this.currentQ[mj.name] = val;
      mj.pivotGroup.quaternion.setFromAxisAngle(mj.axis, val);
    }
  }

  getHoofWorldPosition(leg, target = new THREE.Vector3()) {
    const marker = this.hoofMarkers[leg];
    if (!marker) return target.set(0, 0, 0);
    return marker.getWorldPosition(target);
  }
}
