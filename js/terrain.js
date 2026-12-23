import * as THREE from 'three';

/**
 * Deterministic smooth 2D value noise + fBm for rolling pastoral hills.
 */
function hash2(ix, iz) {
  let n = Math.sin(ix * 127.1 + iz * 311.7) * 43758.5453123;
  return n - Math.floor(n);
}

function smoothNoise(x, z) {
  const ix = Math.floor(x);
  const iz = Math.floor(z);
  const fx = x - ix;
  const fz = z - iz;
  const ux = fx * fx * (3 - 2 * fx);
  const uz = fz * fz * (3 - 2 * fz);
  const a = hash2(ix, iz);
  const b = hash2(ix + 1, iz);
  const c = hash2(ix, iz + 1);
  const d = hash2(ix + 1, iz + 1);
  return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}

function fbm(x, z) {
  let v = 0;
  let amp = 0.5;
  let freq = 1.0;
  for (let i = 0; i < 4; i++) {
    v += amp * (smoothNoise(x * freq, z * freq) * 2 - 1);
    freq *= 2.03;
    amp *= 0.48;
  }
  return v;
}

export class GrassyHillsWorld {
  constructor(scene) {
    this.scene = scene;
    this.worldRadius = 170;
    this.hillScale = 1.0;
    this.time = 0;
    this._tmpNormal = new THREE.Vector3();

    this._buildSkyAndLighting();
    this._buildTerrain();
    this._buildGrassBlades();
    this._buildWildflowers();
    this._buildTreesAndRocks();
    this._buildMeadowRing();
    this._buildClouds();
  }

  /**
   * Sample smooth hill height at world (x, z).
   * Keeps a gentle flat clearing around spawn (0, 0) so the robot starts on an inviting meadow.
   */
  getHeight(x, z) {
    const r = Math.hypot(x, z);
    const spawnFlat = THREE.MathUtils.smoothstep(r, 3.0, 14.0);
    const broadHills =
      Math.sin(x * 0.028 + 0.4) * Math.cos(z * 0.025 - 0.3) * 4.8 +
      Math.sin((x * 0.017 - z * 0.021) + 1.2) * 3.4;
    const mediumUndulation = fbm(x * 0.045 + 10.2, z * 0.045 - 4.7) * 3.2;
    const micro = fbm(x * 0.14 - 3.1, z * 0.14 + 7.4) * 0.38;
    // Gentle valley bowl near perimeter so you feel nestled in rolling countryside
    const rim = Math.pow(Math.max(0, (r - 115) / 55), 2) * 14.0;
    return this.hillScale * spawnFlat * (broadHills + mediumUndulation + micro) + rim;
  }

  getNormal(x, z, target = new THREE.Vector3()) {
    const e = 0.35;
    const hL = this.getHeight(x - e, z);
    const hR = this.getHeight(x + e, z);
    const hD = this.getHeight(x, z - e);
    const hU = this.getHeight(x, z + e);
    return target.set(hL - hR, 2 * e, hD - hU).normalize();
  }

  /**
   * Distance to a winding dirt/clover footpath so we can color the ground subtly.
   */
  pathFactor(x, z) {
    // A scenic figure-8 / loop path around the meadow
    const angle = Math.atan2(z, x);
    const targetR = 26 + 8 * Math.sin(angle * 2 + 0.6) + 5 * Math.cos(angle * 3);
    const d = Math.abs(Math.hypot(x, z) - targetR);
    return 1.0 - THREE.MathUtils.smoothstep(d, 1.3, 3.4);
  }

  _buildSkyAndLighting() {
    this.scene.fog = new THREE.FogExp2(0xc7dff0, 0.0058);

    // Gradient sky dome
    const skyGeo = new THREE.SphereGeometry(320, 32, 20);
    const skyMat = new THREE.ShaderMaterial({
      side: THREE.BackSide,
      depthWrite: false,
      uniforms: {
        topColor: { value: new THREE.Color(0x3a7bd5) },
        midColor: { value: new THREE.Color(0x8ec5ea) },
        horizonColor: { value: new THREE.Color(0xe6f2f8) },
        sunDir: { value: new THREE.Vector3(0.55, 0.48, 0.68).normalize() },
      },
      vertexShader: `
        varying vec3 vWorldPos;
        void main() {
          vec4 wp = modelMatrix * vec4(position, 1.0);
          vWorldPos = wp.xyz;
          gl_Position = projectionMatrix * viewMatrix * wp;
        }
      `,
      fragmentShader: `
        uniform vec3 topColor;
        uniform vec3 midColor;
        uniform vec3 horizonColor;
        uniform vec3 sunDir;
        varying vec3 vWorldPos;
        void main() {
          vec3 dir = normalize(vWorldPos);
          float h = clamp(dir.y, 0.0, 1.0);
          vec3 col = mix(horizonColor, midColor, smoothstep(0.0, 0.25, h));
          col = mix(col, topColor, smoothstep(0.22, 0.85, h));
          float sunDot = max(dot(dir, normalize(sunDir)), 0.0);
          col += vec3(1.0, 0.94, 0.78) * pow(sunDot, 22.0) * 0.35;
          col += vec3(1.0, 0.98, 0.92) * smoothstep(0.996, 0.9995, sunDot) * 1.4;
          gl_FragColor = vec4(col, 1.0);
        }
      `,
    });
    this.scene.add(new THREE.Mesh(skyGeo, skyMat));

    // Warm sun + sky/grass hemisphere fill
    const hemi = new THREE.HemisphereLight(0xbbe0ff, 0x4c7036, 0.95);
    this.scene.add(hemi);

    this.sun = new THREE.DirectionalLight(0xfff5e0, 2.3);
    this.sun.position.set(35, 42, 38);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    this.sun.shadow.camera.near = 2;
    this.sun.shadow.camera.far = 160;
    const d = 38;
    this.sun.shadow.camera.left = -d;
    this.sun.shadow.camera.right = d;
    this.sun.shadow.camera.top = d;
    this.sun.shadow.camera.bottom = -d;
    this.sun.shadow.bias = -0.0005;
    this.scene.add(this.sun);
    this.scene.add(this.sun.target);

    // Subtle cool rim light so Threehalves's black anodized shell catches crisp highlights
    const rim = new THREE.DirectionalLight(0xaad0ff, 0.75);
    rim.position.set(-28, 18, -24);
    this.scene.add(rim);
  }

  _buildTerrain() {
    const size = this.worldRadius * 2;
    const segs = 180;
    const geo = new THREE.PlaneGeometry(size, size, segs, segs);
    geo.rotateX(-Math.PI / 2);

    const pos = geo.attributes.position;
    const colors = new Float32Array(pos.count * 3);
    const cMeadow = new THREE.Color(0x5ea342);
    const cLush = new THREE.Color(0x3f8232);
    const cSunlit = new THREE.Color(0x88ba4c);
    const cPath = new THREE.Color(0xbca57a);
    const cTmp = new THREE.Color();

    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i);
      const z = pos.getZ(i);
      const y = this.getHeight(x, z);
      pos.setY(i, y);

      const patch = fbm(x * 0.055 + 4.1, z * 0.055 - 2.3) * 0.5 + 0.5;
      const pf = this.pathFactor(x, z);
      cTmp.copy(cMeadow).lerp(cLush, patch * 0.7);
      if (y > 2.2) {
        cTmp.lerp(cSunlit, THREE.MathUtils.clamp((y - 2.2) / 5.0, 0, 0.65));
      }
      if (pf > 0.02) {
        cTmp.lerp(cPath, pf * 0.72);
      }
      colors[i * 3] = cTmp.r;
      colors[i * 3 + 1] = cTmp.g;
      colors[i * 3 + 2] = cTmp.b;
    }

    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geo.computeVertexNormals();

    const mat = new THREE.MeshStandardMaterial({
      vertexColors: true,
      roughness: 0.92,
      metalness: 0.0,
    });
    this.terrainMesh = new THREE.Mesh(geo, mat);
    this.terrainMesh.receiveShadow = true;
    this.scene.add(this.terrainMesh);
  }

  _buildGrassBlades() {
    // Stylized wind-swaying instanced grass tufts distributed around the hills
    const count = 16000;
    const bladeGeo = new THREE.BufferGeometry();
    // Crossed double-blade tuft (6 triangles)
    const verts = new Float32Array([
      // Blade 1
      -0.06, 0.0, 0.0,   0.06, 0.0, 0.0,   0.0, 0.34, 0.02,
      // Blade 2 (crossed)
      0.0, 0.0, -0.06,   0.0, 0.0, 0.06,   0.02, 0.30, 0.0,
      // Blade 3 (angled side blade)
      -0.05, 0.0, -0.03,  0.04, 0.0, 0.05,  -0.07, 0.25, 0.04,
    ]);
    bladeGeo.setAttribute('position', new THREE.BufferAttribute(verts, 3));
    bladeGeo.computeVertexNormals();

    this.grassUniforms = {
      uTime: { value: 0 },
    };

    const grassMat = new THREE.MeshLambertMaterial({
      color: 0xffffff,
      side: THREE.DoubleSide,
    });
    grassMat.onBeforeCompile = (shader) => {
      shader.uniforms.uTime = this.grassUniforms.uTime;
      shader.vertexShader = shader.vertexShader
        .replace(
          '#include <common>',
          `#include <common>
           uniform float uTime;`
        )
        .replace(
          '#include <begin_vertex>',
          `#include <begin_vertex>
           vec4 wp = instanceMatrix * vec4(0.0, 0.0, 0.0, 1.0);
           float sway = sin(uTime * 2.1 + wp.x * 0.22 + wp.z * 0.17) * 0.09
                      + cos(uTime * 1.3 + wp.x * 0.09 - wp.z * 0.14) * 0.05;
           float tip = smoothstep(0.0, 0.34, position.y);
           transformed.x += sway * tip * tip;
           transformed.z += sway * 0.55 * tip * tip;`
        );
    };

    const inst = new THREE.InstancedMesh(bladeGeo, grassMat, count);
    const dummy = new THREE.Object3D();
    const color = new THREE.Color();
    let placed = 0;

    for (let i = 0; i < count * 2 && placed < count; i++) {
      // Higher density within 85m of center
      const r = Math.pow(hash2(i * 1.13, 7.7), 0.65) * 95;
      const a = hash2(i * 2.71, 3.1) * Math.PI * 2;
      const x = Math.cos(a) * r;
      const z = Math.sin(a) * r;
      if (this.pathFactor(x, z) > 0.45) continue;

      const y = this.getHeight(x, z);
      dummy.position.set(x, y - 0.02, z);
      dummy.rotation.set(0, hash2(i, 9.2) * Math.PI * 2, 0);
      const s = 0.7 + hash2(i, 14.3) * 0.95;
      dummy.scale.set(s, s * (0.8 + hash2(i, 19.1) * 0.6), s);
      dummy.updateMatrix();
      inst.setMatrixAt(placed, dummy.matrix);

      const hue = 0.24 + (hash2(i, 23.4) - 0.5) * 0.06;
      const sat = 0.48 + hash2(i, 29.1) * 0.22;
      const lit = 0.34 + hash2(i, 31.7) * 0.18;
      color.setHSL(hue, sat, lit);
      inst.setColorAt(placed, color);
      placed++;
    }
    inst.count = placed;
    inst.instanceMatrix.needsUpdate = true;
    if (inst.instanceColor) inst.instanceColor.needsUpdate = true;
    inst.frustumCulled = false;
    this.scene.add(inst);
  }

  _buildWildflowers() {
    const count = 900;
    const geo = new THREE.DodecahedronGeometry(0.085, 0);
    const mat = new THREE.MeshLambertMaterial({ color: 0xffffff });
    const inst = new THREE.InstancedMesh(geo, mat, count);
    const dummy = new THREE.Object3D();
    const palette = [0xfff176, 0xffffff, 0xffb74d, 0xce93d8, 0x90caf9, 0xff8a80];
    const col = new THREE.Color();
    let placed = 0;

    for (let i = 0; i < count * 2 && placed < count; i++) {
      const r = 4 + Math.pow(hash2(i * 3.7, 1.3), 0.7) * 78;
      const a = hash2(i * 5.1, 8.9) * Math.PI * 2;
      const x = Math.cos(a) * r;
      const z = Math.sin(a) * r;
      if (this.pathFactor(x, z) > 0.35) continue;
      const y = this.getHeight(x, z);
      dummy.position.set(x, y + 0.14, z);
      const s = 0.6 + hash2(i, 41.2) * 0.8;
      dummy.scale.set(s, s * 0.65, s);
      dummy.rotation.set(0, hash2(i, 44.1) * Math.PI, 0);
      dummy.updateMatrix();
      inst.setMatrixAt(placed, dummy.matrix);
      col.setHex(palette[Math.floor(hash2(i, 51.9) * palette.length)]);
      inst.setColorAt(placed, col);
      placed++;
    }
    inst.count = placed;
    inst.instanceMatrix.needsUpdate = true;
    if (inst.instanceColor) inst.instanceColor.needsUpdate = true;
    this.scene.add(inst);
  }

  _buildTreesAndRocks() {
    const trunkGeo = new THREE.CylinderGeometry(0.18, 0.30, 2.6, 7);
    const trunkMat = new THREE.MeshStandardMaterial({ color: 0x6b4b32, roughness: 0.95 });
    const crownGeo = new THREE.IcosahedronGeometry(1.75, 1);
    const crownMat = new THREE.MeshStandardMaterial({ color: 0x3b7a36, roughness: 0.88 });
    const rockGeo = new THREE.DodecahedronGeometry(0.85, 0);
    const rockMat = new THREE.MeshStandardMaterial({ color: 0x868c90, roughness: 0.92 });

    const treeCount = 65;
    const trunks = new THREE.InstancedMesh(trunkGeo, trunkMat, treeCount);
    const crowns = new THREE.InstancedMesh(crownGeo, crownMat, treeCount * 2);
    trunks.castShadow = true;
    trunks.receiveShadow = true;
    crowns.castShadow = true;
    crowns.receiveShadow = true;

    const dummy = new THREE.Object3D();
    const col = new THREE.Color();
    let tIdx = 0;
    let cIdx = 0;

    for (let i = 0; i < 220 && tIdx < treeCount; i++) {
      const r = 14 + hash2(i * 4.3, 12.1) * 98;
      const a = hash2(i * 6.7, 2.4) * Math.PI * 2;
      const x = Math.cos(a) * r;
      const z = Math.sin(a) * r;
      if (this.pathFactor(x, z) > 0.25) continue;

      const y = this.getHeight(x, z);
      const scale = 0.8 + hash2(i, 61.3) * 0.85;
      dummy.position.set(x, y + 1.2 * scale, z);
      dummy.rotation.set(0, hash2(i, 62.1) * Math.PI * 2, (hash2(i, 63.2) - 0.5) * 0.08);
      dummy.scale.set(scale, scale, scale);
      dummy.updateMatrix();
      trunks.setMatrixAt(tIdx, dummy.matrix);

      // Primary crown puff
      dummy.position.set(x, y + 3.1 * scale, z);
      dummy.scale.set(scale * 1.05, scale * 0.95, scale * 1.05);
      dummy.updateMatrix();
      crowns.setMatrixAt(cIdx, dummy.matrix);
      col.setHSL(0.28 + (hash2(i, 71.1) - 0.5) * 0.06, 0.45, 0.30 + hash2(i, 72.3) * 0.12);
      crowns.setColorAt(cIdx, col);
      cIdx++;

      // Secondary upper-side crown puff
      dummy.position.set(x + 0.6 * scale, y + 3.8 * scale, z - 0.4 * scale);
      dummy.scale.set(scale * 0.72, scale * 0.72, scale * 0.72);
      dummy.updateMatrix();
      crowns.setMatrixAt(cIdx, dummy.matrix);
      col.offsetHSL(0.01, 0.02, 0.04);
      crowns.setColorAt(cIdx, col);
      cIdx++;

      tIdx++;
    }
    trunks.count = tIdx;
    crowns.count = cIdx;
    trunks.instanceMatrix.needsUpdate = true;
    crowns.instanceMatrix.needsUpdate = true;
    if (crowns.instanceColor) crowns.instanceColor.needsUpdate = true;
    this.scene.add(trunks);
    this.scene.add(crowns);

    // Scenic boulders
    const rockCount = 40;
    const rocks = new THREE.InstancedMesh(rockGeo, rockMat, rockCount);
    rocks.castShadow = true;
    rocks.receiveShadow = true;
    let rIdx = 0;
    for (let i = 0; i < 120 && rIdx < rockCount; i++) {
      const r = 10 + hash2(i * 9.1, 4.4) * 90;
      const a = hash2(i * 2.2, 88.3) * Math.PI * 2;
      const x = Math.cos(a) * r;
      const z = Math.sin(a) * r;
      if (this.pathFactor(x, z) > 0.25) continue;
      const y = this.getHeight(x, z);
      const sx = 0.5 + hash2(i, 91.1) * 1.1;
      const sy = 0.35 + hash2(i, 92.2) * 0.6;
      const sz = 0.5 + hash2(i, 93.3) * 1.0;
      dummy.position.set(x, y + sy * 0.3, z);
      dummy.rotation.set(hash2(i, 94.1) * 3, hash2(i, 95.1) * 3, hash2(i, 96.1) * 3);
      dummy.scale.set(sx, sy, sz);
      dummy.updateMatrix();
      rocks.setMatrixAt(rIdx++, dummy.matrix);
    }
    rocks.count = rIdx;
    rocks.instanceMatrix.needsUpdate = true;
    this.scene.add(rocks);
  }

  _buildMeadowRing() {
    // Playful wooden pasture fence posts along a scenic hillside arc (gives great speed reference!)
    const postGeo = new THREE.BoxGeometry(0.14, 1.15, 0.14);
    const railGeo = new THREE.BoxGeometry(3.2, 0.09, 0.07);
    const woodMat = new THREE.MeshStandardMaterial({ color: 0x8f6b47, roughness: 0.9 });

    const group = new THREE.Group();
    const numPosts = 22;
    const startAngle = -0.8;
    const arcStep = 0.14;
    let prevPos = null;

    for (let i = 0; i < numPosts; i++) {
      const ang = startAngle + i * arcStep;
      const rad = 18.5;
      const x = Math.cos(ang) * rad;
      const z = Math.sin(ang) * rad;
      const y = this.getHeight(x, z);

      const post = new THREE.Mesh(postGeo, woodMat);
      post.position.set(x, y + 0.5, z);
      post.castShadow = true;
      post.receiveShadow = true;
      group.add(post);

      const cur = new THREE.Vector3(x, y, z);
      if (prevPos) {
        const mid = prevPos.clone().add(cur).multiplyScalar(0.5);
        const dir = cur.clone().sub(prevPos);
        const len = dir.length();
        const yaw = Math.atan2(-dir.z, dir.x);
        const pitch = Math.atan2(dir.y, Math.hypot(dir.x, dir.z));

        for (const hOff of [0.42, 0.82]) {
          const rail = new THREE.Mesh(railGeo, woodMat);
          rail.scale.x = len / 3.2;
          rail.position.set(mid.x, mid.y + hOff, mid.z);
          rail.rotation.order = 'YXZ';
          rail.rotation.y = yaw;
          rail.rotation.z = pitch;
          rail.castShadow = true;
          group.add(rail);
        }
      }
      prevPos = cur;
    }
    this.scene.add(group);
  }

  _buildClouds() {
    this.clouds = new THREE.Group();
    const geo = new THREE.IcosahedronGeometry(1, 1);
    const mat = new THREE.MeshLambertMaterial({ color: 0xffffff, transparent: true, opacity: 0.88 });
    for (let i = 0; i < 18; i++) {
      const cluster = new THREE.Group();
      const angle = (i / 18) * Math.PI * 2 + hash2(i, 101.2) * 0.4;
      const dist = 55 + hash2(i, 102.3) * 115;
      cluster.position.set(Math.cos(angle) * dist, 38 + hash2(i, 103.4) * 18, Math.sin(angle) * dist);
      for (let p = 0; p < 4; p++) {
        const puff = new THREE.Mesh(geo, mat);
        puff.position.set((p - 1.5) * 3.4, (hash2(i * 4 + p, 105.1) - 0.5) * 1.5, (hash2(i * 4 + p, 106.2) - 0.5) * 2.5);
        const s = 3.2 + hash2(i * 4 + p, 107.3) * 2.8;
        puff.scale.set(s * 1.4, s * 0.62, s);
        cluster.add(puff);
      }
      this.clouds.add(cluster);
    }
    this.scene.add(this.clouds);
  }

  update(dt, focusX, focusZ) {
    this.time += dt;
    if (this.grassUniforms) {
      this.grassUniforms.uTime.value = this.time;
    }
    if (this.clouds) {
      this.clouds.rotation.y += dt * 0.004;
    }
    // Keep directional shadow frustum centered on Threehalves for crisp shadows everywhere!
    if (this.sun) {
      this.sun.position.set(focusX + 32, 40, focusZ + 34);
      this.sun.target.position.set(focusX, this.getHeight(focusX, focusZ), focusZ);
      this.sun.target.updateMatrixWorld();
    }
  }
}
