import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { GrassyHillsWorld } from './terrain.js';
import { ThreehalvesAssets, LEG_IDS } from './robot.js';
import { GAIT_CATALOG, getGaitInfo } from './gaits.js';
import { ThreehalvesSwarm } from './boids.js';

/**
 * Lightweight hoof-strike grass/dust puff particle pool sized for a full herd.
 */
class HoofParticles {
  constructor(scene) {
    this.max = 360;
    this.idx = 0;
    this.geo = new THREE.DodecahedronGeometry(0.06, 0);
    this.mat = new THREE.MeshLambertMaterial({ color: 0xbda87c, transparent: true, opacity: 0.72 });
    this.mesh = new THREE.InstancedMesh(this.geo, this.mat, this.max);
    this.mesh.instanceMatrix.setUsage(THREE.DynamicDrawUsage);
    this.mesh.frustumCulled = false;

    this.items = Array.from({ length: this.max }, () => ({
      active: false,
      age: 0,
      life: 0.6,
      pos: new THREE.Vector3(),
      vel: new THREE.Vector3(),
      scale: 1,
    }));
    this.dummy = new THREE.Object3D();
    for (let i = 0; i < this.max; i++) {
      this.dummy.scale.set(0, 0, 0);
      this.dummy.updateMatrix();
      this.mesh.setMatrixAt(i, this.dummy.matrix);
    }
    scene.add(this.mesh);
  }

  burst(worldPos, intensity = 1.0) {
    const n = Math.min(6, Math.max(2, Math.round(2 + intensity * 2.5)));
    for (let k = 0; k < n; k++) {
      const p = this.items[this.idx];
      this.idx = (this.idx + 1) % this.max;
      p.active = true;
      p.age = 0;
      p.life = 0.32 + Math.random() * 0.36;
      p.pos.copy(worldPos).add(
        new THREE.Vector3(
          (Math.random() - 0.5) * 0.14,
          0.04,
          (Math.random() - 0.5) * 0.14
        )
      );
      const a = Math.random() * Math.PI * 2;
      const spd = (0.4 + Math.random() * 1.05) * intensity;
      p.vel.set(Math.cos(a) * spd, 0.65 + Math.random() * 1.05 * intensity, Math.sin(a) * spd);
      p.scale = (0.55 + Math.random() * 0.85) * Math.min(intensity, 1.4);
    }
  }

  update(dt) {
    let dirty = false;
    for (let i = 0; i < this.max; i++) {
      const p = this.items[i];
      if (!p.active) continue;
      dirty = true;
      p.age += dt;
      if (p.age >= p.life) {
        p.active = false;
        this.dummy.scale.set(0, 0, 0);
        this.dummy.updateMatrix();
        this.mesh.setMatrixAt(i, this.dummy.matrix);
        continue;
      }
      p.vel.y -= 4.2 * dt;
      p.pos.addScaledVector(p.vel, dt);
      const t = p.age / p.life;
      const s = p.scale * Math.sin(t * Math.PI) * (1.2 - 0.4 * t);
      this.dummy.position.copy(p.pos);
      this.dummy.scale.setScalar(Math.max(0.001, s));
      this.dummy.rotation.set(p.age * 4, p.age * 3, 0);
      this.dummy.updateMatrix();
      this.mesh.setMatrixAt(i, this.dummy.matrix);
    }
    if (dirty) {
      this.mesh.instanceMatrix.needsUpdate = true;
    }
  }
}

class GaitStripChart {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext('2d');
    this.w = canvas.width;
    this.h = canvas.height;
    this.cols = 150;
    this.history = Array.from({ length: this.cols }, () => ({ FL: true, FR: true, RL: true, RR: true }));
    this.acc = 0;
  }

  push(dt, contacts) {
    this.acc += dt;
    const step = 1 / 45;
    while (this.acc >= step) {
      this.acc -= step;
      this.history.shift();
      this.history.push({ ...contacts });
    }
    this.draw();
  }

  draw() {
    const ctx = this.ctx;
    ctx.clearRect(0, 0, this.w, this.h);
    const colors = {
      FL: '#7ee081',
      FR: '#4cc9f0',
      RL: '#ffd166',
      RR: '#ff758f',
    };
    const rowH = this.h / 4;
    const colW = this.w / this.cols;

    for (let r = 0; r < 4; r++) {
      const leg = LEG_IDS[r];
      const y = r * rowH + 2;
      const barH = rowH - 4;
      ctx.fillStyle = 'rgba(255,255,255,0.04)';
      ctx.fillRect(0, y, this.w, barH);

      ctx.fillStyle = colors[leg];
      for (let c = 0; c < this.cols; c++) {
        if (this.history[c][leg]) {
          ctx.fillRect(c * colW, y, Math.ceil(colW), barH);
        }
      }
      ctx.fillStyle = 'rgba(255,255,255,0.7)';
      ctx.font = 'bold 9px ui-monospace, monospace';
      ctx.fillText(leg, 4, y + barH - 1.5);
    }
  }
}

async function boot() {
  const host = document.getElementById('canvas-host');
  const loaderOverlay = document.getElementById('loading-overlay');
  const loaderBar = document.getElementById('loader-bar');
  const loaderStatus = document.getElementById('loader-status');

  const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(window.innerWidth, window.innerHeight);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.08;
  host.appendChild(renderer.domElement);

  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(48, window.innerWidth / window.innerHeight, 0.1, 450);

  const controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.08;
  controls.maxPolarAngle = Math.PI * 0.495;
  controls.minDistance = 2.0;
  controls.maxDistance = 42.0;

  // Build rolling grassy hills & shared asset bundle
  const world = new GrassyHillsWorld(scene);
  const particles = new HoofParticles(scene);

  const assets = new ThreehalvesAssets();
  try {
    await assets.load('./urdf/threehalves_v12.urdf', (done, total) => {
      const pct = Math.round((done / total) * 100);
      loaderBar.style.width = `${pct}%`;
      loaderStatus.textContent = `Loaded ${done} / ${total} shared Threehalves meshes...`;
    });
  } catch (err) {
    loaderStatus.textContent = `Error loading robot: ${err.message}`;
    console.error(err);
    return;
  }

  // Spawn default swarm of 10 boids!
  const DEFAULT_SWARM = 10;
  const swarm = new ThreehalvesSwarm(scene, assets, world, particles);
  swarm.setCount(DEFAULT_SWARM);

  // Populate gait dropdown
  const gaitSelect = document.getElementById('gait-select');
  const gaitBeatsEl = document.getElementById('gait-beats');
  const gaitDescEl = document.getElementById('gait-desc');
  const groups = new Map();
  for (const g of GAIT_CATALOG) {
    if (!groups.has(g.group)) {
      const og = document.createElement('optgroup');
      og.label = g.group;
      gaitSelect.appendChild(og);
      groups.set(g.group, og);
    }
    const opt = document.createElement('option');
    opt.value = g.id;
    opt.textContent = g.name;
    groups.get(g.group).appendChild(opt);
  }

  function applyGaitSelection(id) {
    gaitSelect.value = id;
    swarm.setGait(id);
    const info = getGaitInfo(id);
    gaitBeatsEl.textContent = info.beats;
    gaitDescEl.textContent = info.description;
  }
  applyGaitSelection('trot');

  gaitSelect.addEventListener('change', () => {
    applyGaitSelection(gaitSelect.value);
    gaitSelect.blur();
  });

  // Swarm size slider + numeric input
  const swarmSlider = document.getElementById('swarm-slider');
  const swarmNum = document.getElementById('swarm-num');
  const swarmLabel = document.getElementById('swarm-label');
  const herdVal = document.getElementById('herd-val');

  function applySwarmCount(val) {
    const c = Math.max(1, Math.min(30, parseInt(val, 10) || 1));
    swarm.setCount(c);
    swarmSlider.value = String(c);
    swarmNum.value = String(c);
    swarmLabel.textContent = c === 1 ? '1 Threehalves (Solo)' : `${c} Threehalves`;
    herdVal.textContent = c === 1 ? 'Solo mode' : `Herd: ${c} boids`;
  }
  applySwarmCount(DEFAULT_SWARM);

  swarmSlider.addEventListener('input', () => applySwarmCount(swarmSlider.value));
  swarmNum.addEventListener('change', () => {
    applySwarmCount(swarmNum.value);
    swarmNum.blur();
  });

  // UI state & camera presets
  let autoCruise = true;
  let cadenceMul = 1.0;
  const camModes = [
    { name: 'Herd 3/4',    offset: new THREE.Vector3(-7.6, 3.3, 6.8),  followCentroid: true },
    { name: 'Follow Lead', offset: new THREE.Vector3(-3.6, 1.55, 4.0), followCentroid: false },
    { name: 'Side Stampede', offset: new THREE.Vector3(0.4, 2.2, 10.5), followCentroid: true },
    { name: 'Front Hero',  offset: new THREE.Vector3(8.5, 2.4, 4.2),   followCentroid: true },
    { name: 'Free Orbit',  offset: null,                               followCentroid: true },
  ];
  let camModeIdx = 0;

  const liveries = [
    { id: 'mixed',   label: 'Mixed' },
    { id: 'black',   label: 'Black' },
    { id: 'beige',   label: 'Beige' },
    { id: 'crimson', label: 'Crimson' },
  ];
  let liveryIdx = 0;

  const btnCruise = document.getElementById('btn-cruise');
  const btnCam = document.getElementById('btn-cam');
  const btnLivery = document.getElementById('btn-livery');
  const btnSync = document.getElementById('btn-sync');
  const btnReset = document.getElementById('btn-reset');
  const cadenceSlider = document.getElementById('cadence-slider');
  const cadenceLabel = document.getElementById('cadence-label');
  const speedVal = document.getElementById('speed-val');
  const kmhVal = document.getElementById('kmh-val');
  const elevVal = document.getElementById('elev-val');
  const stripChart = new GaitStripChart(document.getElementById('gait-strip'));
  const pills = Object.fromEntries(LEG_IDS.map((l) => [l, document.getElementById(`pill-${l}`)]));

  function syncCruiseBtn() {
    btnCruise.textContent = `Auto-Cruise: ${autoCruise ? 'ON' : 'OFF'}`;
    btnCruise.classList.toggle('on', autoCruise);
  }
  btnCruise.addEventListener('click', () => {
    autoCruise = !autoCruise;
    syncCruiseBtn();
    btnCruise.blur();
  });

  function cycleCamera() {
    camModeIdx = (camModeIdx + 1) % camModes.length;
    btnCam.textContent = `Cam: ${camModes[camModeIdx].name}`;
    btnCam.blur();
  }
  btnCam.addEventListener('click', cycleCamera);

  btnLivery.addEventListener('click', () => {
    liveryIdx = (liveryIdx + 1) % liveries.length;
    swarm.setLiveryMode(liveries[liveryIdx].id);
    btnLivery.textContent = `Finish: ${liveries[liveryIdx].label}`;
    btnLivery.blur();
  });

  btnSync.addEventListener('click', () => {
    swarm.syncCadence = !swarm.syncCadence;
    btnSync.textContent = `Cadence: ${swarm.syncCadence ? 'Synced' : 'Organic'}`;
    btnSync.classList.toggle('on', swarm.syncCadence);
    btnSync.blur();
  });

  cadenceSlider.addEventListener('input', () => {
    cadenceMul = parseFloat(cadenceSlider.value);
    cadenceLabel.textContent = `${cadenceMul.toFixed(2)}×`;
  });

  btnReset.addEventListener('click', () => {
    swarm.resetFormation();
    btnReset.blur();
  });

  // Keyboard input
  const keys = new Set();
  window.addEventListener('keydown', (e) => {
    if (document.activeElement === gaitSelect || document.activeElement === swarmNum) return;
    keys.add(e.code);
    if (e.code === 'Space') {
      e.preventDefault();
      autoCruise = !autoCruise;
      syncCruiseBtn();
    } else if (e.code === 'KeyC') {
      cycleCamera();
    } else if (e.code.startsWith('Digit')) {
      const idx = parseInt(e.code.slice(5), 10) - 1;
      if (idx >= 0 && idx < GAIT_CATALOG.length) {
        applyGaitSelection(GAIT_CATALOG[idx].id);
      }
    }
    if (['KeyW', 'KeyS', 'ArrowUp', 'ArrowDown'].includes(e.code) && autoCruise) {
      autoCruise = false;
      syncCruiseBtn();
    }
  });
  window.addEventListener('keyup', (e) => {
    keys.delete(e.code);
  });

  let userDragging = false;
  controls.addEventListener('start', () => { userDragging = true; });
  controls.addEventListener('end', () => { userDragging = false; });

  // Initial camera placement overlooking the herd
  const c0 = swarm.getCentroid();
  camera.position.set(c0.x - 8.0, c0.y + 3.6, c0.z + 7.5);
  controls.target.set(c0.x, c0.y + 1.05, c0.z);
  controls.update();

  loaderOverlay.classList.add('hidden');

  const centroid = new THREE.Vector3();
  const focusPos = new THREE.Vector3();
  const prevFocusPos = c0.clone();
  const desiredCamPos = new THREE.Vector3();
  const desiredTarget = new THREE.Vector3();

  let cruiseClock = 0;
  let elapsed = 0;
  let lastTime = performance.now();

  function animate(now) {
    requestAnimationFrame(animate);
    const dt = Math.min((now - lastTime) / 1000, 0.05);
    lastTime = now;
    elapsed += dt;

    const lead = swarm.leader;
    const info = getGaitInfo(swarm.gaitId);

    // Steering & throttle for Leader (Boid #0)
    const fwdIn = (keys.has('KeyW') || keys.has('ArrowUp') ? 1 : 0) - (keys.has('KeyS') || keys.has('ArrowDown') ? 1 : 0);
    const turnIn = (keys.has('KeyA') || keys.has('ArrowLeft') ? 1 : 0) - (keys.has('KeyD') || keys.has('ArrowRight') ? 1 : 0);
    const boost = keys.has('ShiftLeft') || keys.has('ShiftRight') ? 1.38 : 1.0;

    let targetSpeed = 0;
    let targetTurn = turnIn * 1.45;

    if (autoCruise) {
      cruiseClock += dt;
      targetSpeed = info.cruiseSpeed * cadenceMul * boost;
      const r = Math.hypot(lead.x, lead.z);
      if (r > 68) {
        const toCenter = Math.atan2(-lead.z, -lead.x);
        let diff = toCenter - lead.heading;
        while (diff > Math.PI) diff -= Math.PI * 2;
        while (diff < -Math.PI) diff += Math.PI * 2;
        targetTurn += THREE.MathUtils.clamp(diff * 1.2, -1.1, 1.1);
      } else {
        targetTurn += Math.sin(cruiseClock * 0.25) * 0.20;
      }
    } else {
      if (fwdIn > 0) {
        targetSpeed = info.cruiseSpeed * cadenceMul * boost;
      } else if (fwdIn < 0) {
        targetSpeed = -Math.min(1.6, info.cruiseSpeed * 0.55) * cadenceMul;
      }
    }

    // Step entire swarm!
    const leadRes = swarm.update(dt, targetSpeed, targetTurn, cadenceMul, elapsed);

    // Centroid & world update
    swarm.getCentroid(centroid);
    world.update(dt, centroid.x, centroid.z);
    particles.update(dt);

    // Camera follow
    const camCfg = camModes[camModeIdx];
    const useCentroid = camCfg.followCentroid && swarm.activeCount > 1;
    if (useCentroid) {
      // Blend toward lead + centroid so the player's lead stays prominent while framing the whole herd
      focusPos.set(
        THREE.MathUtils.lerp(lead.x, centroid.x, 0.55),
        THREE.MathUtils.lerp(world.getHeight(lead.x, lead.z), centroid.y, 0.55),
        THREE.MathUtils.lerp(lead.z, centroid.z, 0.55)
      );
    } else {
      focusPos.set(lead.x, world.getHeight(lead.x, lead.z), lead.z);
    }

    const dx = focusPos.x - prevFocusPos.x;
    const dy = focusPos.y - prevFocusPos.y;
    const dz = focusPos.z - prevFocusPos.z;
    prevFocusPos.copy(focusPos);

    desiredTarget.set(focusPos.x, focusPos.y + 1.05, focusPos.z);
    if (camCfg.offset && !userDragging) {
      // Scale distance gently when herd is large (15..30)
      const herdZoom = useCentroid ? 1.0 + Math.max(0, swarm.activeCount - 8) * 0.028 : 1.0;
      const cosH = Math.cos(lead.heading);
      const sinH = Math.sin(lead.heading);
      const ox = camCfg.offset.x * herdZoom;
      const oy = camCfg.offset.y * (0.85 + 0.15 * herdZoom);
      const oz = camCfg.offset.z * herdZoom;
      const wx = focusPos.x + ox * cosH + oz * sinH;
      const wz = focusPos.z - ox * sinH + oz * cosH;
      const wy = Math.max(world.getHeight(wx, wz) + 0.85, focusPos.y + oy);
      desiredCamPos.set(wx, wy, wz);
      camera.position.lerp(desiredCamPos, 1 - Math.exp(-dt * 3.8));
      controls.target.lerp(desiredTarget, 1 - Math.exp(-dt * 6.5));
    } else {
      camera.position.x += dx;
      camera.position.y += dy;
      camera.position.z += dz;
      controls.target.x += dx;
      controls.target.y += dy;
      controls.target.z += dz;
    }
    controls.update();

    // HUD updates
    const absSpd = Math.abs(lead.speed);
    speedVal.textContent = absSpd.toFixed(1);
    kmhVal.textContent = (absSpd * 3.6).toFixed(1);
    elevVal.textContent = `Elev ${world.getHeight(lead.x, lead.z).toFixed(1)} m`;
    if (leadRes) {
      for (const leg of LEG_IDS) {
        pills[leg].classList.toggle('active', !!leadRes.contacts[leg]);
      }
      stripChart.push(dt, leadRes.contacts);
    }

    renderer.render(scene, camera);
  }

  window.addEventListener('resize', () => {
    camera.aspect = window.innerWidth / window.innerHeight;
    camera.updateProjectionMatrix();
    renderer.setSize(window.innerWidth, window.innerHeight);
  });

  requestAnimationFrame(animate);
}

boot();
