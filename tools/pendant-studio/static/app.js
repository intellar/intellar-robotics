// Intellar Robotics — Local Teach Pendant Studio (Three.js 3D MechArm 270)
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { ColladaLoader } from "three/addons/loaders/ColladaLoader.js";

const api = async (url, method = "GET", body = null) => {
  const opts = { method, headers: {} };
  if (body !== null) {
    opts.headers["Content-Type"] = "application/json";
    opts.body = JSON.stringify(body);
  }
  const res = await fetch(url, opts);
  return res.json();
};

let state = null;
let jointStep = 5;
let cartStep = 15;
let draggingSlider = false;
let imuHeld = false;
let imuPitch = 0;
let imuRoll = 0;
let imuYaw = 0;

// ------------------------------------------------------------------
// Official MechArm 270 M5 URDF Kinematic & Visual Specification
// (aligned with elephantrobotics/mycobot_ros2 mecharm_270_m5.urdf)
// ------------------------------------------------------------------
const URDF_LINKS = [
  {
    name: "base",
    file: "/assets/mecharm_270_m5/base.dae",
    jxyz: [0, 0, 0],
    jrpy: [0, 0, 0],
    vxyz: [0, 0, 0],
    vrpy: [0, 0, -Math.PI],
  },
  {
    name: "link1",
    file: "/assets/mecharm_270_m5/link1.dae",
    jxyz: [0, 0, 0.1],
    jrpy: [0, 0, 0],
    vxyz: [0, 0, -0.132],
    vrpy: [0, 0, 0],
  },
  {
    name: "link2",
    file: "/assets/mecharm_270_m5/link2.dae",
    jxyz: [0, 0, 0.038],
    jrpy: [-Math.PI / 2, 0, 0],
    vxyz: [-0.005, 0.21, 0.002],
    vrpy: [Math.PI / 2, -Math.PI, 0],
  },
  {
    name: "link3",
    file: "/assets/mecharm_270_m5/link3.dae",
    jxyz: [0, -0.1, 0],
    jrpy: [0, 0, 0],
    vxyz: [-0.09, 0.306, 0.005],
    vrpy: [Math.PI / 2, Math.PI, 0],
  },
  {
    name: "link4",
    file: "/assets/mecharm_270_m5/link4.dae",
    jxyz: [0.108, -0.005, -0.001],
    jrpy: [0, Math.PI / 2, 0],
    vxyz: [0.009, -0.311, -0.228],
    vrpy: [0, Math.PI / 2, Math.PI / 2],
  },
  {
    name: "link5",
    file: "/assets/mecharm_270_m5/link5.dae",
    jxyz: [-0.001, 0, 0],
    jrpy: [0, -Math.PI / 2, 0],
    vxyz: [-0.292, -0.318, -0.007],
    vrpy: [Math.PI / 2, 0, Math.PI],
  },
  {
    name: "link6",
    file: "/assets/mecharm_270_m5/link6.dae",
    jxyz: [0.06, 0, 0],
    jrpy: [0, Math.PI / 2, 0],
    vxyz: [-0.1645, 0.0536, -0.211],
    vrpy: [0, Math.PI / 2, 0],
  },
];

// ------------------------------------------------------------------
// Three.js WebGL Studio Scene
// ------------------------------------------------------------------
let renderer, scene, camera, controls;
let robotRoot, trailLine;
const jointPivots = []; // 6 revolute joint groups (index 0..5 -> J1..J6)

function initThreeScene() {
  const container = document.getElementById("viewport3d");

  scene = new THREE.Scene();
  scene.fog = new THREE.FogExp2(0x0b0f17, 0.65);

  camera = new THREE.PerspectiveCamera(42, container.clientWidth / container.clientHeight, 0.01, 10);
  camera.position.set(0.38, 0.32, 0.42);

  renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
  renderer.setSize(container.clientWidth, container.clientHeight);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;
  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 1.15;
  container.appendChild(renderer.domElement);

  controls = new OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
  controls.dampingFactor = 0.07;
  controls.target.set(0.05, 0.17, 0);
  controls.minDistance = 0.18;
  controls.maxDistance = 1.6;
  controls.update();

  // Studio 3-point lighting
  const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.9);
  scene.add(hemi);

  const keyLight = new THREE.DirectionalLight(0xffffff, 2.0);
  keyLight.position.set(0.7, 1.2, 0.8);
  keyLight.castShadow = true;
  keyLight.shadow.mapSize.set(1024, 1024);
  keyLight.shadow.camera.near = 0.1;
  keyLight.shadow.camera.far = 3.0;
  const d = 0.45;
  keyLight.shadow.camera.left = -d;
  keyLight.shadow.camera.right = d;
  keyLight.shadow.camera.top = d;
  keyLight.shadow.camera.bottom = -d;
  keyLight.shadow.bias = -0.0005;
  scene.add(keyLight);

  const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.85);
  rimLight.position.set(-0.8, 0.5, -0.7);
  scene.add(rimLight);

  // Floor plane + technical grid
  const floor = new THREE.Mesh(
    new THREE.CircleGeometry(0.65, 64),
    new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.85, metalness: 0.1 })
  );
  floor.rotation.x = -Math.PI / 2;
  floor.receiveShadow = true;
  scene.add(floor);

  const grid = new THREE.GridHelper(0.7, 14, 0x38bdf8, 0x1e293b);
  grid.position.y = 0.0005;
  scene.add(grid);

  // Z-up ROS coordinate root (rotates ROS +Z up into Three.js +Y up)
  robotRoot = new THREE.Group();
  robotRoot.rotation.x = -Math.PI / 2;
  scene.add(robotRoot);

  // Base world triad (X red, Y green, Z blue)
  robotRoot.add(new THREE.AxesHelper(0.08));

  // Build URDF joint hierarchy
  let parentNode = robotRoot;
  const loader = new ColladaLoader();
  let loadedCount = 0;

  const loadingOverlay = document.getElementById("loadingOverlay");
  const loadingText = document.getElementById("loadingText");

  URDF_LINKS.forEach((spec, idx) => {
    // Fixed joint origin frame
    const originFrame = new THREE.Group();
    originFrame.position.set(...spec.jxyz);
    originFrame.rotation.order = "ZYX";
    originFrame.rotation.set(...spec.jrpy);
    parentNode.add(originFrame);

    // Revolute joint pivot (rotates around local +Z for link1..link6)
    const pivot = new THREE.Group();
    originFrame.add(pivot);
    if (idx > 0) {
      jointPivots.push(pivot);
    }

    // Visual offset frame
    const visualFrame = new THREE.Group();
    visualFrame.position.set(...spec.vxyz);
    visualFrame.rotation.order = "ZYX";
    visualFrame.rotation.set(...spec.vrpy);
    pivot.add(visualFrame);

    // Attach end-effector triad on link6 flange
    if (idx === URDF_LINKS.length - 1) {
      const flangeTriad = new THREE.AxesHelper(0.045);
      flangeTriad.position.set(0, 0, 0.006);
      pivot.add(flangeTriad);
    }

    loader.load(
      spec.file,
      (collada) => {
        const model = collada.scene;
        // Neutralize ColladaLoader's automatic Z_UP -> Y_UP rotation since robotRoot is already Z_UP
        model.rotation.set(0, 0, 0);

        // Strip embedded CAD cameras & lights, enable shadows & crisp shading
        const toRemove = [];
        model.traverse((child) => {
          if (child.isCamera || child.isLight) {
            toRemove.push(child);
          } else if (child.isMesh) {
            child.castShadow = true;
            child.receiveShadow = true;
            if (child.material) {
              const mats = Array.isArray(child.material) ? child.material : [child.material];
              mats.forEach((m) => {
                if (m.color) {
                  m.roughness = 0.42;
                  m.metalness = 0.12;
                }
              });
            }
          }
        });
        toRemove.forEach((c) => c.parent && c.parent.remove(c));

        visualFrame.add(model);
        loadedCount++;
        loadingText.textContent = `Chargement des maillages 3D MechArm 270 (${loadedCount}/7)...`;
        if (loadedCount === URDF_LINKS.length) {
          loadingOverlay.classList.add("hidden");
        }
      },
      undefined,
      (err) => {
        console.error(`Failed to load ${spec.file}:`, err);
        loadingText.textContent = `Erreur chargement ${spec.name}.dae`;
      }
    );

    parentNode = pivot;
  });

  // 3D Cyan trajectory trail (in robotRoot Z-up space, meters)
  const trailGeom = new THREE.BufferGeometry();
  const trailMat = new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.75 });
  trailLine = new THREE.Line(trailGeom, trailMat);
  robotRoot.add(trailLine);

  // Resize observer for crisp canvas resizing
  const ro = new ResizeObserver(() => {
    const w = container.clientWidth;
    const h = container.clientHeight;
    if (w > 0 && h > 0) {
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    }
  });
  ro.observe(container);
}

function update3DFromState() {
  if (!state || jointPivots.length < 6) return;

  for (let i = 0; i < 6; i++) {
    jointPivots[i].rotation.z = THREE.MathUtils.degToRad(state.joints[i]);
  }

  if (state.trail && state.trail.length > 1) {
    const positions = new Float32Array(state.trail.length * 3);
    for (let i = 0; i < state.trail.length; i++) {
      positions[i * 3 + 0] = state.trail[i][0] * 0.001;
      positions[i * 3 + 1] = state.trail[i][1] * 0.001;
      positions[i * 3 + 2] = state.trail[i][2] * 0.001;
    }
    trailLine.geometry.setAttribute("position", new THREE.BufferAttribute(positions, 3));
    trailLine.geometry.computeBoundingSphere();
  }
}

// ------------------------------------------------------------------
// Build Joint Controls (J1..J6)
// ------------------------------------------------------------------
function initJointControls() {
  const container = document.getElementById("jointsContainer");
  container.innerHTML = "";
  const mins = [-160, -85, -115, -160, -100, -180];
  const maxs = [160, 90, 45, 160, 100, 180];

  for (let i = 0; i < 6; i++) {
    const row = document.createElement("div");
    row.className = "joint-row";
    row.innerHTML = `
      <label>J${i + 1}</label>
      <button class="mini-btn" data-j="${i}" data-dir="-1">−</button>
      <input type="range" id="jSlider${i}" min="${mins[i]}" max="${maxs[i]}" value="0" step="0.5" />
      <button class="mini-btn" data-j="${i}" data-dir="1">+</button>
      <span class="joint-val mono" id="jVal${i}">0.0°</span>
    `;
    container.appendChild(row);

    const slider = row.querySelector("input");
    slider.addEventListener("pointerdown", () => (draggingSlider = true));
    slider.addEventListener("pointerup", () => (draggingSlider = false));
    slider.addEventListener("input", () => {
      document.getElementById(`jVal${i}`).textContent = `${parseFloat(slider.value).toFixed(1)}°`;
      const target = [];
      for (let k = 0; k < 6; k++) target.push(parseFloat(document.getElementById(`jSlider${k}`).value));
      api("/api/move_joints", "POST", { joints: target, duration_s: 0.14 });
    });

    row.querySelectorAll(".mini-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        const j = parseInt(btn.dataset.j, 10);
        const dir = parseInt(btn.dataset.dir, 10);
        api("/api/jog_joint", "POST", { joint: j, delta: dir * jointStep });
      });
    });
  }
}

// ------------------------------------------------------------------
// Tabs, Chips, Topbar, Touchpad Shortcuts
// ------------------------------------------------------------------
function initUI() {
  initJointControls();
  initThreeScene();

  document.querySelectorAll(".tab").forEach((tab) => {
    tab.addEventListener("click", () => {
      document.querySelectorAll(".tab").forEach((t) => t.classList.remove("active"));
      document.querySelectorAll(".tab-pane").forEach((p) => p.classList.remove("active"));
      tab.classList.add("active");
      document.getElementById(`tab-${tab.dataset.tab}`).classList.add("active");
    });
  });

  document.querySelectorAll("[data-jstep]").forEach((chip) => {
    chip.addEventListener("click", () => {
      document.querySelectorAll("[data-jstep]").forEach((c) => c.classList.remove("active"));
      chip.classList.add("active");
      jointStep = parseFloat(chip.dataset.jstep);
    });
  });

  document.querySelectorAll("[data-cstep]").forEach((chip) => {
    chip.addEventListener("click", () => {
      document.querySelectorAll("[data-cstep]").forEach((c) => c.classList.remove("active"));
      chip.classList.add("active");
      cartStep = parseFloat(chip.dataset.cstep);
    });
  });

  document.querySelectorAll("[data-cart]").forEach((btn) => {
    btn.addEventListener("click", () => {
      const [axis, sign] = btn.dataset.cart.split(":");
      const payload = {};
      payload[axis] = parseFloat(sign) * cartStep;
      api("/api/jog_cartesian", "POST", payload);
    });
  });

  document.getElementById("cartHomeBtn").addEventListener("click", () => api("/api/home", "POST"));
  document.getElementById("wristMinus").addEventListener("click", () => api("/api/jog_joint", "POST", { joint: 5, delta: -15 }));
  document.getElementById("wristPlus").addEventListener("click", () => api("/api/jog_joint", "POST", { joint: 5, delta: 15 }));

  const speedSlider = document.getElementById("speedSlider");
  speedSlider.addEventListener("input", () => {
    const pct = parseInt(speedSlider.value, 10);
    document.getElementById("speedVal").textContent = `${pct}%`;
    api("/api/speed", "POST", { scale: pct / 100.0 });
  });

  const mspBtn = document.getElementById("mspToggle");
  mspBtn.addEventListener("click", () => {
    const shell = document.getElementById("pendantShell");
    shell.classList.toggle("msp4031");
    mspBtn.classList.toggle("active");
  });

  document.getElementById("torqueBtn").addEventListener("click", () => {
    if (!state) return;
    api("/api/torque", "POST", { enable: !state.torque });
  });
  document.getElementById("estopBtn").addEventListener("click", () => {
    if (!state) return;
    api("/api/estop", "POST", { active: !state.estop });
  });

  const modeSel = document.getElementById("modeSelect");
  const portSel = document.getElementById("portSelect");
  modeSel.addEventListener("change", async () => {
    if (modeSel.value === "intellar_usb" || modeSel.value === "mecharm_stock") {
      portSel.classList.remove("hidden");
      const res = await api("/api/ports");
      portSel.innerHTML = res.ports.length
        ? res.ports.map((p) => `<option value="${p.device}">${p.device} — ${p.description}</option>`).join("")
        : `<option value="">Aucun port détecté</option>`;
    } else {
      portSel.classList.add("hidden");
    }
  });
  document.getElementById("connectBtn").addEventListener("click", async () => {
    const res = await api("/api/connect", "POST", { mode: modeSel.value, port: portSel.value });
    if (!res.ok && res.error) {
      alert("Erreur de connexion : " + res.error);
    }
  });

  document.getElementById("addWpBtn").addEventListener("click", async () => {
    const inp = document.getElementById("wpNameInput");
    await api("/api/waypoints", "POST", { name: inp.value, duration_s: 1.2 });
    inp.value = "";
  });
  document.getElementById("playOnceBtn").addEventListener("click", () => api("/api/sequence/play", "POST", { loop: false }));
  document.getElementById("playLoopBtn").addEventListener("click", () => api("/api/sequence/play", "POST", { loop: true }));
  document.getElementById("stopSeqBtn").addEventListener("click", () => api("/api/sequence/stop", "POST"));

  // Benchmark controls
  document.getElementById("benchSineBtn").addEventListener("click", () => api("/api/benchmark/start", "POST", { type: "sine", duration_s: 6.0 }));
  document.getElementById("benchCircleBtn").addEventListener("click", () => api("/api/benchmark/start", "POST", { type: "circle", duration_s: 6.0 }));
  document.getElementById("benchStopBtn").addEventListener("click", () => api("/api/benchmark/stop", "POST"));
  document.getElementById("benchExportBtn").addEventListener("click", async () => {
    const data = await api("/api/benchmark/data");
    const blob = new Blob([JSON.stringify(data, null, 2)], { type: "application/json" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = `benchmark_${data.metrics.mode}_${data.metrics.type}.json`;
    a.click();
  });

  // Simulated peri_touchpad physical keys
  document.getElementById("tpHome").addEventListener("click", () => api("/api/home", "POST"));
  document.getElementById("tpSave").addEventListener("click", () => api("/api/waypoints", "POST", { name: "", duration_s: 1.2 }));
  document.getElementById("tpPlay").addEventListener("click", () => {
    if (state && state.seq_playing) api("/api/sequence/stop", "POST");
    else api("/api/sequence/play", "POST", { loop: false });
  });

  const imuPad = document.getElementById("imuPad");
  const imuKnob = document.getElementById("imuKnob");
  const imuZ = document.getElementById("imuZSlider");
  const setHold = (active) => {
    imuHeld = active;
    document.getElementById("holdImuBtn").classList.toggle("active", active);
    document.getElementById("tpImu").classList.toggle("active", active);
    api("/api/imu", "POST", { held: imuHeld, pitch: imuPitch, roll: imuRoll, yaw: imuYaw });
  };

  ["holdImuBtn", "tpImu"].forEach((id) => {
    const el = document.getElementById(id);
    el.addEventListener("pointerdown", () => setHold(true));
    el.addEventListener("pointerup", () => setHold(false));
    el.addEventListener("pointerleave", () => { if (imuHeld) setHold(false); });
  });

  window.addEventListener("keydown", (e) => {
    if (e.code === "Space" && document.activeElement.tagName !== "INPUT" && !imuHeld) {
      e.preventDefault();
      setHold(true);
    }
  });
  window.addEventListener("keyup", (e) => {
    if (e.code === "Space" && imuHeld) {
      e.preventDefault();
      setHold(false);
    }
  });

  const updatePad = (ev) => {
    const rect = imuPad.getBoundingClientRect();
    const nx = Math.max(-1, Math.min(1, ((ev.clientX - rect.left) / rect.width) * 2 - 1));
    const ny = Math.max(-1, Math.min(1, ((ev.clientY - rect.top) / rect.height) * 2 - 1));
    imuRoll = nx * 45;
    imuPitch = -ny * 45;
    imuKnob.style.left = `${(nx * 0.5 + 0.5) * 100}%`;
    imuKnob.style.top = `${(ny * 0.5 + 0.5) * 100}%`;
    if (imuHeld) {
      api("/api/imu", "POST", { held: true, pitch: imuPitch, roll: imuRoll, yaw: imuYaw });
    }
  };
  let padDrag = false;
  imuPad.addEventListener("pointerdown", (e) => { padDrag = true; updatePad(e); });
  window.addEventListener("pointermove", (e) => { if (padDrag) updatePad(e); });
  window.addEventListener("pointerup", () => { padDrag = false; });

  imuZ.addEventListener("input", () => {
    imuYaw = parseFloat(imuZ.value);
    document.getElementById("imuZVal").textContent = `${imuYaw}°`;
    if (imuHeld) api("/api/imu", "POST", { held: true, pitch: imuPitch, roll: imuRoll, yaw: imuYaw });
  });
}

// ------------------------------------------------------------------
// Polling & UI Sync
// ------------------------------------------------------------------
let lastWpJson = "";
function syncUI() {
  if (!state) return;

  const dot = document.getElementById("statusDot");
  const badge = document.getElementById("stateBadge");
  dot.classList.toggle("estop", state.estop);
  badge.textContent = state.state;
  badge.className = "badge " + (state.estop ? "estop" : state.moving ? "moving" : "");
  document.getElementById("loopBadge").textContent = `${state.loop_hz.toFixed(0)} Hz · ${state.loop_time_us} µs`;

  const estopBtn = document.getElementById("estopBtn");
  estopBtn.textContent = state.estop ? "RÉARMER" : "STOP";
  estopBtn.classList.toggle("armed", state.estop);
  document.getElementById("torqueBtn").textContent = `Couple: ${state.torque ? "ON" : "OFF"}`;

  document.getElementById("poseX").textContent = state.pose.x.toFixed(1);
  document.getElementById("poseY").textContent = state.pose.y.toFixed(1);
  document.getElementById("poseZ").textContent = state.pose.z.toFixed(1);
  document.getElementById("poseR").textContent = state.pose.roll.toFixed(1);
  document.getElementById("poseP").textContent = state.pose.pitch.toFixed(1);
  document.getElementById("poseYaw").textContent = state.pose.yaw.toFixed(1);

  const errEl = document.getElementById("errorBanner");
  if (state.error) {
    errEl.textContent = state.error;
    errEl.classList.remove("hidden");
  } else {
    errEl.classList.add("hidden");
  }

  if (!draggingSlider) {
    for (let i = 0; i < 6; i++) {
      document.getElementById(`jSlider${i}`).value = state.joints[i];
      document.getElementById(`jVal${i}`).textContent = `${state.joints[i].toFixed(1)}°`;
    }
  }

  const wpJson = JSON.stringify(state.waypoints);
  if (wpJson !== lastWpJson) {
    lastWpJson = wpJson;
    const list = document.getElementById("waypointsList");
    list.innerHTML = "";
    state.waypoints.forEach((wp, idx) => {
      const item = document.createElement("div");
      item.className = "wp-item";
      item.innerHTML = `
        <div class="wp-info">
          <strong>${idx + 1}. ${wp.name}</strong>
          <small>[${wp.joints.map((v) => v.toFixed(0)).join(", ")}]°</small>
        </div>
        <button class="mini-btn" title="Supprimer">✕</button>
      `;
      item.querySelector(".wp-info").addEventListener("click", () => {
        api("/api/move_joints", "POST", { joints: wp.joints, duration_s: wp.duration_s });
      });
      item.querySelector("button").addEventListener("click", () => {
        api(`/api/waypoints/${idx}`, "DELETE");
      });
      list.appendChild(item);
    });
  }

  update3DFromState();
}

function drawBenchChart(bench) {
  const canvas = document.getElementById("benchChart");
  if (!canvas) return;
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 10 || rect.height < 10) return;
  if (canvas.width !== rect.width || canvas.height !== rect.height) {
    canvas.width = rect.width;
    canvas.height = rect.height;
  }
  const ctx = canvas.getContext("2d");
  const w = canvas.width, h = canvas.height;
  ctx.clearRect(0, 0, w, h);

  // Midline
  ctx.strokeStyle = "rgba(139,155,180,0.18)";
  ctx.beginPath(); ctx.moveTo(0, h / 2); ctx.lineTo(w, h / 2); ctx.stroke();

  const samples = bench.samples || [];
  if (samples.length < 2) return;

  const tMin = samples[0].t;
  const tMax = Math.max(tMin + 1.0, samples[samples.length - 1].t);
  let yMin = Infinity, yMax = -Infinity;
  for (const s of samples) {
    yMin = Math.min(yMin, s.cmd, s.real);
    yMax = Math.max(yMax, s.cmd, s.real);
  }
  const pad = Math.max(2.0, (yMax - yMin) * 0.15);
  yMin -= pad; yMax += pad;

  const mapX = (t) => ((t - tMin) / (tMax - tMin)) * (w - 8) + 4;
  const mapY = (y) => h - 6 - ((y - yMin) / (yMax - yMin)) * (h - 12);

  const plotLine = (key, color) => {
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.beginPath();
    samples.forEach((s, i) => {
      const x = mapX(s.t), y = mapY(s[key]);
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();
  };
  plotLine("cmd", "#38bdf8");
  plotLine("real", "#f59e0b");
}

let benchPollCounter = 0;
async function pollLoop() {
  try {
    state = await api("/api/state");
    syncUI();
    benchPollCounter++;
    if (benchPollCounter >= 4) {
      benchPollCounter = 0;
      const benchPane = document.getElementById("tab-bench");
      if (benchPane && benchPane.classList.contains("active")) {
        const b = await api("/api/benchmark/data");
        document.getElementById("kpiHz").textContent = `${b.metrics.hz.toFixed(1)} Hz`;
        document.getElementById("kpiRtt").textContent = `${b.metrics.avg_rtt_ms.toFixed(1)} ms`;
        document.getElementById("kpiErr").textContent = `${b.metrics.rms_err_deg.toFixed(2)}°`;
        document.getElementById("kpiJerk").textContent = `${b.metrics.jerk_rms.toFixed(0)}`;
        drawBenchChart(b);
      }
    }
  } catch (e) {
    // Ignore transient errors on reload
  }
  setTimeout(pollLoop, 50);
}

function animate() {
  requestAnimationFrame(animate);
  controls.update();
  renderer.render(scene, camera);
}

initUI();
pollLoop();
animate();
