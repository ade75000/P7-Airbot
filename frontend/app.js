(() => {
  const RAD2DEG = 180 / Math.PI;
  const DEG2RAD = Math.PI / 180;

  let latest = null;
  let ws = null;
  let uiInitialized = false;
  let numJoints = 7;
  let draggingSlider = new Set();
  let selectedDriverTab = "p7_grpc";
  let activeJog = [];

  // 3D Orbit camera state
  let camYaw = 0.65;
  let camPitch = 0.35;
  let isOrbiting = false;
  let lastPointer = { x: 0, y: 0 };

  // DOM refs
  const wsDot = document.getElementById("ws-dot");
  const serviceSubtitle = document.getElementById("service-subtitle");
  const connLabel = document.getElementById("conn-label");
  const safetyBadge = document.getElementById("safety-badge");
  const safetyText = document.getElementById("safety-text");
  const btnArm = document.getElementById("btn-arm");
  const btnArmBanner = document.getElementById("btn-arm-banner");
  const btnDisarm = document.getElementById("btn-disarm");
  const btnResetIdle = document.getElementById("btn-reset-idle");
  const btnResetIdleBanner = document.getElementById("btn-reset-idle-banner");
  const stuckBanner = document.getElementById("stuck-banner");
  const stuckReason = document.getElementById("stuck-reason");
  const btnReset = document.getElementById("btn-reset");
  const btnResetBanner = document.getElementById("btn-reset-banner");
  const btnEstop = document.getElementById("btn-estop");
  const readonlyBanner = document.getElementById("readonly-banner");
  const faultBanner = document.getElementById("fault-banner");
  const faultReason = document.getElementById("fault-reason");
  const profileDesc = document.getElementById("profile-desc");
  const tcpReadout = document.getElementById("tcp-readout");
  const clampVel = document.getElementById("clamp-vel");
  const clampTorque = document.getElementById("clamp-torque");
  const clampZ = document.getElementById("clamp-z");
  const clampSingularity = document.getElementById("clamp-singularity");
  const telemetryGrid = document.getElementById("telemetry-grid");
  const poseGrid = document.getElementById("pose-grid");
  const posControls = document.getElementById("position-controls");
  const cartControls = document.getElementById("cartesian-controls");
  const cartSpeedReadout = document.getElementById("cart-speed-readout");
  const cartPosStep = document.getElementById("cart-pos-step");
  const cartRotStep = document.getElementById("cart-rot-step");
  const btnCartSync = document.getElementById("btn-cart-sync");
  const btnCartApply = document.getElementById("btn-cart-apply");
  const cartError = document.getElementById("cart-error");
  const ptpControls = document.getElementById("ptp-controls");
  const ptpJointSliders = document.getElementById("ptp-joint-sliders");
  const sliderPtpVel = document.getElementById("slider-ptp-vel");
  const valPtpVel = document.getElementById("val-ptp-vel");
  const sliderPtpAcc = document.getElementById("slider-ptp-acc");
  const valPtpAcc = document.getElementById("val-ptp-acc");
  const btnPtpSync = document.getElementById("btn-ptp-sync");
  const btnPtpExec = document.getElementById("btn-ptp-exec");
  const ptpError = document.getElementById("ptp-error");
  const velControls = document.getElementById("velocity-controls");
  const gravNotice = document.getElementById("gravity-notice");
  const ctrlPanelTitle = document.getElementById("ctrl-panel-title");
  const ctrlPanelSub = document.getElementById("ctrl-panel-sub");
  const gripperSlider = document.getElementById("gripper-slider");
  const gripperVal = document.getElementById("gripper-val");
  const eefBadge = document.getElementById("eef-badge");
  const gripEffReadout = document.getElementById("grip-eff-readout");
  const meterGripEff = document.getElementById("meter-grip-eff");
  const gripVelReadout = document.getElementById("grip-vel-readout");
  const gripTempReadout = document.getElementById("grip-temp-readout");
  const sliderGripSpeed = document.getElementById("slider-grip-speed");
  const valGripSpeed = document.getElementById("val-grip-speed");
  const sliderGripEffort = document.getElementById("slider-grip-effort");
  const valGripEffort = document.getElementById("val-grip-effort");
  const eventLog = document.getElementById("event-log");
  const btnObstacle = document.getElementById("btn-obstacle");
  const canvas = document.getElementById("arm-canvas");
  const ctx = canvas.getContext("2d");

  const sliderSpeed = document.getElementById("slider-speed");
  const valSpeed = document.getElementById("val-speed");
  const sliderTorque = document.getElementById("slider-torque");
  const valTorque = document.getElementById("val-torque");
  const sliderStiff = document.getElementById("slider-stiffness");
  const valStiff = document.getElementById("val-stiffness");
  const sliderZmin = document.getElementById("slider-zmin");
  const valZmin = document.getElementById("val-zmin");
  const sliderContactSens = document.getElementById("slider-contact-sens");
  const valContactSens = document.getElementById("val-contact-sens");
  const chkCollision = document.getElementById("chk-collision");
  const chkSingularity = document.getElementById("chk-singularity");

  const connModal = document.getElementById("conn-modal");
  const connError = document.getElementById("conn-error");

  async function apiPost(path, payload = {}) {
    const res = await fetch(path, {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });
    const data = await res.json();
    if (data.snapshot) applySnapshot(data.snapshot);
    return { ok: res.ok && data.ok !== false, data };
  }

  function wsSend(msg) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(msg));
    }
  }

  function connectWS() {
    const proto = location.protocol === "https:" ? "wss:" : "ws:";
    ws = new WebSocket(`${proto}//${location.host}/ws`);
    ws.onopen = () => wsDot.classList.remove("offline");
    ws.onmessage = (evt) => {
      try {
        const msg = JSON.parse(evt.data);
        if (msg && msg.state) applySnapshot(msg);
      } catch (_) {}
    };
    ws.onclose = () => {
      wsDot.classList.add("offline");
      setTimeout(connectWS, 1200);
    };
  }

  function buildDynamicUI(snap) {
    const names = snap.meta.joint_names;
    numJoints = snap.state.num_joints || names.length;
    activeJog = new Array(numJoints).fill(0);
    const lower = snap.safety.limits.soft_lower;
    const upper = snap.safety.limits.soft_upper;

    telemetryGrid.innerHTML = names
      .map(
        (name, i) => `
      <div class="telem-card" id="telem-card-${i}">
        <div class="telem-head">
          <span>${name}</span>
          <span class="telem-temp" id="telem-temp-${i}">30°C</span>
        </div>
        <div class="meter-row">
          <div class="meter-meta">
            <span>Torque / Effort</span>
            <span id="telem-tau-${i}">0.00 / 8.00 N·m</span>
          </div>
          <div class="meter-track"><div class="meter-fill" id="meter-tau-${i}"></div></div>
        </div>
        <div class="meter-row">
          <div class="meter-meta">
            <span>Velocity</span>
            <span id="telem-vel-${i}">0.0 / 17.0 °/s</span>
          </div>
          <div class="meter-track"><div class="meter-fill" id="meter-vel-${i}"></div></div>
        </div>
      </div>`
      )
      .join("");

    poseGrid.innerHTML = Object.entries(snap.meta.poses)
      .map(
        ([id, p]) => `
      <button class="pose-btn" data-pose="${id}">
        <strong>${p.name}</strong>
        <span>${p.description}</span>
      </button>`
      )
      .join("");

    poseGrid.querySelectorAll(".pose-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        apiPost("/api/command", { pose: btn.dataset.pose });
      });
    });

    posControls.innerHTML = names
      .map((name, i) => {
        const minDeg = Math.round(lower[i] * RAD2DEG);
        const maxDeg = Math.round(upper[i] * RAD2DEG);
        const curDeg = Math.round(snap.state.target_q[i] * RAD2DEG);
        return `
        <div class="joint-row">
          <div class="joint-row-top">
            <span class="joint-name">${name}</span>
            <span class="joint-val" id="pos-val-${i}">${curDeg}°</span>
          </div>
          <input type="range" id="pos-slider-${i}" min="${minDeg}" max="${maxDeg}" step="1" value="${curDeg}" />
        </div>`;
      })
      .join("");

    for (let i = 0; i < numJoints; i++) {
      const sl = document.getElementById(`pos-slider-${i}`);
      sl.addEventListener("pointerdown", () => draggingSlider.add(i));
      sl.addEventListener("pointerup", () => draggingSlider.delete(i));
      sl.addEventListener("change", () => draggingSlider.delete(i));
      sl.addEventListener("input", () => {
        if (!latest || !latest.control_armed) return;
        const q = [...latest.state.target_q];
        q[i] = Number(sl.value) * DEG2RAD;
        wsSend({ action: "set_q", q });
      });
    }

    // PTP staged target sliders (preview in 3D without moving until Execute PTP)
    const ptpInitQ = (snap.ptp && snap.ptp.target_q) || snap.state.q;
    ptpJointSliders.innerHTML = names
      .map((name, i) => {
        const minDeg = Math.round(lower[i] * RAD2DEG);
        const maxDeg = Math.round(upper[i] * RAD2DEG);
        const curDeg = Math.round((ptpInitQ[i] || 0) * RAD2DEG);
        return `
        <div class="joint-row">
          <div class="joint-row-top">
            <span class="joint-name">${name}</span>
            <span class="joint-val" id="ptp-val-${i}">target ${curDeg}°</span>
          </div>
          <input type="range" id="ptp-slider-${i}" min="${minDeg}" max="${maxDeg}" step="1" value="${curDeg}" />
        </div>`;
      })
      .join("");

    for (let i = 0; i < numJoints; i++) {
      const sl = document.getElementById(`ptp-slider-${i}`);
      sl.addEventListener("pointerdown", () => draggingSlider.add(`ptp_${i}`));
      sl.addEventListener("pointerup", () => draggingSlider.delete(`ptp_${i}`));
      sl.addEventListener("input", () => {
        const lbl = document.getElementById(`ptp-val-${i}`);
        if (lbl) lbl.textContent = `target ${sl.value}°`;
      });
      sl.addEventListener("change", () => {
        draggingSlider.delete(`ptp_${i}`);
        const q = [];
        for (let k = 0; k < numJoints; k++) {
          q.push(Number(document.getElementById(`ptp-slider-${k}`).value) * DEG2RAD);
        }
        apiPost("/api/ptp", { q, preview_only: true });
      });
    }

    velControls.innerHTML = names
      .map(
        (name, i) => `
      <div class="jog-row">
        <span class="joint-name">${name}</span>
        <span class="joint-val" id="jog-val-${i}">0.0 °/s</span>
        <button class="jog-btn" data-j="${i}" data-dir="-1">−</button>
        <button class="jog-btn" data-j="${i}" data-dir="1">+</button>
      </div>`
      )
      .join("");

    velControls.querySelectorAll(".jog-btn").forEach((btn) => {
      const j = Number(btn.dataset.j);
      const dir = Number(btn.dataset.dir);
      const startJog = (e) => {
        e.preventDefault();
        if (!latest || !latest.control_armed) return;
        const maxV = latest.safety.limits.effective_max_vel[j];
        activeJog[j] = dir * maxV * 0.85;
        wsSend({ action: "set_v", v: activeJog });
      };
      const stopJog = () => {
        if (activeJog[j] !== 0) {
          activeJog[j] = 0;
          wsSend({ action: "set_v", v: activeJog });
        }
      };
      btn.addEventListener("pointerdown", startJog);
      btn.addEventListener("pointerup", stopJog);
      btn.addEventListener("pointerleave", stopJog);
      btn.addEventListener("pointercancel", stopJog);
    });

    uiInitialized = true;
  }

  function applySnapshot(snap) {
    latest = snap;
    if (!uiInitialized) buildDynamicUI(snap);

    const armed = !!snap.control_armed;
    const safe = !!snap.safety.safe_to_move;

    connLabel.textContent = snap.connection.endpoint;
    const svc = snap.service || {};
    const snPart = svc.arm_sn ? ` · SN ${svc.arm_sn}` : "";
    serviceSubtitle.textContent = `FSM: ${svc.fsm_state || "IDLE"} · Controller: ${svc.controller_state || "idle"}${snPart}`;

    btnObstacle.classList.toggle("hidden", snap.connection.driver !== "simulation");

    // Arm / Disarm / Reset controls
    btnArm.classList.toggle("hidden", armed || !safe);
    btnDisarm.classList.toggle("hidden", !armed || !safe);
    readonlyBanner.classList.toggle("hidden", armed || !safe);

    // Show stuck-recovery banner if arm reports non-IDLE (e.g. SERVO_CONTROL or EMERGENCY_STOPPED) while disarmed
    const fsmUpper = String(svc.fsm_state || "IDLE").toUpperCase();
    const isStuck = !armed && fsmUpper !== "IDLE" && fsmUpper !== "UNKNOWN";
    stuckBanner.classList.toggle("hidden", !isStuck);
    if (isStuck) {
      stuckReason.textContent = `Current P7 state: FSM=${svc.fsm_state} · Controller=${svc.controller_state || "unknown"}. Click "Recover → IDLE" to switch back to IDLE with no motion.`;
    }

    // Safety status pill
    if (!safe) {
      safetyBadge.className = "safety-badge danger";
      safetyText.textContent = snap.safety.estop_active ? "EMERGENCY STOP" : "OVER-TORQUE STOP";
    } else if (!armed) {
      safetyBadge.className = "safety-badge readonly";
      safetyText.textContent = "READ-ONLY (IDLE)";
    } else {
      safetyBadge.className = "safety-badge ok";
      safetyText.textContent = "SAFE CONTROL ACTIVE";
    }

    btnReset.classList.toggle("hidden", safe);
    faultBanner.classList.toggle("hidden", safe);
    if (!safe) {
      faultReason.textContent = snap.safety.trip_reason || "Safety stop triggered.";
    }

    // Lock motion widgets when in read-only or fault state
    const canCommand = armed && safe;
    poseGrid.querySelectorAll(".pose-btn").forEach((b) => (b.disabled = !canCommand));
    for (let i = 0; i < numJoints; i++) {
      const sl = document.getElementById(`pos-slider-${i}`);
      if (sl) sl.disabled = !canCommand;
    }
    btnPtpExec.disabled = !canCommand;
    velControls.querySelectorAll(".jog-btn").forEach((b) => (b.disabled = !canCommand));
    gripperSlider.disabled = !canCommand;
    document.querySelectorAll(".gripper-btn").forEach((b) => {
      b.disabled = b.dataset.gripAction === "idle" ? !safe : !canCommand;
    });
    document.querySelectorAll("#mode-buttons .seg-btn").forEach((b) => (b.disabled = !canCommand));

    // Active profile highlight
    const pid = snap.safety.limits.profile_id;
    document.querySelectorAll("#profile-buttons .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.profile === pid);
    });
    if (snap.meta.profiles[pid]) {
      profileDesc.textContent = snap.meta.profiles[pid].description;
    }

    // Active mode highlight
    document.querySelectorAll("#mode-buttons .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.mode === snap.mode);
    });
    posControls.classList.toggle("hidden", snap.mode !== "position_mit");
    cartControls.classList.toggle("hidden", snap.mode !== "cartesian");
    ptpControls.classList.toggle("hidden", snap.mode !== "ptp");
    velControls.classList.toggle("hidden", snap.mode !== "velocity");
    gravNotice.classList.toggle("hidden", snap.mode !== "gravity_comp");
    if (snap.mode === "position_mit") {
      ctrlPanelTitle.textContent = "Joint Control (Real-time Servo)";
      ctrlPanelSub.textContent = armed
        ? "Move sliders: velocity and torque remain capped."
        : "Read-only: enable control to move the arm.";
    } else if (snap.mode === "cartesian") {
      ctrlPanelTitle.textContent = "Tool Pose Control (XYZ + Rotations)";
      ctrlPanelSub.textContent = armed
        ? "Move the tool in X, Y, Z and Roll/Pitch/Yaw: velocity and torque remain capped."
        : "Read-only: enable control to command the tool pose.";
    } else if (snap.mode === "ptp") {
      ctrlPanelTitle.textContent = "PTP Control (Planned Point-to-Point)";
      ctrlPanelSub.textContent =
        "Set target joint angles (blue circle in 3D), then click \"Execute PTP Move\".";
    } else if (snap.mode === "velocity") {
      ctrlPanelTitle.textContent = "Velocity Control (Dead-Man Jog)";
      ctrlPanelSub.textContent = "Hold − or +: the arm stops as soon as you release.";
    } else {
      ctrlPanelTitle.textContent = "Gravity Compensation (Hand Guiding)";
      ctrlPanelSub.textContent = "The P7 arm moves freely by hand without jerks.";
    }

    if (snap.cartesian) {
      const cp = snap.cartesian.position || [0, 0, 0];
      const cr = snap.cartesian.rpy_deg || [0, 0, 0];
      const tp = snap.cartesian.target_position || cp;
      const tr = snap.cartesian.target_rpy_deg || cr;
      const curMap = {
        x: `${(cp[0] * 1000).toFixed(1)} mm`,
        y: `${(cp[1] * 1000).toFixed(1)} mm`,
        z: `${(cp[2] * 1000).toFixed(1)} mm`,
        roll: `${cr[0].toFixed(1)}°`,
        pitch: `${cr[1].toFixed(1)}°`,
        yaw: `${cr[2].toFixed(1)}°`,
      };
      const tgtMap = {
        x: (tp[0] * 1000).toFixed(1),
        y: (tp[1] * 1000).toFixed(1),
        z: (tp[2] * 1000).toFixed(1),
        roll: tr[0].toFixed(1),
        pitch: tr[1].toFixed(1),
        yaw: tr[2].toFixed(1),
      };
      for (const k of Object.keys(curMap)) {
        const curEl = document.getElementById(`cart-cur-${k}`);
        if (curEl) curEl.textContent = curMap[k];
        const inp = document.getElementById(`cart-tgt-${k}`);
        if (inp && document.activeElement !== inp) inp.value = tgtMap[k];
      }
      if (cartSpeedReadout) {
        const linCm = ((snap.cartesian.max_linear_vel_m_s || 0.06) * 100).toFixed(1);
        const angDeg = (snap.cartesian.max_angular_vel_deg_s || 12.6).toFixed(1);
        cartSpeedReadout.textContent = `Tool speed ≤ ${linCm} cm/s · Rotation ≤ ${angDeg} °/s`;
      }
    }

    if (snap.ptp) {
      const ptpQ = snap.ptp.target_q || [];
      for (let i = 0; i < numJoints; i++) {
        const ptpDeg = Math.round((ptpQ[i] || 0) * RAD2DEG);
        const curDeg = Math.round((snap.state.q[i] || 0) * RAD2DEG);
        const sl = document.getElementById(`ptp-slider-${i}`);
        if (sl && !draggingSlider.has(`ptp_${i}`)) sl.value = ptpDeg;
        const lbl = document.getElementById(`ptp-val-${i}`);
        if (lbl && !draggingSlider.has(`ptp_${i}`)) lbl.textContent = `${curDeg}° → target ${ptpDeg}°`;
      }
      if (!draggingSlider.has("ptp_vel")) {
        const pv = Math.round((snap.ptp.velocity_scaling || 0.1) * 100);
        sliderPtpVel.value = pv;
        valPtpVel.textContent = `${pv} %`;
      }
      if (!draggingSlider.has("ptp_acc")) {
        const pa = Math.round((snap.ptp.acceleration_scaling || 0.15) * 100);
        sliderPtpAcc.value = pa;
        valPtpAcc.textContent = `${pa} %`;
      }
    }

    const c = snap.safety.active_clamps;
    clampVel.classList.toggle("active", !!c.velocity);
    clampTorque.classList.toggle("active", !!c.torque_window);
    clampZ.classList.toggle("active", !!c.z_floor);
    if (clampSingularity) {
      const sing = snap.safety.singularity || {};
      const singActive = !!c.singularity || sing.risk === "warning" || sing.risk === "critical";
      clampSingularity.classList.toggle("active", singActive);
      clampSingularity.title =
        (sing.reasons && sing.reasons.length ? sing.reasons.join(" · ") : "Kinematic singularity avoidance active") +
        (sing.manipulability !== undefined ? ` (w=${sing.manipulability})` : "");
    }

    const [tx, ty, tz] = snap.state.tcp;
    const rpy = (snap.cartesian && snap.cartesian.rpy_deg) || [0, 0, 0];
    tcpReadout.textContent =
      `X: ${(tx * 100).toFixed(1)} · Y: ${(ty * 100).toFixed(1)} · Z: ${(tz * 100).toFixed(1)} cm` +
      ` · Rx/Ry/Rz: ${rpy[0].toFixed(0)}° / ${rpy[1].toFixed(0)}° / ${rpy[2].toFixed(0)}°`;

    const lim = snap.safety.limits;
    for (let i = 0; i < numJoints; i++) {
      const tau = Math.abs(snap.state.torque[i] || 0);
      const maxTau = lim.effective_max_torque[i];
      const tauPct = Math.min(100, (tau / Math.max(maxTau, 0.01)) * 100);
      const velDeg = Math.abs(snap.state.v[i] || 0) * RAD2DEG;
      const maxVelDeg = lim.effective_max_vel[i] * RAD2DEG;
      const velPct = Math.min(100, (velDeg / Math.max(maxVelDeg, 0.1)) * 100);

      document.getElementById(`telem-temp-${i}`).textContent = `${(snap.state.temperature[i] || 0).toFixed(0)}°C`;
      document.getElementById(`telem-tau-${i}`).textContent = `${tau.toFixed(2)} / ${maxTau.toFixed(2)} N·m`;
      document.getElementById(`telem-vel-${i}`).textContent = `${velDeg.toFixed(1)} / ${maxVelDeg.toFixed(1)} °/s`;

      const barTau = document.getElementById(`meter-tau-${i}`);
      barTau.style.width = `${tauPct}%`;
      barTau.className = `meter-fill ${tauPct >= 90 ? "danger" : tauPct >= 65 ? "warn" : ""}`;

      const barVel = document.getElementById(`meter-vel-${i}`);
      barVel.style.width = `${velPct}%`;
      barVel.className = `meter-fill ${velPct >= 95 ? "warn" : ""}`;

      const card = document.getElementById(`telem-card-${i}`);
      card.classList.toggle("tripped", snap.safety.trip_joint === i && snap.safety.collision_tripped);

      const curDeg = Math.round((snap.state.q[i] || 0) * RAD2DEG);
      const tgtDeg = Math.round((snap.state.target_q[i] || 0) * RAD2DEG);
      const posVal = document.getElementById(`pos-val-${i}`);
      if (posVal) posVal.textContent = `${curDeg}° (target ${tgtDeg}°)`;
      const sl = document.getElementById(`pos-slider-${i}`);
      if (sl && !draggingSlider.has(i)) sl.value = tgtDeg;

      const jogVal = document.getElementById(`jog-val-${i}`);
      if (jogVal) jogVal.textContent = `${((snap.state.v[i] || 0) * RAD2DEG).toFixed(1)} °/s`;
    }

    if (!draggingSlider.has("gripper")) {
      gripperSlider.value = Math.round((snap.state.target_gripper || 0) * 100);
    }
    const mm = snap.state.gripper_mm != null ? snap.state.gripper_mm.toFixed(1) : "0.0";
    gripperVal.textContent = `${mm} mm (${Math.round((snap.state.gripper || 0) * 100)} %)`;

    const eefMode = (snap.state.eef_mode || "idle").toUpperCase();
    const eefName = (snap.service && snap.service.eef_type) || "Gripper";
    eefBadge.textContent = snap.state.eef_detected ? `${eefName} · ${eefMode}` : "No gripper detected";
    eefBadge.classList.toggle("active", snap.state.eef_detected && eefMode !== "IDLE");

    const gLim = snap.state.gripper_limits || { max_speed_mms: 50, max_effort: 3.0 };
    const gEff = Math.abs(snap.state.gripper_effort || 0);
    const gEffPct = Math.min(100, (gEff / Math.max(gLim.max_effort, 0.5)) * 100);
    gripEffReadout.textContent = `${gEff.toFixed(2)} / ${gLim.max_effort.toFixed(1)}`;
    meterGripEff.style.width = `${gEffPct}%`;
    meterGripEff.className = `meter-fill ${gEffPct >= 90 ? "danger" : gEffPct >= 65 ? "warn" : ""}`;
    gripVelReadout.textContent = `Speed: ${(snap.state.gripper_vel_mms || 0).toFixed(1)} mm/s`;
    gripTempReadout.textContent = `Temp: ${(snap.state.gripper_temp || 0).toFixed(0)}°C`;

    if (!draggingSlider.has("grip_speed")) {
      sliderGripSpeed.value = Math.round(gLim.max_speed_mms);
      valGripSpeed.textContent = `${Math.round(gLim.max_speed_mms)} mm/s`;
    }
    if (!draggingSlider.has("grip_effort")) {
      sliderGripEffort.value = gLim.max_effort;
      valGripEffort.textContent = `${Number(gLim.max_effort).toFixed(1)}`;
    }

    if (!draggingSlider.has("speed")) {
      const sp = Math.round(lim.speed_scale * 100);
      sliderSpeed.value = sp;
      valSpeed.textContent = `${sp} %`;
    }
    if (!draggingSlider.has("torque")) {
      const tq = Math.round(lim.torque_scale * 100);
      sliderTorque.value = tq;
      valTorque.textContent = `${tq} %`;
    }
    if (!draggingSlider.has("stiff")) {
      const st = Math.round(lim.stiffness_scale * 100);
      sliderStiff.value = st;
      valStiff.textContent = `${st} %`;
    }
    if (!draggingSlider.has("zmin")) {
      const zm = Math.round(lim.z_min_m * 100);
      sliderZmin.value = zm;
      valZmin.textContent = `${zm} cm`;
    }
    if (!draggingSlider.has("contact_sens") && sliderContactSens) {
      const cs = Math.round((lim.contact_sensitivity || 1.3) * 100);
      sliderContactSens.value = cs;
      valContactSens.textContent = `${cs} %`;
    }
    chkCollision.checked = !!lim.collision_stop_enabled;
    if (chkSingularity) {
      chkSingularity.checked = lim.singularity_avoidance_enabled !== false;
    }

    eventLog.innerHTML = snap.events
      .map(
        (ev) => `
      <li class="event-item ${ev.level}">
        <span class="event-ts">${ev.timestamp}</span>
        <span>${ev.message}</span>
      </li>`
      )
      .join("");
  }

  // --- 3D Projection & Canvas Renderer (7-DOF P7) ---
  function project3D(pt, w, h) {
    const [x, y, z] = pt;
    const cy = Math.cos(camYaw);
    const sy = Math.sin(camYaw);
    const cp = Math.cos(camPitch);
    const sp = Math.sin(camPitch);

    const rx = x * cy - y * sy;
    const ry = x * sy + y * cy;
    const rz = z - 0.30;

    const py = ry * cp - rz * sp;
    const pz = ry * sp + rz * cp;

    const scale = 470 / (1.65 - py * 0.52);
    return [w * 0.5 + rx * scale, h * 0.62 - pz * scale, py];
  }

  function renderCanvas() {
    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    ctx.strokeStyle = "rgba(100, 116, 139, 0.20)";
    ctx.lineWidth = 1;
    const gridR = 0.6;
    for (let g = -6; g <= 6; g++) {
      const v = g * 0.1;
      const a = project3D([-gridR, v, 0], w, h);
      const b = project3D([gridR, v, 0], w, h);
      ctx.beginPath();
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
      ctx.stroke();

      const c = project3D([v, -gridR, 0], w, h);
      const d = project3D([v, gridR, 0], w, h);
      ctx.beginPath();
      ctx.moveTo(c[0], c[1]);
      ctx.lineTo(d[0], d[1]);
      ctx.stroke();
    }

    const zMin = latest ? latest.safety.limits.z_min_m : 0.08;
    if (zMin > 0.005) {
      const corners = [
        project3D([-0.55, -0.55, zMin], w, h),
        project3D([0.55, -0.55, zMin], w, h),
        project3D([0.55, 0.55, zMin], w, h),
        project3D([-0.55, 0.55, zMin], w, h),
      ];
      ctx.fillStyle = "rgba(245, 158, 11, 0.08)";
      ctx.strokeStyle = "rgba(245, 158, 11, 0.55)";
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      ctx.moveTo(corners[0][0], corners[0][1]);
      corners.slice(1).forEach((p) => ctx.lineTo(p[0], p[1]));
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.setLineDash([]);
    }

    const origin = project3D([0, 0, 0], w, h);
    [
      { pt: [0.16, 0, 0], color: "#ef4444", label: "X" },
      { pt: [0, 0.16, 0], color: "#22c55e", label: "Y" },
      { pt: [0, 0, 0.16], color: "#3b82f6", label: "Z" },
    ].forEach((ax) => {
      const end = project3D(ax.pt, w, h);
      ctx.strokeStyle = ax.color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(origin[0], origin[1]);
      ctx.lineTo(end[0], end[1]);
      ctx.stroke();
      ctx.fillStyle = ax.color;
      ctx.font = "bold 11px sans-serif";
      ctx.fillText(ax.label, end[0] + 4, end[1]);
    });

    if (latest && latest.state.skeleton) {
      const skel = latest.state.skeleton;
      const proj = skel.map((p) => project3D(p, w, h));

      ctx.strokeStyle = "rgba(15, 23, 42, 0.12)";
      ctx.lineWidth = 6;
      ctx.lineCap = "round";
      ctx.beginPath();
      skel.forEach((p, idx) => {
        const sp = project3D([p[0], p[1], 0], w, h);
        if (idx === 0) ctx.moveTo(sp[0], sp[1]);
        else ctx.lineTo(sp[0], sp[1]);
      });
      ctx.stroke();

      if (latest.state.target_tcp && latest.control_armed) {
        const tp = project3D(latest.state.target_tcp, w, h);
        ctx.strokeStyle = "rgba(29, 99, 220, 0.65)";
        ctx.lineWidth = 2;
        ctx.setLineDash([3, 3]);
        ctx.beginPath();
        ctx.arc(tp[0], tp[1], 9, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);
      }

      ctx.fillStyle = "#1e293b";
      ctx.beginPath();
      ctx.ellipse(proj[0][0], proj[0][1], 24, 10, 0, 0, Math.PI * 2);
      ctx.fill();

      const widths = [16, 14, 12, 11, 9, 8, 6];
      for (let i = 0; i < proj.length - 1; i++) {
        ctx.strokeStyle = i < 4 ? "#1e293b" : "#334155";
        ctx.lineWidth = widths[i] || 6;
        ctx.lineCap = "round";
        ctx.beginPath();
        ctx.moveTo(proj[i][0], proj[i][1]);
        ctx.lineTo(proj[i + 1][0], proj[i + 1][1]);
        ctx.stroke();

        ctx.strokeStyle = "rgba(255, 255, 255, 0.25)";
        ctx.lineWidth = Math.max(2, (widths[i] || 6) * 0.28);
        ctx.beginPath();
        ctx.moveTo(proj[i][0], proj[i][1]);
        ctx.lineTo(proj[i + 1][0], proj[i + 1][1]);
        ctx.stroke();
      }

      const ratios = latest.state.torque_ratios || [];
      for (let i = 0; i < numJoints && i < proj.length - 1; i++) {
        const jp = proj[i];
        const r = ratios[i] || 0;
        const color = r >= 0.9 ? "#ef4444" : r >= 0.65 ? "#f59e0b" : "#10b981";
        ctx.fillStyle = color;
        ctx.globalAlpha = 0.25;
        ctx.beginPath();
        ctx.arc(jp[0], jp[1], 12 + r * 6, 0, Math.PI * 2);
        ctx.fill();
        ctx.globalAlpha = 1;

        ctx.fillStyle = "#ffffff";
        ctx.strokeStyle = color;
        ctx.lineWidth = 3;
        ctx.beginPath();
        ctx.arc(jp[0], jp[1], 6.5, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fill();

        ctx.fillStyle = "#0f172a";
        ctx.font = "bold 10px sans-serif";
        ctx.fillText(`J${i + 1}`, jp[0] + 9, jp[1] - 5);
      }

      const tcpP = proj[proj.length - 1];
      const gripGap = 4 + (latest.state.gripper || 0) * 10;
      ctx.strokeStyle = "#1d63dc";
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(tcpP[0] - gripGap, tcpP[1] - 6);
      ctx.lineTo(tcpP[0] - gripGap, tcpP[1] + 8);
      ctx.moveTo(tcpP[0] + gripGap, tcpP[1] - 6);
      ctx.lineTo(tcpP[0] + gripGap, tcpP[1] + 8);
      ctx.stroke();
    }

    requestAnimationFrame(renderCanvas);
  }

  canvas.addEventListener("pointerdown", (e) => {
    isOrbiting = true;
    lastPointer = { x: e.clientX, y: e.clientY };
  });
  window.addEventListener("pointerup", () => {
    isOrbiting = false;
  });
  window.addEventListener("pointermove", (e) => {
    if (!isOrbiting) return;
    const dx = e.clientX - lastPointer.x;
    const dy = e.clientY - lastPointer.y;
    lastPointer = { x: e.clientX, y: e.clientY };
    camYaw += dx * 0.008;
    camPitch = Math.max(-0.2, Math.min(1.3, camPitch + dy * 0.008));
  });
  document.getElementById("btn-reset-cam").addEventListener("click", () => {
    camYaw = 0.65;
    camPitch = 0.35;
  });

  // Safety & Arming actions
  btnEstop.addEventListener("click", () => apiPost("/api/estop"));
  btnReset.addEventListener("click", () => apiPost("/api/reset"));
  btnResetBanner.addEventListener("click", () => apiPost("/api/reset"));
  btnObstacle.addEventListener("click", () => apiPost("/api/obstacle", { joint_index: 1 }));
  btnDisarm.addEventListener("click", () => apiPost("/api/disarm"));

  async function requestArm(evt) {
    if (!evt || evt.isTrusted !== true) return;
    const okConfirm = window.confirm(
      "Confirm that the workspace around the AIRBOT P7 is clear and the physical emergency stop is within reach?"
    );
    if (!okConfirm) return;
    const armToken = latest && latest.arm_token ? latest.arm_token : "";
    const res = await apiPost("/api/arm", { confirm: true, arm_token: armToken });
    if (!res.ok) {
      alert(res.data.error || "Unable to enable control.");
    }
  }
  btnArm.addEventListener("click", requestArm);
  btnArmBanner.addEventListener("click", requestArm);

  async function requestResetIdle() {
    const okConfirm = window.confirm(
      "Run Reset / Return to IDLE (clears motor faults and switches controller to IDLE with no motion commands)?"
    );
    if (!okConfirm) return;
    btnResetIdle.disabled = true;
    btnResetIdleBanner.disabled = true;
    try {
      const res = await apiPost("/api/reset-idle", { confirm: true, allow_preempt: true });
      const msg =
        (res.data && res.data.result && res.data.result.message) ||
        (res.data && res.data.error) ||
        (res.ok ? "Arm returned to IDLE." : "Reset IDLE incomplete.");
      if (!res.ok) {
        alert(msg);
      }
    } finally {
      btnResetIdle.disabled = false;
      btnResetIdleBanner.disabled = false;
    }
  }
  btnResetIdle.addEventListener("click", requestResetIdle);
  btnResetIdleBanner.addEventListener("click", requestResetIdle);

  window.addEventListener("keydown", (e) => {
    if (e.code === "Space" && !["INPUT", "SELECT", "TEXTAREA"].includes(document.activeElement.tagName)) {
      e.preventDefault();
      apiPost("/api/estop", { reason: "EMERGENCY STOP (Spacebar)" });
    }
  });

  document.querySelectorAll("#profile-buttons .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => apiPost("/api/profile", { profile_id: btn.dataset.profile }));
  });

  document.querySelectorAll("#mode-buttons .seg-btn").forEach((btn) => {
    btn.addEventListener("click", () => apiPost("/api/mode", { mode: btn.dataset.mode }));
  });

  // PTP controls
  sliderPtpVel.addEventListener("pointerdown", () => draggingSlider.add("ptp_vel"));
  sliderPtpVel.addEventListener("pointerup", () => draggingSlider.delete("ptp_vel"));
  sliderPtpVel.addEventListener("input", () => {
    valPtpVel.textContent = `${sliderPtpVel.value} %`;
  });
  sliderPtpVel.addEventListener("change", () => {
    draggingSlider.delete("ptp_vel");
    apiPost("/api/ptp", { velocity_scaling: Number(sliderPtpVel.value) / 100, preview_only: true });
  });

  sliderPtpAcc.addEventListener("pointerdown", () => draggingSlider.add("ptp_acc"));
  sliderPtpAcc.addEventListener("pointerup", () => draggingSlider.delete("ptp_acc"));
  sliderPtpAcc.addEventListener("input", () => {
    valPtpAcc.textContent = `${sliderPtpAcc.value} %`;
  });
  sliderPtpAcc.addEventListener("change", () => {
    draggingSlider.delete("ptp_acc");
    apiPost("/api/ptp", { acceleration_scaling: Number(sliderPtpAcc.value) / 100, preview_only: true });
  });

  btnPtpSync.addEventListener("click", () => {
    ptpError.classList.add("hidden");
    apiPost("/api/ptp", { action: "sync_current" });
  });

  btnPtpExec.addEventListener("click", async () => {
    ptpError.classList.add("hidden");
    const q = [];
    for (let k = 0; k < numJoints; k++) {
      q.push(Number(document.getElementById(`ptp-slider-${k}`).value) * DEG2RAD);
    }
    const { ok, data } = await apiPost("/api/ptp", {
      q,
      velocity_scaling: Number(sliderPtpVel.value) / 100,
      acceleration_scaling: Number(sliderPtpAcc.value) / 100,
    });
    if (!ok) {
      ptpError.textContent = data.error || "PTP trajectory rejected.";
      ptpError.classList.remove("hidden");
    }
  });

  gripperSlider.addEventListener("pointerdown", () => draggingSlider.add("gripper"));
  gripperSlider.addEventListener("pointerup", () => draggingSlider.delete("gripper"));
  gripperSlider.addEventListener("input", () => {
    if (!latest || !latest.control_armed) return;
    const val = Number(gripperSlider.value) / 100;
    gripperVal.textContent = `${(val * 70).toFixed(1)} mm (${gripperSlider.value} %)`;
    wsSend({ action: "set_gripper", gripper: val });
  });

  document.querySelectorAll(".gripper-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      apiPost("/api/gripper", { action: btn.dataset.gripAction });
    });
  });

  sliderGripSpeed.addEventListener("pointerdown", () => draggingSlider.add("grip_speed"));
  sliderGripSpeed.addEventListener("pointerup", () => draggingSlider.delete("grip_speed"));
  sliderGripSpeed.addEventListener("input", () => {
    valGripSpeed.textContent = `${sliderGripSpeed.value} mm/s`;
  });
  sliderGripSpeed.addEventListener("change", () => {
    draggingSlider.delete("grip_speed");
    apiPost("/api/gripper", { speed_mms: Number(sliderGripSpeed.value) });
  });

  sliderGripEffort.addEventListener("pointerdown", () => draggingSlider.add("grip_effort"));
  sliderGripEffort.addEventListener("pointerup", () => draggingSlider.delete("grip_effort"));
  sliderGripEffort.addEventListener("input", () => {
    valGripEffort.textContent = `${Number(sliderGripEffort.value).toFixed(1)}`;
  });
  sliderGripEffort.addEventListener("change", () => {
    draggingSlider.delete("grip_effort");
    apiPost("/api/gripper", { effort_limit: Number(sliderGripEffort.value) });
  });

  function bindLimitSlider(el, key, labelEl, suffix, transform) {
    el.addEventListener("pointerdown", () => draggingSlider.add(key));
    el.addEventListener("pointerup", () => draggingSlider.delete(key));
    el.addEventListener("input", () => {
      labelEl.textContent = `${el.value}${suffix}`;
    });
    el.addEventListener("change", () => {
      draggingSlider.delete(key);
      apiPost("/api/limits", transform(Number(el.value)));
    });
  }

  bindLimitSlider(sliderSpeed, "speed", valSpeed, " %", (v) => ({ speed_scale: v / 100 }));
  bindLimitSlider(sliderTorque, "torque", valTorque, " %", (v) => ({ torque_scale: v / 100 }));
  bindLimitSlider(sliderStiff, "stiff", valStiff, " %", (v) => ({ stiffness_scale: v / 100 }));
  bindLimitSlider(sliderZmin, "zmin", valZmin, " cm", (v) => ({ z_min_m: v / 100 }));
  if (sliderContactSens) {
    bindLimitSlider(sliderContactSens, "contact_sens", valContactSens, " %", (v) => ({
      contact_sensitivity: v / 100,
    }));
  }

  chkCollision.addEventListener("change", () => {
    apiPost("/api/limits", { collision_stop_enabled: chkCollision.checked });
  });
  if (chkSingularity) {
    chkSingularity.addEventListener("change", () => {
      apiPost("/api/limits", { singularity_avoidance_enabled: chkSingularity.checked });
    });
  }

  function openModal() {
    connError.classList.add("hidden");
    connModal.classList.remove("hidden");
  }
  function closeModal() {
    connModal.classList.add("hidden");
  }
  document.getElementById("btn-open-conn").addEventListener("click", openModal);
  document.getElementById("btn-close-conn").addEventListener("click", closeModal);
  document.getElementById("btn-cancel-conn").addEventListener("click", closeModal);

  document.querySelectorAll("#driver-tabs .tab-btn").forEach((btn) => {
    btn.addEventListener("click", () => {
      selectedDriverTab = btn.dataset.driver;
      document.querySelectorAll("#driver-tabs .tab-btn").forEach((b) =>
        b.classList.toggle("active", b === btn)
      );
      ["p7_grpc", "p7_dds", "simulation"].forEach((id) => {
        document.getElementById(`form-${id}`).classList.toggle("hidden", id !== selectedDriverTab);
      });
      connError.classList.add("hidden");
    });
  });

  document.getElementById("btn-apply-conn").addEventListener("click", async () => {
    connError.classList.add("hidden");
    const payload = { driver: selectedDriverTab };
    if (selectedDriverTab === "p7_grpc") {
      payload.host = document.getElementById("inp-grpc-host").value.trim() || "192.168.25.201";
      payload.port = Number(document.getElementById("inp-grpc-port").value) || 50071;
    } else if (selectedDriverTab === "p7_dds") {
      payload.domain_id = Number(document.getElementById("inp-dds-domain").value) || 0;
      payload.side = document.getElementById("inp-dds-side").value;
    }
    const { ok, data } = await apiPost("/api/connect", payload);
    if (!ok) {
      connError.textContent = data.error || "Unable to connect.";
      connError.classList.remove("hidden");
    } else {
      closeModal();
    }
  });

  btnCartSync.addEventListener("click", async () => {
    cartError.classList.add("hidden");
    const { ok, data } = await apiPost("/api/cartesian", { action: "sync_current" });
    if (!ok) {
      cartError.textContent = data.error || "Unable to sync pose.";
      cartError.classList.remove("hidden");
    }
  });

  btnCartApply.addEventListener("click", async () => {
    cartError.classList.add("hidden");
    const posMm = [
      Number(document.getElementById("cart-tgt-x").value) || 0,
      Number(document.getElementById("cart-tgt-y").value) || 0,
      Number(document.getElementById("cart-tgt-z").value) || 0,
    ];
    const rpyDeg = [
      Number(document.getElementById("cart-tgt-roll").value) || 0,
      Number(document.getElementById("cart-tgt-pitch").value) || 0,
      Number(document.getElementById("cart-tgt-yaw").value) || 0,
    ];
    const { ok, data } = await apiPost("/api/cartesian", {
      position_mm: posMm,
      rpy_deg: rpyDeg,
    });
    if (!ok) {
      cartError.textContent = data.error || "Cartesian command rejected.";
      cartError.classList.remove("hidden");
    }
  });

  document.querySelectorAll(".cart-jog").forEach((btn) => {
    btn.addEventListener("click", async () => {
      cartError.classList.add("hidden");
      const axis = btn.dataset.axis;
      const sign = Number(btn.dataset.sign) || 1;
      const isPos = axis === "x" || axis === "y" || axis === "z";
      const step = isPos ? Number(cartPosStep.value) || 10 : Number(cartRotStep.value) || 5;
      const delta = {};
      delta[isPos ? `${axis}_mm` : `${axis}_deg`] = sign * step;
      const { ok, data } = await apiPost("/api/cartesian", { delta });
      if (!ok) {
        cartError.textContent = data.error || "Cartesian command rejected.";
        cartError.classList.remove("hidden");
      }
    });
  });

  fetch("/api/state")
    .then((r) => r.json())
    .then((snap) => applySnapshot(snap))
    .catch(() => {});
  connectWS();
  requestAnimationFrame(renderCanvas);
})();
