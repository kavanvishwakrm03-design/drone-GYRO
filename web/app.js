(() => {
  const TILT_INFO = {
    hover:   { label: "Hover (stay still)", durationS: 5.0, hint: "Keep the drone flat and still on a level surface for 5 seconds. Pass if drift and noise stay within limits.", arrow: "M27 12 A15 15 0 1 0 27 42 A15 15 0 1 0 27 12 M27 23 A4 4 0 1 0 27 31 A4 4 0 1 0 27 23" },
    front:   { label: "Tilt Front (Nose Down)", durationS: 2.5, hint: "Pitch nose down smoothly ~25 deg.", arrow: "M27 8 L27 44 M15 32 L27 44 L39 32" },
    back:    { label: "Tilt Back (Nose Up)",   durationS: 2.5, hint: "Pitch nose up smoothly ~25 deg.",   arrow: "M27 46 L27 10 M15 22 L27 10 L39 22" },
    left:    { label: "Tilt Left (Left Wing Down)", durationS: 2.5, hint: "Roll left wing down ~25 deg.", arrow: "M46 27 L10 27 M22 15 L10 27 L22 39" },
    right:   { label: "Tilt Right (Right Wing Down)", durationS: 2.5, hint: "Roll right wing down ~25 deg.", arrow: "M8 27 L44 27 M32 15 L44 27 L32 39" },
    cw:      { label: "Yaw Clockwise",         durationS: 2.5, hint: "Rotate clockwise from top ~30 deg.", arrow: "M16 18 A14 14 0 1 1 18 38 M35 14 L41 21 L32 22" },
    ccw:     { label: "Yaw Anticlockwise",     durationS: 2.5, hint: "Rotate anticlockwise from top ~30 deg.", arrow: "M38 18 A14 14 0 1 0 36 38 M19 14 L13 21 L22 22" },
  };

  const DRONE_TYPE_FALLBACK = {
    tricopter: "Tricopter",
    quadcopter: "Quadcopter",
    hexacopter: "Hexacopter",
    octocopter: "Octocopter",
    y6: "Y6 Coaxial",
    x8: "X8 Coaxial",
    vtol_quadplane: "VTOL Quadplane",
    tiltrotor: "Tiltrotor",
    tailsitter: "Tailsitter",
    fixed_wing: "Fixed Wing",
    helicopter: "Helicopter",
    other: "Other",
  };

  const BOARD_FALLBACK = {
    stm32_f4: "STM32 F4",
    stm32_f7: "STM32 F7",
    stm32_h7: "STM32 H7",
    stm32_g4: "STM32 G4",
    esp32: "ESP32",
    esp32_s3: "ESP32-S3",
    rp2040: "RP2040",
    teensy: "Teensy",
    arduino: "Arduino",
    other: "Other",
  };

  const EPHEMERAL_FALLBACK_CONFIG = {
    profile_id: "ephemeral",
    company_name: "",
    drone_name: "Sample-Quad",
    drone_type: "quadcopter",
    other_rotor_count: 4,
    firmware: "ardupilot",
    board: "stm32_f4",
    connection: "usb",
    port: "",
    baudrate: "auto",
    wifi_host: "192.168.4.1",
    wifi_port: 8765,
  };

  const HISTORY_KEY = "gyrocheck_history_v1";
  const PROFILES_KEY = "gyrocheck_profiles_v1";
  const ACTIVE_PROFILE_KEY = "gyrocheck_active_profile_id_v1";
  const SETUP_KEY = "gyrocheck_setup";
  const THRESHOLDS_KEY = "gyrocheck_thresholds_yaml";
  const THEME_KEY = "gyrocheck_theme";

  let setupMeta = null;
  let profiles = [];
  let activeProfileId = null;
  let editingProfileId = null;

  let activeMode = "home"; // home | live | simulator | csv
  let activeEngine = "browser_sim"; // browser_sim | webserial | local_ws
  let isConnected = false;
  let isSampleRun = false;
  let sampleRunCancelled = false;
  let showLocalHostControls = false;
  let wifiAllowedHere = false;
  let wifiBlockedReason = "";

  let currentArmState = "unknown"; // unknown | disarmed | armed
  let safetyConfirmedByUser = false;

  let liveWs = null;
  let webSerialClient = null;
  let browserSim = null;
  let browserSimTimer = null;
  let watchdogTimer = null;
  let lastSampleWallMs = 0;
  let disconnectNotified = false;

  let selectedTiltDir = "front";
  let liveHistory = [];
  let guidedCaptureActive = false;
  let guidedCaptureSamples = [];
  let browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
  let browserAngleTracker = null;
  let liveSessionSummary = null;

  let lastCsvReport = null;
  let lastCsvRequestState = null;
  let tiltCountdownTimer = null;

  const drone3d = new window.Drone3DRenderer(document.getElementById("drone3dCanvas"));

  function $(id) { return document.getElementById(id); }

  // ---------------- STYLED IN-APP DIALOGS (NO BROWSER alert/confirm/prompt) ----------------
  function closeAppDialog() {
    $("appDialogModal").classList.add("hidden");
  }

  function showAppDialog({ title = "Notice", message = "", buttons = null } = {}) {
    $("appDialogTitle").textContent = title;
    $("appDialogMessage").textContent = message;
    const actionsEl = $("appDialogActions");
    actionsEl.innerHTML = "";
    const list = buttons && buttons.length
      ? buttons
      : [{ label: "OK", variant: "btn-primary", onClick: closeAppDialog }];
    for (const b of list) {
      const btn = document.createElement("button");
      btn.type = "button";
      btn.className = `btn btn-sm ${b.variant || "btn-secondary"}`;
      btn.textContent = b.label;
      btn.onclick = () => {
        closeAppDialog();
        if (typeof b.onClick === "function") b.onClick();
      };
      actionsEl.appendChild(btn);
    }
    $("appDialogModal").classList.remove("hidden");
  }

  function showNotConnectedDialog() {
    showAppDialog({
      title: "Drone not connected",
      message: "Connect a flight controller over USB or launch the built-in Simulator before running live IMU checks.",
      buttons: [
        {
          label: "Connect",
          variant: "btn-primary",
          onClick: () => {
            showView("live");
            connectLive(false);
          },
        },
        {
          label: "Use Simulator",
          variant: "btn-accent",
          onClick: () => {
            showView("simulator");
            connectLive(true);
          },
        },
        { label: "Cancel", variant: "btn-ghost" },
      ],
    });
  }

  function stopTiltCountdown() {
    if (tiltCountdownTimer) {
      clearInterval(tiltCountdownTimer);
      tiltCountdownTimer = null;
    }
    $("guidedCountdownBadge").classList.add("hidden");
  }

  function setBadge(el, status, customText) {
    if (!el) return;
    el.className = "badge " + (status === "green" ? "badge-green" : status === "red" ? "badge-red" : "badge-grey");
    el.textContent = customText || status.toUpperCase();
  }

  function isLocalHost() {
    const h = window.location.hostname;
    return h === "localhost" || h === "127.0.0.1" || h === "[::1]";
  }

  function genId() {
    return "prof_" + Date.now().toString(36) + "_" + Math.random().toString(36).slice(2, 6);
  }

  function sleep(ms) {
    return new Promise((r) => setTimeout(r, ms));
  }

  async function safeParseJson(res) {
    const txt = await res.text();
    try { return JSON.parse(txt); } catch (_) { return { detail: txt || `HTTP ${res.status}` }; }
  }

  // ---------------- DAY / NIGHT THEME ----------------
  function applyTheme(theme) {
    const clean = theme === "night" ? "night" : "day";
    document.documentElement.dataset.theme = clean;
    localStorage.setItem(THEME_KEY, clean);
    const lbl = $("themeToggleLabel");
    if (lbl) lbl.textContent = clean === "night" ? "Day" : "Night";
    const icon = $("themeToggleIcon");
    if (icon) icon.textContent = clean === "night" ? "☀" : "◐";
    drone3d.draw();
    window.GyroCharts.drawLiveSparkline($("liveSparkCanvas"), liveHistory.slice(-180));
    redrawCsvCharts();
  }

  function initTheme() {
    const saved = localStorage.getItem(THEME_KEY);
    applyTheme(saved === "night" ? "night" : "day");
  }

  function normalizeProfile(raw = {}) {
    let fw = raw.firmware || "ardupilot";
    if (fw === "custom_esp32") fw = "custom_serial";
    if (fw === "simulator") fw = "ardupilot";

    let board = raw.board || "stm32_f4";
    if (board === "stm32") board = "stm32_f4";

    let conn = raw.connection || "usb";
    if (conn === "simulator") conn = "usb";
    if (!wifiAllowedHere && conn === "wifi") conn = "usb";

    let baud = raw.baudrate;
    if (baud === undefined || baud === null || baud === "") baud = "auto";
    else if (String(baud).toLowerCase() !== "auto") {
      const n = Number(baud);
      baud = Number.isFinite(n) && n >= 9600 && n <= 921600 ? n : "auto";
    } else {
      baud = "auto";
    }

    const rawRotors = Number(raw.other_rotor_count);
    const otherRotorCount = Number.isFinite(rawRotors) ? Math.max(1, Math.min(16, Math.round(rawRotors))) : 4;

    return {
      profile_id: raw.profile_id || raw.id || genId(),
      company_name: String(raw.company_name || "").trim(),
      drone_name: String(raw.drone_name || "").trim(),
      drone_type: raw.drone_type || "quadcopter",
      other_rotor_count: otherRotorCount,
      firmware: fw,
      board,
      connection: conn,
      port: String(raw.port || ""),
      baudrate: baud,
      wifi_host: String(raw.wifi_host || "192.168.4.1"),
      wifi_port: Number(raw.wifi_port) || 8765,
    };
  }

  function getActiveProfile() {
    if (!profiles.length) return null;
    return profiles.find(p => p.profile_id === activeProfileId) || profiles[0];
  }

  function getEffectiveConfig() {
    return getActiveProfile() || { ...EPHEMERAL_FALLBACK_CONFIG };
  }

  function persistProfiles() {
    localStorage.setItem(PROFILES_KEY, JSON.stringify(profiles));
    if (activeProfileId) {
      localStorage.setItem(ACTIVE_PROFILE_KEY, activeProfileId);
      const act = getActiveProfile();
      if (act) localStorage.setItem(SETUP_KEY, JSON.stringify(act));
    } else {
      localStorage.removeItem(ACTIVE_PROFILE_KEY);
      localStorage.removeItem(SETUP_KEY);
    }
  }

  // ---------------- SAFETY STATUS BUTTON (RED / BLUE / GREEN) ----------------
  function getSafetyColor() {
    if (!isConnected || currentArmState === "armed") return "red";
    if (safetyConfirmedByUser) return "green";
    return "blue";
  }

  function syncSafetyStatusUI() {
    const color = getSafetyColor();
    const btn = $("btnSafetyStatus");
    const txt = $("safetyStatusText");
    btn.className = `safety-status-btn safety-${color}`;

    const modalBadge = $("safetyModalColorBadge");
    const stateDesc = $("safetyStateDescription");
    const btnConfirm = $("btnConfirmSafe");
    const chkProps = $("chkPropsOff");
    const chkBatt = $("chkBatteryOut");

    if (!isConnected) {
      safetyConfirmedByUser = false;
      txt.textContent = "Safety: Red — Not Connected";
      setBadge(modalBadge, "red", "RED");
      stateDesc.textContent = "Not connected. Connect to a controller or simulator first before confirming hardware safety.";
      btnConfirm.disabled = true;
    } else if (currentArmState === "armed") {
      safetyConfirmedByUser = false;
      txt.textContent = "Safety: Red — ARMED (Disarm Motors!)";
      setBadge(modalBadge, "red", "RED · ARMED");
      stateDesc.textContent = "DANGER: Controller reports ARMED. Disarm motors on your transmitter and disconnect flight battery before confirming.";
      btnConfirm.disabled = true;
    } else if (safetyConfirmedByUser) {
      if (currentArmState === "unknown") {
        txt.textContent = "Safety: Green — Confirmed by User Only";
        setBadge(modalBadge, "green", "GREEN · USER ONLY");
        stateDesc.textContent = "Arm state cannot be read from this link — confirmed by user only (propellers off & flight battery disconnected).";
      } else {
        txt.textContent = isSampleRun ? "Safety: Green — Confirmed (SAMPLE)" : "Safety: Green — Safe (Disarmed & Confirmed)";
        setBadge(modalBadge, "green", "GREEN · SAFE");
        stateDesc.textContent = "Controller reports DISARMED, and you confirmed propellers off & flight battery disconnected.";
      }
      btnConfirm.disabled = !(chkProps.checked && chkBatt.checked);
    } else {
      txt.textContent = "Safety: Blue — Click to Confirm Safe";
      setBadge(modalBadge, "grey", "BLUE · UNCONFIRMED");
      if (currentArmState === "unknown") {
        stateDesc.textContent = "Connected, awaiting confirmation. Arm state cannot be read — if confirmed safe, status will be marked confirmed by user only.";
      } else {
        stateDesc.textContent = "Connected and controller reports DISARMED. Check propellers off and flight battery out to turn status Green.";
      }
      btnConfirm.disabled = !(chkProps.checked && chkBatt.checked);
    }

    const armLbl = currentArmState === "armed" ? "ARMED" : (currentArmState === "disarmed" ? "Disarmed" : "Unknown");
    $("valArmState").textContent = armLbl;
    $("valArmState").style.color = currentArmState === "armed" ? "#dc2626" : (currentArmState === "disarmed" ? "#059669" : "var(--ink-muted)");

    if (liveSessionSummary) {
      liveSessionSummary.arm_state = currentArmState;
      liveSessionSummary.safety_status = getSafetyColor() === "green" && currentArmState === "unknown"
        ? "green (confirmed by user only)"
        : getSafetyColor();
      liveSessionSummary.sample_mode = isSampleRun;
    }
  }

  function getFaultAndMismatchMeta() {
    const fSel = $("simFaultSelect");
    const fwSel = $("simFwOverride");
    const fOpt = fSel && fSel.selectedIndex >= 0 ? fSel.options[fSel.selectedIndex] : null;
    const fVal = fSel ? fSel.value : "none";
    const faultLabel = fVal === "none" ? "None" : (fOpt ? fOpt.textContent.trim() : fVal);
    const mismatchEnabled = Boolean(fwSel && fwSel.value);
    return { injected_fault: faultLabel, mismatch_enabled: mismatchEnabled };
  }

  function syncSimMetadataToSummary() {
    if (!liveSessionSummary) return;
    const meta = getFaultAndMismatchMeta();
    liveSessionSummary.injected_fault = meta.injected_fault;
    liveSessionSummary.mismatch_enabled = meta.mismatch_enabled;
  }

  function createEmptyLiveSummary(setup) {
    const cfg = setup || getEffectiveConfig();
    const meta = getFaultAndMismatchMeta();
    return {
      company_name: cfg.company_name || "",
      drone_name: isSampleRun ? `SAMPLE - ${cfg.drone_name || "Sample-Quad"}` : (cfg.drone_name || "Drone"),
      drone_type: cfg.drone_type || "quadcopter",
      other_rotor_count: cfg.other_rotor_count || 4,
      firmware: activeMode === "simulator" ? "simulator" : (cfg.firmware || "ardupilot"),
      board: cfg.board || "stm32_f4",
      connection: activeMode === "simulator" ? "simulator" : (cfg.connection || "usb"),
      baudrate: String(cfg.baudrate || "auto"),
      arm_state: currentArmState,
      safety_status: getSafetyColor(),
      sample_mode: isSampleRun,
      injected_fault: meta.injected_fault,
      mismatch_enabled: meta.mismatch_enabled,
      safety_mode: "READ-ONLY (Arming & Motor Control Disabled)",
      calibration_gyro: null,
      calibration_accel: null,
      guided_tilt_results: {},
      angle_test_results: [],
    };
  }

  // ---------------- BROWSER HISTORY & CLEAR ALL DATA ----------------
  function loadBrowserHistory() {
    try { return JSON.parse(localStorage.getItem(HISTORY_KEY) || "[]"); }
    catch (_) { return []; }
  }

  function saveBrowserHistoryItem(item) {
    const items = loadBrowserHistory();
    items.unshift(item);
    localStorage.setItem(HISTORY_KEY, JSON.stringify(items.slice(0, 20)));
    renderBrowserHistory();
  }

  function renderBrowserHistory() {
    const container = $("historyList");
    const items = loadBrowserHistory();
    if (!items.length) {
      container.innerHTML = `<p class="muted">No diagnostics recorded yet in this browser. Run a CSV analysis, Live Test, or Simulator session to save results locally.</p>`;
      return;
    }
    container.innerHTML = items.map((it, idx) => `
      <div class="history-row">
        <div class="history-meta">
          <strong>${escapeHtml(it.drone_name)}</strong> · <code>${escapeHtml(it.kind.toUpperCase())}</code> · ${escapeHtml(it.summary)}
          <div class="muted">${escapeHtml(it.timestamp)} · ${escapeHtml(it.detail)}</div>
        </div>
        <div class="btn-row">
          ${it.kind === "live" && it.live_summary ? `<button type="button" class="btn btn-secondary btn-sm" data-history-pdf="${idx}">PDF</button>` : ""}
        </div>
      </div>
    `).join("");

    container.querySelectorAll("[data-history-pdf]").forEach((btn) => {
      btn.onclick = async () => {
        const entry = items[Number(btn.dataset.historyPdf)];
        if (entry) await downloadLivePdfPayload(entry.live_summary, entry.samples || [], null);
      };
    });
  }

  // ---------------- NAVIGATION & 3D CARD SPREAD ----------------
  function closeAllModals() {
    $("setupModal").classList.add("hidden");
    $("safetyModal").classList.add("hidden");
    $("appDialogModal").classList.add("hidden");
  }

  function setHomeSpread(spread) {
    const stage = $("homeCardsStage");
    stage.dataset.spread = spread ? "true" : "false";
    stage.setAttribute("aria-hidden", spread ? "false" : "true");
  }

  function showView(name) {
    closeAllModals();
    activeMode = name;
    document.querySelectorAll(".view").forEach(v => v.classList.remove("active"));

    const onHome = name === "home";
    const navHomeEl = $("btnNavHome");
    if (navHomeEl) navHomeEl.classList.toggle("hidden", onHome);

    if (onHome) {
      $("viewHome").classList.add("active");
      renderProfilesList();
      renderBrowserHistory();
    } else if (name === "csv") {
      $("viewCsv").classList.add("active");
    } else {
      $("viewLive").classList.add("active");
      const isSim = name === "simulator";
      $("liveViewTitle").textContent = isSim ? "3D Simulator — Virtual IMU Test" : "Live Hardware IMU Test";
      $("simControlsPanel").classList.toggle("hidden", !isSim);
      $("liveTransportWrap").classList.toggle("hidden", isSim || !showLocalHostControls);
      const effCfg = getEffectiveConfig();
      drone3d.setDroneType(effCfg.drone_type, effCfg.other_rotor_count);
      updateWebSerialNotice();
    }
    window.scrollTo({ top: 0, behavior: "smooth" });
  }

  function resetAllTestResultsKeepProfile() {
    sampleRunCancelled = true;
    isSampleRun = false;
    $("sampleModeBanner").classList.add("hidden");
    $("liveSampleBadge").classList.add("hidden");

    const active = getEffectiveConfig();
    liveHistory = [];
    guidedCaptureActive = false;
    guidedCaptureSamples = [];
    browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
    browserAngleTracker = null;
    liveSessionSummary = createEmptyLiveSummary(active);

    safetyConfirmedByUser = false;
    $("chkPropsOff").checked = false;
    $("chkBatteryOut").checked = false;
    syncSafetyStatusUI();

    $("disconnectBanner").classList.add("hidden");
    $("mismatchBanner").classList.add("hidden");
    setBadge($("calGyroBadge"), "grey", "Pending");
    $("calGyroMsg").textContent = "Keep drone still and press Calibrate.";
    setBadge($("calAccelBadge"), "grey", "Pending");
    $("calAccelMsg").textContent = "Keep drone flat and level on surface.";

    setBadge($("tiltGyroBadge"), "grey", "Idle");
    $("tiltGyroMsg").textContent = "Run a guided tilt step.";
    setBadge($("tiltAccelBadge"), "grey", "Idle");
    $("tiltAccelMsg").textContent = "Run a guided tilt step.";
    $("tiltSummaryGrid").innerHTML = "";
    $("btnEvalTiltStep").disabled = true;
    stopTiltCountdown();
    $("noMovementBanner").classList.add("hidden");

    $("angleHoldBar").style.width = "0%";
    $("angleHoldStatus").textContent = "Ready (hold target within tolerance for 2.0s)";
    $("angleMeasuredLive").textContent = "Gyro: --° | Accel: --°";
    setBadge($("angleGyroBadge"), "grey", "Idle");
    $("angleGyroMsg").textContent = "Start angle test.";
    setBadge($("angleAccelBadge"), "grey", "Idle");
    $("angleAccelMsg").textContent = "Start angle test.";
    $("btnFinishAngleTest").disabled = true;

    if (!isConnected) {
      drone3d.setAttitude(0, 0, 0);
      $("valRoll").textContent = "0.0°";
      $("valPitch").textContent = "0.0°";
      $("valYaw").textContent = "0.0°";
      $("valGyro").textContent = "0.0, 0.0, 0.0";
      $("valAccel").textContent = "0.00, 0.00, -9.81";
    }
    window.GyroCharts.drawLiveSparkline($("liveSparkCanvas"), []);

    lastCsvReport = null;
    lastCsvRequestState = null;
    $("csvResultsArea").classList.add("hidden");
    $("btnDownloadCsvPdf").classList.add("hidden");
    $("csvFileInput").value = "";
    $("csvHandTiltBanner").classList.add("hidden");
    $("csvWarningsBox").classList.add("hidden");
  }

  function updateWebSerialNotice() {
    const notice = $("webSerialNotice");
    if (activeMode !== "live") {
      notice.classList.add("hidden");
      return;
    }
    const usePicker = !showLocalHostControls || $("liveTransportSelect").value === "webserial";
    if (usePicker && !window.GyroWebSerial.WebSerialIMUClient.isSupported()) {
      notice.textContent = "Direct USB port selection requires Chrome or Edge on desktop. You can use Simulator, Try sample drone, or Upload CSV anytime.";
      notice.classList.remove("hidden");
    } else {
      notice.classList.add("hidden");
    }
  }

  // ---------------- PROFILES (BROWSER-ONLY, ZERO DEFAULT SEED) ----------------
  async function loadSetup() {
    try {
      const res = await fetch("/api/setup");
      setupMeta = await res.json();
    } catch (_) {
      setupMeta = { setup: null, valid_matrix: {}, labels: {}, ports: [], is_vercel: false, esp32_wifi_allowed: true };
    }

    showLocalHostControls = isLocalHost() && !Boolean(setupMeta.is_vercel);
    wifiAllowedHere = showLocalHostControls && Boolean(setupMeta.esp32_wifi_allowed);
    wifiBlockedReason = "Device Wi-Fi telemetry works on a local computer network only. Online deployments select USB devices directly through your browser port picker.";

    const trSel = $("liveTransportSelect");
    const optLocal = Array.from(trSel.options).find(o => o.value === "local_ws");
    if (optLocal) optLocal.disabled = !showLocalHostControls;
    if (!showLocalHostControls) trSel.value = "webserial";

    // Strictly load ONLY what is already saved in this browser; never auto-create a default profile
    let savedList = [];
    try {
      const raw = JSON.parse(localStorage.getItem(PROFILES_KEY) || "null");
      if (Array.isArray(raw)) savedList = raw;
    } catch (_) {}

    profiles = savedList
      .map(normalizeProfile)
      .filter(p => p.drone_name.length > 0);

    const savedId = localStorage.getItem(ACTIVE_PROFILE_KEY);
    if (profiles.length) {
      activeProfileId = profiles.some(p => p.profile_id === savedId) ? savedId : profiles[0].profile_id;
    } else {
      activeProfileId = null;
    }
    persistProfiles();

    const active = getActiveProfile();
    populatePortList(setupMeta.ports || [], active ? active.port : "");
    applyProfileToApp(active);
    syncSafetyStatusUI();
  }

  function renderProfilesList() {
    const container = $("profilesList");
    const dtLabels = setupMeta?.labels?.drone_type || DRONE_TYPE_FALLBACK;
    const fwLabels = setupMeta?.labels?.firmware || {};
    const bLabels = setupMeta?.labels?.board || BOARD_FALLBACK;

    const hasProfiles = profiles.length > 0;
    $("btnEditActiveProfile").disabled = !hasProfiles;
    $("btnDeleteActiveProfile").disabled = !hasProfiles;
    $("btnExportProfilePdf").disabled = !hasProfiles;
    $("btnExportProfiles").disabled = !hasProfiles;

    if (!hasProfiles) {
      container.innerHTML = `<div class="profiles-empty">No drone profiles added yet. Click <strong>+ Add Drone</strong> or <strong>Drone Setup</strong> to save one in this browser.</div>`;
      return;
    }

    container.innerHTML = profiles.map(p => {
      const isAct = p.profile_id === activeProfileId;
      const comp = p.company_name ? p.company_name : "No Company";
      const baudTxt = String(p.baudrate).toLowerCase() === "auto" ? "Auto Baud" : `${p.baudrate} baud`;
      const baseDt = dtLabels[p.drone_type] || p.drone_type;
      const dtTxt = p.drone_type === "other" ? `${baseDt} (${p.other_rotor_count || 4} rotors)` : baseDt;
      return `
        <button type="button" class="profile-card ${isAct ? "active" : ""}" data-select-profile="${p.profile_id}">
          <span class="profile-company">${escapeHtml(comp)}</span>
          <span class="profile-name">${escapeHtml(p.drone_name)}</span>
          <span class="profile-meta">${escapeHtml(dtTxt)} · ${escapeHtml(fwLabels[p.firmware] || p.firmware)}</span>
          <span class="profile-meta">${escapeHtml(bLabels[p.board] || p.board)} · ${baudTxt}</span>
        </button>
      `;
    }).join("");

    container.querySelectorAll("[data-select-profile]").forEach(btn => {
      btn.onclick = () => {
        const found = profiles.find(p => p.profile_id === btn.dataset.selectProfile);
        if (found) {
          const changed = found.profile_id !== activeProfileId;
          applyProfileToApp(found);
          if (changed) resetAllTestResultsKeepProfile();
        }
      };
    });
  }

  function escapeHtml(str) {
    return String(str || "")
      .replace(/&/g, "&amp;")
      .replace(/</g, "&lt;")
      .replace(/>/g, "&gt;")
      .replace(/"/g, "&quot;");
  }

  function applyProfileToApp(profile) {
    if (!profile) {
      activeProfileId = null;
      persistProfiles();
      drone3d.setDroneType("quadcopter", 4);
      updateSetupSummary(null);
      renderProfilesList();
      return;
    }
    activeProfileId = profile.profile_id;
    persistProfiles();
    drone3d.setDroneType(profile.drone_type, profile.other_rotor_count);
    updateSetupSummary(profile);
    renderProfilesList();
  }

  function populatePortList(ports, selectedPort) {
    const sel = $("setupPortSelect");
    sel.innerHTML = "";
    const optNone = document.createElement("option");
    optNone.value = "";
    optNone.textContent = ports.length ? "-- Auto / Select Detected Port --" : "No local serial ports detected";
    sel.appendChild(optNone);
    for (const p of ports) {
      const opt = document.createElement("option");
      opt.value = p.device;
      opt.textContent = `${p.device} — ${p.description}`;
      if (p.device === selectedPort) opt.selected = true;
      sel.appendChild(opt);
    }
    $("setupPortManual").value = selectedPort && !ports.some(p => p.device === selectedPort) ? selectedPort : "";
  }

  function rebuildSelectOptions(selectEl, keys, labelMap, preferredValue) {
    selectEl.innerHTML = "";
    for (const k of keys) {
      const opt = document.createElement("option");
      opt.value = k;
      opt.textContent = labelMap[k] || k;
      selectEl.appendChild(opt);
    }
    if (preferredValue && keys.includes(preferredValue)) selectEl.value = preferredValue;
    else if (keys.includes("quadcopter")) selectEl.value = "quadcopter";
    else if (keys.length) selectEl.value = keys[0];
  }

  function syncOtherRotorCountVisibility() {
    const isOther = $("setupDroneType").value === "other";
    $("setupOtherRotorCountWrap").classList.toggle("hidden", !isOther);
  }

  function applyValidSetupConstraints() {
    if (!setupMeta || !setupMeta.valid_matrix) return;
    const fw = $("setupFirmware").value;
    const rules = setupMeta.valid_matrix[fw] || setupMeta.valid_matrix.ardupilot;
    const dtLabels = setupMeta?.labels?.drone_type || DRONE_TYPE_FALLBACK;
    const bLabels = setupMeta?.labels?.board || BOARD_FALLBACK;
    const cLabels = setupMeta?.labels?.connection || { usb: "USB Serial", wifi: "Wi-Fi (Local Network)" };

    const allowedBoards = (rules.boards || []).filter(b => b !== "stm32");
    rebuildSelectOptions($("setupBoard"), allowedBoards, bLabels, $("setupBoard").value);

    const allowedTypes = rules.drone_types || Object.keys(DRONE_TYPE_FALLBACK);
    rebuildSelectOptions($("setupDroneType"), allowedTypes, dtLabels, $("setupDroneType").value);
    syncOtherRotorCountVisibility();

    const selectedBoard = $("setupBoard").value;
    const wifiCapableBoard = !rules.wifi_boards || rules.wifi_boards.includes(selectedBoard);
    const allowedConns = (rules.connections || ["usb"]).filter(c => {
      if (c === "simulator") return false;
      if (c === "wifi") return wifiAllowedHere && wifiCapableBoard;
      return true;
    });
    rebuildSelectOptions($("setupConnection"), allowedConns, cLabels, $("setupConnection").value);

    const conn = $("setupConnection").value;
    const isWifi = conn === "wifi";
    $("setupUsbBlock").classList.toggle("hidden", isWifi);
    $("setupWifiBlock").classList.toggle("hidden", !isWifi);

    $("setupServerPortWrap").classList.toggle("hidden", !showLocalHostControls || isWifi);
    $("setupManualPortWrap").classList.toggle("hidden", !showLocalHostControls || isWifi);
    $("btnRefreshPorts").classList.toggle("hidden", !showLocalHostControls || isWifi);
    $("setupOnlinePortNote").classList.toggle("hidden", showLocalHostControls || isWifi);

    const wifiWarn = $("wifiDisabledOnlineBanner");
    if (fw === "custom_serial" && wifiCapableBoard && !wifiAllowedHere) {
      wifiWarn.textContent = wifiBlockedReason;
      wifiWarn.classList.remove("hidden");
    } else {
      wifiWarn.classList.add("hidden");
    }

    const isCustom = fw === "custom_serial";
    $("esp32DocsBox").classList.toggle("hidden", !isCustom);
    if (isCustom) loadEsp32FirmwareDocs();
    $("setupValidationMsg").classList.add("hidden");
  }

  async function loadEsp32FirmwareDocs() {
    try {
      const res = await fetch("/api/esp32/firmware");
      const data = await res.json();
      $("esp32WiringText").textContent = data.wiring_md;
      $("esp32SketchText").textContent = data.sketch;
    } catch (_) {}
  }

  function openSetupModalForProfile(profile, isNew = false) {
    editingProfileId = isNew ? null : profile?.profile_id || null;
    $("setupModalTitle").textContent = isNew ? "Add New Drone Profile" : "Edit Drone Profile & Setup";
    const norm = normalizeProfile(profile || {});

    $("setupCompanyName").value = norm.company_name;
    $("setupDroneName").value = norm.drone_name;
    $("setupFirmware").value = norm.firmware;
    $("setupOtherRotorCount").value = String(norm.other_rotor_count || 4);
    applyValidSetupConstraints();

    if (Array.from($("setupDroneType").options).some(o => o.value === norm.drone_type)) {
      $("setupDroneType").value = norm.drone_type;
    }
    syncOtherRotorCountVisibility();
    if (Array.from($("setupBoard").options).some(o => o.value === norm.board)) {
      $("setupBoard").value = norm.board;
    }
    applyValidSetupConstraints();

    if (Array.from($("setupDroneType").options).some(o => o.value === norm.drone_type)) {
      $("setupDroneType").value = norm.drone_type;
    }
    syncOtherRotorCountVisibility();
    if (Array.from($("setupConnection").options).some(o => o.value === norm.connection)) {
      $("setupConnection").value = norm.connection;
    }
    applyValidSetupConstraints();
    drone3d.setDroneType($("setupDroneType").value || "quadcopter", $("setupOtherRotorCount").value);

    $("setupBaudrate").value = String(norm.baudrate || "auto");
    $("setupWifiHost").value = norm.wifi_host || "192.168.4.1";
    $("setupWifiPort").value = norm.wifi_port || 8765;
    populatePortList(setupMeta?.ports || [], norm.port || "");
    $("setupValidationMsg").classList.add("hidden");
    $("setupModal").classList.remove("hidden");
  }

  function gatherSetupFromModal() {
    const manualPort = showLocalHostControls ? $("setupPortManual").value.trim() : "";
    const selPort = showLocalHostControls ? $("setupPortSelect").value.trim() : "";
    const rawBaud = $("setupBaudrate").value;
    const rawOther = Number($("setupOtherRotorCount").value);
    const otherRotorCount = Number.isFinite(rawOther) ? Math.max(1, Math.min(16, Math.round(rawOther))) : 4;
    return {
      profile_id: editingProfileId || genId(),
      company_name: $("setupCompanyName").value.trim(),
      drone_name: $("setupDroneName").value.trim(),
      drone_type: $("setupDroneType").value || "quadcopter",
      other_rotor_count: otherRotorCount,
      firmware: $("setupFirmware").value,
      board: $("setupBoard").value,
      connection: $("setupConnection").value,
      port: manualPort || selPort,
      baudrate: rawBaud === "auto" ? "auto" : (Number(rawBaud) || "auto"),
      wifi_host: $("setupWifiHost").value.trim() || "192.168.4.1",
      wifi_port: Number($("setupWifiPort").value) || 8765,
      simulated_firmware_override: $("simFwOverride")?.value || null,
    };
  }

  function updateSetupSummary(setup) {
    if (!setup) {
      $("homeSetupSummary").textContent = "No drone profile saved yet — click + Add Drone to create one in this browser.";
      return;
    }
    const baseDtLbl = setupMeta?.labels?.drone_type?.[setup.drone_type] || DRONE_TYPE_FALLBACK[setup.drone_type] || setup.drone_type;
    const dtLbl = setup.drone_type === "other" ? `${baseDtLbl} (${setup.other_rotor_count || 4} rotors)` : baseDtLbl;
    const fwLbl = setupMeta?.labels?.firmware?.[setup.firmware] || setup.firmware;
    const bLbl = setupMeta?.labels?.board?.[setup.board] || BOARD_FALLBACK[setup.board] || setup.board;
    const baudLbl = String(setup.baudrate).toLowerCase() === "auto" ? "Auto Baud" : `${setup.baudrate} baud`;
    const prefix = setup.company_name ? `${setup.company_name} · ` : "";
    const portPart = setup.connection === "wifi"
      ? `Wi-Fi ${setup.wifi_host}:${setup.wifi_port}`
      : (showLocalHostControls && setup.port ? `USB (${setup.port})` : "USB Port Picker");
    $("homeSetupSummary").textContent = `${prefix}${setup.drone_name} · ${dtLbl} · ${fwLbl} · ${bLbl} · ${baudLbl} · ${portPart}`;
  }

  async function saveSetupFromModal() {
    const setup = gatherSetupFromModal();
    if (!setup.drone_name) {
      $("setupValidationMsg").textContent = "Please enter a Drone Name before saving.";
      $("setupValidationMsg").classList.remove("hidden");
      return false;
    }

    let validated = setup;
    try {
      const res = await fetch("/api/setup", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(setup),
      });
      const data = await safeParseJson(res);
      if (!res.ok) {
        $("setupValidationMsg").textContent = data.detail || "Invalid setup combination.";
        $("setupValidationMsg").classList.remove("hidden");
        return false;
      }
      if (data.setup) validated = data.setup;
    } catch (_) {
      // Allow offline client-side save when already passing UI compatibility matrix
    }

    const saved = normalizeProfile({ ...validated, profile_id: setup.profile_id });
    const idx = profiles.findIndex(p => p.profile_id === saved.profile_id);
    if (idx >= 0) profiles[idx] = saved;
    else profiles.unshift(saved);

    applyProfileToApp(saved);
    $("setupModal").classList.add("hidden");
    return true;
  }

  // ---------------- LIVE TELEMETRY INGESTION ----------------
  function handleIncomingSample(s) {
    lastSampleWallMs = performance.now();
    if (disconnectNotified) {
      disconnectNotified = false;
      $("disconnectBanner").classList.add("hidden");
    }
    setBadge($("wsLiveIndicator"), "green", isSampleRun ? "Sample Stream" : "Streaming");

    if (s.arm_state && s.arm_state !== currentArmState) {
      currentArmState = s.arm_state;
      syncSafetyStatusUI();
    } else if (s.arm_state === "armed" && safetyConfirmedByUser) {
      currentArmState = "armed";
      syncSafetyStatusUI();
    }

    const wrap180 = window.GyroLiveEngine?.wrap180 || ((d) => ((((d + 180) % 360) + 360) % 360) - 180);
    const foldPitch90 = window.GyroLiveEngine?.foldPitch90 || ((d) => {
      const w = wrap180(d);
      return w > 90 ? 180 - w : (w < -90 ? -180 - w : w);
    });
    const rNorm = wrap180(Number(s.roll_deg) || 0);
    const pNorm = foldPitch90(Number(s.pitch_deg) || 0);
    const yNorm = wrap180(Number(s.yaw_deg) || 0);
    const normSample = { ...s, roll_deg: rNorm, pitch_deg: pNorm, yaw_deg: yNorm };

    drone3d.setAttitude(rNorm, pNorm, yNorm);
    $("valRoll").textContent = `${rNorm.toFixed(1)}°`;
    $("valPitch").textContent = `${pNorm.toFixed(1)}°`;
    $("valYaw").textContent = `${yNorm.toFixed(1)}°`;
    $("valGyro").textContent = `${s.gx.toFixed(1)}, ${s.gy.toFixed(1)}, ${s.gz.toFixed(1)}`;
    $("valAccel").textContent = `${s.ax.toFixed(2)}, ${s.ay.toFixed(2)}, ${s.az.toFixed(2)}`;

    liveHistory.push(normSample);
    if (liveHistory.length > 400) liveHistory.shift();
    window.GyroCharts.drawLiveSparkline($("liveSparkCanvas"), liveHistory.slice(-180));

    if (guidedCaptureActive) guidedCaptureSamples.push(normSample);

    if (browserAngleTracker && !browserAngleTracker.completed && (activeEngine === "browser_sim" || activeEngine === "webserial")) {
      const at = browserAngleTracker.update(normSample);
      updateAngleHoldUI(at);
      if (at.completed) {
        lockCompletedAngleResult(at);
      }
    }
  }

  function lockCompletedAngleResult(at) {
    if (!liveSessionSummary) return;
    const locked = {
      axis: at.axis,
      target_deg: at.target_deg,
      tolerance_deg: at.tolerance_deg,
      hold_seconds: at.hold_seconds,
      captured_at: at.captured_at || new Date().toLocaleTimeString(),
      gyro_measured_deg: at.gyro_measured_deg,
      accel_measured_deg: at.accel_measured_deg,
      accel_observable: at.accel_observable !== false && at.axis !== "yaw",
      gyro_outcome: at.gyro_outcome,
      accel_outcome: at.accel_outcome,
    };
    liveSessionSummary.angle_test_results.push(locked);
    $("btnFinishAngleTest").disabled = true;
  }

  function updateAngleHoldUI(at) {
    const progS = at.completed ? at.hold_seconds : (at.elapsed_s !== undefined ? at.elapsed_s : at.gyro_hold_s);
    const pct = Math.min(100, (progS / at.hold_seconds) * 100);
    $("angleHoldBar").style.width = `${pct}%`;
    const accelLbl = (at.axis === "yaw" || at.accel_measured_deg === null || at.accel_measured_deg === undefined)
      ? "N/A"
      : `${at.accel_measured_deg}°`;
    $("angleMeasuredLive").textContent = `Gyro: ${at.gyro_measured_deg}° | Accel: ${accelLbl}`;
    if (at.completed) {
      $("angleHoldStatus").textContent = at.gyro_passed
        ? `COMPLETE (${at.hold_seconds.toFixed(1)} / ${at.hold_seconds.toFixed(1)}s) — PASS`
        : `COMPLETE (${at.hold_seconds.toFixed(1)} / ${at.hold_seconds.toFixed(1)}s) — FAIL`;
    } else {
      $("angleHoldStatus").textContent = `Hold ${at.axis} at ${at.target_deg}° ± ${at.tolerance_deg}° (${progS.toFixed(1)} / ${at.hold_seconds.toFixed(1)}s)`;
    }
    setBadge($("angleGyroBadge"), at.gyro_outcome.status);
    $("angleGyroMsg").textContent = at.gyro_outcome.message;
    setBadge($("angleAccelBadge"), at.accel_outcome.status, at.axis === "yaw" ? "N/A" : undefined);
    $("angleAccelMsg").textContent = at.accel_outcome.message;
  }

  function triggerDisconnectAlert(msg) {
    disconnectNotified = true;
    safetyConfirmedByUser = false;
    currentArmState = "unknown";
    syncSafetyStatusUI();
    $("disconnectText").textContent = msg;
    $("disconnectBanner").classList.remove("hidden");
    setBadge($("wsLiveIndicator"), "red", "Disconnected");
  }

  function startWatchdog() {
    stopWatchdog();
    lastSampleWallMs = performance.now();
    disconnectNotified = false;
    watchdogTimer = setInterval(() => {
      if (!isConnected) return;
      const elapsedS = (performance.now() - lastSampleWallMs) / 1000.0;
      if (elapsedS >= 1.8 && !disconnectNotified) {
        triggerDisconnectAlert(`DISCONNECT WARNING: No telemetry packets received for ${elapsedS.toFixed(1)}s!`);
      }
    }, 250);
  }

  function stopWatchdog() {
    if (watchdogTimer) { clearInterval(watchdogTimer); watchdogTimer = null; }
  }

  function startLocalBackendWebSocket() {
    if (liveWs) { try { liveWs.close(); } catch (_) {} }
    const proto = location.protocol === "https:" ? "wss" : "ws";
    liveWs = new WebSocket(`${proto}://${location.host}/ws/live`);
    liveWs.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        if (msg.type === "telemetry") {
          handleIncomingSample(msg.sample);
          if (msg.angle_test) updateAngleHoldUI(msg.angle_test);
        } else if (msg.type === "disconnect_warning") {
          triggerDisconnectAlert(msg.message);
        }
      } catch (_) {}
    };
    liveWs.onclose = () => {
      if (isConnected && activeEngine === "local_ws") {
        triggerDisconnectAlert("DISCONNECT WARNING: Live connection lost.");
      }
    };
  }

  async function silentTeardownActiveConnection() {
    stopWatchdog();
    if (browserSimTimer) { clearInterval(browserSimTimer); browserSimTimer = null; }
    if (browserSim) { browserSim.disconnect(); browserSim = null; }
    if (webSerialClient) { try { await webSerialClient.disconnect(); } catch (_) {} webSerialClient = null; }
    if (liveWs) { try { liveWs.close(); } catch (_) {} liveWs = null; }
    if (isConnected && activeEngine === "local_ws") {
      try { await fetch("/api/live/disconnect", { method: "POST" }); } catch (_) {}
    }
    isConnected = false;
  }

  async function connectLive(forceSimulator = false) {
    await silentTeardownActiveConnection();
    $("mismatchBanner").classList.add("hidden");
    $("disconnectBanner").classList.add("hidden");
    const setup = getEffectiveConfig();
    setup.simulated_firmware_override = $("simFwOverride").value || null;
    drone3d.setDroneType(setup.drone_type, setup.other_rotor_count);

    liveHistory = [];
    guidedCaptureSamples = [];
    guidedCaptureActive = false;
    browserAngleTracker = null;
    browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
    safetyConfirmedByUser = false;

    const useSimEngine = forceSimulator || activeMode === "simulator";
    if (useSimEngine) {
      activeEngine = "browser_sim";
      browserSim = new window.GyroLiveEngine.BrowserSimulator(setup.firmware, setup.simulated_firmware_override, 50.0);
      browserSim.setArmMode($("simArmSelect").value || "disarmed");
      const probe = browserSim.connect();
      if (!probe.connected || probe.blocked) {
        isConnected = false;
        currentArmState = "unknown";
        syncSafetyStatusUI();
        $("mismatchText").textContent = probe.details;
        $("mismatchBanner").classList.remove("hidden");
        $("liveConnectionStatus").textContent = `Blocked: ${probe.details}`;
        setBadge($("wsLiveIndicator"), "red", "Blocked");
        return false;
      }
      isConnected = true;
      currentArmState = browserSim.armMode;
      liveSessionSummary = createEmptyLiveSummary(setup);
      syncSafetyStatusUI();
      $("liveConnectionStatus").textContent = isSampleRun
        ? "SAMPLE — Simulated Full Flight Check (No Hardware Connected)"
        : probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startWatchdog();
      browserSimTimer = setInterval(() => {
        const s = browserSim?.readSample();
        if (s) handleIncomingSample(s);
      }, 20);
      return true;
    }

    const useBrowserPortPicker = !showLocalHostControls || $("liveTransportSelect").value === "webserial";
    if (useBrowserPortPicker && setup.connection !== "wifi") {
      activeEngine = "webserial";
      webSerialClient = new window.GyroWebSerial.WebSerialIMUClient({
        firmware: setup.firmware,
        baudRate: setup.baudrate || "auto",
        onSample: handleIncomingSample,
        onDisconnect: triggerDisconnectAlert,
      });
      const probe = await webSerialClient.connect();
      if (!probe.connected || probe.blocked) {
        isConnected = false;
        currentArmState = "unknown";
        syncSafetyStatusUI();
        $("mismatchText").textContent = probe.details;
        $("mismatchBanner").classList.remove("hidden");
        $("liveConnectionStatus").textContent = `Blocked: ${probe.details}`;
        setBadge($("wsLiveIndicator"), "red", "Blocked");
        return false;
      }
      isConnected = true;
      currentArmState = webSerialClient.armState || "unknown";
      liveSessionSummary = createEmptyLiveSummary(setup);
      syncSafetyStatusUI();
      $("liveConnectionStatus").textContent = probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startWatchdog();
      return true;
    }

    activeEngine = "local_ws";
    try {
      const res = await fetch("/api/live/connect", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ mode: "live", setup }),
      });
      const data = await safeParseJson(res);
      if (!res.ok || data.blocked || !data.connected) {
        isConnected = false;
        currentArmState = "unknown";
        syncSafetyStatusUI();
        const errMsg = data.detail || data.probe?.details || "Connection blocked.";
        $("mismatchText").textContent = errMsg;
        $("mismatchBanner").classList.remove("hidden");
        $("liveConnectionStatus").textContent = `Blocked: ${errMsg}`;
        setBadge($("wsLiveIndicator"), "red", "Blocked");
        return false;
      }
      isConnected = true;
      currentArmState = "unknown";
      liveSessionSummary = createEmptyLiveSummary(setup);
      syncSafetyStatusUI();
      $("liveConnectionStatus").textContent = data.probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startLocalBackendWebSocket();
      return true;
    } catch (err) {
      isConnected = false;
      currentArmState = "unknown";
      syncSafetyStatusUI();
      const errMsg = `Connection error: ${err?.message || err}`;
      $("mismatchText").textContent = errMsg;
      $("mismatchBanner").classList.remove("hidden");
      $("liveConnectionStatus").textContent = errMsg;
      setBadge($("wsLiveIndicator"), "red", "Error");
      return false;
    }
  }

  async function disconnectLive() {
    sampleRunCancelled = true;
    const wasConnected = isConnected;
    await silentTeardownActiveConnection();

    if (wasConnected && liveSessionSummary) {
      saveBrowserHistoryItem({
        kind: "live",
        timestamp: new Date().toLocaleString(),
        drone_name: liveSessionSummary.drone_name,
        summary: `${liveSessionSummary.sample_mode ? "SAMPLE Flight Check" : (activeMode === "simulator" ? "Simulator" : "Live Test")} (${liveSessionSummary.firmware})`,
        detail: `Cal=${liveSessionSummary.calibration_gyro?.status || "none"} · Tilts=${Object.keys(liveSessionSummary.guided_tilt_results).length}`,
        live_summary: liveSessionSummary,
        samples: liveHistory.slice(-250),
      });
    }

    isSampleRun = false;
    $("sampleModeBanner").classList.add("hidden");
    $("liveSampleBadge").classList.add("hidden");
    currentArmState = "unknown";
    safetyConfirmedByUser = false;
    $("chkPropsOff").checked = false;
    $("chkBatteryOut").checked = false;
    syncSafetyStatusUI();

    $("btnLiveConnect").classList.remove("hidden");
    $("btnLiveDisconnect").classList.add("hidden");
    $("liveConnectionStatus").textContent = "Disconnected";
    setBadge($("wsLiveIndicator"), "grey", "Idle");
  }

  // ---------------- TRY SAMPLE DRONE (FULL FLIGHT CHECK WITH NO HARDWARE) ----------------
  async function runSampleDroneFlightCheck() {
    if (activeMode !== "live" && activeMode !== "simulator") {
      showView("simulator");
    }
    resetAllTestResultsKeepProfile();
    sampleRunCancelled = false;
    isSampleRun = true;
    $("sampleModeBanner").classList.remove("hidden");
    $("liveSampleBadge").classList.remove("hidden");
    $("simControlsPanel").classList.remove("hidden");
    $("simArmSelect").value = "disarmed";
    $("simFaultSelect").value = "none";
    $("simFwOverride").value = "";

    const ok = await connectLive(true);
    if (!ok || sampleRunCancelled) return;

    // Step 1: Confirm Sample Safety (Disarmed + Simulated Props Off & Battery Out)
    safetyConfirmedByUser = true;
    $("chkPropsOff").checked = true;
    $("chkBatteryOut").checked = true;
    syncSafetyStatusUI();

    // Step 2: Still & Level Calibration
    await sleep(650);
    if (sampleRunCancelled || !isConnected) return;
    const cal = window.GyroLiveEngine.evaluateCalibration(liveHistory.slice(-30));
    browserCalibration = cal;
    liveSessionSummary.calibration_gyro = cal.gyro;
    liveSessionSummary.calibration_accel = cal.accelerometer;
    setBadge($("calGyroBadge"), cal.gyro.status);
    $("calGyroMsg").textContent = cal.gyro.message;
    setBadge($("calAccelBadge"), cal.accelerometer.status);
    $("calAccelMsg").textContent = cal.accelerometer.message;

    // Step 3: Guided Checks (Hover and all 6 directions)
    const dirs = ["hover", "front", "back", "left", "right", "cw", "ccw"];
    for (const d of dirs) {
      if (sampleRunCancelled || !isConnected || !browserSim) return;
      renderGuidedPrompt(d);
      guidedCaptureSamples = [];
      guidedCaptureActive = true;
      browserSim.setMotion(`guided_${d}`);
      await sleep(d === "hover" ? 950 : 750);
      if (sampleRunCancelled || !isConnected) return;
      guidedCaptureActive = false;
      const samples = guidedCaptureSamples.length >= 12 ? guidedCaptureSamples : liveHistory.slice(-45);
      const res = window.GyroLiveEngine.evaluateGuidedTilt(d, samples, browserCalibration);
      liveSessionSummary.guided_tilt_results[d] = res;
      setBadge($("tiltGyroBadge"), res.gyro.status);
      $("tiltGyroMsg").textContent = res.gyro.message;
      setBadge($("tiltAccelBadge"), res.accelerometer.status);
      $("tiltAccelMsg").textContent = res.accelerometer.message;
      upsertTiltChip(res);
      browserSim.setMotion("still");
      await sleep(160);
    }

    // Step 4: Angle Hold Verification (Roll +25 deg for 2s)
    if (sampleRunCancelled || !isConnected || !browserSim) return;
    $("angleAxis").value = "roll";
    $("angleTarget").value = "25";
    $("angleTolerance").value = "3.0";
    const startSample = liveHistory[liveHistory.length - 1];
    if (startSample) {
      browserAngleTracker = new window.GyroLiveEngine.AngleHoldTracker(
        "roll", 25, 3.0, 2.0, browserCalibration, startSample
      );
      browserSim.setMotion("manual_pose", { roll: 25, pitch: 0, yaw: 0 });
      await sleep(2350);
      if (sampleRunCancelled || !isConnected) return;
      const lastSnap = browserAngleTracker.update(browserAngleTracker.samples[browserAngleTracker.samples.length - 1]);
      const out = browserAngleTracker.evaluateOutcomes(false, lastSnap.accel_measured_deg);
      const angleRes = {
        axis: browserAngleTracker.axis,
        target_deg: browserAngleTracker.targetDeg,
        tolerance_deg: browserAngleTracker.toleranceDeg,
        gyro_measured_deg: Number(browserAngleTracker.gyroRelDeg.toFixed(2)),
        accel_measured_deg: lastSnap.accel_measured_deg,
        gyro_outcome: out.gyro,
        accel_outcome: out.accelerometer,
      };
      liveSessionSummary.angle_test_results.push(angleRes);
      browserAngleTracker = null;
      setBadge($("angleGyroBadge"), angleRes.gyro_outcome.status);
      $("angleGyroMsg").textContent = angleRes.gyro_outcome.message;
      setBadge($("angleAccelBadge"), angleRes.accel_outcome.status);
      $("angleAccelMsg").textContent = angleRes.accel_outcome.message;
      browserSim.setMotion("still");
    }

    $("liveConnectionStatus").textContent = "SAMPLE FLIGHT CHECK COMPLETE — Simulated telemetry (no real hardware). Download PDF anytime.";
  }

  function upsertTiltChip(d) {
    const existing = $("tiltSummaryGrid").querySelector(`[data-dir="${d.direction}"]`);
    const chip = existing || document.createElement("span");
    chip.className = "tilt-chip";
    chip.dataset.dir = d.direction;
    if (d.skipped || d.verdict === "Not tested") {
      chip.innerHTML = `<strong>${escapeHtml(d.direction.toUpperCase())}</strong>: <span class="badge badge-grey">Not tested</span>`;
    } else {
      const gS = d.gyro?.status || "grey";
      const aS = d.accelerometer?.status || "grey";
      const vTxt = (gS === "green" && aS === "green") ? "PASS" : (gS === "red" || aS === "red") ? "FAIL" : "RETRY";
      const vCls = vTxt === "PASS" ? "badge-green" : vTxt === "FAIL" ? "badge-red" : "badge-grey";
      chip.innerHTML = `<strong>${escapeHtml(d.direction.toUpperCase())}</strong>: <span class="badge ${vCls}">${vTxt}</span>`;
    }
    if (!existing) $("tiltSummaryGrid").appendChild(chip);
  }

  function pushSimControl() {
    if ((activeMode !== "simulator" && activeEngine !== "browser_sim") || !isConnected || !browserSim) return;
    browserSim.setMotion($("simMotionSelect").value, {
      roll: Number($("simPoseRoll").value) || 0,
      pitch: Number($("simPosePitch").value) || 0,
      yaw: Number($("simPoseYaw").value) || 0,
    });
    const fMode = $("simFaultSelect").value;
    browserSim.setFault(fMode);
    if (fMode !== "disconnect") {
      lastSampleWallMs = performance.now();
      disconnectNotified = false;
      $("disconnectBanner").classList.add("hidden");
    }
    const armMode = $("simArmSelect").value || "disarmed";
    browserSim.setArmMode(armMode);
    currentArmState = armMode;
    syncSafetyStatusUI();
    syncSimMetadataToSummary();
  }

  function renderGuidedPrompt(dir) {
    selectedTiltDir = dir;
    document.querySelectorAll(".dir-btn").forEach(b => b.classList.toggle("active", b.dataset.dir === dir));
    const info = TILT_INFO[dir] || TILT_INFO.front;
    $("guidedStepLabel").textContent = info.label;
    $("guidedStepHint").textContent = info.hint;
    $("guidedArrowSvg").innerHTML = `<svg width="44" height="44" viewBox="0 0 54 54"><path d="${info.arrow}" fill="none" stroke="currentColor" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/></svg>`;
    $("guidedArrowSvg").style.color = "var(--accent)";
    $("noMovementBanner").classList.add("hidden");
  }

  function speak(text) {
    if ($("chkVoicePrompts").checked && "speechSynthesis" in window) {
      window.speechSynthesis.cancel();
      window.speechSynthesis.speak(new SpeechSynthesisUtterance(text));
    }
  }

  // ---------------- CSV ANALYSIS ----------------
  function getActiveThresholdsYaml() {
    return localStorage.getItem(THRESHOLDS_KEY) || "";
  }

  async function runCsvAnalysis(useSample) {
    const active = getEffectiveConfig();
    const fd = new FormData();
    const droneName = active.drone_name || "Drone";
    fd.append("drone_name", droneName);
    const rpm = Number($("csvRpm").value);
    const blades = Number($("csvBlades").value);
    if (rpm > 0) fd.append("rpm", String(rpm));
    if (blades > 0) fd.append("blade_count", String(blades));
    const customYaml = getActiveThresholdsYaml();
    if (customYaml) fd.append("thresholds_yaml", customYaml);

    if (useSample) {
      const scen = $("csvSampleSelect").value;
      const fsHz = $("csvSampleFs").value;
      fd.append("sample_scenario", scen);
      fd.append("fs_hz", fsHz);
      lastCsvRequestState = { useSample: true, sample_scenario: scen, fs_hz: fsHz, rpm, blade_count: blades, drone_name: droneName };
    } else {
      const f = $("csvFileInput").files[0];
      if (!f) {
        showAppDialog({ title: "No CSV file selected", message: "Please select a .csv file or click 'Run sample' to try a built-in dataset." });
        return;
      }
      if (!f.name.toLowerCase().endsWith(".csv")) {
        showAppDialog({ title: "Unsupported file type", message: "Only .csv telemetry files are accepted." });
        $("csvFileInput").value = "";
        return;
      }
      fd.append("file", f);
      lastCsvRequestState = { useSample: false, file: f, rpm, blade_count: blades, drone_name: droneName };
    }

    const res = await fetch("/api/csv/analyze", { method: "POST", body: fd });
    const data = await safeParseJson(res);
    if (!res.ok) {
      showAppDialog({ title: "CSV analysis failed", message: data.detail || "Could not analyse this CSV file. Please check the columns and try again." });
      return;
    }

    lastCsvReport = data;
    renderCsvReport(data);

    saveBrowserHistoryItem({
      kind: "csv",
      timestamp: new Date().toLocaleString(),
      drone_name: droneName,
      summary: `${data.verdict} (${data.confidence_pct}%)`,
      detail: `${data.dataset_label} · ${data.likely_causes?.[0]?.cause || ""}`,
    });
  }

  function renderCsvReport(d) {
    $("csvResultsArea").classList.remove("hidden");
    $("btnDownloadCsvPdf").classList.remove("hidden");

    const vCard = $("csvVerdictBox");
    vCard.className = "verdict-card " + (d.verdict === "Abnormal" ? "abnormal" : d.verdict === "Requires inspection" ? "inspect" : "");
    $("csvVerdictMeta").textContent = `DIAGNOSTIC VERDICT — ${d.dataset_label}`;
    $("csvVerdictTitle").textContent = d.verdict;
    $("csvVerdictRationale").textContent = d.verdict_rationale;

    const htBanner = $("csvHandTiltBanner");
    if (d.is_hand_tilt) {
      htBanner.textContent = d.hand_tilt_notice;
      htBanner.classList.remove("hidden");
    } else {
      htBanner.classList.add("hidden");
    }

    const allWarn = [...(d.validation.warnings || []), ...(d.mechanical.warnings || [])];
    const wBox = $("csvWarningsBox");
    wBox.innerHTML = "";
    if (allWarn.length) {
      wBox.classList.remove("hidden");
      for (const w of allWarn) {
        const div = document.createElement("div");
        div.className = "warn-item";
        div.textContent = `⚠ ${w}`;
        wBox.appendChild(div);
      }
    } else {
      wBox.classList.add("hidden");
    }

    $("kpiConf").textContent = `${d.confidence_pct}% (${d.confidence_label})`;
    $("kpiFs").textContent = `${d.validation.fs_hz} Hz / ${d.validation.nyquist_hz} Hz`;
    $("kpiQual").textContent = `${d.validation.data_quality.toUpperCase()} (${Math.round(d.validation.data_quality_score * 100)}%)`;
    $("kpiScores").textContent = `${d.combined_score} / ${d.rules_score} / ${d.ai_score}`;
    $("kpiMech").textContent = d.mechanical.rotor_freq_hz
      ? `${d.mechanical.rotor_freq_hz.toFixed(1)} Hz / ${d.mechanical.bpf_hz ? d.mechanical.bpf_hz.toFixed(1) + " Hz" : "N/A"}`
      : "Not specified";

    $("csvCausesList").innerHTML = d.likely_causes.map(c => `
      <div class="cause-item">
        <strong>${escapeHtml(c.cause)}</strong> — <code>${c.likelihood_pct}%</code>
        <p class="muted">${escapeHtml(c.summary)}</p>
        <ul>${c.evidence.map(e => `<li>${escapeHtml(e)}</li>`).join("")}</ul>
      </div>
    `).join("");

    $("csvChecksList").innerHTML = d.recommended_checks.map(chk => `<li>${escapeHtml(chk)}</li>`).join("");

    $("csvAxesTable").innerHTML = `
      <tr><th>Axis</th><th>Unit</th><th>Raw Mean</th><th>RMS</th><th>Peak</th><th>Crest</th><th>Kurtosis</th><th>Flatness</th><th>Dom Hz</th></tr>
      ${d.axes_metrics.map(a => `
        <tr><td><strong>${a.axis}</strong></td><td>${a.unit}</td><td>${a.raw_mean}</td><td>${a.rms}</td><td>${a.peak}</td><td>${a.crest_factor}</td><td>${a.kurtosis}</td><td>${a.spectral_flatness}</td><td>${a.dominant_freq_hz}</td></tr>
      `).join("")}
    `;

    $("csvAttrTable").innerHTML = `
      <tr><th>Feature</th><th>Observed</th><th>Healthy</th><th>Z-Score</th><th>IF %</th></tr>
      ${d.ai.feature_attributions.map(f => `
        <tr><td>${escapeHtml(f.label)}</td><td>${f.observed_mean.toFixed(2)}</td><td>${f.healthy_mean.toFixed(2)}</td><td>${f.z_score.toFixed(2)}</td><td>${f.contribution_pct.toFixed(1)}%</td></tr>
      `).join("")}
    `;

    $("csvRulesTable").innerHTML = d.rule_flags.length
      ? `<tr><th>Severity</th><th>Rule</th><th>Axis</th><th>Value</th></tr>` + d.rule_flags.map(r => `
          <tr><td><span class="badge ${r.severity === "critical" ? "badge-red" : "badge-grey"}">${r.severity}</span></td><td>${escapeHtml(r.title)}</td><td>${r.axis_or_group}</td><td>${r.measured_value.toFixed(2)} ${r.unit}</td></tr>
        `).join("")
      : `<tr><td>No engineering threshold rules triggered.</td></tr>`;

    $("csvBiasSummary").textContent = `Raw Gyro Bias Norm: ${d.gyro_bias_norm_dps} deg/s | Gravity Error: ${d.accel_gravity_error_mps2} m/s²`;
    redrawCsvCharts();
  }

  function redrawCsvCharts() {
    if (!lastCsvReport) return;
    const d = lastCsvReport;
    const markers = [];
    if (d.mechanical.rotor_freq_hz) markers.push({ x: d.mechanical.rotor_freq_hz, label: `1X (${d.mechanical.rotor_freq_hz.toFixed(1)}Hz)`, yOffset: 48 });
    if (d.mechanical.rotor_2x_hz) markers.push({ x: d.mechanical.rotor_2x_hz, label: `2X (${d.mechanical.rotor_2x_hz.toFixed(1)}Hz)`, yOffset: 76 });
    if (d.mechanical.bpf_hz) markers.push({ x: d.mechanical.bpf_hz, label: `BPF (${d.mechanical.bpf_hz.toFixed(1)}Hz)`, yOffset: 48 });

    const mode = document.querySelector('input[name="specMode"]:checked').value;
    const logY = $("chkLogScale").checked;
    const fKey = mode === "psd" ? "psd_f" : "fft_f";
    const vKey = mode === "psd" ? "psd_v" : "fft_a";
    window.GyroCharts.drawMultiAxisPlot(
      $("csvSpectrumCanvas"),
      d.spectra.ax[fKey],
      {
        ax: d.spectra.ax[vKey], ay: d.spectra.ay[vKey], az: d.spectra.az[vKey],
        gx: d.spectra.gx[vKey], gy: d.spectra.gy[vKey], gz: d.spectra.gz[vKey],
      },
      mode === "psd" ? "Welch PSD" : "FFT Amplitude",
      mode === "psd" ? "Power/Hz" : "Amp",
      { logY, markers }
    );

    const tsSrc = $("chkCsvShowRaw").checked ? d.time_series.raw : d.time_series.conditioned;
    window.GyroCharts.drawMultiAxisPlot(
      $("csvTimeCanvas"),
      d.time_series.time_s,
      tsSrc,
      $("chkCsvShowRaw").checked ? "Raw IMU Signals" : "Conditioned Signals (Gravity & Bias Removed)",
      "deg/s | m/s²"
    );

    const specAx = $("csvSpecAxis").value;
    window.GyroCharts.drawSpectrogram($("csvSpecCanvas"), d.spectrograms[specAx], specAx, markers);
    window.GyroCharts.drawAiTimeline($("csvAiCanvas"), d.ai.windows);
  }

  function triggerBlobDownload(blob, filename) {
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
  }

  function capture3dSnapshotSafely() {
    try {
      const active = getEffectiveConfig();
      drone3d.setDroneType(active.drone_type, active.other_rotor_count);
      return drone3d.capturePngDataUrl();
    } catch (_) {
      return null;
    }
  }

  async function downloadCsvPdfStateless() {
    if (!lastCsvRequestState) {
      showAppDialog({ title: "No analysis yet", message: "Run a CSV analysis first before downloading a PDF report." });
      return;
    }
    const active = getEffectiveConfig();
    const fd = new FormData();
    const droneName = active.drone_name || lastCsvRequestState.drone_name || "Drone";
    fd.append("drone_name", droneName);
    if (lastCsvRequestState.rpm > 0) fd.append("rpm", String(lastCsvRequestState.rpm));
    if (lastCsvRequestState.blade_count > 0) fd.append("blade_count", String(lastCsvRequestState.blade_count));
    const customYaml = getActiveThresholdsYaml();
    if (customYaml) fd.append("thresholds_yaml", customYaml);

    if (lastCsvRequestState.useSample) {
      fd.append("sample_scenario", lastCsvRequestState.sample_scenario);
      fd.append("fs_hz", lastCsvRequestState.fs_hz);
    } else if (lastCsvRequestState.file) {
      fd.append("file", lastCsvRequestState.file);
    }

    fd.append("profile_json", JSON.stringify(active));
    if (liveSessionSummary) fd.append("live_summary_json", JSON.stringify(liveSessionSummary));
    if (liveHistory.length) fd.append("samples_json", JSON.stringify(liveHistory.slice(-300)));
    const snap = capture3dSnapshotSafely();
    if (snap) fd.append("drone_3d_png", snap);

    const res = await fetch("/api/csv/report/pdf", { method: "POST", body: fd });
    if (!res.ok) {
      const err = await safeParseJson(res);
      showAppDialog({ title: "PDF export failed", message: err.detail || "Could not generate the CSV PDF report." });
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    triggerBlobDownload(blob, match ? match[1] : "GyroCheck_CSV_Report.pdf");
  }

  async function downloadLivePdfPayload(summaryObj, sampleList, drone3dPngOverride) {
    // If CSV diagnostics were run in the same session, route via unified CSV+Live PDF so all 5 CSV charts are included too
    if (!summaryObj && lastCsvRequestState) {
      await downloadCsvPdfStateless();
      return;
    }
    const profile = getActiveProfile() || getEffectiveConfig();
    syncSimMetadataToSummary();
    const summary = summaryObj || liveSessionSummary || createEmptyLiveSummary(profile);
    const meta = getFaultAndMismatchMeta();
    summary.injected_fault = summary.injected_fault || meta.injected_fault;
    if (summary.mismatch_enabled === undefined) summary.mismatch_enabled = meta.mismatch_enabled;
    const droneName = summary.drone_name || profile.drone_name || "Drone";
    const snap = drone3dPngOverride !== undefined ? drone3dPngOverride : capture3dSnapshotSafely();

    const res = await fetch("/api/live/report/pdf", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        drone_name: droneName,
        profile,
        live_summary: summary,
        samples: (sampleList || liveHistory).slice(-350),
        drone_3d_png: snap,
        sample_mode: Boolean(summary.sample_mode || isSampleRun),
      }),
    });
    if (!res.ok) {
      const err = await safeParseJson(res);
      showAppDialog({ title: "PDF export failed", message: err.detail || "Could not generate the Live PDF report." });
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    triggerBlobDownload(blob, match ? match[1] : "GyroCheck_Report.pdf");
  }

  // ---------------- EVENT WIRING ----------------
  $("btnThemeToggle").onclick = () => {
    const next = document.documentElement.dataset.theme === "night" ? "day" : "night";
    applyTheme(next);
  };

  $("btnHomeNewTest").onclick = () => {
    resetAllTestResultsKeepProfile();
    const stage = $("homeCardsStage");
    if (stage.dataset.spread === "true") {
      // Gently replay 3D fan-out
      setHomeSpread(false);
      requestAnimationFrame(() => requestAnimationFrame(() => setHomeSpread(true)));
    } else {
      setHomeSpread(true);
    }
  };

  document.querySelectorAll("[data-nav-home]").forEach(btn => {
    btn.onclick = () => showView("home");
  });

  document.querySelectorAll("[data-new-test]").forEach(btn => {
    btn.onclick = resetAllTestResultsKeepProfile;
  });

  $("cardLiveTest").onclick = () => showView("live");
  $("cardUploadCsv").onclick = () => showView("csv");
  $("cardSimulator").onclick = () => showView("simulator");
  $("liveTransportSelect").onchange = updateWebSerialNotice;

  $("btnClearHistory").onclick = () => {
    localStorage.removeItem(HISTORY_KEY);
    renderBrowserHistory();
  };

  $("btnClearAllData").onclick = async () => {
    await disconnectLive();
    localStorage.removeItem(PROFILES_KEY);
    localStorage.removeItem(ACTIVE_PROFILE_KEY);
    localStorage.removeItem(SETUP_KEY);
    localStorage.removeItem(HISTORY_KEY);
    localStorage.removeItem(THRESHOLDS_KEY);
    profiles = [];
    activeProfileId = null;
    resetAllTestResultsKeepProfile();
    applyProfileToApp(null);
    renderBrowserHistory();
  };

  // Profile actions: Add, Edit, Delete (works even on last profile -> 0 profiles), Export PDF, Export JSON
  $("btnOpenSetup").onclick = () => {
    const active = getActiveProfile();
    openSetupModalForProfile(active || {}, !active);
  };
  $("btnAddProfile").onclick = () => openSetupModalForProfile({}, true);
  $("btnEditActiveProfile").onclick = () => {
    const active = getActiveProfile();
    if (active) openSetupModalForProfile(active, false);
  };
  $("btnDeleteActiveProfile").onclick = () => {
    const active = getActiveProfile();
    if (!active) return;
    profiles = profiles.filter(p => p.profile_id !== active.profile_id);
    if (profiles.length > 0) {
      applyProfileToApp(profiles[0]);
    } else {
      applyProfileToApp(null);
    }
  };
  $("btnExportProfilePdf").onclick = () => {
    const active = getActiveProfile();
    if (!active) return;
    downloadLivePdfPayload(null, null);
  };
  $("btnExportProfiles").onclick = () => {
    if (!profiles.length) return;
    const payload = { version: 1, exported_at: new Date().toISOString(), profiles };
    const blob = new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" });
    const day = new Date().toISOString().slice(0, 10);
    triggerBlobDownload(blob, `gyrocheck_drone_profiles_${day}.json`);
  };

  $("btnCloseSetup").onclick = () => $("setupModal").classList.add("hidden");
  $("btnCancelSetup").onclick = () => $("setupModal").classList.add("hidden");
  $("btnCloseAppDialog").onclick = closeAppDialog;
  $("setupFirmware").onchange = () => {
    applyValidSetupConstraints();
    drone3d.setDroneType($("setupDroneType").value || "quadcopter", $("setupOtherRotorCount").value);
  };
  $("setupDroneType").onchange = () => {
    syncOtherRotorCountVisibility();
    drone3d.setDroneType($("setupDroneType").value || "quadcopter", $("setupOtherRotorCount").value);
  };
  $("setupOtherRotorCount").oninput = () => {
    drone3d.setOtherRotorCount($("setupOtherRotorCount").value);
  };
  $("setupOtherRotorCount").onchange = () => {
    drone3d.setOtherRotorCount($("setupOtherRotorCount").value);
  };
  $("setupBoard").onchange = applyValidSetupConstraints;
  $("setupConnection").onchange = applyValidSetupConstraints;
  $("btnRefreshPorts").onclick = async () => {
    try {
      const res = await fetch("/api/ports");
      const d = await res.json();
      populatePortList(d.ports || [], $("setupPortSelect").value);
    } catch (_) {}
  };
  $("btnSaveSetup").onclick = saveSetupFromModal;
  $("btnCopySketch").onclick = () => navigator.clipboard?.writeText($("esp32SketchText").textContent);

  // Safety Confirmation Modal
  $("btnSafetyStatus").onclick = () => {
    syncSafetyStatusUI();
    $("safetyModal").classList.remove("hidden");
  };
  $("btnCloseSafety").onclick = () => $("safetyModal").classList.add("hidden");
  $("chkPropsOff").onchange = syncSafetyStatusUI;
  $("chkBatteryOut").onchange = syncSafetyStatusUI;
  $("btnConfirmSafe").onclick = () => {
    if (!isConnected || currentArmState === "armed") return;
    if ($("chkPropsOff").checked && $("chkBatteryOut").checked) {
      safetyConfirmedByUser = true;
      syncSafetyStatusUI();
      $("safetyModal").classList.add("hidden");
    }
  };
  $("btnResetSafetyConfirm").onclick = () => {
    safetyConfirmedByUser = false;
    $("chkPropsOff").checked = false;
    $("chkBatteryOut").checked = false;
    syncSafetyStatusUI();
  };

  // 3D Viewer Reset & Shift+Arrows Keyboard Orbit
  $("btnReset3dView").onclick = () => drone3d.resetView();
  window.addEventListener("keydown", (e) => {
    if (!e.shiftKey) return;
    if (activeMode !== "live" && activeMode !== "simulator") return;
    const tag = document.activeElement?.tagName || "";
    if (tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT") return;
    if (e.key === "ArrowLeft") { e.preventDefault(); drone3d.nudgeCamera(-10, 0); }
    else if (e.key === "ArrowRight") { e.preventDefault(); drone3d.nudgeCamera(10, 0); }
    else if (e.key === "ArrowUp") { e.preventDefault(); drone3d.nudgeCamera(0, -10); }
    else if (e.key === "ArrowDown") { e.preventDefault(); drone3d.nudgeCamera(0, 10); }
  });

  $("btnTrySampleDrone").onclick = runSampleDroneFlightCheck;
  $("btnLiveConnect").onclick = () => { isSampleRun = false; $("sampleModeBanner").classList.add("hidden"); $("liveSampleBadge").classList.add("hidden"); connectLive(false); };
  $("btnLiveDisconnect").onclick = disconnectLive;
  $("simMotionSelect").onchange = pushSimControl;
  $("simFaultSelect").onchange = pushSimControl;
  $("simArmSelect").onchange = pushSimControl;
  $("simFwOverride").onchange = syncSimMetadataToSummary;
  ["simPoseRoll", "simPosePitch", "simPoseYaw"].forEach(id => {
    const applyPose = () => {
      $("simMotionSelect").value = "manual_pose";
      pushSimControl();
    };
    $(id).onchange = applyPose;
    $(id).oninput = applyPose;
  });

  $("btnCalibrate").onclick = async () => {
    if (!isConnected) { showNotConnectedDialog(); return; }
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/calibrate", { method: "POST" });
      const d = await safeParseJson(res);
      if (!res.ok) {
        showAppDialog({ title: "Calibration failed", message: d.detail || "Could not complete still calibration." });
        return;
      }
      setBadge($("calGyroBadge"), d.gyro.status); $("calGyroMsg").textContent = d.gyro.message;
      setBadge($("calAccelBadge"), d.accelerometer.status); $("calAccelMsg").textContent = d.accelerometer.message;
      return;
    }

    const recent = liveHistory.slice(-45);
    const cal = window.GyroLiveEngine.evaluateCalibration(recent);
    browserCalibration = cal;
    liveSessionSummary.calibration_gyro = cal.gyro;
    liveSessionSummary.calibration_accel = cal.accelerometer;
    // Reset simulator orientation to 0.0 deg on calibration completion
    if (activeEngine === "browser_sim" && browserSim && typeof browserSim.resetOrientation === "function") {
      browserSim.resetOrientation();
      drone3d.setAttitude(0, 0, 0);
      $("valRoll").textContent = "0.0°";
      $("valPitch").textContent = "0.0°";
      $("valYaw").textContent = "0.0°";
    }
    setBadge($("calGyroBadge"), cal.gyro.status);
    $("calGyroMsg").textContent = cal.gyro.message;
    setBadge($("calAccelBadge"), cal.accelerometer.status);
    $("calAccelMsg").textContent = cal.accelerometer.message;
  };

  document.querySelectorAll(".dir-btn").forEach(btn => {
    btn.onclick = () => {
      stopTiltCountdown();
      renderGuidedPrompt(btn.dataset.dir);
    };
  });

  async function evaluateCurrentTiltStep() {
    stopTiltCountdown();
    let d;
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/guided-tilt/evaluate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ direction: selectedTiltDir }),
      });
      d = await safeParseJson(res);
      if (!res.ok) {
        showAppDialog({ title: "Step check failed", message: d.detail || "Could not evaluate this step." });
        return;
      }
    } else {
      guidedCaptureActive = false;
      const samples = guidedCaptureSamples.length >= 12 ? guidedCaptureSamples : liveHistory.slice(-60);
      d = window.GyroLiveEngine.evaluateGuidedTilt(selectedTiltDir, samples, browserCalibration);
      liveSessionSummary.guided_tilt_results[selectedTiltDir] = d;
      if (activeEngine === "browser_sim" && browserSim) browserSim.setMotion("still");
    }

    const noMotion = selectedTiltDir !== "hover" && (
      d.no_movement || (d.gyro?.reason === "no_response")
    );
    $("noMovementBanner").classList.toggle("hidden", !noMotion);

    setBadge($("tiltGyroBadge"), d.gyro.status);
    $("tiltGyroMsg").textContent = d.gyro.message;
    setBadge($("tiltAccelBadge"), d.accelerometer.status);
    $("tiltAccelMsg").textContent = d.accelerometer.message;
    $("btnEvalTiltStep").disabled = true;
    upsertTiltChip(d);
  }

  async function startCurrentTiltStep() {
    if (!isConnected) { showNotConnectedDialog(); return; }
    stopTiltCountdown();
    $("noMovementBanner").classList.add("hidden");
    const info = TILT_INFO[selectedTiltDir] || TILT_INFO.front;
    const durationS = Number(info.durationS || 2.5);

    if (activeEngine === "local_ws") {
      const res = await fetch(`/api/live/guided-tilt/start?direction=${selectedTiltDir}`, { method: "POST" });
      if (!res.ok) {
        const err = await safeParseJson(res);
        showAppDialog({ title: "Could not start step", message: err.detail || "Please try again." });
        return;
      }
    } else {
      guidedCaptureSamples = [];
      guidedCaptureActive = true;
      if (activeEngine === "browser_sim" && browserSim) {
        browserSim.setMotion(`guided_${selectedTiltDir}`);
      }
    }

    $("btnEvalTiltStep").disabled = false;
    speak(info.label);

    const endMs = performance.now() + durationS * 1000;
    const badge = $("guidedCountdownBadge");
    badge.classList.remove("hidden");
    badge.className = "badge badge-grey";
    badge.textContent = `${durationS.toFixed(1)}s`;

    tiltCountdownTimer = setInterval(() => {
      const remS = Math.max(0, (endMs - performance.now()) / 1000);
      badge.textContent = `${remS.toFixed(1)}s`;
      if (remS <= 0) {
        evaluateCurrentTiltStep();
      }
    }, 100);
  }

  $("btnStartTiltStep").onclick = startCurrentTiltStep;
  $("btnEvalTiltStep").onclick = evaluateCurrentTiltStep;
  $("btnRetryTiltStep").onclick = startCurrentTiltStep;
  $("btnSkipTiltStep").onclick = () => {
    stopTiltCountdown();
    guidedCaptureActive = false;
    if (activeEngine === "browser_sim" && browserSim) browserSim.setMotion("still");
    $("noMovementBanner").classList.add("hidden");
    $("btnEvalTiltStep").disabled = true;
    const skipped = {
      direction: selectedTiltDir,
      skipped: true,
      verdict: "Not tested",
      gyro: { sensor: "gyro", status: "grey", reason: "unclear", message: "Not tested (skipped by user)." },
      accelerometer: { sensor: "accelerometer", status: "grey", reason: "unclear", message: "Not tested (skipped by user)." },
    };
    if (liveSessionSummary) liveSessionSummary.guided_tilt_results[selectedTiltDir] = skipped;
    setBadge($("tiltGyroBadge"), "grey", "Not tested");
    $("tiltGyroMsg").textContent = "Step skipped by user.";
    setBadge($("tiltAccelBadge"), "grey", "Not tested");
    $("tiltAccelMsg").textContent = "Step skipped by user.";
    upsertTiltChip(skipped);
  };

  $("btnStartAngleTest").onclick = async () => {
    if (!isConnected) { showNotConnectedDialog(); return; }
    const axis = $("angleAxis").value;
    const target = Number($("angleTarget").value);
    const tol = Number($("angleTolerance").value);

    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/angle-test/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ axis, target_deg: target, tolerance_deg: tol }),
      });
      const d = await safeParseJson(res);
      if (!res.ok) {
        showAppDialog({ title: "Angle test error", message: d.detail || "Could not start angle test." });
        return;
      }
    } else {
      const startSample = liveHistory[liveHistory.length - 1];
      if (!startSample) {
        showAppDialog({ title: "Waiting for telemetry", message: "No IMU samples received yet. Please wait a moment and try again." });
        return;
      }
      browserAngleTracker = new window.GyroLiveEngine.AngleHoldTracker(
        axis, target, tol, 2.0, browserCalibration, startSample
      );
    }

    $("btnFinishAngleTest").disabled = false;
    $("angleHoldBar").style.width = "0%";
    speak(`Rotate ${axis} to ${target} degrees and hold for 2 seconds`);
  };

  $("btnFinishAngleTest").onclick = async () => {
    let d;
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/angle-test/finish", { method: "POST" });
      d = await safeParseJson(res);
      if (!res.ok) {
        showAppDialog({ title: "Angle test error", message: d.detail || "Could not finish angle test." });
        return;
      }
    } else if (browserAngleTracker) {
      if (browserAngleTracker.completed) {
        updateAngleHoldUI(browserAngleTracker.snapshot());
        $("btnFinishAngleTest").disabled = true;
        return;
      }
      const lastSnap = browserAngleTracker.snapshot();
      const out = browserAngleTracker.evaluateOutcomes(false, lastSnap.accel_measured_deg);
      d = {
        axis: browserAngleTracker.axis,
        target_deg: browserAngleTracker.targetDeg,
        tolerance_deg: browserAngleTracker.toleranceDeg,
        hold_seconds: browserAngleTracker.holdSeconds,
        captured_at: new Date().toLocaleTimeString(),
        gyro_measured_deg: Number(browserAngleTracker.gyroRelDeg.toFixed(2)),
        accel_measured_deg: lastSnap.accel_measured_deg,
        accel_observable: browserAngleTracker.axis !== "yaw",
        gyro_outcome: out.gyro,
        accel_outcome: out.accelerometer,
      };
      browserAngleTracker.completed = true;
      liveSessionSummary.angle_test_results.push(d);
      browserAngleTracker = null;
    } else {
      return;
    }
    $("btnFinishAngleTest").disabled = true;
    setBadge($("angleGyroBadge"), d.gyro_outcome.status);
    $("angleGyroMsg").textContent = d.gyro_outcome.message;
    setBadge($("angleAccelBadge"), d.accel_outcome.status, d.axis === "yaw" ? "N/A" : undefined);
    $("angleAccelMsg").textContent = d.accel_outcome.message;
  };

  $("btnDownloadLivePdf").onclick = () => downloadLivePdfPayload(null, null);
  $("btnDownloadCsvPdf").onclick = downloadCsvPdfStateless;

  $("btnAnalyzeCsv").onclick = () => runCsvAnalysis(false);
  $("btnAnalyzeSample").onclick = () => runCsvAnalysis(true);

  $("btnToggleThresholds").onclick = async () => {
    const p = $("thresholdsEditorPanel");
    p.classList.toggle("hidden");
    if (!p.classList.contains("hidden")) {
      const stored = localStorage.getItem(THRESHOLDS_KEY);
      if (stored) {
        $("thresholdsYamlText").value = stored;
      } else {
        const res = await fetch("/api/config");
        const d = await res.json();
        $("thresholdsYamlText").value = d.yaml_text;
      }
    }
  };

  $("btnSaveThresholds").onclick = async () => {
    const yamlText = $("thresholdsYamlText").value;
    const res = await fetch("/api/config", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ yaml_text: yamlText }),
    });
    const d = await safeParseJson(res);
    if (res.ok) {
      localStorage.setItem(THRESHOLDS_KEY, yamlText);
      $("thresholdsSaveStatus").textContent = "Diagnostic thresholds validated and saved in this browser.";
    } else {
      $("thresholdsSaveStatus").textContent = d.detail || "Save failed";
    }
  };

  document.querySelectorAll(".tab-btn").forEach(btn => {
    btn.onclick = () => {
      document.querySelectorAll(".tab-btn").forEach(b => b.classList.remove("active"));
      document.querySelectorAll(".tab-pane").forEach(p => p.classList.remove("active"));
      btn.classList.add("active");
      const map = { spectrum: "tabSpectrum", time: "tabTime", spec: "tabSpec", ai: "tabAi" };
      $(map[btn.dataset.tab]).classList.add("active");
      redrawCsvCharts();
    };
  });

  document.querySelectorAll('input[name="specMode"]').forEach(r => r.onchange = redrawCsvCharts);
  $("chkLogScale").onchange = redrawCsvCharts;
  $("chkCsvShowRaw").onchange = redrawCsvCharts;
  $("csvSpecAxis").onchange = redrawCsvCharts;

  initTheme();
  if (window.TrueAxisSketchDrone) {
    window.TrueAxisSketchDrone.mountHomeBackground($("homeSketchCanvas"));
  }
  renderGuidedPrompt("front");
  renderBrowserHistory();
  loadSetup();
})();
