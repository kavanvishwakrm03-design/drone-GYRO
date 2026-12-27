(() => {
  const TILT_INFO = {
    front: { label: "Tilt Front (Nose Down)", hint: "Pitch nose down smoothly ~25 deg.", arrow: "M27 8 L27 44 M15 32 L27 44 L39 32" },
    back:  { label: "Tilt Back (Nose Up)",   hint: "Pitch nose up smoothly ~25 deg.",   arrow: "M27 46 L27 10 M15 22 L27 10 L39 22" },
    left:  { label: "Tilt Left (Left Wing Down)", hint: "Roll left wing down ~25 deg.", arrow: "M46 27 L10 27 M22 15 L10 27 L22 39" },
    right: { label: "Tilt Right (Right Wing Down)", hint: "Roll right wing down ~25 deg.", arrow: "M8 27 L44 27 M32 15 L44 27 L32 39" },
    cw:    { label: "Yaw Clockwise",         hint: "Rotate clockwise from top ~30 deg.", arrow: "M16 18 A14 14 0 1 1 18 38 M35 14 L41 21 L32 22" },
    ccw:   { label: "Yaw Anticlockwise",     hint: "Rotate anticlockwise from top ~30 deg.", arrow: "M38 18 A14 14 0 1 0 36 38 M19 14 L13 21 L22 22" },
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

  const HISTORY_KEY = "gyrocheck_history_v1";
  const PROFILES_KEY = "gyrocheck_profiles_v1";
  const ACTIVE_PROFILE_KEY = "gyrocheck_active_profile_id_v1";
  const SETUP_KEY = "gyrocheck_setup";
  const THRESHOLDS_KEY = "gyrocheck_thresholds_yaml";

  let setupMeta = null;
  let profiles = [];
  let activeProfileId = "default";
  let editingProfileId = null; // null => creating new or editing active

  let activeMode = "home"; // home | live | simulator | csv
  let activeEngine = "browser_sim"; // browser_sim | webserial | local_ws
  let isConnected = false;
  let showLocalHostControls = false;
  let wifiAllowedHere = false;
  let wifiBlockedReason = "";

  // Safety Status Button state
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

  const drone3d = new window.Drone3DRenderer(document.getElementById("drone3dCanvas"));

  function $(id) { return document.getElementById(id); }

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

  function normalizeLegacySetup(raw = {}) {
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

    return {
      profile_id: raw.profile_id || raw.id || "default",
      company_name: String(raw.company_name || ""),
      drone_name: String(raw.drone_name || "MyQuad-01"),
      drone_type: raw.drone_type || "quadcopter",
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
    return profiles.find(p => p.profile_id === activeProfileId) || profiles[0] || normalizeLegacySetup({});
  }

  function persistProfiles() {
    localStorage.setItem(PROFILES_KEY, JSON.stringify(profiles));
    localStorage.setItem(ACTIVE_PROFILE_KEY, activeProfileId);
    const active = getActiveProfile();
    localStorage.setItem(SETUP_KEY, JSON.stringify(active));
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
        txt.textContent = "Safety: Green — Safe (Disarmed & Confirmed)";
        setBadge(modalBadge, "green", "GREEN · SAFE");
        stateDesc.textContent = "Flight controller reports DISARMED, and you confirmed propellers off & flight battery disconnected.";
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
    $("valArmState").style.color = currentArmState === "armed" ? "#dc2626" : (currentArmState === "disarmed" ? "#059669" : "#4a4a4a");

    if (liveSessionSummary) {
      liveSessionSummary.arm_state = currentArmState;
      liveSessionSummary.safety_status = color;
    }
  }

  function createEmptyLiveSummary(setup) {
    return {
      company_name: setup?.company_name || "",
      drone_name: setup?.drone_name || "MyQuad-01",
      drone_type: setup?.drone_type || "quadcopter",
      firmware: activeMode === "simulator" ? "simulator" : (setup?.firmware || "ardupilot"),
      board: setup?.board || "stm32_f4",
      connection: activeMode === "simulator" ? "simulator" : (setup?.connection || "usb"),
      arm_state: currentArmState,
      safety_status: getSafetyColor(),
      safety_mode: "READ-ONLY (Arming & Motor Control Disabled)",
      calibration_gyro: null,
      calibration_accel: null,
      guided_tilt_results: {},
      angle_test_results: [],
    };
  }

  // ---------------- BROWSER HISTORY ----------------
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
      container.innerHTML = `<p class="muted">No diagnostics recorded yet. Run a CSV analysis, Live Test, or Simulator session to save results.</p>`;
      return;
    }
    container.innerHTML = items.map((it, idx) => `
      <div class="history-row">
        <div class="history-meta">
          <strong>${it.drone_name}</strong> · <code>${it.kind.toUpperCase()}</code> · ${it.summary}
          <div class="muted">${it.timestamp} · ${it.detail}</div>
        </div>
        <div class="btn-row">
          ${it.kind === "live" && it.live_summary ? `<button type="button" class="btn btn-secondary btn-sm" data-history-pdf="${idx}">PDF</button>` : ""}
        </div>
      </div>
    `).join("");

    container.querySelectorAll("[data-history-pdf]").forEach((btn) => {
      btn.onclick = async () => {
        const entry = items[Number(btn.dataset.historyPdf)];
        if (entry) await downloadLivePdfPayload(entry.live_summary, entry.samples || []);
      };
    });
  }

  // ---------------- VIEW NAVIGATION & NEW TEST ----------------
  function closeAllModals() {
    $("setupModal").classList.add("hidden");
    $("safetyModal").classList.add("hidden");
  }

  function showView(name) {
    closeAllModals();
    activeMode = name;
    document.querySelectorAll(".view").forEach(v => v.classList.remove("active"));
    if (name === "home") {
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
      drone3d.setDroneType(getActiveProfile().drone_type);
      updateWebSerialNotice();
    }
    window.scrollTo({ top: 0, behavior: "smooth" });
  }

  function resetAllTestResultsKeepProfile() {
    const active = getActiveProfile();
    liveHistory = [];
    guidedCaptureActive = false;
    guidedCaptureSamples = [];
    browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
    browserAngleTracker = null;
    liveSessionSummary = createEmptyLiveSummary(active);

    // Reset safety confirmation (drop back to blue if connected+disarmed, or red if disconnected/armed)
    safetyConfirmedByUser = false;
    $("chkPropsOff").checked = false;
    $("chkBatteryOut").checked = false;
    syncSafetyStatusUI();

    // Reset Live UI panels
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

    // Clear CSV results while preserving drone profile & RPM defaults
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
      notice.textContent = "Direct USB port selection requires Chrome or Edge on desktop. You can also use Simulator or Upload CSV anytime.";
      notice.classList.remove("hidden");
    } else {
      notice.classList.add("hidden");
    }
  }

  // ---------------- PROFILES & VALID SETUP COMBINATIONS ----------------
  async function loadSetup() {
    try {
      const res = await fetch("/api/setup");
      setupMeta = await res.json();
    } catch (_) {
      setupMeta = { setup: normalizeLegacySetup({}), valid_matrix: {}, labels: {}, ports: [], is_vercel: false, esp32_wifi_allowed: true };
    }

    showLocalHostControls = isLocalHost() && !Boolean(setupMeta.is_vercel);
    wifiAllowedHere = showLocalHostControls && Boolean(setupMeta.esp32_wifi_allowed);
    wifiBlockedReason = "Device Wi-Fi telemetry works on a local computer network only. Online deployments select USB devices directly through your browser port picker.";

    const trSel = $("liveTransportSelect");
    const optLocal = Array.from(trSel.options).find(o => o.value === "local_ws");
    if (optLocal) optLocal.disabled = !showLocalHostControls;
    if (!showLocalHostControls) trSel.value = "webserial";

    // Load or migrate profiles list
    let savedList = [];
    try { savedList = JSON.parse(localStorage.getItem(PROFILES_KEY) || "[]"); } catch (_) {}
    if (!Array.isArray(savedList) || !savedList.length) {
      let seed = setupMeta.setup || {};
      try {
        const legacy = JSON.parse(localStorage.getItem(SETUP_KEY) || "null");
        if (legacy) seed = { ...seed, ...legacy };
      } catch (_) {}
      profiles = [normalizeLegacySetup(seed)];
      activeProfileId = profiles[0].profile_id;
    } else {
      profiles = savedList.map(normalizeLegacySetup);
      activeProfileId = localStorage.getItem(ACTIVE_PROFILE_KEY) || profiles[0].profile_id;
      if (!profiles.some(p => p.profile_id === activeProfileId)) activeProfileId = profiles[0].profile_id;
    }
    persistProfiles();

    const active = getActiveProfile();
    populatePortList(setupMeta.ports || [], active.port);
    applyProfileToApp(active, false);
    renderProfilesList();
    syncSafetyStatusUI();
  }

  function renderProfilesList() {
    const container = $("profilesList");
    const dtLabels = setupMeta?.labels?.drone_type || DRONE_TYPE_FALLBACK;
    const fwLabels = setupMeta?.labels?.firmware || {};
    const bLabels = setupMeta?.labels?.board || BOARD_FALLBACK;

    container.innerHTML = profiles.map(p => {
      const isAct = p.profile_id === activeProfileId;
      const comp = p.company_name ? p.company_name : "Personal Fleet";
      const baudTxt = String(p.baudrate).toLowerCase() === "auto" ? "Auto Baud" : `${p.baudrate} baud`;
      return `
        <button type="button" class="profile-card ${isAct ? "active" : ""}" data-select-profile="${p.profile_id}">
          <span class="profile-company">${escapeHtml(comp)}</span>
          <span class="profile-name">${escapeHtml(p.drone_name)}</span>
          <span class="profile-meta">${escapeHtml(dtLabels[p.drone_type] || p.drone_type)} · ${escapeHtml(fwLabels[p.firmware] || p.firmware)}</span>
          <span class="profile-meta">${escapeHtml(bLabels[p.board] || p.board)} · ${baudTxt}</span>
        </button>
      `;
    }).join("");

    container.querySelectorAll("[data-select-profile]").forEach(btn => {
      btn.onclick = () => {
        const found = profiles.find(p => p.profile_id === btn.dataset.selectProfile);
        if (found) applyProfileToApp(found, true);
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

  async function applyProfileToApp(profile, syncServer = true) {
    activeProfileId = profile.profile_id;
    persistProfiles();
    drone3d.setDroneType(profile.drone_type);
    updateSetupSummary(profile);
    renderProfilesList();
    if (syncServer) {
      try {
        await fetch("/api/setup", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(profile),
        });
      } catch (_) {}
    }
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
    if (keys.includes(preferredValue)) selectEl.value = preferredValue;
    else if (keys.length) selectEl.value = keys[0];
  }

  function applyValidSetupConstraints() {
    if (!setupMeta || !setupMeta.valid_matrix) return;
    const fw = $("setupFirmware").value;
    const rules = setupMeta.valid_matrix[fw] || setupMeta.valid_matrix.ardupilot;
    const dtLabels = setupMeta?.labels?.drone_type || DRONE_TYPE_FALLBACK;
    const bLabels = setupMeta?.labels?.board || BOARD_FALLBACK;
    const cLabels = setupMeta?.labels?.connection || { usb: "USB Serial", wifi: "Wi-Fi (Local Network)" };

    // 1. Show ONLY boards that work with this firmware (skip legacy alias "stm32" in UI list)
    const allowedBoards = (rules.boards || []).filter(b => b !== "stm32");
    rebuildSelectOptions($("setupBoard"), allowedBoards, bLabels, $("setupBoard").value);

    // 2. Show ONLY drone types that work with this firmware
    const allowedTypes = rules.drone_types || Object.keys(DRONE_TYPE_FALLBACK);
    rebuildSelectOptions($("setupDroneType"), allowedTypes, dtLabels, $("setupDroneType").value);

    // 3. Show ONLY connections that actually work for this firmware + selected board + environment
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

    // Show manual/detected port & refresh button ONLY on localhost
    $("setupServerPortWrap").classList.toggle("hidden", !showLocalHostControls || isWifi);
    $("setupManualPortWrap").classList.toggle("hidden", !showLocalHostControls || isWifi);
    $("btnRefreshPorts").classList.toggle("hidden", !showLocalHostControls || isWifi);
    $("setupOnlinePortNote").classList.toggle("hidden", showLocalHostControls || isWifi);

    // Show friendly non-technical Wi-Fi note only when Wi-Fi MCU selected online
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
    editingProfileId = isNew ? null : profile.profile_id;
    $("setupModalTitle").textContent = isNew ? "Add New Drone Profile" : "Edit Drone Profile & Setup";
    const norm = normalizeLegacySetup(profile);

    $("setupCompanyName").value = norm.company_name;
    $("setupDroneName").value = norm.drone_name;
    $("setupFirmware").value = norm.firmware;
    applyValidSetupConstraints();

    if (Array.from($("setupDroneType").options).some(o => o.value === norm.drone_type)) {
      $("setupDroneType").value = norm.drone_type;
    }
    if (Array.from($("setupBoard").options).some(o => o.value === norm.board)) {
      $("setupBoard").value = norm.board;
    }
    applyValidSetupConstraints();

    if (Array.from($("setupConnection").options).some(o => o.value === norm.connection)) {
      $("setupConnection").value = norm.connection;
    }
    applyValidSetupConstraints();

    $("setupBaudrate").value = String(norm.baudrate || "auto");
    $("setupWifiHost").value = norm.wifi_host || "192.168.4.1";
    $("setupWifiPort").value = norm.wifi_port || 8765;
    populatePortList(setupMeta?.ports || [], norm.port || "");
    $("setupModal").classList.remove("hidden");
  }

  function gatherSetupFromModal() {
    const manualPort = showLocalHostControls ? $("setupPortManual").value.trim() : "";
    const selPort = showLocalHostControls ? $("setupPortSelect").value.trim() : "";
    const rawBaud = $("setupBaudrate").value;
    return {
      profile_id: editingProfileId || genId(),
      company_name: $("setupCompanyName").value.trim(),
      drone_name: $("setupDroneName").value.trim() || "MyQuad-01",
      drone_type: $("setupDroneType").value || "quadcopter",
      firmware: $("setupFirmware").value,
      board: $("setupBoard").value,
      connection: $("setupConnection").value,
      port: manualPort || selPort,
      baudrate: rawBaud === "auto" ? "auto" : (Number(rawBaud) || "auto"),
      wifi_host: $("setupWifiHost").value.trim() || "192.168.4.1",
      wifi_port: Number($("setupWifiPort").value) || 8765,
      simulated_firmware_override: $("simFwOverride").value || null,
    };
  }

  function updateSetupSummary(setup) {
    const dtLbl = setupMeta?.labels?.drone_type?.[setup.drone_type] || DRONE_TYPE_FALLBACK[setup.drone_type] || setup.drone_type;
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
    const res = await fetch("/api/setup", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(setup),
    });
    const data = await res.json();
    if (!res.ok) {
      $("setupValidationMsg").textContent = data.detail || "Invalid setup combination.";
      $("setupValidationMsg").classList.remove("hidden");
      return false;
    }

    const saved = normalizeLegacySetup({ ...data.setup, profile_id: setup.profile_id });
    const idx = profiles.findIndex(p => p.profile_id === saved.profile_id);
    if (idx >= 0) profiles[idx] = saved;
    else profiles.unshift(saved);

    await applyProfileToApp(saved, false);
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
    setBadge($("wsLiveIndicator"), "green", "Streaming");

    if (s.arm_state && s.arm_state !== currentArmState) {
      currentArmState = s.arm_state;
      syncSafetyStatusUI();
    } else if (s.arm_state === "armed" && safetyConfirmedByUser) {
      currentArmState = "armed";
      syncSafetyStatusUI();
    }

    drone3d.setAttitude(s.roll_deg, s.pitch_deg, s.yaw_deg);
    $("valRoll").textContent = `${s.roll_deg.toFixed(1)}°`;
    $("valPitch").textContent = `${s.pitch_deg.toFixed(1)}°`;
    $("valYaw").textContent = `${s.yaw_deg.toFixed(1)}°`;
    $("valGyro").textContent = `${s.gx.toFixed(1)}, ${s.gy.toFixed(1)}, ${s.gz.toFixed(1)}`;
    $("valAccel").textContent = `${s.ax.toFixed(2)}, ${s.ay.toFixed(2)}, ${s.az.toFixed(2)}`;

    liveHistory.push(s);
    if (liveHistory.length > 400) liveHistory.shift();
    window.GyroCharts.drawLiveSparkline($("liveSparkCanvas"), liveHistory.slice(-180));

    if (guidedCaptureActive) guidedCaptureSamples.push(s);

    if (browserAngleTracker && (activeEngine === "browser_sim" || activeEngine === "webserial")) {
      const at = browserAngleTracker.update(s);
      updateAngleHoldUI(at);
    }
  }

  function updateAngleHoldUI(at) {
    const pct = Math.min(100, (at.gyro_hold_s / at.hold_seconds) * 100);
    $("angleHoldBar").style.width = `${pct}%`;
    $("angleMeasuredLive").textContent = `Gyro: ${at.gyro_measured_deg}° | Accel: ${at.accel_measured_deg}°`;
    $("angleHoldStatus").textContent = at.gyro_passed
      ? "HOLD TARGET REACHED! Press Finish / Check to save."
      : `Hold ${at.axis} at ${at.target_deg}° ± ${at.tolerance_deg}° (${at.gyro_hold_s.toFixed(1)}/${at.hold_seconds.toFixed(1)}s)`;
    setBadge($("angleGyroBadge"), at.gyro_outcome.status);
    $("angleGyroMsg").textContent = at.gyro_outcome.message;
    setBadge($("angleAccelBadge"), at.accel_outcome.status);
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
      if (elapsedS >= 1.5 && !disconnectNotified) {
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
      const msg = JSON.parse(ev.data);
      if (msg.type === "telemetry") {
        handleIncomingSample(msg.sample);
        if (msg.angle_test) updateAngleHoldUI(msg.angle_test);
      } else if (msg.type === "disconnect_warning") {
        triggerDisconnectAlert(msg.message);
      }
    };
    liveWs.onclose = () => {
      if (isConnected && activeEngine === "local_ws") {
        triggerDisconnectAlert("DISCONNECT WARNING: Live connection lost.");
      }
    };
  }

  async function connectLive() {
    $("mismatchBanner").classList.add("hidden");
    $("disconnectBanner").classList.add("hidden");
    const setup = getActiveProfile();
    setup.simulated_firmware_override = $("simFwOverride").value || null;
    drone3d.setDroneType(setup.drone_type);

    liveHistory = [];
    guidedCaptureSamples = [];
    guidedCaptureActive = false;
    browserAngleTracker = null;
    browserCalibration = { calibrated: false, gyro_bias_dps: [0, 0, 0], accel_offset_deg: [0, 0] };
    safetyConfirmedByUser = false;

    if (activeMode === "simulator") {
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
        return;
      }
      isConnected = true;
      currentArmState = browserSim.armMode;
      liveSessionSummary = createEmptyLiveSummary(setup);
      syncSafetyStatusUI();
      $("liveConnectionStatus").textContent = probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startWatchdog();
      browserSimTimer = setInterval(() => {
        const s = browserSim?.readSample();
        if (s) handleIncomingSample(s);
      }, 20);
      return;
    }

    // Live Hardware Mode: browser port picker online, or local serial/Wi-Fi on localhost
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
        return;
      }
      isConnected = true;
      currentArmState = webSerialClient.armState || "unknown";
      liveSessionSummary = createEmptyLiveSummary(setup);
      syncSafetyStatusUI();
      $("liveConnectionStatus").textContent = probe.details;
      $("btnLiveConnect").classList.add("hidden");
      $("btnLiveDisconnect").classList.remove("hidden");
      startWatchdog();
      return;
    }

    // Localhost Serial / ESP32 Wi-Fi backend fallback
    activeEngine = "local_ws";
    const res = await fetch("/api/live/connect", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ mode: "live", setup }),
    });
    const data = await res.json();
    if (!res.ok || data.blocked || !data.connected) {
      isConnected = false;
      currentArmState = "unknown";
      syncSafetyStatusUI();
      const errMsg = data.detail || data.probe?.details || "Connection blocked.";
      $("mismatchText").textContent = errMsg;
      $("mismatchBanner").classList.remove("hidden");
      $("liveConnectionStatus").textContent = `Blocked: ${errMsg}`;
      setBadge($("wsLiveIndicator"), "red", "Blocked");
      return;
    }
    isConnected = true;
    currentArmState = "unknown";
    liveSessionSummary = createEmptyLiveSummary(setup);
    syncSafetyStatusUI();
    $("liveConnectionStatus").textContent = data.probe.details;
    $("btnLiveConnect").classList.add("hidden");
    $("btnLiveDisconnect").classList.remove("hidden");
    startLocalBackendWebSocket();
  }

  async function disconnectLive() {
    stopWatchdog();
    if (browserSimTimer) { clearInterval(browserSimTimer); browserSimTimer = null; }
    if (browserSim) { browserSim.disconnect(); browserSim = null; }
    if (webSerialClient) { await webSerialClient.disconnect(); webSerialClient = null; }
    if (liveWs) { try { liveWs.close(); } catch (_) {} liveWs = null; }
    if (activeEngine === "local_ws") {
      try { await fetch("/api/live/disconnect", { method: "POST" }); } catch (_) {}
    }

    if (isConnected && liveSessionSummary) {
      saveBrowserHistoryItem({
        kind: "live",
        timestamp: new Date().toLocaleString(),
        drone_name: liveSessionSummary.drone_name,
        summary: `${activeMode === "simulator" ? "Simulator" : "Live Test"} (${liveSessionSummary.firmware})`,
        detail: `Cal=${liveSessionSummary.calibration_gyro?.status || "none"} · Tilts=${Object.keys(liveSessionSummary.guided_tilt_results).length}`,
        live_summary: liveSessionSummary,
        samples: liveHistory.slice(-250),
      });
    }

    isConnected = false;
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

  function pushSimControl() {
    if (activeMode !== "simulator" || !isConnected || !browserSim) return;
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
  }

  function renderGuidedPrompt(dir) {
    selectedTiltDir = dir;
    document.querySelectorAll(".dir-btn").forEach(b => b.classList.toggle("active", b.dataset.dir === dir));
    const info = TILT_INFO[dir];
    $("guidedStepLabel").textContent = info.label;
    $("guidedStepHint").textContent = info.hint;
    $("guidedArrowSvg").innerHTML = `<svg width="44" height="44" viewBox="0 0 54 54"><path d="${info.arrow}" fill="none" stroke="#0A4FD8" stroke-width="4" stroke-linecap="round" stroke-linejoin="round"/></svg>`;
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
    const active = getActiveProfile();
    const fd = new FormData();
    const droneName = active.drone_name || "MyQuad-01";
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
      if (!f) { alert("Please select a CSV file or click 'Run Sample'."); return; }
      fd.append("file", f);
      lastCsvRequestState = { useSample: false, file: f, rpm, blade_count: blades, drone_name: droneName };
    }

    const res = await fetch("/api/csv/analyze", { method: "POST", body: fd });
    const data = await res.json();
    if (!res.ok) { alert(data.detail || "CSV analysis failed."); return; }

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
        <strong>${c.cause}</strong> — <code>${c.likelihood_pct}%</code>
        <p class="muted">${c.summary}</p>
        <ul>${c.evidence.map(e => `<li>${e}</li>`).join("")}</ul>
      </div>
    `).join("");

    $("csvChecksList").innerHTML = d.recommended_checks.map(chk => `<li>${chk}</li>`).join("");

    $("csvAxesTable").innerHTML = `
      <tr><th>Axis</th><th>Unit</th><th>Raw Mean</th><th>RMS</th><th>Peak</th><th>Crest</th><th>Kurtosis</th><th>Flatness</th><th>Dom Hz</th></tr>
      ${d.axes_metrics.map(a => `
        <tr><td><strong>${a.axis}</strong></td><td>${a.unit}</td><td>${a.raw_mean}</td><td>${a.rms}</td><td>${a.peak}</td><td>${a.crest_factor}</td><td>${a.kurtosis}</td><td>${a.spectral_flatness}</td><td>${a.dominant_freq_hz}</td></tr>
      `).join("")}
    `;

    $("csvAttrTable").innerHTML = `
      <tr><th>Feature</th><th>Observed</th><th>Healthy</th><th>Z-Score</th><th>IF %</th></tr>
      ${d.ai.feature_attributions.map(f => `
        <tr><td>${f.label}</td><td>${f.observed_mean.toFixed(2)}</td><td>${f.healthy_mean.toFixed(2)}</td><td>${f.z_score.toFixed(2)}</td><td>${f.contribution_pct.toFixed(1)}%</td></tr>
      `).join("")}
    `;

    $("csvRulesTable").innerHTML = d.rule_flags.length
      ? `<tr><th>Severity</th><th>Rule</th><th>Axis</th><th>Value</th></tr>` + d.rule_flags.map(r => `
          <tr><td><span class="badge ${r.severity === "critical" ? "badge-red" : "badge-grey"}">${r.severity}</span></td><td>${r.title}</td><td>${r.axis_or_group}</td><td>${r.measured_value.toFixed(2)} ${r.unit}</td></tr>
        `).join("")
      : `<tr><td>No engineering threshold rules triggered.</td></tr>`;

    $("csvBiasSummary").textContent = `Raw Gyro Bias Norm: ${d.gyro_bias_norm_dps} deg/s | Gravity Error: ${d.accel_gravity_error_mps2} m/s²`;
    redrawCsvCharts();
  }

  function redrawCsvCharts() {
    if (!lastCsvReport) return;
    const d = lastCsvReport;
    const markers = [];
    if (d.mechanical.rotor_freq_hz) markers.push({ x: d.mechanical.rotor_freq_hz, label: `1X (${d.mechanical.rotor_freq_hz.toFixed(1)}Hz)`, color: "#111111", yOffset: 48 });
    if (d.mechanical.rotor_2x_hz) markers.push({ x: d.mechanical.rotor_2x_hz, label: `2X (${d.mechanical.rotor_2x_hz.toFixed(1)}Hz)`, color: "#64748B", yOffset: 76 });
    if (d.mechanical.bpf_hz) markers.push({ x: d.mechanical.bpf_hz, label: `BPF (${d.mechanical.bpf_hz.toFixed(1)}Hz)`, color: "#DB2777", yOffset: 48 });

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

  async function downloadCsvPdfStateless() {
    if (!lastCsvRequestState) { alert("Run a CSV analysis first."); return; }
    const active = getActiveProfile();
    const fd = new FormData();
    const droneName = active.drone_name || lastCsvRequestState.drone_name || "MyQuad-01";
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

    const res = await fetch("/api/csv/report/pdf", { method: "POST", body: fd });
    if (!res.ok) {
      const err = await res.json();
      alert(err.detail || "Could not generate CSV PDF.");
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    triggerBlobDownload(blob, match ? match[1] : "GyroCheck_CSV_Report.pdf");
  }

  async function downloadLivePdfPayload(summaryObj, sampleList) {
    const summary = summaryObj || liveSessionSummary || createEmptyLiveSummary(getActiveProfile());
    const droneName = summary.drone_name || getActiveProfile().drone_name || "MyQuad-01";
    const res = await fetch("/api/live/report/pdf", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        drone_name: droneName,
        live_summary: summary,
        samples: (sampleList || liveHistory).slice(-350),
      }),
    });
    if (!res.ok) {
      const err = await res.json();
      alert(err.detail || "Could not generate Live PDF.");
      return;
    }
    const blob = await res.blob();
    const disp = res.headers.get("Content-Disposition") || "";
    const match = /filename="([^"]+)"/.exec(disp);
    triggerBlobDownload(blob, match ? match[1] : "GyroCheck_Live_Report.pdf");
  }

  // ---------------- EVENT WIRING ----------------
  document.querySelectorAll("[data-nav-home]").forEach(btn => {
    btn.onclick = () => showView("home");
  });
  $("brandHomeLink").onclick = () => showView("home");

  $("btnNewTest").onclick = resetAllTestResultsKeepProfile;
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

  // Profile actions: Add, Edit, Delete, Export, Import
  $("btnOpenSetup").onclick = () => openSetupModalForProfile(getActiveProfile(), false);
  $("btnAddProfile").onclick = () => openSetupModalForProfile(
    normalizeLegacySetup({ company_name: getActiveProfile().company_name, drone_name: `Drone-${profiles.length + 1}` }),
    true
  );
  $("btnEditActiveProfile").onclick = () => openSetupModalForProfile(getActiveProfile(), false);
  $("btnDeleteActiveProfile").onclick = async () => {
    const active = getActiveProfile();
    if (profiles.length <= 1) {
      const reset = normalizeLegacySetup({ drone_name: "MyQuad-01" });
      profiles = [reset];
      await applyProfileToApp(reset, true);
      return;
    }
    profiles = profiles.filter(p => p.profile_id !== active.profile_id);
    await applyProfileToApp(profiles[0], true);
  };
  $("btnExportProfiles").onclick = () => {
    const payload = { version: 1, exported_at: new Date().toISOString(), profiles };
    const blob = new Blob([JSON.stringify(payload, null, 2)], { type: "application/json" });
    const day = new Date().toISOString().slice(0, 10);
    triggerBlobDownload(blob, `gyrocheck_drone_profiles_${day}.json`);
  };
  $("btnImportProfiles").onclick = () => $("profilesImportInput").click();
  $("profilesImportInput").onchange = async (ev) => {
    const file = ev.target.files?.[0];
    if (!file) return;
    try {
      const parsed = JSON.parse(await file.text());
      const arr = Array.isArray(parsed) ? parsed : (Array.isArray(parsed.profiles) ? parsed.profiles : null);
      if (!arr || !arr.length) throw new Error("No drone profiles found in JSON.");
      const imported = arr.map(item => normalizeLegacySetup({ ...item, profile_id: item.profile_id || genId() }));
      const byId = new Map(profiles.map(p => [p.profile_id, p]));
      for (const p of imported) byId.set(p.profile_id, p);
      profiles = Array.from(byId.values());
      await applyProfileToApp(imported[0], true);
    } catch (err) {
      alert(`Could not import profiles: ${err?.message || err}`);
    } finally {
      $("profilesImportInput").value = "";
    }
  };

  $("btnCloseSetup").onclick = () => $("setupModal").classList.add("hidden");
  $("btnCancelSetup").onclick = () => $("setupModal").classList.add("hidden");
  $("setupFirmware").onchange = applyValidSetupConstraints;
  $("setupBoard").onchange = applyValidSetupConstraints;
  $("setupConnection").onchange = applyValidSetupConstraints;
  $("btnRefreshPorts").onclick = async () => {
    const res = await fetch("/api/ports");
    const d = await res.json();
    populatePortList(d.ports || [], $("setupPortSelect").value);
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

  $("btnLiveConnect").onclick = connectLive;
  $("btnLiveDisconnect").onclick = disconnectLive;
  $("simMotionSelect").onchange = pushSimControl;
  $("simFaultSelect").onchange = pushSimControl;
  $("simArmSelect").onchange = pushSimControl;
  ["simPoseRoll", "simPosePitch", "simPoseYaw"].forEach(id => {
    const applyPose = () => {
      $("simMotionSelect").value = "manual_pose";
      pushSimControl();
    };
    $(id).onchange = applyPose;
    $(id).oninput = applyPose;
  });

  $("btnCalibrate").onclick = async () => {
    if (!isConnected) { alert("Connect to Simulator or Drone first."); return; }
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/calibrate", { method: "POST" });
      const d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
      setBadge($("calGyroBadge"), d.gyro.status); $("calGyroMsg").textContent = d.gyro.message;
      setBadge($("calAccelBadge"), d.accelerometer.status); $("calAccelMsg").textContent = d.accelerometer.message;
      return;
    }

    const recent = liveHistory.slice(-45);
    const cal = window.GyroLiveEngine.evaluateCalibration(recent);
    browserCalibration = cal;
    liveSessionSummary.calibration_gyro = cal.gyro;
    liveSessionSummary.calibration_accel = cal.accelerometer;
    setBadge($("calGyroBadge"), cal.gyro.status);
    $("calGyroMsg").textContent = cal.gyro.message;
    setBadge($("calAccelBadge"), cal.accelerometer.status);
    $("calAccelMsg").textContent = cal.accelerometer.message;
  };

  document.querySelectorAll(".dir-btn").forEach(btn => {
    btn.onclick = () => renderGuidedPrompt(btn.dataset.dir);
  });

  $("btnStartTiltStep").onclick = async () => {
    if (!isConnected) { alert("Connect to Simulator or Drone first."); return; }
    if (activeEngine === "local_ws") {
      const res = await fetch(`/api/live/guided-tilt/start?direction=${selectedTiltDir}`, { method: "POST" });
      if (!res.ok) { alert((await res.json()).detail); return; }
    } else {
      guidedCaptureSamples = [];
      guidedCaptureActive = true;
      if (activeEngine === "browser_sim" && browserSim) {
        browserSim.setMotion(`guided_${selectedTiltDir}`);
      }
    }
    $("btnEvalTiltStep").disabled = false;
    speak(TILT_INFO[selectedTiltDir].label);
  };

  $("btnEvalTiltStep").onclick = async () => {
    let d;
    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/guided-tilt/evaluate", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ direction: selectedTiltDir }),
      });
      d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
    } else {
      guidedCaptureActive = false;
      const samples = guidedCaptureSamples.length >= 12 ? guidedCaptureSamples : liveHistory.slice(-60);
      d = window.GyroLiveEngine.evaluateGuidedTilt(selectedTiltDir, samples, browserCalibration);
      liveSessionSummary.guided_tilt_results[selectedTiltDir] = d;
      if (activeEngine === "browser_sim" && browserSim) browserSim.setMotion("still");
    }

    setBadge($("tiltGyroBadge"), d.gyro.status);
    $("tiltGyroMsg").textContent = d.gyro.message;
    setBadge($("tiltAccelBadge"), d.accelerometer.status);
    $("tiltAccelMsg").textContent = d.accelerometer.message;
    $("btnEvalTiltStep").disabled = true;

    const existing = $("tiltSummaryGrid").querySelector(`[data-dir="${d.direction}"]`);
    const chip = existing || document.createElement("span");
    chip.className = "tilt-chip";
    chip.dataset.dir = d.direction;
    chip.innerHTML = `<strong>${d.direction.toUpperCase()}</strong>: G=<span class="badge badge-${d.gyro.status}">${d.gyro.status}</span> A=<span class="badge badge-${d.accelerometer.status}">${d.accelerometer.status}</span>`;
    if (!existing) $("tiltSummaryGrid").appendChild(chip);
  };

  $("btnStartAngleTest").onclick = async () => {
    if (!isConnected) { alert("Connect to Simulator or Drone first."); return; }
    const axis = $("angleAxis").value;
    const target = Number($("angleTarget").value);
    const tol = Number($("angleTolerance").value);

    if (activeEngine === "local_ws") {
      const res = await fetch("/api/live/angle-test/start", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ axis, target_deg: target, tolerance_deg: tol }),
      });
      const d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
    } else {
      const startSample = liveHistory[liveHistory.length - 1];
      if (!startSample) { alert("Waiting for telemetry samples..."); return; }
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
      d = await res.json();
      if (!res.ok) { alert(d.detail); return; }
    } else if (browserAngleTracker) {
      const lastSnap = browserAngleTracker.update(browserAngleTracker.samples[browserAngleTracker.samples.length - 1]);
      const out = browserAngleTracker.evaluateOutcomes(false, lastSnap.accel_measured_deg);
      d = {
        axis: browserAngleTracker.axis,
        target_deg: browserAngleTracker.targetDeg,
        tolerance_deg: browserAngleTracker.toleranceDeg,
        gyro_measured_deg: Number(browserAngleTracker.gyroRelDeg.toFixed(2)),
        accel_measured_deg: lastSnap.accel_measured_deg,
        gyro_outcome: out.gyro,
        accel_outcome: out.accelerometer,
      };
      liveSessionSummary.angle_test_results.push(d);
      browserAngleTracker = null;
    } else {
      return;
    }
    $("btnFinishAngleTest").disabled = true;
    setBadge($("angleGyroBadge"), d.gyro_outcome.status);
    $("angleGyroMsg").textContent = d.gyro_outcome.message;
    setBadge($("angleAccelBadge"), d.accel_outcome.status);
    $("angleAccelMsg").textContent = d.accel_outcome.message;
  };

  $("btnDownloadLivePdf").onclick = () => downloadLivePdfPayload(liveSessionSummary, liveHistory);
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
    const d = await res.json();
    if (res.ok) {
      localStorage.setItem(THRESHOLDS_KEY, yamlText);
      $("thresholdsSaveStatus").textContent = "Diagnostic thresholds validated and saved.";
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

  renderGuidedPrompt("front");
  renderBrowserHistory();
  loadSetup();
})();
