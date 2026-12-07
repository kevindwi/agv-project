import { createAgvSocket } from "../lib/ws.js";

const INITIAL_WAYPOINTS = [
  { id: "CP1", name: "Start / Home", x: 2.2, y: 5.0, status: "DONE" },
  { id: "CP2", name: "T-Junction Kiri", x: 2.2, y: 3.0, status: "ACTIVE" },
  { id: "CP3", name: "T-Junction Kanan", x: 7.8, y: 3.0, status: "PENDING" },
  { id: "CP4", name: "Ujung Atas Kanan", x: 7.8, y: 5.0, status: "PENDING" },
  { id: "CP5", name: "Bawah Kiri", x: 2.2, y: 1.0, status: "PENDING" },
  { id: "CP6", name: "Bawah Kanan", x: 7.8, y: 1.0, status: "PENDING" },
];

const DRIVE_KEYS = new Set([
  "w",
  "s",
  "a",
  "d",
  "arrowup",
  "arrowdown",
  "arrowleft",
  "arrowright",
]);

export function createAgvStore() {
  let connStatus = $state("OFFLINE");
  let latencyMs = $state(null);

  let mode = $state("IDLE");
  let manualSource = $state("JOYSTICK");
  let joyConnected = $state(false);
  let estop = $state(false);
  let rosActive = $state(false);
  let missionState = $state("IDLE");
  let failsafeTriggered = $state(false);
  let activeCommand = $state("STOP");
  let theme = $state("light");
  let mapExpanded = $state(false);
  let showConfig = $state(false);

  let speed = $state({ linear: 0, angular: 0, rpm_left: 0, rpm_right: 0 });
  let pose = $state({ x: 2.2, y: 5.0, heading: 270, active_waypoint: "CP2" });
  let rpi = $state({ temp: 0, cpu: 0 });
  let waypoints = $state(INITIAL_WAYPOINTS.map((w) => ({ ...w })));
  let config = $state({
    max_speed: 0.3,
    failsafe_timeout_ms: 800,
    telemetry_hz: 10,
    node_ip: "",
  });

  let chartData = $state([[], [], []]);
  let logs = $state([
    {
      ts: Date.now() / 1000,
      level: "INFO",
      message: "UI siap. Menunggu koneksi ke Raspberry Pi 5...",
    },
  ]);

  let manualUnlocked = $derived(
    connStatus === "ONLINE" &&
      !estop &&
      mode === "MANUAL" &&
      manualSource === "WEB",
  );
  let autoWaypointUnlocked = $derived(
    connStatus === "ONLINE" && !estop && mode === "AUTO",
  );
  let failsafeAlert = $derived(
    failsafeTriggered || estop || connStatus !== "ONLINE",
  );

  let socket = null;
  let manualHeartbeatTimer = null;
  const pressedKeys = new Set();
  const doneWaypoints = new Set(["CP1"]);
  let prevMissionState = "IDLE";
  let prevActiveWaypoint = "CP1";

  function stopManualHeartbeat() {
    if (manualHeartbeatTimer) {
      clearInterval(manualHeartbeatTimer);
      manualHeartbeatTimer = null;
    }
  }

  function startManualHeartbeat() {
    if (manualHeartbeatTimer) return;
    manualHeartbeatTimer = setInterval(() => {
      if (manualUnlocked && activeCommand !== "STOP") {
        socket?.send({ type: "heartbeat" });
      } else {
        stopManualHeartbeat();
      }
    }, 120);
  }

  function pushLog(entry) {
    logs = [entry, ...logs].slice(0, 60);
  }

  function applyTheme(nextTheme) {
    theme = nextTheme;
    document.documentElement.classList.toggle("dark", nextTheme === "dark");
    localStorage.setItem("agv_theme", nextTheme);
  }

  function toggleTheme() {
    applyTheme(theme === "dark" ? "light" : "dark");
  }

  function setMode(nextMode) {
    pressedKeys.clear();
    activeCommand = "STOP";
    stopManualHeartbeat();
    socket?.send({ type: "set_mode", mode: nextMode });
  }

  function setManualSource(nextSource) {
    pressedKeys.clear();
    activeCommand = "STOP";
    stopManualHeartbeat();
    manualSource = nextSource;
    socket?.send({ type: "set_manual_source", source: nextSource });
  }

  function toggleEstop() {
    pressedKeys.clear();
    activeCommand = "STOP";
    stopManualHeartbeat();
    socket?.send({ type: "estop", active: !estop });
  }

  function setDriveCommand(dir) {
    if (dir === "STOP") {
      activeCommand = "STOP";
      stopManualHeartbeat();
      socket?.send({ type: "cmd_vel", linear: 0, angular: 0 });
      return;
    }
    if (!manualUnlocked) return;
    activeCommand = dir;
    startManualHeartbeat();
    const map = {
      UP: { linear: config.max_speed * 0.75, angular: 0 },
      DOWN: { linear: -config.max_speed * 0.55, angular: 0 },
      LEFT: { linear: 0, angular: 0.55 },
      RIGHT: { linear: 0, angular: -0.55 },
    };
    const cmd = map[dir];
    if (cmd) socket?.send({ type: "cmd_vel", ...cmd });
  }

  function syncKeyboardDrive() {
    if (!manualUnlocked) return;
    const up = pressedKeys.has("w") || pressedKeys.has("arrowup");
    const down = pressedKeys.has("s") || pressedKeys.has("arrowdown");
    const left = pressedKeys.has("a") || pressedKeys.has("arrowleft");
    const right = pressedKeys.has("d") || pressedKeys.has("arrowright");

    let lin = 0;
    let ang = 0;
    if (up && !down) lin = config.max_speed * 0.75;
    else if (down && !up) lin = -config.max_speed * 0.55;
    if (left && !right) ang = 0.55;
    else if (right && !left) ang = -0.55;

    if (lin === 0 && ang === 0) {
      setDriveCommand("STOP");
      return;
    }

    activeCommand =
      lin > 0 ? "UP" : lin < 0 ? "DOWN" : ang > 0 ? "LEFT" : "RIGHT";
    startManualHeartbeat();
    socket?.send({ type: "cmd_vel", linear: lin, angular: ang });
  }

  function selectWaypoint(wpId) {
    if (!autoWaypointUnlocked) return;
    waypoints = waypoints.map((w) => {
      if (w.id === wpId) return { ...w, status: "ACTIVE" };
      if (doneWaypoints.has(w.id)) return { ...w, status: "DONE" };
      return { ...w, status: "PENDING" };
    });
    pose = { ...pose, active_waypoint: wpId };
    socket?.send({ type: "set_waypoint", waypoint_id: wpId });
  }

  function saveConfig(draft) {
    const nextHost = String(draft.node_ip || "").trim();
    const hostChanged = nextHost !== config.node_ip;
    config.node_ip = nextHost;
    if (nextHost) localStorage.setItem("agv_node_ip", nextHost);
    else localStorage.removeItem("agv_node_ip");

    socket?.send({
      type: "update_config",
      max_speed: Number(draft.max_speed),
      failsafe_timeout_ms: Number(draft.failsafe_timeout_ms),
      telemetry_hz: Number(draft.telemetry_hz),
    });

    if (hostChanged) {
      socket?.reconnect(nextHost);
      pushLog({
        ts: Date.now() / 1000,
        level: "INFO",
        message: `Menghubungkan ulang WebSocket ke ${nextHost || window.location.host}...`,
      });
    }
    showConfig = false;
  }

  function handleKeyDown(e) {
    if (showConfig) return;
    const key = e.key.toLowerCase();
    if (key === " ") {
      e.preventDefault();
      pressedKeys.clear();
      setDriveCommand("STOP");
      return;
    }
    if (DRIVE_KEYS.has(key)) {
      e.preventDefault();
      if (pressedKeys.has(key)) return;
      pressedKeys.add(key);
      syncKeyboardDrive();
    }
  }

  function handleKeyUp(e) {
    const key = e.key.toLowerCase();
    if (pressedKeys.delete(key)) syncKeyboardDrive();
  }

  function handleWindowBlur() {
    if (pressedKeys.size > 0) {
      pressedKeys.clear();
      setDriveCommand("STOP");
    }
  }

  function handleTelemetry(t) {
    mode = t.mode;
    if (t.manual_source) manualSource = t.manual_source;
    joyConnected = Boolean(t.joy_connected);
    estop = t.estop;
    rosActive = Boolean(t.ros_active);
    const nextMissionState = t.mission_state || "IDLE";
    missionState = nextMissionState;
    failsafeTriggered = t.failsafe_triggered;
    speed = t.speed;
    pose = t.pose;
    rpi = t.rpi;

    const tsSec = t.ts || Date.now() / 1000;
    const avgRpm =
      (Math.abs(t.speed?.rpm_left || 0) + Math.abs(t.speed?.rpm_right || 0)) / 2;
    chartData = [
      [...chartData[0], tsSec].slice(-60),
      [...chartData[1], Number(t.speed?.linear || 0)].slice(-60),
      [...chartData[2], Number(avgRpm.toFixed(1))].slice(-60),
    ];

    const curWp = t.pose?.active_waypoint;
    const activeStates = new Set(["NAVIGATING", "CREEPING", "TURNING", "TRANSIT"]);
    const wasRunning = activeStates.has(prevMissionState);
    const isRunning = activeStates.has(nextMissionState);

    if (curWp) {
      if (isRunning && prevActiveWaypoint && prevActiveWaypoint !== curWp) {
        doneWaypoints.add(prevActiveWaypoint);
      }
      if (
        (wasRunning && (nextMissionState === "IDLE" || nextMissionState === "ARRIVED")) ||
        nextMissionState === "ARRIVED"
      ) {
        doneWaypoints.add(curWp);
      }

      waypoints = waypoints.map((w) => {
        if (isRunning && w.id === curWp) return { ...w, status: "ACTIVE" };
        if (doneWaypoints.has(w.id)) return { ...w, status: "DONE" };
        if (!isRunning && w.id === curWp) return { ...w, status: "DONE" };
        return { ...w, status: "PENDING" };
      });
      prevActiveWaypoint = curWp;
    }
    prevMissionState = nextMissionState;

    if (t.config && !showConfig) {
      config = { ...config, ...t.config };
    }
  }

  function mount() {
    applyTheme(localStorage.getItem("agv_theme") || "light");
    config.node_ip = localStorage.getItem("agv_node_ip") || window.location.host;

    window.addEventListener("keydown", handleKeyDown);
    window.addEventListener("keyup", handleKeyUp);
    window.addEventListener("blur", handleWindowBlur);

    socket = createAgvSocket({
      host: localStorage.getItem("agv_node_ip") || "",
      onStatus: (s) => (connStatus = s),
      onLatency: (ms) => (latencyMs = ms),
      onLog: (entry) => pushLog(entry),
      onTelemetry: handleTelemetry,
    });

    return () => {
      stopManualHeartbeat();
      window.removeEventListener("keydown", handleKeyDown);
      window.removeEventListener("keyup", handleKeyUp);
      window.removeEventListener("blur", handleWindowBlur);
      socket?.destroy();
    };
  }

  return {
    get connStatus() { return connStatus; },
    get latencyMs() { return latencyMs; },
    get mode() { return mode; },
    get manualSource() { return manualSource; },
    get joyConnected() { return joyConnected; },
    get estop() { return estop; },
    get rosActive() { return rosActive; },
    get missionState() { return missionState; },
    get failsafeTriggered() { return failsafeTriggered; },
    get failsafeAlert() { return failsafeAlert; },
    get activeCommand() { return activeCommand; },
    get theme() { return theme; },
    get mapExpanded() { return mapExpanded; },
    set mapExpanded(v) { mapExpanded = v; },
    get showConfig() { return showConfig; },
    set showConfig(v) { showConfig = v; },
    get speed() { return speed; },
    get pose() { return pose; },
    get rpi() { return rpi; },
    get waypoints() { return waypoints; },
    get config() { return config; },
    get chartData() { return chartData; },
    get logs() { return logs; },
    get manualUnlocked() { return manualUnlocked; },
    get autoWaypointUnlocked() { return autoWaypointUnlocked; },
    mount,
    toggleTheme,
    setMode,
    setManualSource,
    toggleEstop,
    setDriveCommand,
    selectWaypoint,
    saveConfig,
  };
}
