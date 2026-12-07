<script>
  import { onMount, onDestroy } from "svelte";
  import { createAgvSocket } from "./lib/ws.js";
  import MiniMap from "./lib/MiniMap.svelte";
  import UPlotChart from "./lib/UPlotChart.svelte";

  let connStatus = $state("OFFLINE"); // ONLINE | CONNECTING | OFFLINE
  let latencyMs = $state(null);

  let mode = $state("IDLE"); // IDLE | MANUAL | AUTO
  let manualSource = $state("JOYSTICK"); // JOYSTICK | WEB (default: JOYSTICK)
  let joyConnected = $state(false);
  let estop = $state(false);
  let rosActive = $state(false);
  let missionState = $state("IDLE");
  let failsafeTriggered = $state(false);
  let activeCommand = $state("STOP");
  let theme = $state("light");
  let mapExpanded = $state(false);

  let speed = $state({ linear: 0, angular: 0, rpm_left: 0, rpm_right: 0 });
  let pose = $state({ x: 2.2, y: 5.0, heading: 270, active_waypoint: "CP2" });
  let rpi = $state({ temp: 0, cpu: 0 });

  let waypoints = $state([
    { id: "CP1", name: "Start / Home", x: 2.2, y: 5.0, status: "DONE" },
    { id: "CP2", name: "T-Junction Kiri", x: 2.2, y: 3.0, status: "ACTIVE" },
    { id: "CP3", name: "T-Junction Kanan", x: 7.8, y: 3.0, status: "PENDING" },
    { id: "CP4", name: "Ujung Atas Kanan", x: 7.8, y: 5.0, status: "PENDING" },
    { id: "CP5", name: "Bawah Kiri", x: 2.2, y: 1.0, status: "PENDING" },
    { id: "CP6", name: "Bawah Kanan", x: 7.8, y: 1.0, status: "PENDING" },
  ]);

  // Konfigurasi Dasar
  let showConfig = $state(false);
  let config = $state({
    max_speed: 0.3,
    failsafe_timeout_ms: 800,
    telemetry_hz: 10,
    node_ip: "",
  });
  let draftConfig = $state({
    max_speed: 0.3,
    failsafe_timeout_ms: 800,
    telemetry_hz: 10,
    node_ip: "",
  });

  // Buffer data grafik telemetri (60 sampel terakhir)
  let chartData = $state([[], [], []]);
  let doneWaypoints = new Set(["CP1"]);
  let prevMissionState = "IDLE";
  let prevActiveWaypoint = "CP1";

  // Live Event / Error Log
  let logFilter = $state("ALL");
  let logs = $state([
    {
      ts: Date.now() / 1000,
      level: "INFO",
      message: "UI siap. Menunggu koneksi ke Raspberry Pi 5...",
    },
  ]);

  let filteredLogs = $derived(
    logFilter === "ALL" ? logs : logs.filter((l) => l.level === logFilter),
  );

  let linearPct = $derived(
    Math.min(
      100,
      Math.round(
        (Math.abs(speed.linear) / Math.max(0.1, config.max_speed)) * 100,
      ),
    ),
  );
  let leftRpmPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.rpm_left) / 180) * 100)),
  );
  let rightRpmPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.rpm_right) / 180) * 100)),
  );
  let angularPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.angular) / 1.5) * 100)),
  );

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

  function stopManualHeartbeat() {
    if (manualHeartbeatTimer) {
      clearInterval(manualHeartbeatTimer);
      manualHeartbeatTimer = null;
    }
  }

  /**
   * Mengirim paket `heartbeat` tiap 120 ms selama tombol gerak manual Web ditahan
   * agar watchdog backend (`failsafe_timeout_ms`, default 800 ms) tidak memutus aktuator.
   */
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

  /**
   * Mengaktifkan/melepas Software E-Stop via WebSocket; langsung membersihkan
   * input keyboard tertahan dan menghentikan timer heartbeat manual.
   */
  function toggleEstop() {
    pressedKeys.clear();
    activeCommand = "STOP";
    stopManualHeartbeat();
    socket?.send({ type: "estop", active: !estop });
  }

  /**
   * Mengirim perintah gerak manual tombol Web (`linear` [m/s], `angular` [rad/s]).
   * - `"STOP"` selalu diteruskan tanpa guard agar perintah berhenti selalu dieksekusi.
   * - Arah lain hanya diizinkan saat `manualUnlocked` (`ONLINE && !estop && MANUAL && WEB`):
   *   maju `+75% max_speed`, mundur `-55% max_speed`, belok kiri `+0.55 rad/s` (CCW), kanan `-0.55 rad/s` (CW).
   */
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
    if (dir === "UP")
      socket?.send({
        type: "cmd_vel",
        linear: config.max_speed * 0.75,
        angular: 0,
      });
    if (dir === "DOWN")
      socket?.send({
        type: "cmd_vel",
        linear: -config.max_speed * 0.55,
        angular: 0,
      });
    if (dir === "LEFT")
      socket?.send({ type: "cmd_vel", linear: 0, angular: 0.55 });
    if (dir === "RIGHT")
      socket?.send({ type: "cmd_vel", linear: 0, angular: -0.55 });
  }

  /**
   * Memetakan kombinasi tombol WASD/Panah aktif menjadi `(linear, angular)` [m/s, rad/s]
   * hanya saat `manualUnlocked`; tombol berlawanan saling meniadakan dan berhenti otomatis saat dilepas.
   */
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

    if (lin > 0) activeCommand = "UP";
    else if (lin < 0) activeCommand = "DOWN";
    else if (ang > 0) activeCommand = "LEFT";
    else activeCommand = "RIGHT";

    startManualHeartbeat();
    socket?.send({ type: "cmd_vel", linear: lin, angular: ang });
  }

  /**
   * Mengirim target checkpoint `/mission/goal`; dikunci hanya untuk mode `AUTO`
   * (`autoWaypointUnlocked`) agar klik tak sengaja di `IDLE`/`MANUAL` tidak menggerakkan robot.
   */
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

  function openConfigModal() {
    draftConfig = { ...config };
    showConfig = true;
  }

  function saveConfig() {
    const nextHost = String(draftConfig.node_ip || "").trim();
    const hostChanged = nextHost !== config.node_ip;
    config.node_ip = nextHost;
    if (nextHost) {
      localStorage.setItem("agv_node_ip", nextHost);
    } else {
      localStorage.removeItem("agv_node_ip");
    }

    socket?.send({
      type: "update_config",
      max_speed: Number(draftConfig.max_speed),
      failsafe_timeout_ms: Number(draftConfig.failsafe_timeout_ms),
      telemetry_hz: Number(draftConfig.telemetry_hz),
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

  function formatTime(ts) {
    return new Date(ts * 1000).toLocaleTimeString("id-ID", {
      hour12: false,
      hour: "2-digit",
      minute: "2-digit",
      second: "2-digit",
    });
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
    if (
      [
        "w",
        "s",
        "a",
        "d",
        "arrowup",
        "arrowdown",
        "arrowleft",
        "arrowright",
      ].includes(key)
    ) {
      e.preventDefault();
      if (pressedKeys.has(key)) return;
      pressedKeys.add(key);
      syncKeyboardDrive();
    }
  }

  function handleKeyUp(e) {
    const key = e.key.toLowerCase();
    if (pressedKeys.delete(key)) {
      syncKeyboardDrive();
    }
  }

  /**
   * Failsafe kehilangan fokus jendela: segera mengirim `STOP` bila tombol gerak
   * sedang ditekan saat pengguna berpindah tab/aplikasi agar tidak terjadi stuck-key runaway.
   */
  function handleWindowBlur() {
    if (pressedKeys.size > 0) {
      pressedKeys.clear();
      setDriveCommand("STOP");
    }
  }

  function applyTheme(nextTheme) {
    theme = nextTheme;
    document.documentElement.classList.toggle("dark", nextTheme === "dark");
    localStorage.setItem("agv_theme", nextTheme);
  }

  function toggleTheme() {
    applyTheme(theme === "dark" ? "light" : "dark");
  }

  onMount(() => {
    const savedTheme = localStorage.getItem("agv_theme") || "light";
    applyTheme(savedTheme);

    const savedHost = localStorage.getItem("agv_node_ip") || window.location.host;
    config.node_ip = savedHost;
    draftConfig.node_ip = savedHost;

    window.addEventListener("keydown", handleKeyDown);
    window.addEventListener("keyup", handleKeyUp);
    window.addEventListener("blur", handleWindowBlur);

    socket = createAgvSocket({
      host: localStorage.getItem("agv_node_ip") || "",
      onStatus: (s) => (connStatus = s),
      onLatency: (ms) => (latencyMs = ms),
      onLog: (entry) => pushLog(entry),
      onTelemetry: (t) => {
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

        // Update grafik telemetri (60 sampel terakhir)
        const tsSec = t.ts || Date.now() / 1000;
        const avgRpm =
          (Math.abs(t.speed?.rpm_left || 0) + Math.abs(t.speed?.rpm_right || 0)) /
          2;
        const nextTs = [...chartData[0], tsSec].slice(-60);
        const nextLin = [...chartData[1], Number(t.speed?.linear || 0)].slice(-60);
        const nextRpm = [...chartData[2], Number(avgRpm.toFixed(1))].slice(-60);
        chartData = [nextTs, nextLin, nextRpm];

        // Update status waypoint DONE / ACTIVE / PENDING secara real-time
        const curWp = t.pose?.active_waypoint;
        const wasRunning = ["NAVIGATING", "CREEPING", "TURNING", "TRANSIT"].includes(
          prevMissionState,
        );
        const isRunning = ["NAVIGATING", "CREEPING", "TURNING", "TRANSIT"].includes(
          nextMissionState,
        );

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
      },
    });
  });

  onDestroy(() => {
    stopManualHeartbeat();
    window.removeEventListener("keydown", handleKeyDown);
    window.removeEventListener("keyup", handleKeyUp);
    window.removeEventListener("blur", handleWindowBlur);
    socket?.destroy();
  });
</script>

<!-- TOP HEADER BAR -->
<header
  class="sticky top-0 z-30 bg-[#F3F3F1]/95 dark:bg-[#111111]/95 backdrop-blur-md border-b border-[#E6E6E2] dark:border-[#262626] transition-colors"
>
  <div
    class="max-w-[1640px] mx-auto px-4 sm:px-6 py-3 flex flex-wrap items-center justify-between gap-3"
  >
    <!-- Left: Brand Identity + Connection & Heartbeat -->
    <div class="flex flex-wrap items-center gap-3 sm:gap-4">
      <div class="flex items-center gap-2.5">
        <div>
          <h1
            class="text-sm sm:text-[15px] font-semibold tracking-tight leading-tight"
          >
            AGV Control &amp; Telemetry
          </h1>
        </div>
      </div>

      <div
        class="hidden md:block h-5 w-[1px] bg-[#E6E6E2] dark:bg-[#262626]"
      ></div>

      <!-- Status Koneksi & Heartbeat -->
      <div
        title="Status koneksi WebSocket Laptop ↔ RPi 5"
        class="inline-flex items-center gap-2 px-3 py-1.5 rounded-full bg-white dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] text-[11px] font-mono transition-colors"
      >
        <span
          class="w-2 h-2 rounded-full {connStatus === 'ONLINE'
            ? 'bg-[#1F8A5B] dark:bg-[#22A06B] animate-pulse'
            : connStatus === 'CONNECTING'
              ? 'bg-[#C97A16] animate-pulse'
              : 'bg-[#D94336]'}"
        ></span>
        <span
          class="font-semibold {connStatus === 'ONLINE'
            ? 'text-[#1F8A5B] dark:text-[#22A06B]'
            : connStatus === 'CONNECTING'
              ? 'text-[#C97A16]'
              : 'text-[#D94336]'}"
        >
          {connStatus}
        </span>
        <span class="text-[#D0D0CC] dark:text-[#3A3A38]">|</span>
        <span class="text-[#141413] dark:text-[#F2F2F0] tabular-nums">
          {latencyMs !== null ? `${latencyMs} ms` : "-- ms"}
        </span>
      </div>

      <!-- Fail-safe Timeout (samping Heartbeat) -->
      <div
        title="Status Fail-safe Watchdog Timeout"
        class="inline-flex items-center gap-2 px-3 py-1.5 rounded-full border text-[11px] font-mono transition-colors {failsafeAlert
          ? 'bg-[#FEF5E7] dark:bg-[#3A2810] border-[#FDE68A] dark:border-[#63441B] text-[#C97A16] dark:text-[#F5B969]'
          : 'bg-white dark:bg-[#1C1C1C] border-[#E6E6E2] dark:border-[#282828] text-[#141413] dark:text-[#F2F2F0]'}"
      >
        <span
          class="w-1.5 h-1.5 rounded-full {failsafeAlert
            ? 'bg-[#C97A16]'
            : 'bg-[#1F8A5B] dark:bg-[#22A06B]'}"
        ></span>
        <span>
          Fail-safe: <strong class="tabular-nums">
            {config.failsafe_timeout_ms}
          </strong> ms
        </span>
        <span class="opacity-40">|</span>
        <span class="font-semibold">
          {failsafeTriggered ? "TRIGGERED" : failsafeAlert ? "LOCKED" : "ARMED"}
        </span>
      </div>
    </div>

    <!-- Right: Mode Operasi + Theme Toggle + Konfigurasi + E-Stop -->
    <div class="flex flex-wrap items-center gap-2">
      <!-- Mode Operasi Segmented Control -->
      <div
        class="inline-flex p-0.5 rounded-xl bg-[#E6E6E2]/80 dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828]"
        role="group"
        aria-label="Mode Operasi"
      >
        {#each ["IDLE", "MANUAL", "AUTO"] as m}
          <button
            type="button"
            onclick={() => setMode(m)}
            class="px-3 py-1.5 rounded-[10px] text-[11px] font-mono transition-all {mode ===
            m
              ? 'font-semibold bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111] shadow-xs'
              : 'font-medium text-[#6E6E6A] dark:text-[#8A8A86] hover:text-[#141413] dark:hover:text-white'}"
          >
            {m}
          </button>
        {/each}
      </div>

      <!-- Theme Toggle (Light / Dark) -->
      <button
        onclick={toggleTheme}
        type="button"
        title={theme === "dark" ? "Ubah ke Light Mode" : "Ubah ke Dark Mode"}
        aria-label="Toggle Light/Dark Theme"
        class="inline-flex items-center justify-center w-8 h-8 rounded-xl bg-white dark:bg-[#1C1C1C] hover:bg-[#F7F7F5] dark:hover:bg-[#252525] border border-[#E6E6E2] dark:border-[#282828] text-[#141413] dark:text-[#F2F2F0] transition-colors"
      >
        {#if theme === "light"}
          <svg
            class="w-4 h-4"
            fill="none"
            viewBox="0 0 24 24"
            stroke="currentColor"
            stroke-width="1.9"
          >
            <path
              stroke-linecap="round"
              stroke-linejoin="round"
              d="M20.354 15.354A9 9 0 018.646 3.646 9.003 9.003 0 0012 21a9.003 9.003 0 008.354-5.646z"
            />
          </svg>
        {:else}
          <svg
            class="w-4 h-4"
            fill="none"
            viewBox="0 0 24 24"
            stroke="currentColor"
            stroke-width="1.9"
          >
            <path
              stroke-linecap="round"
              stroke-linejoin="round"
              d="M12 3v1m0 16v1m9-9h-1M4 12H3m15.364 6.364l-.707-.707M6.343 6.343l-.707-.707m12.728 0l-.707.707M6.343 17.657l-.707.707M16 12a4 4 0 11-8 0 4 4 0 018 0z"
            />
          </svg>
        {/if}
      </button>

      <!-- Konfigurasi Dasar Button -->
      <button
        onclick={openConfigModal}
        type="button"
        class="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-xl bg-white dark:bg-[#1C1C1C] hover:bg-[#F7F7F5] dark:hover:bg-[#252525] border border-[#E6E6E2] dark:border-[#282828] text-xs font-medium text-[#141413] dark:text-[#F2F2F0] transition-colors"
      >
        <svg
          class="w-3.5 h-3.5 text-[#6E6E6A] dark:text-[#8A8A86]"
          fill="none"
          viewBox="0 0 24 24"
          stroke="currentColor"
          stroke-width="2"
        >
          <path
            stroke-linecap="round"
            stroke-linejoin="round"
            d="M10.325 4.317c.426-1.756 2.924-1.756 3.35 0a1.724 1.724 0 002.573 1.066c1.543-.94 3.31.826 2.37 2.37a1.724 1.724 0 001.065 2.572c1.756.426 1.756 2.924 0 3.35a1.724 1.724 0 00-1.066 2.573c.94 1.543-.826 3.31-2.37 2.37a1.724 1.724 0 00-2.572 1.065c-.426 1.756-2.924 1.756-3.35 0a1.724 1.724 0 00-2.573-1.066c-1.543.94-3.31-.826-2.37-2.37a1.724 1.724 0 00-1.065-2.572c-1.756-.426-1.756-2.924 0-3.35a1.724 1.724 0 001.066-2.573c-.94-1.543.826-3.31 2.37-2.37.996.608 2.296.07 2.572-1.065z"
          />
          <path
            stroke-linecap="round"
            stroke-linejoin="round"
            d="M15 12a3 3 0 11-6 0 3 3 0 016 0z"
          />
        </svg>
        <span>Konfigurasi</span>
      </button>

      <!-- Tombol Emergency Stop (E-Stop) -->
      <button
        onclick={toggleEstop}
        type="button"
        class="inline-flex items-center gap-1.5 px-3.5 py-1.5 rounded-xl font-mono text-[11px] font-semibold tracking-wide transition-all shadow-xs {estop
          ? 'bg-[#181818] dark:bg-[#F2F2F0] hover:opacity-90 text-white dark:text-[#111111]'
          : 'bg-[#D94336] hover:bg-[#c2382c] text-white'}"
      >
        <svg
          class="w-3.5 h-3.5 {estop ? 'text-[#D94336]' : 'text-white'}"
          fill="none"
          viewBox="0 0 24 24"
          stroke="currentColor"
          stroke-width="2.4"
        >
          <path
            stroke-linecap="round"
            stroke-linejoin="round"
            d="M12 9v2m0 4h.01m-6.938 4h13.856c1.54 0 2.502-1.667 1.732-3L13.732 4c-.77-1.333-2.694-1.333-3.464 0L3.34 16c-.77 1.333.192 3 1.732 3z"
          />
        </svg>
        <span>{estop ? "RELEASE E-STOP" : "EMERGENCY STOP"}</span>
      </button>
    </div>
  </div>
</header>

<!-- SLIM REFINED E-STOP ALERT STRIP -->
{#if estop}
  <div class="max-w-[1640px] w-full mx-auto px-4 sm:px-6 pt-3.5">
    <div
      class="flex flex-wrap items-center justify-between gap-2 px-4 py-2 rounded-xl bg-[#FCECEB] dark:bg-[#3A1614] border border-[#F5C6C2] dark:border-[#632622] text-[#9E2A20] dark:text-[#F5B5B0] text-xs"
    >
      <div class="flex items-center gap-2.5">
        <span class="w-2 h-2 rounded-full bg-[#D94336] animate-ping shrink-0"
        ></span>
        <span>
          <strong class="font-mono font-semibold">EMERGENCY STOP AKTIF</strong>
          — Semua aktuator motor terkunci pada 0 RPM. Tekan
          <strong class="font-mono">RELEASE E-STOP</strong> untuk melanjutkan operasi.
        </span>
      </div>
      <span class="font-mono text-[10px] uppercase tracking-wider opacity-80">
        Safety Interlock
      </span>
    </div>
  </div>
{/if}

<!-- MAIN ASYMMETRIC WORKSPACE -->
<main
  class="flex-1 max-w-[1640px] w-full mx-auto px-4 sm:px-6 py-4 grid grid-cols-1 xl:grid-cols-12 gap-4 items-start"
>
  <!-- LEFT / HERO AREA (8 cols on xl, expandable to 12 cols) -->
  <section
    class="space-y-4 transition-all duration-200 {mapExpanded
      ? 'xl:col-span-12'
      : 'xl:col-span-8'}"
  >
    <!-- HERO MINI-MAP CARD -->
    <MiniMap
      {pose}
      {waypoints}
      {estop}
      darkMode={theme === "dark"}
      expanded={mapExpanded}
      selectable={autoWaypointUnlocked}
      onToggleExpand={() => (mapExpanded = !mapExpanded)}
      onSelectWaypoint={selectWaypoint}
    />

    <!-- BELOW MINI-MAP: 2-COLUMN ROW (Status Waypoint + Live Event & Error Log) -->
    <div class="grid grid-cols-1 md:grid-cols-2 gap-4">
      <!-- Status Waypoint List -->
      <div
        class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 transition-colors"
      >
        <div class="flex flex-wrap items-center justify-between gap-2 mb-3.5">
          <div>
            <h2 class="text-sm font-semibold tracking-tight">
              Status Waypoint
            </h2>
            <p class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86]">
              {#if autoWaypointUnlocked}
                Klik waypoint untuk mengirim target navigasi
              {:else}
                Pindah ke mode AUTO untuk memilih target waypoint
              {/if}
            </p>
          </div>
          <div class="flex items-center gap-1.5">
            <span
              class="px-2.5 py-1 rounded-lg bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono text-[11px] text-[#6E6E6A] dark:text-[#8A8A86]"
            >
              {missionState}
            </span>
            <span
              class="px-2.5 py-1 rounded-lg bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono text-[11px] font-semibold"
            >
              {pose.active_waypoint}
            </span>
          </div>
        </div>

        <div class="space-y-2">
          {#each waypoints as wp}
            {@const dist = Math.hypot(wp.x - pose.x, wp.y - pose.y).toFixed(2)}
            {@const isSelected = wp.id === pose.active_waypoint}
            <button
              type="button"
              disabled={!autoWaypointUnlocked}
              onclick={() => selectWaypoint(wp.id)}
              class="w-full text-left p-2.5 rounded-xl border transition-all flex items-center justify-between gap-2 disabled:opacity-60 disabled:cursor-not-allowed {isSelected
                ? 'bg-[#F7F7F5] dark:bg-[#1C1C1C] border-[#141413]/30 dark:border-[#F2F2F0]/30'
                : 'bg-white dark:bg-[#151515] border-[#E6E6E2] dark:border-[#262626] hover:enabled:bg-[#F7F7F5] dark:hover:enabled:bg-[#1C1C1C]'}"
            >
              <div class="min-w-0">
                <div class="flex items-center gap-2">
                  <span class="font-mono text-xs font-semibold">{wp.id}</span>
                  <span class="text-xs font-medium truncate">{wp.name}</span>
                </div>
                <div
                  class="mt-0.5 font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums"
                >
                  X:{wp.x.toFixed(1)}m, Y:{wp.y.toFixed(1)}m &middot; {dist}m
                </div>
              </div>
              <div class="shrink-0">
                <span
                  class="px-2 py-0.5 rounded-md font-mono text-[10px] {wp.status ===
                  'DONE'
                    ? 'bg-[#EAF6F0] dark:bg-[#132F23] text-[#1F8A5B] dark:text-[#22A06B] font-semibold'
                    : wp.status === 'ACTIVE'
                      ? 'bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111] font-semibold'
                      : 'bg-[#E6E6E2]/70 dark:bg-[#262626] text-[#6E6E6A] dark:text-[#8A8A86] font-medium'}"
                >
                  {wp.status}
                </span>
              </div>
            </button>
          {/each}
        </div>
      </div>

      <!-- Live Event & Error Log -->
      <div
        class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 flex flex-col transition-colors"
      >
        <div class="flex flex-wrap items-center justify-between gap-2 mb-3.5">
          <h2 class="text-sm font-semibold tracking-tight">
            Live Event &amp; Error Log
          </h2>
          <div
            class="inline-flex items-center gap-1"
            role="group"
            aria-label="Filter Log"
          >
            {#each ["ALL", "INFO", "WARN", "ERROR"] as lvl}
              <button
                type="button"
                onclick={() => (logFilter = lvl)}
                class="px-2 py-0.5 rounded-md text-[10px] font-mono transition-colors {logFilter ===
                lvl
                  ? 'font-semibold bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111]'
                  : 'font-medium bg-[#F7F7F5] dark:bg-[#1C1C1C] text-[#6E6E6A] dark:text-[#8A8A86] hover:text-[#141413] dark:hover:text-white'}"
              >
                {lvl}
              </button>
            {/each}
          </div>
        </div>

        <div class="space-y-2 max-h-[340px] overflow-y-auto pr-1">
          {#if filteredLogs.length === 0}
            <div
              class="py-8 text-center text-xs text-[#6E6E6A] dark:text-[#8A8A86]"
            >
              Tidak ada log untuk filter [{logFilter}]
            </div>
          {:else}
            {#each filteredLogs as entry}
              <div
                class="p-2.5 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/70 dark:border-[#282828] flex items-start justify-between gap-2.5"
              >
                <div class="space-y-1 min-w-0">
                  <span
                    class="inline-block px-1.5 py-0.5 rounded font-mono text-[10px] font-semibold {entry.level ===
                    'ERROR'
                      ? 'bg-[#FCECEB] dark:bg-[#3A1614] text-[#D94336] dark:text-[#F5B5B0]'
                      : entry.level === 'WARN'
                        ? 'bg-[#FEF5E7] dark:bg-[#3A2810] text-[#C97A16] dark:text-[#F5B969]'
                        : 'bg-[#EAF6F0] dark:bg-[#132F23] text-[#1F8A5B] dark:text-[#22A06B]'}"
                  >
                    {entry.level}
                  </span>
                  <p
                    class="text-xs text-[#141413] dark:text-[#F2F2F0] leading-snug break-words"
                  >
                    {entry.message}
                  </p>
                </div>
                <span
                  class="font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums shrink-0 mt-0.5"
                >
                  {formatTime(entry.ts)}
                </span>
              </div>
            {/each}
          {/if}
        </div>
      </div>
    </div>

    <!-- GRAFIK TELEMETRI REAL-TIME (Kecepatan Linear & Rata-rata RPM) -->
    <div
      class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 transition-colors"
    >
      <div class="flex flex-wrap items-center justify-between gap-2 mb-3">
        <div>
          <h2 class="text-sm font-semibold tracking-tight">
            Grafik Telemetri Real-Time
          </h2>
          <p class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86]">
            Kecepatan linear (m/s) &amp; rata-rata kecepatan motor (RPM)
          </p>
        </div>
        <span
          class="px-2.5 py-1 rounded-lg bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums"
        >
          {chartData[0].length} sampel
        </span>
      </div>
      <UPlotChart data={chartData} darkMode={theme === "dark"} />
    </div>
  </section>

  <!-- RIGHT TELEMETRY & CONTROL PANEL (4 cols on xl) -->
  <aside class="space-y-4 {mapExpanded ? 'xl:col-span-12' : 'xl:col-span-4'}">
    <div
      class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 space-y-4 transition-colors"
    >
      <div class="flex items-center justify-between">
        <h2 class="text-sm font-semibold tracking-tight">
          Telemetri &amp; Kendali
        </h2>
        <span
          class="font-mono text-[11px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums"
        >
          {config.telemetry_hz} Hz
        </span>
      </div>

      <!-- Compact 2-Card KPI Grid -->
      <div class="grid grid-cols-2 gap-3">
        <!-- Kecepatan Linear -->
        <div
          class="p-3.5 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828] flex flex-col justify-between"
        >
          <span
            class="text-[11px] font-medium text-[#6E6E6A] dark:text-[#8A8A86]"
          >
            Kecepatan Linear
          </span>
          <div
            class="mt-2 font-mono text-2xl font-semibold tracking-tight tabular-nums"
          >
            <span>{speed.linear.toFixed(2)}</span>
            <span
              class="text-xs font-normal text-[#6E6E6A] dark:text-[#8A8A86]"
            >
              m/s
            </span>
          </div>
          <div
            class="mt-2 flex items-center justify-between text-[11px] font-mono text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums"
          >
            <span>Max {config.max_speed.toFixed(1)} m/s</span>
          </div>
          <div
            class="mt-2 w-full h-1 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden"
          >
            <div
              class="h-full rounded-full bg-[#1F8A5B] dark:bg-[#22A06B] transition-all duration-150"
              style="width: {linearPct}%;"
            ></div>
          </div>
        </div>

        <!-- Kecepatan Angular -->
        <div
          class="p-3.5 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828] flex flex-col justify-between"
        >
          <span
            class="text-[11px] font-medium text-[#6E6E6A] dark:text-[#8A8A86]"
          >
            Kecepatan Angular
          </span>
          <div
            class="mt-2 font-mono text-2xl font-semibold tracking-tight tabular-nums"
          >
            <span>{speed.angular.toFixed(2)}</span>
            <span
              class="text-xs font-normal text-[#6E6E6A] dark:text-[#8A8A86]"
            >
              rad/s
            </span>
          </div>
          <div
            class="mt-2 flex items-center justify-between text-[11px] font-mono text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums"
          >
            <span>Heading {pose.heading.toFixed(1)}°</span>
          </div>
          <div
            class="mt-2 w-full h-1 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden"
          >
            <div
              class="h-full rounded-full bg-[#141413] dark:bg-[#F2F2F0] transition-all duration-150"
              style="width: {angularPct}%;"
            ></div>
          </div>
        </div>
      </div>

      <!-- Kecepatan Motor (L / R) Card -->
      <div
        class="p-4 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828] space-y-3"
      >
        <div class="flex items-center justify-between">
          <span class="text-xs font-medium text-[#6E6E6A] dark:text-[#8A8A86]">
            Kecepatan Motor (L / R)
          </span>
          <span
            class="font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86]"
          >
            RPM
          </span>
        </div>

        <!-- Left Motor -->
        <div class="space-y-1.5">
          <div class="flex items-baseline justify-between text-xs">
            <span class="text-[#6E6E6A] dark:text-[#8A8A86]">
              Motor Kiri (L)
            </span>
            <span class="font-mono font-semibold tabular-nums">
              {speed.rpm_left}
              <span
                class="text-[10px] font-normal text-[#6E6E6A] dark:text-[#8A8A86]"
              >
                RPM
              </span>
            </span>
          </div>
          <div
            class="w-full h-1.5 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden"
          >
            <div
              class="h-full rounded-full bg-[#141413] dark:bg-[#F2F2F0] transition-all duration-150"
              style="width: {leftRpmPct}%;"
            ></div>
          </div>
        </div>

        <!-- Right Motor -->
        <div class="space-y-1.5">
          <div class="flex items-baseline justify-between text-xs">
            <span class="text-[#6E6E6A] dark:text-[#8A8A86]">
              Motor Kanan (R)
            </span>
            <span class="font-mono font-semibold tabular-nums">
              {speed.rpm_right}
              <span
                class="text-[10px] font-normal text-[#6E6E6A] dark:text-[#8A8A86]"
              >
                RPM
              </span>
            </span>
          </div>
          <div
            class="w-full h-1.5 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden"
          >
            <div
              class="h-full rounded-full bg-[#141413] dark:bg-[#F2F2F0] transition-all duration-150"
              style="width: {rightRpmPct}%;"
            ></div>
          </div>
        </div>
      </div>

      <!-- Kontrol Manual (Joystick / Tombol Web) -->
      <div
        class="p-4 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828]"
      >
        <div class="flex items-center justify-between mb-3">
          <div>
            <h3 class="text-xs font-semibold">Kontrol Manual</h3>
            <p class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86]">
              {#if connStatus !== "ONLINE"}
                Koneksi ke RPi 5 terputus
              {:else if estop}
                Terkunci &middot; E-Stop Aktif
              {:else if mode !== "MANUAL"}
                {mode === "AUTO"
                  ? "Navigasi otonom aktif"
                  : "Mode standby (IDLE)"}
              {:else if manualSource === "JOYSTICK"}
                Sumber: Joystick Rexus Asta GX150 V2
              {:else}
                Perintah aktif: {activeCommand}
              {/if}
            </p>
          </div>
          <span
            class="px-2 py-0.5 rounded-md font-mono text-[10px] font-semibold {connStatus !==
              'ONLINE' || estop
              ? 'bg-[#FCECEB] dark:bg-[#3A1614] text-[#D94336] dark:text-[#F5B5B0]'
              : mode !== 'MANUAL'
                ? 'bg-[#E6E6E2] dark:bg-[#262626] text-[#141413] dark:text-[#F2F2F0]'
                : 'bg-[#EAF6F0] dark:bg-[#132F23] text-[#1F8A5B] dark:text-[#22A06B]'}"
          >
            {#if connStatus !== "ONLINE"}
              OFFLINE
            {:else if estop}
              LOCKED
            {:else if mode !== "MANUAL"}
              {mode}
            {:else if manualSource === "JOYSTICK"}
              JOYSTICK
            {:else}
              WEB READY
            {/if}
          </span>
        </div>

        <!-- Pilihan Sumber Kontrol Manual: Joystick (default) vs Tombol Web -->
        <div
          class="grid grid-cols-2 gap-1 p-1 mb-3.5 rounded-xl bg-[#EAEAE6] dark:bg-[#141414] border border-[#E6E6E2] dark:border-[#262626]"
          role="group"
          aria-label="Sumber Kontrol Manual"
        >
          <button
            type="button"
            onclick={() => setManualSource("JOYSTICK")}
            class="px-2.5 py-1.5 rounded-lg text-[11px] font-mono font-semibold transition-all flex items-center justify-center gap-1.5 {manualSource ===
            'JOYSTICK'
              ? 'bg-white dark:bg-[#262626] text-[#141413] dark:text-[#F2F2F0] shadow-2xs'
              : 'text-[#6E6E6A] dark:text-[#8A8A86] hover:text-[#141413] dark:hover:text-[#F2F2F0]'}"
          >
            <span
              class="w-1.5 h-1.5 rounded-full {joyConnected
                ? 'bg-[#1F8A5B] dark:bg-[#22A06B]'
                : 'bg-[#A1A19D] dark:bg-[#555550]'}"
            ></span>
            Joystick
          </button>
          <button
            type="button"
            onclick={() => setManualSource("WEB")}
            class="px-2.5 py-1.5 rounded-lg text-[11px] font-mono font-semibold transition-all flex items-center justify-center gap-1.5 {manualSource ===
            'WEB'
              ? 'bg-white dark:bg-[#262626] text-[#141413] dark:text-[#F2F2F0] shadow-2xs'
              : 'text-[#6E6E6A] dark:text-[#8A8A86] hover:text-[#141413] dark:hover:text-[#F2F2F0]'}"
          >
            Tombol Web
          </button>
        </div>

        {#if manualSource === "JOYSTICK"}
          <div
            class="rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] p-3.5 text-center space-y-2"
          >
            <div class="flex items-center justify-center gap-2">
              <span
                class="w-2 h-2 rounded-full {joyConnected
                  ? 'bg-[#1F8A5B] dark:bg-[#22A06B] animate-pulse'
                  : 'bg-[#C97A16]'}"
              ></span>
              <span class="font-mono text-[11px] font-semibold">
                {joyConnected
                  ? "Rexus Asta GX150 V2 Terhubung"
                  : "Menunggu Sinyal Joystick (/joy)"}
              </span>
            </div>
            <p
              class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86] leading-relaxed"
            >
              {#if mode === "MANUAL" && !estop}
                Tahan <strong
                  class="font-mono text-[#141413] dark:text-[#F2F2F0]"
                >
                  LB
                </strong>
                + gerakkan
                <strong class="font-mono text-[#141413] dark:text-[#F2F2F0]">
                  Analog Kiri
                </strong>
                untuk mengendalikan robot (<strong
                  class="font-mono text-[#141413] dark:text-[#F2F2F0]"
                >
                  RB
                </strong> untuk Turbo).
              {:else}
                Pindah ke mode <strong
                  class="font-mono text-[#141413] dark:text-[#F2F2F0]"
                >
                  MANUAL
                </strong> untuk mengaktifkan kendali joystick fisik.
              {/if}
            </p>
            <p class="text-[10px] font-mono text-[#6E6E6A] dark:text-[#8A8A86]">
              Tombol D-Pad &amp; keyboard Web dinonaktifkan agar tidak bentrok.
            </p>
          </div>
        {:else}
          <div class="flex justify-center py-1">
            <div class="grid grid-cols-3 gap-2 w-[204px]">
              <div></div>
              <button
                type="button"
                aria-label="Maju"
                disabled={!manualUnlocked}
                onmousedown={() => setDriveCommand("UP")}
                onmouseup={() => setDriveCommand("STOP")}
                onmouseleave={() =>
                  activeCommand === "UP" && setDriveCommand("STOP")}
                ontouchstart={(e) => {
                  e.preventDefault();
                  setDriveCommand("UP");
                }}
                ontouchend={() => setDriveCommand("STOP")}
                class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
              >
                <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
                  <path
                    fill-rule="evenodd"
                    d="M10 3a.75.75 0 01.55.24l3.25 3.5a.75.75 0 11-1.1 1.02L10 4.852 7.3 7.76a.75.75 0 01-1.1-1.02l3.25-3.5A.75.75 0 0110 3z"
                    clip-rule="evenodd"
                  />
                </svg>
                <span
                  class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]"
                >
                  W
                </span>
              </button>
              <div></div>

              <button
                type="button"
                aria-label="Belok Kiri"
                disabled={!manualUnlocked}
                onmousedown={() => setDriveCommand("LEFT")}
                onmouseup={() => setDriveCommand("STOP")}
                onmouseleave={() =>
                  activeCommand === "LEFT" && setDriveCommand("STOP")}
                ontouchstart={(e) => {
                  e.preventDefault();
                  setDriveCommand("LEFT");
                }}
                ontouchend={() => setDriveCommand("STOP")}
                class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
              >
                <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
                  <path
                    fill-rule="evenodd"
                    d="M12.79 5.23a.75.75 0 01-.02 1.06L8.832 10l3.938 3.71a.75.75 0 11-1.04 1.08l-4.5-4.25a.75.75 0 010-1.08l4.5-4.25a.75.75 0 011.06.02z"
                    clip-rule="evenodd"
                  />
                </svg>
                <span
                  class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]"
                >
                  A
                </span>
              </button>

              <button
                type="button"
                aria-label="Stop"
                onclick={() => setDriveCommand("STOP")}
                class="dpad-btn h-12 rounded-xl bg-[#FCECEB] dark:bg-[#3A1614] border border-[#F5C6C2] dark:border-[#632622] hover:bg-[#D94336] hover:text-white text-[#D94336] dark:text-[#F5B5B0] font-mono text-[10px] font-bold tracking-wider flex items-center justify-center transition-all"
              >
                STOP
              </button>

              <button
                type="button"
                aria-label="Belok Kanan"
                disabled={!manualUnlocked}
                onmousedown={() => setDriveCommand("RIGHT")}
                onmouseup={() => setDriveCommand("STOP")}
                onmouseleave={() =>
                  activeCommand === "RIGHT" && setDriveCommand("STOP")}
                ontouchstart={(e) => {
                  e.preventDefault();
                  setDriveCommand("RIGHT");
                }}
                ontouchend={() => setDriveCommand("STOP")}
                class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
              >
                <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
                  <path
                    fill-rule="evenodd"
                    d="M7.21 14.77a.75.75 0 01.02-1.06L11.168 10 7.23 6.29a.75.75 0 111.04-1.08l4.5 4.25a.75.75 0 010 1.08l-4.5 4.25a.75.75 0 01-1.06-.02z"
                    clip-rule="evenodd"
                  />
                </svg>
                <span
                  class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]"
                >
                  D
                </span>
              </button>

              <div></div>
              <button
                type="button"
                aria-label="Mundur"
                disabled={!manualUnlocked}
                onmousedown={() => setDriveCommand("DOWN")}
                onmouseup={() => setDriveCommand("STOP")}
                onmouseleave={() =>
                  activeCommand === "DOWN" && setDriveCommand("STOP")}
                ontouchstart={(e) => {
                  e.preventDefault();
                  setDriveCommand("DOWN");
                }}
                ontouchend={() => setDriveCommand("STOP")}
                class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
              >
                <span
                  class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]"
                >
                  S
                </span>
                <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
                  <path
                    fill-rule="evenodd"
                    d="M10 17a.75.75 0 01-.55-.24l-3.25-3.5a.75.75 0 111.1-1.02L10 15.148l2.7-2.908a.75.75 0 111.1 1.02l-3.25 3.5A.75.75 0 0110 17z"
                    clip-rule="evenodd"
                  />
                </svg>
              </button>
              <div></div>
            </div>
          </div>

          <p
            class="mt-3 text-center text-[10px] font-mono text-[#6E6E6A] dark:text-[#8A8A86]"
          >
            Gunakan tombol panah / WASD &middot; Spasi untuk STOP
          </p>
        {/if}
      </div>
    </div>
  </aside>
</main>

<!-- KONFIGURASI DASAR MODAL -->
{#if showConfig}
  <div
    class="fixed inset-0 z-50 flex items-center justify-center bg-black/50 dark:bg-black/75 backdrop-blur-xs p-4"
  >
    <div
      class="w-full max-w-md rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] shadow-2xl overflow-hidden"
    >
      <div
        class="px-5 py-4 border-b border-[#E6E6E2] dark:border-[#262626] flex items-center justify-between"
      >
        <div>
          <h3 class="text-sm font-semibold">Konfigurasi Dasar</h3>
          <p class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86] mt-0.5">
            Parameter kecepatan, fail-safe &amp; koneksi Raspberry Pi 5
          </p>
        </div>
        <button
          onclick={() => (showConfig = false)}
          type="button"
          aria-label="Tutup"
          class="p-1.5 rounded-lg text-[#6E6E6A] hover:bg-[#F7F7F5] dark:hover:bg-[#1C1C1C] transition-colors"
        >
          <svg
            class="w-4 h-4"
            fill="none"
            viewBox="0 0 24 24"
            stroke="currentColor"
            stroke-width="2"
          >
            <path
              stroke-linecap="round"
              stroke-linejoin="round"
              d="M6 18L18 6M6 6l12 12"
            />
          </svg>
        </button>
      </div>

      <div class="p-5 space-y-3.5 text-xs">
        <div>
          <label
            for="inputMaxSpeed"
            class="block font-medium text-[#141413] dark:text-[#F2F2F0] mb-1.5"
          >
            Batas Kecepatan Maksimal (m/s)
          </label>
          <input
            id="inputMaxSpeed"
            type="number"
            step="0.1"
            min="0.2"
            max="3.0"
            bind:value={draftConfig.max_speed}
            class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none focus:border-[#141413] dark:focus:border-[#F2F2F0]"
          />
        </div>
        <div>
          <label
            for="inputWatchdog"
            class="block font-medium text-[#141413] dark:text-[#F2F2F0] mb-1.5"
          >
            Watchdog Timeout (ms)
          </label>
          <input
            id="inputWatchdog"
            type="number"
            step="50"
            min="100"
            max="5000"
            bind:value={draftConfig.failsafe_timeout_ms}
            class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none focus:border-[#141413] dark:focus:border-[#F2F2F0]"
          />
        </div>
        <div class="grid grid-cols-2 gap-3">
          <div>
            <label
              for="inputNodeIp"
              class="block font-medium text-[#141413] dark:text-[#F2F2F0] mb-1.5"
            >
              RPi 5 IP / Port
            </label>
            <input
              id="inputNodeIp"
              type="text"
              bind:value={draftConfig.node_ip}
              class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none focus:border-[#141413] dark:focus:border-[#F2F2F0]"
            />
          </div>
          <div>
            <label
              for="inputTelemetryRate"
              class="block font-medium text-[#141413] dark:text-[#F2F2F0] mb-1.5"
            >
              Telemetry Rate (Hz)
            </label>
            <input
              id="inputTelemetryRate"
              type="number"
              step="5"
              min="5"
              max="50"
              bind:value={draftConfig.telemetry_hz}
              class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none focus:border-[#141413] dark:focus:border-[#F2F2F0]"
            />
          </div>
        </div>
      </div>

      <div
        class="px-5 py-3.5 bg-[#F7F7F5] dark:bg-[#1C1C1C] border-t border-[#E6E6E2] dark:border-[#262626] flex justify-end gap-2"
      >
        <button
          onclick={() => (showConfig = false)}
          type="button"
          class="px-3.5 py-1.5 rounded-xl border border-[#E6E6E2] dark:border-[#282828] text-xs font-medium hover:bg-white dark:hover:bg-[#242424] transition-colors"
        >
          Batal
        </button>
        <button
          onclick={saveConfig}
          type="button"
          class="px-3.5 py-1.5 rounded-xl bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111] text-xs font-semibold hover:opacity-90 transition-opacity"
        >
          Simpan
        </button>
      </div>
    </div>
  </div>
{/if}
