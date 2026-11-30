<script>
  import { onMount, onDestroy } from "svelte";
  import { createAgvSocket } from "./lib/ws.js";
  // import UPlotChart from "./lib/UPlotChart.svelte";
  import MiniMap from "./lib/MiniMap.svelte";

  const MAX_POINTS = 100;

  let connStatus = $state("OFFLINE"); // ONLINE | CONNECTING | OFFLINE
  let latencyMs = $state(null);

  let mode = $state("IDLE"); // IDLE | MANUAL | AUTO
  let estop = $state(false);
  let rosActive = $state(false);
  let missionState = $state("IDLE");
  let failsafeTriggered = $state(false);
  let activeCommand = $state("STOP");
  let theme = $state("dark");

  let speed = $state({ linear: 0, angular: 0, rpm_left: 0, rpm_right: 0 });
  let pose = $state({ x: 2.2, y: 5.0, heading: 270, active_waypoint: "CP2" });
  let rpi = $state({ temp: 0, cpu: 0 });

  let waypoints = $state([
    { id: "CP1", name: "Start / Home", x: 2.2, y: 5.0, status: "DONE" },
    { id: "CP2", name: "T-Junction Kiri", x: 2.2, y: 3.0, status: "ACTIVE" },
    { id: "CP3", name: "T-Junction Kanan", x: 7.8, y: 3.0, status: "PENDING" },
    { id: "CP20", name: "Ujung Atas Kanan", x: 7.8, y: 5.0, status: "PENDING" },
    { id: "CP5", name: "Bawah Kiri", x: 2.2, y: 1.0, status: "PENDING" },
    { id: "CP30", name: "Bawah Kanan", x: 7.8, y: 1.0, status: "PENDING" },
  ]);

  // Konfigurasi Dasar
  let showConfig = $state(false);
  let config = $state({
    max_speed: 0.3,
    failsafe_timeout_ms: 800,
    telemetry_hz: 10,
    node_ip: "192.168.1.50:8000",
  });
  let draftConfig = $state({
    max_speed: 0.3,
    failsafe_timeout_ms: 800,
    telemetry_hz: 10,
    node_ip: "192.168.1.50:8000",
  });

  // Buffer data untuk uPlot: [timestamps, linear_speed, avg_rpm]
  let chartData = $state([[], [], []]);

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

  let manualUnlocked = $derived(
    connStatus === "ONLINE" && !estop && mode === "MANUAL",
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

  function appendChartPoint(ts, linear, avgRpm) {
    const nextTs = [...chartData[0], ts].slice(-MAX_POINTS);
    const nextLin = [...chartData[1], linear].slice(-MAX_POINTS);
    const nextRpm = [...chartData[2], avgRpm].slice(-MAX_POINTS);
    chartData = [nextTs, nextLin, nextRpm];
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

  function selectWaypoint(wpId) {
    waypoints = waypoints.map((w) => {
      if (w.id === wpId) return { ...w, status: "ACTIVE" };
      if (w.status === "ACTIVE") return { ...w, status: "PENDING" };
      return w;
    });
    pose = { ...pose, active_waypoint: wpId };
    socket?.send({ type: "set_waypoint", waypoint_id: wpId });
  }

  function openConfigModal() {
    draftConfig = { ...config };
    showConfig = true;
  }

  function saveConfig() {
    config.node_ip = draftConfig.node_ip;
    socket?.send({
      type: "update_config",
      max_speed: Number(draftConfig.max_speed),
      failsafe_timeout_ms: Number(draftConfig.failsafe_timeout_ms),
      telemetry_hz: Number(draftConfig.telemetry_hz),
    });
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
      ["w", "s", "a", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(key)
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

  function handleWindowBlur() {
    if (pressedKeys.size > 0) {
      pressedKeys.clear();
      setDriveCommand("STOP");
    }
  }

  function toggleTheme() {
    theme = theme === "dark" ? "light" : "dark";
    document.documentElement.setAttribute("data-theme", theme);
    localStorage.setItem("agv_theme", theme);
  }

  onMount(() => {
    const savedTheme = localStorage.getItem("agv_theme") || "dark";
    theme = savedTheme;
    document.documentElement.setAttribute("data-theme", savedTheme);

    window.addEventListener("keydown", handleKeyDown);
    window.addEventListener("keyup", handleKeyUp);
    window.addEventListener("blur", handleWindowBlur);

    socket = createAgvSocket({
      onStatus: (s) => (connStatus = s),
      onLatency: (ms) => (latencyMs = ms),
      onLog: (entry) => pushLog(entry),
      onTelemetry: (t) => {
        mode = t.mode;
        estop = t.estop;
        rosActive = Boolean(t.ros_active);
        missionState = t.mission_state || "IDLE";
        failsafeTriggered = t.failsafe_triggered;
        speed = t.speed;
        pose = t.pose;
        rpi = t.rpi;
        if (t.pose?.active_waypoint) {
          waypoints = waypoints.map((w) => {
            if (w.id === t.pose.active_waypoint) return { ...w, status: "ACTIVE" };
            if (w.status === "ACTIVE") return { ...w, status: "PENDING" };
            return w;
          });
        }
        if (t.config && !showConfig) {
          config = { ...config, ...t.config };
        }
        const avgRpm =
          Math.round(((t.speed.rpm_left + t.speed.rpm_right) / 2) * 10) / 10;
        appendChartPoint(t.ts, t.speed.linear, avgRpm);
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

<div class="min-h-screen bg-[#11100F] text-white flex flex-col">
  <!-- 1. TOP HEADER BAR -->
  <header
    class="sticky top-0 z-30 bg-[#11100F]/95 backdrop-blur-md border-b border-[#2F2E2C]"
  >
    <div
      class="max-w-[1680px] mx-auto px-4 sm:px-6 py-3 flex flex-wrap items-center justify-between gap-3"
    >
      <!-- Left: Brand Title + Status Koneksi & Heartbeat + Fail-safe Timeout -->
      <div class="flex flex-wrap items-center gap-3 sm:gap-4">
        <div class="flex items-center gap-2.5">
          <div>
            <h1
              class="text-base sm:text-lg font-bold tracking-tight text-white leading-tight"
            >
              AGV Control &amp; Telemetry
            </h1>
          </div>
        </div>

        <div class="hidden md:block h-5 w-[1px] bg-[#2F2E2C]"></div>

        <!-- Status Koneksi & Heartbeat -->
        <div
          title="Status koneksi WebSocket Laptop ↔ RPi 5"
          class="inline-flex items-center gap-2 px-3 py-1 rounded-full bg-[#201F1E] border border-[#2F2E2C] text-[11px] font-mono"
        >
          <span
            class="w-2 h-2 rounded-full {connStatus === 'ONLINE'
              ? 'bg-emerald-400 animate-pulse'
              : connStatus === 'CONNECTING'
                ? 'bg-amber-400 animate-pulse'
                : 'bg-red-500'}"
          ></span>
          <span class="font-semibold text-white">{connStatus}</span>
          <span class="text-stone-500">|</span>
          <span class="text-[#D7D1B0] tabular-nums">
            {latencyMs !== null ? `${latencyMs} ms` : "-- ms"}
          </span>
          <span class="text-stone-500">|</span>
          <span class="text-stone-400">{rosActive ? "ROS2" : "SIM"}</span>
        </div>

        <!-- Fail-safe Timeout Pill Badge -->
        <div
          class="inline-flex items-center gap-1.5 px-3 py-1 rounded-full border text-[11px] font-mono font-medium {failsafeTriggered
            ? 'bg-amber-500/10 border-amber-500/30 text-amber-300'
            : 'bg-[#201F1E] border-[#2F2E2C] text-stone-300'}"
        >
          <span
            class="w-1.5 h-1.5 rounded-full {failsafeTriggered
              ? 'bg-amber-400'
              : 'bg-emerald-400'}"
          ></span>
          <span>
            Watchdog: <strong>{config.failsafe_timeout_ms}</strong> ms
          </span>
          <span class="opacity-50">&middot;</span>
          <span>{failsafeTriggered ? "TRIGGERED" : "OK"}</span>
        </div>
      </div>

      <!-- Right: Mode Operasi + Konfigurasi Dasar + Tombol Emergency Stop -->
      <div class="flex flex-wrap items-center gap-2.5">
        <!-- Mode Operasi Segmented Selector -->
        <div
          class="inline-flex p-1 rounded-full bg-[#201F1E] border border-[#2F2E2C]"
          role="group"
          aria-label="Mode Operasi"
        >
          {#each ["IDLE", "MANUAL", "AUTO"] as m}
            <button
              type="button"
              onclick={() => setMode(m)}
              class="px-3.5 py-1 rounded-full text-xs font-mono transition-all {mode ===
              m
                ? 'font-bold bg-[#D7D1B0] text-[#11100F]'
                : 'font-medium text-stone-400 hover:text-white'}"
            >
              {m}
            </button>
          {/each}
        </div>

        <!-- Theme Toggle (Light / Dark) -->
        <button
          onclick={toggleTheme}
          type="button"
          title={theme === "dark"
            ? "Ganti ke Light Mode"
            : "Ganti ke Dark Mode"}
          aria-label="Toggle Light/Dark Theme"
          class="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-full bg-[#201F1E] hover:bg-[#2F2E2C] border border-[#2F2E2C] text-xs font-medium text-stone-200 transition-colors"
        >
          {#if theme === "dark"}
            <!-- Sun Icon -->
            <svg
              class="w-3.5 h-3.5 text-[#D7D1B0]"
              fill="none"
              viewBox="0 0 24 24"
              stroke="currentColor"
              stroke-width="2"
            >
              <path
                stroke-linecap="round"
                stroke-linejoin="round"
                d="M12 3v1m0 16v1m9-9h-1M4 12H3m15.364 6.364l-.707-.707M6.343 6.343l-.707-.707m12.728 0l-.707.707M6.343 17.657l-.707.707M16 12a4 4 0 11-8 0 4 4 0 018 0z"
              />
            </svg>
            <span class="hidden sm:inline">Light</span>
          {:else}
            <!-- Moon Icon -->
            <svg
              class="w-3.5 h-3.5 text-[#D7D1B0]"
              fill="none"
              viewBox="0 0 24 24"
              stroke="currentColor"
              stroke-width="2"
            >
              <path
                stroke-linecap="round"
                stroke-linejoin="round"
                d="M20.354 15.354A9 9 0 018.646 3.646 9.003 9.003 0 0012 21a9.003 9.003 0 008.354-5.646z"
              />
            </svg>
            <span class="hidden sm:inline">Dark</span>
          {/if}
        </button>

        <!-- Konfigurasi Dasar Button -->
        <button
          onclick={openConfigModal}
          type="button"
          class="inline-flex items-center gap-1.5 px-3.5 py-1.5 rounded-full bg-[#201F1E] hover:bg-[#2F2E2C] border border-[#2F2E2C] text-xs font-medium text-stone-200 transition-colors"
        >
          <svg
            class="w-3.5 h-3.5 text-[#D7D1B0]"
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
          <span>Konfigurasi Dasar</span>
        </button>

        <!-- Tombol Emergency Stop (E-Stop) -->
        <button
          onclick={toggleEstop}
          type="button"
          class="inline-flex items-center gap-2 px-4 py-1.5 rounded-full font-mono text-xs font-bold tracking-wide transition-all {estop
            ? 'bg-[#D7D1B0] hover:bg-[#e5dfc0] text-[#11100F]'
            : 'bg-red-600 hover:bg-red-500 text-white shadow-lg shadow-red-600/20'}"
        >
          <svg
            class="w-3.5 h-3.5"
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
          <span>{estop ? "RELEASE E-STOP" : "E-STOP"}</span>
        </button>
      </div>
    </div>
  </header>

  <!-- EMERGENCY STOP WARNING BANNER -->
  {#if estop}
    <div class="max-w-[1680px] w-full mx-auto px-4 sm:px-6 pt-4">
      <div
        class="flex flex-wrap items-center justify-between gap-2 px-4 py-2.5 rounded-2xl bg-red-500/10 border border-red-500/30 text-red-200 text-xs"
      >
        <div class="flex items-center gap-2.5">
          <span class="w-2 h-2 rounded-full bg-red-500 animate-ping"></span>
          <span>
            <strong class="font-mono text-red-400">EMERGENCY STOP AKTIF</strong>
            — Semua aktuator motor terkunci pada 0 RPM. Tekan
            <strong class="font-mono text-[#D7D1B0]">"RELEASE E-STOP"</strong> untuk
            melanjutkan.
          </span>
        </div>
        <span
          class="font-mono text-[10px] uppercase tracking-wider text-red-400"
        >
          Fail-safe Interlock
        </span>
      </div>
    </div>
  {/if}

  <!-- MAIN WORKSPACE: LEFT TELEMETRY & LOGS (4 cols) | RIGHT HERO MINI-MAP & WAYPOINTS (8 cols) -->
  <main
    class="flex-1 max-w-[1680px] w-full mx-auto px-4 sm:px-6 py-4 grid grid-cols-1 lg:grid-cols-12 gap-4 items-start"
  >
    <!-- 2. LEFT COLUMN (4 of 12 cols) -->
    <aside class="lg:col-span-4 space-y-4">
      <!-- DATA SENSOR & AKTUATOR + KONTROL MANUAL -->
      <div class="rounded-2xl bg-[#201F1E] border border-[#2F2E2C] p-5">
        <div class="flex items-center justify-between mb-4">
          <div>
            <h2 class="text-base font-semibold tracking-tight text-white">
              Data Sensor &amp; Aktuator
            </h2>
            <p class="text-[11px] text-stone-400">
              Kecepatan linear, angular &amp; RPM motor penggerak
            </p>
          </div>
          <span class="font-mono text-[11px] text-[#D7D1B0] tabular-nums">
            {config.telemetry_hz} Hz
          </span>
        </div>

        <!-- Linear & Angular Velocity with Bar Gauges -->
        <div class="space-y-3.5 mb-5">
          <!-- Linear Velocity -->
          <div class="p-3.5 rounded-xl bg-[#161514] border border-[#2F2E2C]">
            <div class="flex items-baseline justify-between mb-1.5">
              <span class="text-xs text-stone-400">Kecepatan Linear</span>
              <span class="font-mono text-[11px] text-stone-500 tabular-nums">
                Max {config.max_speed.toFixed(1)} m/s
              </span>
            </div>
            <div class="flex items-baseline justify-between mb-2">
              <div
                class="font-mono text-2xl font-bold text-[#D7D1B0] tabular-nums"
              >
                <span>{speed.linear.toFixed(2)}</span>
                <span class="text-xs font-normal text-stone-400">m/s</span>
              </div>
              <span class="font-mono text-xs text-stone-300 tabular-nums">
                Angular: <strong class="text-white">
                  {speed.angular.toFixed(2)}
                </strong> rad/s
              </span>
            </div>
            <div class="w-full h-1.5 rounded-full bg-[#11100F] overflow-hidden">
              <div
                class="h-full rounded-full bg-[#D7D1B0] transition-all duration-150"
                style="width: {linearPct}%;"
              ></div>
            </div>
          </div>

          <!-- Left & Right Motor RPM with Bar Gauges -->
          <div class="grid grid-cols-2 gap-3">
            <div class="p-3.5 rounded-xl bg-[#161514] border border-[#2F2E2C]">
              <div
                class="flex items-center justify-between text-[11px] text-stone-400 mb-1"
              >
                <span>Motor Kiri (L)</span>
                <span class="font-mono text-[10px] text-stone-500">M1</span>
              </div>
              <div
                class="font-mono text-xl font-bold text-white tabular-nums mb-2"
              >
                <span>{speed.rpm_left}</span>
                <span class="text-[11px] font-normal text-stone-400">RPM</span>
              </div>
              <div
                class="w-full h-1.5 rounded-full bg-[#11100F] overflow-hidden"
              >
                <div
                  class="h-full rounded-full bg-[#D7D1B0] transition-all duration-150"
                  style="width: {leftRpmPct}%;"
                ></div>
              </div>
            </div>

            <div class="p-3.5 rounded-xl bg-[#161514] border border-[#2F2E2C]">
              <div
                class="flex items-center justify-between text-[11px] text-stone-400 mb-1"
              >
                <span>Motor Kanan (R)</span>
                <span class="font-mono text-[10px] text-stone-500">M2</span>
              </div>
              <div
                class="font-mono text-xl font-bold text-white tabular-nums mb-2"
              >
                <span>{speed.rpm_right}</span>
                <span class="text-[11px] font-normal text-stone-400">RPM</span>
              </div>
              <div
                class="w-full h-1.5 rounded-full bg-[#11100F] overflow-hidden"
              >
                <div
                  class="h-full rounded-full bg-[#D7D1B0] transition-all duration-150"
                  style="width: {rightRpmPct}%;"
                ></div>
              </div>
            </div>
          </div>
        </div>

        <!-- Compact Manual Control D-Pad -->
        <div class="pt-4 border-t border-[#2F2E2C]">
          <div class="flex items-center justify-between mb-3">
            <div>
              <h3 class="text-xs font-semibold text-white">
                Kontrol Manual (D-Pad / WASD)
              </h3>
              <p class="text-[11px] text-stone-400">
                Status: {manualUnlocked ? activeCommand : "Terkunci"}
              </p>
            </div>
            <span
              class="px-2.5 py-0.5 rounded-full border font-mono text-[10px] {estop
                ? 'bg-red-500/15 border-red-500/30 text-red-300'
                : manualUnlocked
                  ? 'bg-emerald-500/15 border-emerald-500/30 text-emerald-300'
                  : 'bg-[#161514] border-[#2F2E2C] text-stone-400'}"
            >
              {estop
                ? "E-Stop Aktif"
                : manualUnlocked
                  ? "Siap"
                  : `Mode ${mode}`}
            </span>
          </div>

          <div class="flex justify-center py-1">
            <div class="grid grid-cols-3 gap-2 w-[198px]">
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
                class="dpad-btn h-12 rounded-xl bg-[#11100F] border border-[#2F2E2C] hover:border-[#D7D1B0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center text-white transition-all"
              >
                <svg
                  class="w-4 h-4 text-[#D7D1B0]"
                  fill="currentColor"
                  viewBox="0 0 20 20"
                >
                  <path
                    fill-rule="evenodd"
                    d="M10 3a.75.75 0 01.55.24l3.25 3.5a.75.75 0 11-1.1 1.02L10 4.852 7.3 7.76a.75.75 0 01-1.1-1.02l3.25-3.5A.75.75 0 0110 3z"
                    clip-rule="evenodd"
                  />
                </svg>
                <span class="font-mono text-[9px] text-stone-500">W</span>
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
                class="dpad-btn h-12 rounded-xl bg-[#11100F] border border-[#2F2E2C] hover:border-[#D7D1B0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center text-white transition-all"
              >
                <svg
                  class="w-4 h-4 text-[#D7D1B0]"
                  fill="currentColor"
                  viewBox="0 0 20 20"
                >
                  <path
                    fill-rule="evenodd"
                    d="M12.79 5.23a.75.75 0 01-.02 1.06L8.832 10l3.938 3.71a.75.75 0 11-1.04 1.08l-4.5-4.25a.75.75 0 010-1.08l4.5-4.25a.75.75 0 011.06.02z"
                    clip-rule="evenodd"
                  />
                </svg>
                <span class="font-mono text-[9px] text-stone-500">A</span>
              </button>

              <button
                type="button"
                aria-label="Stop"
                onclick={() => setDriveCommand("STOP")}
                class="dpad-btn h-12 rounded-xl bg-red-500/15 border border-red-500/40 hover:bg-red-500/25 text-red-300 font-mono text-[10px] font-bold tracking-wider flex items-center justify-center transition-all"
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
                class="dpad-btn h-12 rounded-xl bg-[#11100F] border border-[#2F2E2C] hover:border-[#D7D1B0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center text-white transition-all"
              >
                <svg
                  class="w-4 h-4 text-[#D7D1B0]"
                  fill="currentColor"
                  viewBox="0 0 20 20"
                >
                  <path
                    fill-rule="evenodd"
                    d="M7.21 14.77a.75.75 0 01.02-1.06L11.168 10 7.23 6.29a.75.75 0 111.04-1.08l4.5 4.25a.75.75 0 010 1.08l-4.5 4.25a.75.75 0 01-1.06-.02z"
                    clip-rule="evenodd"
                  />
                </svg>
                <span class="font-mono text-[9px] text-stone-500">D</span>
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
                class="dpad-btn h-12 rounded-xl bg-[#11100F] border border-[#2F2E2C] hover:border-[#D7D1B0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center text-white transition-all"
              >
                <span class="font-mono text-[9px] text-stone-500">S</span>
                <svg
                  class="w-4 h-4 text-[#D7D1B0]"
                  fill="currentColor"
                  viewBox="0 0 20 20"
                >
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
        </div>
      </div>

      <!-- LIVE EVENT / ERROR LOG -->
      <div
        class="rounded-2xl bg-[#201F1E] border border-[#2F2E2C] p-5 flex flex-col"
      >
        <div class="flex flex-wrap items-center justify-between gap-2 mb-3">
          <h2 class="text-base font-semibold tracking-tight text-white">
            Live Event &amp; Error Log
          </h2>
          <div
            class="flex items-center gap-1"
            role="group"
            aria-label="Filter Log"
          >
            {#each ["ALL", "INFO", "WARN", "ERROR"] as lvl}
              <button
                type="button"
                onclick={() => (logFilter = lvl)}
                class="px-2.5 py-1 rounded-full text-[10px] font-mono transition-colors {logFilter ===
                lvl
                  ? 'font-bold bg-[#D7D1B0] text-[#11100F]'
                  : 'font-medium bg-[#161514] text-stone-400 hover:text-white border border-[#2F2E2C]'}"
              >
                {lvl}
              </button>
            {/each}
          </div>
        </div>

        <div
          class="space-y-2 max-h-[235px] overflow-y-auto pr-1 font-mono text-xs"
        >
          {#if filteredLogs.length === 0}
            <div class="py-6 text-center text-stone-500 text-xs">
              Tidak ada log untuk filter [{logFilter}]
            </div>
          {:else}
            {#each filteredLogs as entry}
              <div
                class="p-3 rounded-xl bg-[#161514] border border-[#2F2E2C] space-y-1"
              >
                <div class="flex items-center justify-between">
                  <span
                    class="px-2 py-0.5 rounded-full border text-[10px] font-bold {entry.level ===
                    'ERROR'
                      ? 'bg-red-500/15 text-red-300 border-red-500/30'
                      : entry.level === 'WARN'
                        ? 'bg-amber-500/15 text-amber-300 border-amber-500/30'
                        : 'bg-[#D7D1B0]/15 text-[#D7D1B0] border-[#D7D1B0]/30'}"
                  >
                    {entry.level}
                  </span>
                  <span class="text-[11px] text-stone-400 tabular-nums">
                    {formatTime(entry.ts)}
                  </span>
                </div>
                <p class="text-stone-200 leading-relaxed">{entry.message}</p>
              </div>
            {/each}
          {/if}
        </div>
      </div>
    </aside>

    <!-- 3. RIGHT HERO SECTION (8 of 12 cols): MINI-MAP & STATUS WAYPOINT -->
    <section class="lg:col-span-8 space-y-4">
      <MiniMap {pose} {waypoints} onSelectWaypoint={selectWaypoint} />

      <!-- STATUS WAYPOINT TABLE -->
      <div class="rounded-2xl bg-[#201F1E] border border-[#2F2E2C] p-5">
        <div class="flex flex-wrap items-center justify-between gap-2 mb-3.5">
          <div>
            <h2 class="text-base font-semibold tracking-tight text-white">
              Status Waypoint
            </h2>
            <p class="text-[11px] text-stone-400">
              Klik baris waypoint untuk mengatur target navigasi AGV
            </p>
          </div>
          <div class="flex items-center gap-2">
            <span
              class="px-3 py-1 rounded-full border border-[#2F2E2C] bg-[#161514] text-stone-300 font-mono text-xs"
            >
              Mission: {missionState}
            </span>
            <span
              class="px-3 py-1 rounded-full bg-[#D7D1B0] text-[#11100F] font-mono text-xs font-bold"
            >
              Target: {pose.active_waypoint}
            </span>
          </div>
        </div>

        <div class="overflow-x-auto">
          <table class="w-full text-left border-collapse">
            <thead>
              <tr
                class="border-b border-[#2F2E2C] text-[11px] font-mono uppercase tracking-wider text-stone-400"
              >
                <th class="py-2.5 px-3 font-medium">Waypoint</th>
                <th class="py-2.5 px-3 font-medium">Lokasi / Stasiun</th>
                <th class="py-2.5 px-3 font-medium">Koordinat</th>
                <th class="py-2.5 px-3 font-medium">Jarak</th>
                <th class="py-2.5 px-3 font-medium text-right">Status</th>
              </tr>
            </thead>
            <tbody class="divide-y divide-[#2F2E2C]/60 text-xs">
              {#each waypoints as wp}
                {@const dist = Math.hypot(wp.x - pose.x, wp.y - pose.y).toFixed(
                  2,
                )}
                {@const isTarget = wp.id === pose.active_waypoint}
                <tr
                  onclick={() => selectWaypoint(wp.id)}
                  class="cursor-pointer transition-colors {isTarget
                    ? 'bg-[#D7D1B0]/10 hover:bg-[#D7D1B0]/15'
                    : 'hover:bg-[#161514]'}"
                >
                  <td class="py-2.5 px-3 font-mono font-bold text-white">
                    {wp.id}
                  </td>
                  <td class="py-2.5 px-3 text-stone-200">{wp.name}</td>
                  <td class="py-2.5 px-3 font-mono text-stone-400 tabular-nums">
                    ({wp.x.toFixed(1)}m, {wp.y.toFixed(1)}m)
                  </td>
                  <td class="py-2.5 px-3 font-mono text-[#D7D1B0] tabular-nums">
                    {dist} m
                  </td>
                  <td class="py-2.5 px-3 text-right">
                    <span
                      class="inline-block px-2.5 py-0.5 rounded-full font-mono text-[10px] font-bold {wp.status ===
                      'DONE'
                        ? 'bg-emerald-500/15 text-emerald-300 border border-emerald-500/30'
                        : wp.status === 'ACTIVE'
                          ? 'bg-[#D7D1B0] text-[#11100F]'
                          : 'bg-[#161514] text-stone-400 border border-[#2F2E2C]'}"
                    >
                      {wp.status}
                    </span>
                  </td>
                </tr>
              {/each}
            </tbody>
          </table>
        </div>
      </div>
    </section>
  </main>

  <!-- KONFIGURASI DASAR MODAL -->
  {#if showConfig}
    <div
      class="fixed inset-0 z-50 flex items-center justify-center bg-black/75 backdrop-blur-xs p-4"
    >
      <div
        class="w-full max-w-md rounded-2xl bg-[#201F1E] border border-[#2F2E2C] shadow-2xl overflow-hidden"
      >
        <div
          class="px-6 py-4 border-b border-[#2F2E2C] flex items-center justify-between"
        >
          <div>
            <h3 class="text-base font-semibold text-white">
              Konfigurasi Dasar AGV
            </h3>
            <p class="text-xs text-stone-400 mt-0.5">
              Parameter kinematika, fail-safe &amp; koneksi RPi 5
            </p>
          </div>
          <button
            onclick={() => (showConfig = false)}
            type="button"
            aria-label="Tutup"
            class="p-1.5 rounded-full text-stone-400 hover:text-white hover:bg-[#2F2E2C] transition-colors"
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

        <div class="p-6 space-y-4 text-xs">
          <div>
            <label
              for="inputMaxSpeed"
              class="block font-medium text-stone-300 mb-1.5"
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
              class="w-full px-3.5 py-2.5 rounded-xl bg-[#11100F] border border-[#2F2E2C] font-mono text-white focus:outline-none focus:border-[#D7D1B0]"
            />
          </div>
          <div>
            <label
              for="inputWatchdog"
              class="block font-medium text-stone-300 mb-1.5"
            >
              Fail-safe Watchdog Timeout (ms)
            </label>
            <input
              id="inputWatchdog"
              type="number"
              step="50"
              min="100"
              max="5000"
              bind:value={draftConfig.failsafe_timeout_ms}
              class="w-full px-3.5 py-2.5 rounded-xl bg-[#11100F] border border-[#2F2E2C] font-mono text-white focus:outline-none focus:border-[#D7D1B0]"
            />
          </div>
          <div class="grid grid-cols-2 gap-3">
            <div>
              <label
                for="inputNodeIp"
                class="block font-medium text-stone-300 mb-1.5"
              >
                RPi 5 Node IP / Port
              </label>
              <input
                id="inputNodeIp"
                type="text"
                bind:value={draftConfig.node_ip}
                class="w-full px-3.5 py-2.5 rounded-xl bg-[#11100F] border border-[#2F2E2C] font-mono text-white focus:outline-none focus:border-[#D7D1B0]"
              />
            </div>
            <div>
              <label
                for="inputTelemetryRate"
                class="block font-medium text-stone-300 mb-1.5"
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
                class="w-full px-3.5 py-2.5 rounded-xl bg-[#11100F] border border-[#2F2E2C] font-mono text-white focus:outline-none focus:border-[#D7D1B0]"
              />
            </div>
          </div>
        </div>

        <div
          class="px-6 py-4 bg-[#161514] border-t border-[#2F2E2C] flex justify-end gap-2.5"
        >
          <button
            onclick={() => (showConfig = false)}
            type="button"
            class="px-4 py-2 rounded-full border border-[#2F2E2C] text-xs font-medium text-stone-300 hover:bg-[#2F2E2C] transition-colors"
          >
            Batal
          </button>
          <button
            onclick={saveConfig}
            type="button"
            class="px-4 py-2 rounded-full bg-[#D7D1B0] hover:bg-[#e5dfc0] text-[#11100F] text-xs font-bold transition-colors"
          >
            Simpan Parameter
          </button>
        </div>
      </div>
    </div>
  {/if}
</div>
