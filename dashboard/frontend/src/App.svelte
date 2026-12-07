<script>
  import { onMount } from "svelte";
  import MiniMap from "./lib/MiniMap.svelte";
  import UPlotChart from "./lib/UPlotChart.svelte";
  import ConfigModal from "./components/ConfigModal.svelte";
  import EstopBanner from "./components/EstopBanner.svelte";
  import EventLogPanel from "./components/EventLogPanel.svelte";
  import HeaderBar from "./components/HeaderBar.svelte";
  import ManualControlPanel from "./components/ManualControlPanel.svelte";
  import TelemetryPanel from "./components/TelemetryPanel.svelte";
  import WaypointPanel from "./components/WaypointPanel.svelte";
  import { createAgvStore } from "./stores/agv.svelte.js";

  const agv = createAgvStore();

  onMount(() => agv.mount());
</script>

<HeaderBar
  connStatus={agv.connStatus}
  latencyMs={agv.latencyMs}
  failsafeTimeoutMs={agv.config.failsafe_timeout_ms}
  failsafeTriggered={agv.failsafeTriggered}
  failsafeAlert={agv.failsafeAlert}
  mode={agv.mode}
  theme={agv.theme}
  estop={agv.estop}
  onSetMode={agv.setMode}
  onToggleTheme={agv.toggleTheme}
  onOpenConfig={() => (agv.showConfig = true)}
  onToggleEstop={agv.toggleEstop}
/>

<EstopBanner active={agv.estop} />

<main
  class="flex-1 max-w-[1640px] w-full mx-auto px-4 sm:px-6 py-4 grid grid-cols-1 xl:grid-cols-12 gap-4 items-start"
>
  <section
    class="space-y-4 transition-all duration-200 {agv.mapExpanded
      ? 'xl:col-span-12'
      : 'xl:col-span-8'}"
  >
    <MiniMap
      pose={agv.pose}
      waypoints={agv.waypoints}
      estop={agv.estop}
      darkMode={agv.theme === "dark"}
      expanded={agv.mapExpanded}
      selectable={agv.autoWaypointUnlocked}
      onToggleExpand={() => (agv.mapExpanded = !agv.mapExpanded)}
      onSelectWaypoint={agv.selectWaypoint}
    />

    <div class="grid grid-cols-1 md:grid-cols-2 gap-4">
      <WaypointPanel
        waypoints={agv.waypoints}
        pose={agv.pose}
        missionState={agv.missionState}
        unlocked={agv.autoWaypointUnlocked}
        onSelectWaypoint={agv.selectWaypoint}
      />
      <EventLogPanel logs={agv.logs} />
    </div>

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
          {agv.chartData[0].length} sampel
        </span>
      </div>
      <UPlotChart data={agv.chartData} darkMode={agv.theme === "dark"} />
    </div>
  </section>

  <aside class="space-y-4 {agv.mapExpanded ? 'xl:col-span-12' : 'xl:col-span-4'}">
    <div
      class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 space-y-4 transition-colors"
    >
      <TelemetryPanel
        speed={agv.speed}
        pose={agv.pose}
        maxSpeed={agv.config.max_speed}
        telemetryHz={agv.config.telemetry_hz}
      />
      <ManualControlPanel
        connStatus={agv.connStatus}
        estop={agv.estop}
        mode={agv.mode}
        manualSource={agv.manualSource}
        joyConnected={agv.joyConnected}
        activeCommand={agv.activeCommand}
        manualUnlocked={agv.manualUnlocked}
        onSetManualSource={agv.setManualSource}
        onDriveCommand={agv.setDriveCommand}
      />
    </div>
  </aside>
</main>

<ConfigModal
  open={agv.showConfig}
  config={agv.config}
  onClose={() => (agv.showConfig = false)}
  onSave={agv.saveConfig}
/>
