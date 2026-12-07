<script>
  let { speed, pose, maxSpeed, telemetryHz } = $props();

  let linearPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.linear) / Math.max(0.1, maxSpeed)) * 100)),
  );
  let angularPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.angular) / 1.5) * 100)),
  );
  let leftRpmPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.rpm_left) / 180) * 100)),
  );
  let rightRpmPct = $derived(
    Math.min(100, Math.round((Math.abs(speed.rpm_right) / 180) * 100)),
  );
</script>

<div class="space-y-4">
  <div class="flex items-center justify-between">
    <h2 class="text-sm font-semibold tracking-tight">Telemetri &amp; Kendali</h2>
    <span class="font-mono text-[11px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums">
      {telemetryHz} Hz
    </span>
  </div>

  <div class="grid grid-cols-2 gap-3">
    <div
      class="p-3.5 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828] flex flex-col justify-between"
    >
      <span class="text-[11px] font-medium text-[#6E6E6A] dark:text-[#8A8A86]">
        Kecepatan Linear
      </span>
      <div class="mt-2 font-mono text-2xl font-semibold tracking-tight tabular-nums">
        <span>{speed.linear.toFixed(2)}</span>
        <span class="text-xs font-normal text-[#6E6E6A] dark:text-[#8A8A86]"> m/s</span>
      </div>
      <div class="mt-2 text-[11px] font-mono text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums">
        Max {maxSpeed.toFixed(1)} m/s
      </div>
      <div class="mt-2 w-full h-1 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden">
        <div
          class="h-full rounded-full bg-[#1F8A5B] dark:bg-[#22A06B] transition-all duration-150"
          style="width: {linearPct}%;"
        ></div>
      </div>
    </div>

    <div
      class="p-3.5 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828] flex flex-col justify-between"
    >
      <span class="text-[11px] font-medium text-[#6E6E6A] dark:text-[#8A8A86]">
        Kecepatan Angular
      </span>
      <div class="mt-2 font-mono text-2xl font-semibold tracking-tight tabular-nums">
        <span>{speed.angular.toFixed(2)}</span>
        <span class="text-xs font-normal text-[#6E6E6A] dark:text-[#8A8A86]"> rad/s</span>
      </div>
      <div class="mt-2 text-[11px] font-mono text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums">
        Heading {pose.heading.toFixed(1)}°
      </div>
      <div class="mt-2 w-full h-1 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden">
        <div
          class="h-full rounded-full bg-[#141413] dark:bg-[#F2F2F0] transition-all duration-150"
          style="width: {angularPct}%;"
        ></div>
      </div>
    </div>
  </div>

  <div
    class="p-4 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/80 dark:border-[#282828] space-y-3"
  >
    <div class="flex items-center justify-between">
      <span class="text-xs font-medium text-[#6E6E6A] dark:text-[#8A8A86]">
        Kecepatan Motor (L / R)
      </span>
      <span class="font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86]">RPM</span>
    </div>

    {#each [
      { label: "Motor Kiri (L)", value: speed.rpm_left, pct: leftRpmPct },
      { label: "Motor Kanan (R)", value: speed.rpm_right, pct: rightRpmPct },
    ] as motor}
      <div class="space-y-1.5">
        <div class="flex items-baseline justify-between text-xs">
          <span class="text-[#6E6E6A] dark:text-[#8A8A86]">{motor.label}</span>
          <span class="font-mono font-semibold tabular-nums">
            {motor.value}
            <span class="text-[10px] font-normal text-[#6E6E6A] dark:text-[#8A8A86]">RPM</span>
          </span>
        </div>
        <div class="w-full h-1.5 rounded-full bg-[#E6E6E2] dark:bg-[#2A2A2A] overflow-hidden">
          <div
            class="h-full rounded-full bg-[#141413] dark:bg-[#F2F2F0] transition-all duration-150"
            style="width: {motor.pct}%;"
          ></div>
        </div>
      </div>
    {/each}
  </div>
</div>
