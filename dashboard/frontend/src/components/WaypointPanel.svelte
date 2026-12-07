<script>
  let { waypoints, pose, missionState, unlocked, onSelectWaypoint } = $props();
</script>

<div
  class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 transition-colors"
>
  <div class="flex flex-wrap items-center justify-between gap-2 mb-3.5">
    <div>
      <h2 class="text-sm font-semibold tracking-tight">Status Waypoint</h2>
      <p class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86]">
        {#if unlocked}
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
        disabled={!unlocked}
        onclick={() => onSelectWaypoint(wp.id)}
        class="w-full text-left p-2.5 rounded-xl border transition-all flex items-center justify-between gap-2 disabled:opacity-60 disabled:cursor-not-allowed {isSelected
          ? 'bg-[#F7F7F5] dark:bg-[#1C1C1C] border-[#141413]/30 dark:border-[#F2F2F0]/30'
          : 'bg-white dark:bg-[#151515] border-[#E6E6E2] dark:border-[#262626] hover:enabled:bg-[#F7F7F5] dark:hover:enabled:bg-[#1C1C1C]'}"
      >
        <div class="min-w-0">
          <div class="flex items-center gap-2">
            <span class="font-mono text-xs font-semibold">{wp.id}</span>
            <span class="text-xs font-medium truncate">{wp.name}</span>
          </div>
          <div class="mt-0.5 font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums">
            X:{wp.x.toFixed(1)}m, Y:{wp.y.toFixed(1)}m &middot; {dist}m
          </div>
        </div>
        <span
          class="shrink-0 px-2 py-0.5 rounded-md font-mono text-[10px] {wp.status === 'DONE'
            ? 'bg-[#EAF6F0] dark:bg-[#132F23] text-[#1F8A5B] dark:text-[#22A06B] font-semibold'
            : wp.status === 'ACTIVE'
              ? 'bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111] font-semibold'
              : 'bg-[#E6E6E2]/70 dark:bg-[#262626] text-[#6E6E6A] dark:text-[#8A8A86] font-medium'}"
        >
          {wp.status}
        </span>
      </button>
    {/each}
  </div>
</div>
