<script>
  let { logs } = $props();
  let logFilter = $state("ALL");

  let filteredLogs = $derived(
    logFilter === "ALL" ? logs : logs.filter((l) => l.level === logFilter),
  );

  function formatTime(ts) {
    return new Date(ts * 1000).toLocaleTimeString("id-ID", {
      hour12: false,
      hour: "2-digit",
      minute: "2-digit",
      second: "2-digit",
    });
  }
</script>

<div
  class="rounded-2xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#262626] p-4 sm:p-5 flex flex-col transition-colors"
>
  <div class="flex flex-wrap items-center justify-between gap-2 mb-3.5">
    <h2 class="text-sm font-semibold tracking-tight">Live Event &amp; Error Log</h2>
    <div class="inline-flex items-center gap-1" role="group" aria-label="Filter Log">
      {#each ["ALL", "INFO", "WARN", "ERROR"] as lvl}
        <button
          type="button"
          onclick={() => (logFilter = lvl)}
          class="px-2 py-0.5 rounded-md text-[10px] font-mono transition-colors {logFilter === lvl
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
      <div class="py-8 text-center text-xs text-[#6E6E6A] dark:text-[#8A8A86]">
        Tidak ada log untuk filter [{logFilter}]
      </div>
    {:else}
      {#each filteredLogs as entry}
        <div
          class="p-2.5 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2]/70 dark:border-[#282828] flex items-start justify-between gap-2.5"
        >
          <div class="space-y-1 min-w-0">
            <span
              class="inline-block px-1.5 py-0.5 rounded font-mono text-[10px] font-semibold {entry.level === 'ERROR'
                ? 'bg-[#FCECEB] dark:bg-[#3A1614] text-[#D94336] dark:text-[#F5B5B0]'
                : entry.level === 'WARN'
                  ? 'bg-[#FEF5E7] dark:bg-[#3A2810] text-[#C97A16] dark:text-[#F5B969]'
                  : 'bg-[#EAF6F0] dark:bg-[#132F23] text-[#1F8A5B] dark:text-[#22A06B]'}"
            >
              {entry.level}
            </span>
            <p class="text-xs text-[#141413] dark:text-[#F2F2F0] leading-snug break-words">
              {entry.message}
            </p>
          </div>
          <span class="font-mono text-[10px] text-[#6E6E6A] dark:text-[#8A8A86] tabular-nums shrink-0 mt-0.5">
            {formatTime(entry.ts)}
          </span>
        </div>
      {/each}
    {/if}
  </div>
</div>
