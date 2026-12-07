<script>
  let {
    connStatus,
    latencyMs,
    failsafeTimeoutMs,
    failsafeTriggered,
    failsafeAlert,
    mode,
    theme,
    estop,
    onSetMode,
    onToggleTheme,
    onOpenConfig,
    onToggleEstop,
  } = $props();
</script>

<header
  class="sticky top-0 z-30 bg-[#F3F3F1]/95 dark:bg-[#111111]/95 backdrop-blur-md border-b border-[#E6E6E2] dark:border-[#262626] transition-colors"
>
  <div
    class="max-w-[1640px] mx-auto px-4 sm:px-6 py-3 flex flex-wrap items-center justify-between gap-3"
  >
    <div class="flex flex-wrap items-center gap-3 sm:gap-4">
      <h1 class="text-sm sm:text-[15px] font-semibold tracking-tight leading-tight">
        AGV Control &amp; Telemetry
      </h1>

      <div class="hidden md:block h-5 w-[1px] bg-[#E6E6E2] dark:bg-[#262626]"></div>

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
          Fail-safe: <strong class="tabular-nums">{failsafeTimeoutMs}</strong> ms
        </span>
        <span class="opacity-40">|</span>
        <span class="font-semibold">
          {failsafeTriggered ? "TRIGGERED" : failsafeAlert ? "LOCKED" : "ARMED"}
        </span>
      </div>
    </div>

    <div class="flex flex-wrap items-center gap-2">
      <div
        class="inline-flex p-0.5 rounded-xl bg-[#E6E6E2]/80 dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828]"
        role="group"
        aria-label="Mode Operasi"
      >
        {#each ["IDLE", "MANUAL", "AUTO"] as m}
          <button
            type="button"
            onclick={() => onSetMode(m)}
            class="px-3 py-1.5 rounded-[10px] text-[11px] font-mono transition-all {mode === m
              ? 'font-semibold bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111] shadow-xs'
              : 'font-medium text-[#6E6E6A] dark:text-[#8A8A86] hover:text-[#141413] dark:hover:text-white'}"
          >
            {m}
          </button>
        {/each}
      </div>

      <button
        onclick={onToggleTheme}
        type="button"
        title={theme === "dark" ? "Ubah ke Light Mode" : "Ubah ke Dark Mode"}
        aria-label="Toggle Light/Dark Theme"
        class="inline-flex items-center justify-center w-8 h-8 rounded-xl bg-white dark:bg-[#1C1C1C] hover:bg-[#F7F7F5] dark:hover:bg-[#252525] border border-[#E6E6E2] dark:border-[#282828] text-[#141413] dark:text-[#F2F2F0] transition-colors"
      >
        {#if theme === "light"}
          <svg class="w-4 h-4" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="1.9">
            <path stroke-linecap="round" stroke-linejoin="round" d="M20.354 15.354A9 9 0 018.646 3.646 9.003 9.003 0 0012 21a9.003 9.003 0 008.354-5.646z" />
          </svg>
        {:else}
          <svg class="w-4 h-4" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="1.9">
            <path stroke-linecap="round" stroke-linejoin="round" d="M12 3v1m0 16v1m9-9h-1M4 12H3m15.364 6.364l-.707-.707M6.343 6.343l-.707-.707m12.728 0l-.707.707M6.343 17.657l-.707.707M16 12a4 4 0 11-8 0 4 4 0 018 0z" />
          </svg>
        {/if}
      </button>

      <button
        onclick={onOpenConfig}
        type="button"
        class="inline-flex items-center gap-1.5 px-3 py-1.5 rounded-xl bg-white dark:bg-[#1C1C1C] hover:bg-[#F7F7F5] dark:hover:bg-[#252525] border border-[#E6E6E2] dark:border-[#282828] text-xs font-medium text-[#141413] dark:text-[#F2F2F0] transition-colors"
      >
        <svg class="w-3.5 h-3.5 text-[#6E6E6A] dark:text-[#8A8A86]" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
          <path stroke-linecap="round" stroke-linejoin="round" d="M10.325 4.317c.426-1.756 2.924-1.756 3.35 0a1.724 1.724 0 002.573 1.066c1.543-.94 3.31.826 2.37 2.37a1.724 1.724 0 001.065 2.572c1.756.426 1.756 2.924 0 3.35a1.724 1.724 0 00-1.066 2.573c.94 1.543-.826 3.31-2.37 2.37a1.724 1.724 0 00-2.572 1.065c-.426 1.756-2.924 1.756-3.35 0a1.724 1.724 0 00-2.573-1.066c-1.543.94-3.31-.826-2.37-2.37a1.724 1.724 0 00-1.065-2.572c-1.756-.426-1.756-2.924 0-3.35a1.724 1.724 0 001.066-2.573c-.94-1.543.826-3.31 2.37-2.37.996.608 2.296.07 2.572-1.065z" />
          <path stroke-linecap="round" stroke-linejoin="round" d="M15 12a3 3 0 11-6 0 3 3 0 016 0z" />
        </svg>
        <span>Konfigurasi</span>
      </button>

      <button
        onclick={onToggleEstop}
        type="button"
        class="inline-flex items-center gap-1.5 px-3.5 py-1.5 rounded-xl font-mono text-[11px] font-semibold tracking-wide transition-all shadow-xs {estop
          ? 'bg-[#181818] dark:bg-[#F2F2F0] hover:opacity-90 text-white dark:text-[#111111]'
          : 'bg-[#D94336] hover:bg-[#c2382c] text-white'}"
      >
        <svg class="w-3.5 h-3.5 {estop ? 'text-[#D94336]' : 'text-white'}" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2.4">
          <path stroke-linecap="round" stroke-linejoin="round" d="M12 9v2m0 4h.01m-6.938 4h13.856c1.54 0 2.502-1.667 1.732-3L13.732 4c-.77-1.333-2.694-1.333-3.464 0L3.34 16c-.77 1.333.192 3 1.732 3z" />
        </svg>
        <span>{estop ? "RELEASE E-STOP" : "EMERGENCY STOP"}</span>
      </button>
    </div>
  </div>
</header>
