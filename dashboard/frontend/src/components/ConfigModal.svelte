<script>
  let { open, config, onClose, onSave } = $props();
  let draft = $state({
    max_speed: 0.3,
    failsafe_timeout_ms: 800,
    telemetry_hz: 10,
    node_ip: "",
  });

  $effect(() => {
    if (open) {
      draft = { ...config };
    }
  });
</script>

{#if open}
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
          onclick={onClose}
          type="button"
          aria-label="Tutup"
          class="p-1.5 rounded-lg text-[#6E6E6A] hover:bg-[#F7F7F5] dark:hover:bg-[#1C1C1C] transition-colors"
        >
          <svg class="w-4 h-4" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
            <path stroke-linecap="round" stroke-linejoin="round" d="M6 18L18 6M6 6l12 12" />
          </svg>
        </button>
      </div>

      <div class="p-5 space-y-3.5 text-xs">
        <div>
          <label for="inputMaxSpeed" class="block font-medium mb-1.5">
            Batas Kecepatan Maksimal (m/s)
          </label>
          <input
            id="inputMaxSpeed"
            type="number"
            step="0.1"
            min="0.1"
            max="3.0"
            bind:value={draft.max_speed}
            class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none"
          />
        </div>
        <div>
          <label for="inputWatchdog" class="block font-medium mb-1.5">
            Watchdog Timeout (ms)
          </label>
          <input
            id="inputWatchdog"
            type="number"
            step="50"
            min="100"
            max="5000"
            bind:value={draft.failsafe_timeout_ms}
            class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none"
          />
        </div>
        <div class="grid grid-cols-2 gap-3">
          <div>
            <label for="inputNodeIp" class="block font-medium mb-1.5">RPi 5 IP / Port</label>
            <input
              id="inputNodeIp"
              type="text"
              bind:value={draft.node_ip}
              class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none"
            />
          </div>
          <div>
            <label for="inputTelemetryRate" class="block font-medium mb-1.5">
              Telemetry Rate (Hz)
            </label>
            <input
              id="inputTelemetryRate"
              type="number"
              step="5"
              min="1"
              max="20"
              bind:value={draft.telemetry_hz}
              class="w-full px-3 py-2 rounded-xl bg-[#F7F7F5] dark:bg-[#1C1C1C] border border-[#E6E6E2] dark:border-[#282828] font-mono focus:outline-none"
            />
          </div>
        </div>
      </div>

      <div
        class="px-5 py-3.5 bg-[#F7F7F5] dark:bg-[#1C1C1C] border-t border-[#E6E6E2] dark:border-[#262626] flex justify-end gap-2"
      >
        <button
          onclick={onClose}
          type="button"
          class="px-3.5 py-1.5 rounded-xl border border-[#E6E6E2] dark:border-[#282828] text-xs font-medium hover:bg-white dark:hover:bg-[#242424] transition-colors"
        >
          Batal
        </button>
        <button
          onclick={() => onSave(draft)}
          type="button"
          class="px-3.5 py-1.5 rounded-xl bg-[#181818] dark:bg-[#F2F2F0] text-white dark:text-[#111111] text-xs font-semibold hover:opacity-90 transition-opacity"
        >
          Simpan
        </button>
      </div>
    </div>
  </div>
{/if}
