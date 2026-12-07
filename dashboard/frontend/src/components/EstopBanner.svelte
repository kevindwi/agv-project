<script>
  let { active } = $props();
</script>

{#if active}
  <div class="max-w-[1640px] w-full mx-auto px-4 sm:px-6 pt-3.5">
    <div
      class="flex flex-wrap items-center justify-between gap-2 px-4 py-2 rounded-xl bg-[#FCECEB] dark:bg-[#3A1614] border border-[#F5C6C2] dark:border-[#632622] text-[#9E2A20] dark:text-[#F5B5B0] text-xs"
    >
      <div class="flex items-center gap-2.5">
        <span class="w-2 h-2 rounded-full bg-[#D94336] animate-ping shrink-0"></span>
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
