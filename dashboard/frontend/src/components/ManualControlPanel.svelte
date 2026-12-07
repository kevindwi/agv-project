<script>
  let {
    connStatus,
    estop,
    mode,
    manualSource,
    joyConnected,
    activeCommand,
    manualUnlocked,
    onSetManualSource,
    onDriveCommand,
  } = $props();
</script>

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
          {mode === "AUTO" ? "Navigasi otonom aktif" : "Mode standby (IDLE)"}
        {:else if manualSource === "JOYSTICK"}
          Sumber: Joystick Rexus Asta GX150 V2
        {:else}
          Perintah aktif: {activeCommand}
        {/if}
      </p>
    </div>
    <span
      class="px-2 py-0.5 rounded-md font-mono text-[10px] font-semibold {connStatus !== 'ONLINE' || estop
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

  <div
    class="grid grid-cols-2 gap-1 p-1 mb-3.5 rounded-xl bg-[#EAEAE6] dark:bg-[#141414] border border-[#E6E6E2] dark:border-[#262626]"
    role="group"
    aria-label="Sumber Kontrol Manual"
  >
    <button
      type="button"
      onclick={() => onSetManualSource("JOYSTICK")}
      class="px-2.5 py-1.5 rounded-lg text-[11px] font-mono font-semibold transition-all flex items-center justify-center gap-1.5 {manualSource === 'JOYSTICK'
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
      onclick={() => onSetManualSource("WEB")}
      class="px-2.5 py-1.5 rounded-lg text-[11px] font-mono font-semibold transition-all flex items-center justify-center gap-1.5 {manualSource === 'WEB'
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
      <p class="text-[11px] text-[#6E6E6A] dark:text-[#8A8A86] leading-relaxed">
        {#if mode === "MANUAL" && !estop}
          Tahan <strong class="font-mono text-[#141413] dark:text-[#F2F2F0]">LB</strong> + gerakkan
          <strong class="font-mono text-[#141413] dark:text-[#F2F2F0]">Analog Kiri</strong>
          (<strong class="font-mono text-[#141413] dark:text-[#F2F2F0]">RB</strong> untuk Turbo).
        {:else}
          Pindah ke mode <strong class="font-mono text-[#141413] dark:text-[#F2F2F0]">MANUAL</strong> untuk kendali joystick fisik.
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
          onmousedown={() => onDriveCommand("UP")}
          onmouseup={() => onDriveCommand("STOP")}
          onmouseleave={() => activeCommand === "UP" && onDriveCommand("STOP")}
          ontouchstart={(e) => { e.preventDefault(); onDriveCommand("UP"); }}
          ontouchend={() => onDriveCommand("STOP")}
          class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
        >
          <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
            <path fill-rule="evenodd" d="M10 3a.75.75 0 01.55.24l3.25 3.5a.75.75 0 11-1.1 1.02L10 4.852 7.3 7.76a.75.75 0 01-1.1-1.02l3.25-3.5A.75.75 0 0110 3z" clip-rule="evenodd" />
          </svg>
          <span class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]">W</span>
        </button>
        <div></div>

        <button
          type="button"
          aria-label="Belok Kiri"
          disabled={!manualUnlocked}
          onmousedown={() => onDriveCommand("LEFT")}
          onmouseup={() => onDriveCommand("STOP")}
          onmouseleave={() => activeCommand === "LEFT" && onDriveCommand("STOP")}
          ontouchstart={(e) => { e.preventDefault(); onDriveCommand("LEFT"); }}
          ontouchend={() => onDriveCommand("STOP")}
          class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
        >
          <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
            <path fill-rule="evenodd" d="M12.79 5.23a.75.75 0 01-.02 1.06L8.832 10l3.938 3.71a.75.75 0 11-1.04 1.08l-4.5-4.25a.75.75 0 010-1.08l4.5-4.25a.75.75 0 011.06.02z" clip-rule="evenodd" />
          </svg>
          <span class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]">A</span>
        </button>

        <button
          type="button"
          aria-label="Stop"
          onclick={() => onDriveCommand("STOP")}
          class="dpad-btn h-12 rounded-xl bg-[#FCECEB] dark:bg-[#3A1614] border border-[#F5C6C2] dark:border-[#632622] hover:bg-[#D94336] hover:text-white text-[#D94336] dark:text-[#F5B5B0] font-mono text-[10px] font-bold tracking-wider flex items-center justify-center transition-all"
        >
          STOP
        </button>

        <button
          type="button"
          aria-label="Belok Kanan"
          disabled={!manualUnlocked}
          onmousedown={() => onDriveCommand("RIGHT")}
          onmouseup={() => onDriveCommand("STOP")}
          onmouseleave={() => activeCommand === "RIGHT" && onDriveCommand("STOP")}
          ontouchstart={(e) => { e.preventDefault(); onDriveCommand("RIGHT"); }}
          ontouchend={() => onDriveCommand("STOP")}
          class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
        >
          <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
            <path fill-rule="evenodd" d="M7.21 14.77a.75.75 0 01.02-1.06L11.168 10 7.23 6.29a.75.75 0 111.04-1.08l4.5 4.25a.75.75 0 010 1.08l-4.5 4.25a.75.75 0 01-1.06-.02z" clip-rule="evenodd" />
          </svg>
          <span class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]">D</span>
        </button>

        <div></div>
        <button
          type="button"
          aria-label="Mundur"
          disabled={!manualUnlocked}
          onmousedown={() => onDriveCommand("DOWN")}
          onmouseup={() => onDriveCommand("STOP")}
          onmouseleave={() => activeCommand === "DOWN" && onDriveCommand("STOP")}
          ontouchstart={(e) => { e.preventDefault(); onDriveCommand("DOWN"); }}
          ontouchend={() => onDriveCommand("STOP")}
          class="dpad-btn h-12 rounded-xl bg-white dark:bg-[#151515] border border-[#E6E6E2] dark:border-[#2C2C2C] hover:border-[#141413] dark:hover:border-[#F2F2F0] disabled:opacity-40 disabled:cursor-not-allowed flex flex-col items-center justify-center transition-all shadow-2xs"
        >
          <span class="font-mono text-[9px] text-[#6E6E6A] dark:text-[#8A8A86]">S</span>
          <svg class="w-4 h-4" fill="currentColor" viewBox="0 0 20 20">
            <path fill-rule="evenodd" d="M10 17a.75.75 0 01-.55-.24l-3.25-3.5a.75.75 0 111.1-1.02L10 15.148l2.7-2.908a.75.75 0 111.1 1.02l-3.25 3.5A.75.75 0 0110 17z" clip-rule="evenodd" />
          </svg>
        </button>
        <div></div>
      </div>
    </div>

    <p class="mt-3 text-center text-[10px] font-mono text-[#6E6E6A] dark:text-[#8A8A86]">
      Gunakan tombol panah / WASD &middot; Spasi untuk STOP
    </p>
  {/if}
</div>
