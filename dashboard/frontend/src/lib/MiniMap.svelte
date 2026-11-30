<script>
  import { onMount, onDestroy } from "svelte";

  let {
    pose = { x: 2.2, y: 5.0, heading: 270.0, active_waypoint: "CP2" },
    waypoints = [],
    onSelectWaypoint = () => {},
  } = $props();

  let canvasEl;
  let wrapperEl;
  let mapZoom = $state(1.0);
  let waypointScreenCoords = [];
  let resizeObserver = null;

  let activeTarget = $derived(
    waypoints.find((w) => w.id === pose.active_waypoint) || waypoints[0],
  );

  function zoomIn() {
    mapZoom = Math.min(1.5, +(mapZoom + 0.15).toFixed(2));
  }

  function zoomOut() {
    mapZoom = Math.max(0.75, +(mapZoom - 0.15).toFixed(2));
  }

  function recenter() {
    mapZoom = 1.0;
  }

  function handleCanvasClick(e) {
    if (!canvasEl) return;
    const rect = canvasEl.getBoundingClientRect();
    const clickX = e.clientX - rect.left;
    const clickY = e.clientY - rect.top;
    for (const wpPt of waypointScreenCoords) {
      if (Math.hypot(clickX - wpPt.x, clickY - wpPt.y) <= 22) {
        onSelectWaypoint(wpPt.id);
        break;
      }
    }
  }

  function drawMiniMap() {
    if (!canvasEl || !wrapperEl) return;
    const ctx = canvasEl.getContext("2d");
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    const rect = wrapperEl.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return;

    canvasEl.width = rect.width * dpr;
    canvasEl.height = rect.height * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const w = rect.width;
    const h = rect.height;

    // Warm Ivory Floorplan Base (#F4F1EA)
    ctx.fillStyle = "#F4F1EA";
    ctx.fillRect(0, 0, w, h);

    ctx.save();
    ctx.translate(w / 2, h / 2);
    ctx.scale(mapZoom, mapZoom);
    ctx.translate(-w / 2, -h / 2);

    const toCanvas = (wx, wy) => {
      const padX = 56;
      const padY = 58;
      return {
        x: padX + (wx / 10) * (w - padX * 2),
        y: h - padY - (wy / 6) * (h - padY * 2),
      };
    };

    // Corridor / Obstacle Zoning Blocks (#E7E2D6)
    ctx.fillStyle = "#E7E2D6";
    const drawZone = (x1, y1, x2, y2) => {
      const p1 = toCanvas(x1, y1);
      const p2 = toCanvas(x2, y2);
      ctx.beginPath();
      ctx.roundRect(p1.x, p1.y, p2.x - p1.x, p2.y - p1.y, 12);
      ctx.fill();
    };
    drawZone(0.4, 5.4, 1.4, 0.6);
    drawZone(3.1, 5.4, 6.9, 3.6);
    drawZone(3.1, 2.4, 6.9, 1.6);
    drawZone(8.6, 5.4, 9.6, 0.6);

    // Subtle Architectural Gridlines (#DCD5C5)
    ctx.strokeStyle = "#DCD5C5";
    ctx.lineWidth = 1;
    for (let gx = 0; gx <= 10; gx += 1) {
      const pTop = toCanvas(gx, 6);
      const pBot = toCanvas(gx, 0);
      ctx.beginPath();
      ctx.moveTo(pTop.x, pTop.y);
      ctx.lineTo(pBot.x, pBot.y);
      ctx.stroke();
    }
    for (let gy = 0; gy <= 6; gy += 1) {
      const pLeft = toCanvas(0, gy);
      const pRight = toCanvas(10, gy);
      ctx.beginPath();
      ctx.moveTo(pLeft.x, pLeft.y);
      ctx.lineTo(pRight.x, pRight.y);
      ctx.stroke();
    }

    // Track Topology:
    // [CP1] ----------- [CP20] (top ends)
    //   |                  |
    // [CP2] ----------- [CP3]  (T-junction)
    //   |                  |
    // [CP5] ----------- [CP30] (bottom loop)
    const trackEdges = [
      ["CP1", "CP2"],
      ["CP2", "CP5"],
      ["CP20", "CP3"],
      ["CP3", "CP30"],
      ["CP2", "CP3"],
      ["CP5", "CP30"],
    ];

    const wpMap = Object.fromEntries(waypoints.map((w) => [w.id, w]));

    for (const [fromId, toId] of trackEdges) {
      const curr = wpMap[fromId];
      const next = wpMap[toId];
      if (!curr || !next) continue;
      const p1 = toCanvas(curr.x, curr.y);
      const p2 = toCanvas(next.x, next.y);

      ctx.save();
      // Outer track corridor
      ctx.beginPath();
      ctx.strokeStyle = "rgba(17, 16, 15, 0.14)";
      ctx.lineWidth = 10;
      ctx.lineCap = "round";
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();

      // Inner guidepath line
      ctx.beginPath();
      ctx.strokeStyle = "#11100F";
      ctx.lineWidth = 2.5;
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
      ctx.restore();
    }

    // Interactive Waypoint Pins
    waypointScreenCoords = [];
    for (const wp of waypoints) {
      const p = toCanvas(wp.x, wp.y);
      const screenX = (p.x - w / 2) * mapZoom + w / 2;
      const screenY = (p.y - h / 2) * mapZoom + h / 2;
      waypointScreenCoords.push({ id: wp.id, x: screenX, y: screenY });

      const isTarget = wp.id === pose.active_waypoint;
      if (isTarget) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, 17, 0, Math.PI * 2);
        ctx.fillStyle = "rgba(17, 16, 15, 0.14)";
        ctx.fill();
      }

      ctx.beginPath();
      ctx.arc(p.x, p.y, 14, 0, Math.PI * 2);
      ctx.fillStyle = isTarget
        ? "#11100F"
        : wp.status === "DONE"
          ? "#2F2E2C"
          : "#57534E";
      ctx.fill();
      ctx.strokeStyle = "#FFFFFF";
      ctx.lineWidth = 2;
      ctx.stroke();

      ctx.fillStyle = isTarget ? "#D7D1B0" : "#FFFFFF";
      ctx.font = '700 7.5px "JetBrains Mono", monospace';
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(wp.id, p.x, p.y + 0.5);

      const isLeftSide = wp.x < 5;
      const labelX = isLeftSide ? p.x - 18 : p.x + 18;
      ctx.font = '600 10px "Space Grotesk", sans-serif';
      ctx.textAlign = isLeftSide ? "right" : "left";
      ctx.lineJoin = "round";
      ctx.strokeStyle = "#F4F1EA";
      ctx.lineWidth = 3.5;
      ctx.strokeText(wp.name, labelX, p.y);
      ctx.fillStyle = "#11100F";
      ctx.fillText(wp.name, labelX, p.y);
    }

    // Live AGV Position & Heading Indicator
    const agvPt = toCanvas(pose.x, pose.y);
    const rad = (pose.heading * Math.PI) / 180;

    ctx.save();
    ctx.translate(agvPt.x, agvPt.y);
    ctx.beginPath();
    ctx.arc(0, 0, 14, 0, Math.PI * 2);
    ctx.fillStyle = "#11100F";
    ctx.fill();
    ctx.strokeStyle = "#D7D1B0";
    ctx.lineWidth = 2.5;
    ctx.stroke();

    ctx.rotate(-rad);
    ctx.beginPath();
    ctx.moveTo(7.5, 0);
    ctx.lineTo(-4.5, -4.5);
    ctx.lineTo(-2, 0);
    ctx.lineTo(-4.5, 4.5);
    ctx.closePath();
    ctx.fillStyle = "#D7D1B0";
    ctx.fill();
    ctx.restore();

    // Floating White AGV Pose Callout Card
    const cardW = 160;
    const cardH = 42;
    let cardX = agvPt.x + 18;
    let cardY = agvPt.y - 44;
    if (cardX + cardW > w - 16) cardX = agvPt.x - cardW - 18;
    if (cardY < 54) cardY = agvPt.y + 18;

    ctx.save();
    ctx.shadowColor = "rgba(17, 16, 15, 0.14)";
    ctx.shadowBlur = 10;
    ctx.shadowOffsetY = 3;
    ctx.fillStyle = "#FFFFFF";
    ctx.beginPath();
    ctx.roundRect(cardX, cardY, cardW, cardH, 10);
    ctx.fill();
    ctx.restore();

    ctx.strokeStyle = "#DCD5C5";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.roundRect(cardX, cardY, cardW, cardH, 10);
    ctx.stroke();

    ctx.textAlign = "left";
    ctx.fillStyle = "#11100F";
    ctx.font = '700 11px "JetBrains Mono", monospace';
    ctx.fillText(
      `AGV-01 · ${pose.heading.toFixed(1)}°`,
      cardX + 12,
      cardY + 15,
    );

    ctx.fillStyle = "#57534E";
    ctx.font = '500 10px "JetBrains Mono", monospace';
    ctx.fillText(
      `X:${pose.x.toFixed(2)}m Y:${pose.y.toFixed(2)}m`,
      cardX + 12,
      cardY + 30,
    );

    ctx.restore();
  }

  onMount(() => {
    drawMiniMap();
    resizeObserver = new ResizeObserver(() => drawMiniMap());
    resizeObserver.observe(wrapperEl);
  });

  $effect(() => {
    pose;
    waypoints;
    mapZoom;
    drawMiniMap();
  });

  onDestroy(() => {
    resizeObserver?.disconnect();
  });
</script>

<div
  bind:this={wrapperEl}
  class="relative rounded-2xl bg-[#F4F1EA] border border-[#2F2E2C] overflow-hidden shadow-xl h-[430px] sm:h-[490px]"
>
  <canvas
    bind:this={canvasEl}
    onclick={handleCanvasClick}
    class="w-full h-full block cursor-pointer"
  ></canvas>

  <!-- Top-Left Floating Target Waypoint Pill -->
  <div
    class="absolute top-3.5 left-3.5 right-14 flex flex-wrap items-center gap-2 pointer-events-none"
  >
    <div
      class="pointer-events-auto inline-flex items-center gap-2 px-3.5 py-2 rounded-full bg-white/95 backdrop-blur-xs border border-[#DCD5C5] shadow-md text-[#11100F] text-xs font-medium"
    >
      <svg
        class="w-3.5 h-3.5 text-[#11100F]"
        fill="none"
        viewBox="0 0 24 24"
        stroke="currentColor"
        stroke-width="2.2"
      >
        <path
          stroke-linecap="round"
          stroke-linejoin="round"
          d="M17.657 16.657L13.414 20.9a1.998 1.998 0 01-2.827 0l-4.244-4.243a8 8 0 1111.314 0z"
        />
        <path
          stroke-linecap="round"
          stroke-linejoin="round"
          d="M15 11a3 3 0 11-6 0 3 3 0 016 0z"
        />
      </svg>
      <span class="font-semibold">
        Target: {activeTarget
          ? `${activeTarget.id} · ${activeTarget.name}`
          : pose.active_waypoint}
      </span>
    </div>
  </div>

  <!-- Top-Right Recenter Map Button -->
  <button
    onclick={recenter}
    type="button"
    title="Reset Zoom Peta"
    class="absolute top-3.5 right-3.5 w-9 h-9 rounded-full bg-white/95 hover:bg-white border border-[#DCD5C5] shadow-md flex items-center justify-center text-[#11100F] transition-colors"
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
        d="M4 8V4m0 0h4M4 4l5 5m11-1V4m0 0h-4m4 0l-5 5M4 16v4m0 0h4m-4 0l5-5m11 5l-5-5m5 5v-4m0 4h-4"
      />
    </svg>
  </button>

  <!-- Bottom-Left Live Spatial Telemetry Pill -->
  <div class="absolute bottom-3.5 left-3.5 pointer-events-none">
    <div
      class="inline-flex flex-wrap items-center gap-3 px-3.5 py-1.5 rounded-full bg-[#11100F]/90 backdrop-blur-xs text-white font-mono text-[11px] shadow-md tabular-nums"
    >
      <span class="flex items-center gap-1.5">
        <span class="w-2 h-2 rounded-full bg-[#D7D1B0]"></span>
        <span>X: {pose.x.toFixed(2)}m, Y: {pose.y.toFixed(2)}m</span>
      </span>
      <span class="text-stone-500">|</span>
      <span>
        Heading: <strong class="text-[#D7D1B0]">
          {pose.heading.toFixed(1)}°
        </strong>
      </span>
      <span class="hidden sm:inline text-stone-500">|</span>
      <span class="hidden sm:inline text-stone-300">
        Klik pin waypoint untuk memilih target
      </span>
    </div>
  </div>

  <!-- Bottom-Right Zoom (+/-) Floating Buttons -->
  <div class="absolute bottom-3.5 right-3.5 flex flex-col gap-1.5">
    <button
      onclick={zoomIn}
      type="button"
      aria-label="Perbesar Peta"
      class="w-9 h-9 rounded-full bg-white/95 hover:bg-white border border-[#DCD5C5] shadow-md flex items-center justify-center text-[#11100F] font-bold text-base transition-colors"
    >
      +
    </button>
    <button
      onclick={zoomOut}
      type="button"
      aria-label="Perkecil Peta"
      class="w-9 h-9 rounded-full bg-white/95 hover:bg-white border border-[#DCD5C5] shadow-md flex items-center justify-center text-[#11100F] font-bold text-base transition-colors"
    >
      &minus;
    </button>
  </div>
</div>
