<script>
  import { onMount, onDestroy } from 'svelte';

  let {
    pose = { x: 2.2, y: 5.0, heading: 270.0, active_waypoint: 'CP2' },
    waypoints = [],
    estop = false,
    darkMode = false,
    expanded = false,
    selectable = false,
    onToggleExpand = () => {},
    onSelectWaypoint = () => {},
  } = $props();

  let canvasEl;
  let wrapperEl;
  let mapZoom = $state(1.0);
  let showPath = $state(true);
  let waypointScreenCoords = [];
  let resizeObserver = null;

  let activeTarget = $derived(
    waypoints.find((w) => w.id === pose.active_waypoint) || waypoints[0]
  );

  function zoomIn() {
    mapZoom = Math.min(1.55, +(mapZoom + 0.15).toFixed(2));
  }

  function zoomOut() {
    mapZoom = Math.max(0.75, +(mapZoom - 0.15).toFixed(2));
  }

  function recenter() {
    mapZoom = 1.0;
  }

  function togglePath() {
    showPath = !showPath;
  }

  function handleCanvasClick(e) {
    if (!selectable || !canvasEl) return;
    const rect = canvasEl.getBoundingClientRect();
    const cx = e.clientX - rect.left;
    const cy = e.clientY - rect.top;
    for (const pt of waypointScreenCoords) {
      if (Math.hypot(cx - pt.x, cy - pt.y) <= 20) {
        onSelectWaypoint(pt.id);
        break;
      }
    }
  }

  function drawMiniMap() {
    if (!canvasEl || !wrapperEl) return;
    const ctx = canvasEl.getContext('2d');
    if (!ctx) return;

    const dpr = window.devicePixelRatio || 1;
    const rect = wrapperEl.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return;

    canvasEl.width = rect.width * dpr;
    canvasEl.height = rect.height * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const w = rect.width;
    const h = rect.height;

    const bg = darkMode ? '#0E1416' : '#F7F7F5';
    const zoneFillA = darkMode ? '#1C282B' : '#ECECE7';
    const zoneFillB = darkMode ? '#182225' : '#E7E7E1';
    const zoneStroke = darkMode ? 'rgba(255, 255, 255, 0.05)' : 'rgba(20, 20, 19, 0.06)';
    const gridStroke = darkMode ? 'rgba(255, 255, 255, 0.055)' : 'rgba(20, 20, 19, 0.055)';
    const corridorIdle = darkMode ? 'rgba(255, 255, 255, 0.06)' : 'rgba(20, 20, 19, 0.06)';
    const corridorActive = darkMode ? 'rgba(34, 160, 107, 0.14)' : 'rgba(31, 138, 91, 0.14)';
    const lineIdle = darkMode ? 'rgba(255, 255, 255, 0.34)' : 'rgba(20, 20, 19, 0.35)';
    const lineActive = darkMode ? 'rgba(34, 160, 107, 0.88)' : 'rgba(31, 138, 91, 0.9)';
    const accentGreen = darkMode ? '#22A06B' : '#1F8A5B';
    const labelColor = darkMode ? 'rgba(242, 242, 240, 0.92)' : '#141413';

    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, w, h);

    ctx.save();
    ctx.translate(w / 2, h / 2);
    ctx.scale(mapZoom, mapZoom);
    ctx.translate(-w / 2, -h / 2);

    const toCanvas = (wx, wy) => {
      const padX = 64;
      const padY = 58;
      return {
        x: padX + (wx / 10) * (w - padX * 2),
        y: h - padY - (wy / 6) * (h - padY * 2),
      };
    };

    // Floorplan Zones around the CP1-CP6 track
    const drawZone = (x1, y1, x2, y2, fill) => {
      const p1 = toCanvas(x1, y1);
      const p2 = toCanvas(x2, y2);
      ctx.fillStyle = fill;
      ctx.beginPath();
      ctx.roundRect(p1.x, p1.y, p2.x - p1.x, p2.y - p1.y, 14);
      ctx.fill();
      ctx.strokeStyle = zoneStroke;
      ctx.lineWidth = 1;
      ctx.stroke();
    };
    drawZone(0.3, 5.4, 1.3, 0.6, zoneFillA);
    drawZone(3.1, 5.4, 6.9, 3.6, zoneFillB);
    drawZone(3.1, 2.4, 6.9, 1.6, zoneFillA);
    drawZone(8.7, 5.4, 9.7, 0.6, zoneFillB);

    // Subtle Coordinate Grid
    ctx.strokeStyle = gridStroke;
    ctx.lineWidth = 1;
    for (let gx = 0; gx <= 10; gx += 1) {
      const t = toCanvas(gx, 6);
      const b = toCanvas(gx, 0);
      ctx.beginPath();
      ctx.moveTo(t.x, t.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }
    for (let gy = 0; gy <= 6; gy += 1) {
      const l = toCanvas(0, gy);
      const r = toCanvas(10, gy);
      ctx.beginPath();
      ctx.moveTo(l.x, l.y);
      ctx.lineTo(r.x, r.y);
      ctx.stroke();
    }

    // Track Topology (H-shape + closed bottom loop):
    //   [CP1] ----------- [CP4]
    //     |                 |
    //   [CP2] ----------- [CP3]
    //     |                 |
    //   [CP5] ----------- [CP6]
    if (showPath) {
      const trackEdges = [
        ['CP1', 'CP2'],
        ['CP2', 'CP5'],
        ['CP4', 'CP3'],
        ['CP3', 'CP6'],
        ['CP2', 'CP3'],
        ['CP5', 'CP6'],
      ];
      const wpMap = Object.fromEntries(waypoints.map((wp) => [wp.id, wp]));

      for (const [fromId, toId] of trackEdges) {
        const curr = wpMap[fromId];
        const next = wpMap[toId];
        if (!curr || !next) continue;
        const p1 = toCanvas(curr.x, curr.y);
        const p2 = toCanvas(next.x, next.y);

        const isActiveLeg =
          (curr.status === 'DONE' && next.status !== 'PENDING') ||
          (next.status === 'DONE' && curr.status !== 'PENDING') ||
          (curr.id === pose.active_waypoint && next.status === 'DONE') ||
          (next.id === pose.active_waypoint && curr.status === 'DONE');

        ctx.save();
        // Track corridor band
        ctx.beginPath();
        ctx.strokeStyle = isActiveLeg ? corridorActive : corridorIdle;
        ctx.lineWidth = 10;
        ctx.lineCap = 'round';
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();

        // Centerline guidepath
        ctx.beginPath();
        if (isActiveLeg) {
          ctx.strokeStyle = lineActive;
          ctx.lineWidth = 2.2;
        } else {
          ctx.setLineDash([6, 5]);
          ctx.strokeStyle = lineIdle;
          ctx.lineWidth = 1.6;
        }
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
        ctx.restore();
      }
    }

    // Interactive Circular Waypoint Markers
    waypointScreenCoords = [];
    for (const wp of waypoints) {
      const p = toCanvas(wp.x, wp.y);
      waypointScreenCoords.push({
        id: wp.id,
        x: (p.x - w / 2) * mapZoom + w / 2,
        y: (p.y - h / 2) * mapZoom + h / 2,
      });

      const isTarget = wp.id === pose.active_waypoint;
      if (isTarget) {
        ctx.beginPath();
        ctx.arc(p.x, p.y, 18, 0, Math.PI * 2);
        ctx.strokeStyle = darkMode ? 'rgba(34, 160, 107, 0.65)' : 'rgba(31, 138, 91, 0.5)';
        ctx.lineWidth = 1.5;
        ctx.stroke();
      }

      ctx.beginPath();
      ctx.arc(p.x, p.y, 13, 0, Math.PI * 2);
      ctx.fillStyle = '#FFFFFF';
      ctx.fill();
      ctx.strokeStyle = isTarget
        ? accentGreen
        : darkMode
          ? 'rgba(20, 20, 19, 0.3)'
          : 'rgba(20, 20, 19, 0.25)';
      ctx.lineWidth = isTarget ? 2.5 : 1.5;
      ctx.stroke();

      ctx.fillStyle = '#141413';
      ctx.font = '700 8px "JetBrains Mono", monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(wp.id, p.x, p.y + 0.5);

      const isLeftSide = wp.x < 5;
      const labelX = isLeftSide ? p.x - 18 : p.x + 18;
      ctx.font = '500 10.5px "Inter", sans-serif';
      ctx.textAlign = isLeftSide ? 'right' : 'left';
      ctx.lineJoin = 'round';
      ctx.strokeStyle = bg;
      ctx.lineWidth = 3.5;
      ctx.strokeText(wp.name, labelX, p.y);
      ctx.fillStyle = labelColor;
      ctx.fillText(wp.name, labelX, p.y);
    }

    // Live AGV Heading Marker
    const agvPt = toCanvas(pose.x, pose.y);
    const rad = (pose.heading * Math.PI) / 180;
    ctx.save();
    ctx.translate(agvPt.x, agvPt.y);

    ctx.beginPath();
    ctx.arc(0, 0, 16, 0, Math.PI * 2);
    ctx.fillStyle = estop
      ? 'rgba(217, 67, 54, 0.22)'
      : darkMode
        ? 'rgba(34, 160, 107, 0.25)'
        : 'rgba(31, 138, 91, 0.2)';
    ctx.fill();

    ctx.beginPath();
    ctx.arc(0, 0, 11, 0, Math.PI * 2);
    ctx.fillStyle = estop ? '#D94336' : accentGreen;
    ctx.fill();
    ctx.strokeStyle = '#FFFFFF';
    ctx.lineWidth = 2;
    ctx.stroke();

    ctx.rotate(-rad);
    ctx.beginPath();
    ctx.moveTo(6.5, 0);
    ctx.lineTo(-4, -3.8);
    ctx.lineTo(-1.8, 0);
    ctx.lineTo(-4, 3.8);
    ctx.closePath();
    ctx.fillStyle = '#FFFFFF';
    ctx.fill();
    ctx.restore();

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
    estop;
    darkMode;
    mapZoom;
    showPath;
    expanded;
    drawMiniMap();
  });

  onDestroy(() => {
    resizeObserver?.disconnect();
  });
</script>

<div
  bind:this={wrapperEl}
  class="relative rounded-2xl bg-[#F7F7F5] dark:bg-[#0E1416] border border-[#E6E6E2] dark:border-[#262626] overflow-hidden shadow-xs h-[380px] sm:h-[440px] transition-colors"
>
  <canvas
    bind:this={canvasEl}
    onclick={handleCanvasClick}
    class="w-full h-full block cursor-pointer"
  ></canvas>

  <!-- Top-Left Floating Target Waypoint Pill -->
  <div class="absolute top-3.5 left-3.5 right-28 flex flex-wrap items-center gap-2 pointer-events-none">
    <div class="pointer-events-auto inline-flex items-center gap-2 px-3 py-1.5 rounded-xl bg-white/90 dark:bg-[#111111]/80 backdrop-blur-md border border-[#E6E6E2] dark:border-white/10 text-[#141413] dark:text-white text-xs shadow-xs">
      <span class="w-2 h-2 rounded-full bg-[#1F8A5B] dark:bg-[#22A06B]"></span>
      <span class="font-medium">
        Target: {activeTarget ? `${activeTarget.id} · ${activeTarget.name}` : pose.active_waypoint}
      </span>
    </div>
  </div>

  <!-- Top-Right Expand Button -->
  <button
    onclick={onToggleExpand}
    type="button"
    class="absolute top-3.5 right-3.5 inline-flex items-center gap-1.5 px-3 py-1.5 rounded-xl bg-white/90 dark:bg-[#111111]/75 hover:bg-white dark:hover:bg-[#111111]/95 backdrop-blur-md border border-[#E6E6E2] dark:border-white/15 text-[#141413] dark:text-white text-xs font-medium shadow-xs transition-colors"
  >
    <span>{expanded ? 'Collapse' : 'Expand'}</span>
    <svg class="w-3.5 h-3.5" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
      <path stroke-linecap="round" stroke-linejoin="round" d="M4 8V4m0 0h4M4 4l5 5m11-1V4m0 0h-4m4 0l-5 5M4 16v4m0 0h4m-4 0l5-5m11 5l-5-5m5 5v-4m0 4h-4" />
    </svg>
  </button>

  <!-- Bottom-Left Live Spatial Telemetry Pill -->
  <div class="absolute bottom-3.5 left-3.5 pointer-events-none">
    <div class="inline-flex flex-wrap items-center gap-2.5 px-3 py-1.5 rounded-xl bg-white/90 dark:bg-[#111111]/80 backdrop-blur-md border border-[#E6E6E2] dark:border-white/10 text-[#141413] dark:text-white font-mono text-[11px] tabular-nums shadow-xs">
      <span>X: {pose.x.toFixed(2)}m, Y: {pose.y.toFixed(2)}m</span>
      <span class="text-[#D0D0CC] dark:text-white/25">|</span>
      <span>Heading: <strong class="text-[#1F8A5B] dark:text-[#22A06B]">{pose.heading.toFixed(1)}°</strong></span>
    </div>
  </div>

  <!-- Bottom-Right Sleek Floating Map Toolbar -->
  <div class="absolute bottom-3.5 right-3.5 inline-flex items-center gap-1 p-1 rounded-xl bg-white/90 dark:bg-[#111111]/85 backdrop-blur-md border border-[#E6E6E2] dark:border-white/15 text-[#141413] dark:text-white shadow-xs">
    <button
      onclick={zoomIn}
      type="button"
      title="Perbesar Peta"
      class="w-7 h-7 rounded-lg hover:bg-[#F3F3F1] dark:hover:bg-white/10 flex items-center justify-center font-mono text-sm transition-colors"
    >
      +
    </button>
    <button
      onclick={zoomOut}
      type="button"
      title="Perkecil Peta"
      class="w-7 h-7 rounded-lg hover:bg-[#F3F3F1] dark:hover:bg-white/10 flex items-center justify-center font-mono text-sm transition-colors"
    >
      &minus;
    </button>
    <div class="w-[1px] h-4 bg-[#E6E6E2] dark:bg-white/15 mx-0.5"></div>
    <button
      onclick={recenter}
      type="button"
      title="Pusatkan Peta"
      aria-label="Pusatkan Peta"
      class="w-7 h-7 rounded-lg hover:bg-[#F3F3F1] dark:hover:bg-white/10 flex items-center justify-center transition-colors"
    >
      <svg class="w-3.5 h-3.5" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
        <circle cx="12" cy="12" r="3" />
        <path stroke-linecap="round" d="M12 2v3m0 14v3M2 12h3m14 0h3" />
      </svg>
    </button>
    <button
      onclick={togglePath}
      type="button"
      title="Tampilkan/Sembunyikan Track"
      aria-label="Tampilkan/Sembunyikan Track"
      class="w-7 h-7 rounded-lg hover:bg-[#F3F3F1] dark:hover:bg-white/20 flex items-center justify-center transition-colors {showPath
        ? 'bg-[#EAF6F0] dark:bg-white/15 text-[#1F8A5B] dark:text-[#22A06B]'
        : 'text-[#6E6E6A] dark:text-white/50'}"
    >
      <svg class="w-3.5 h-3.5" fill="none" viewBox="0 0 24 24" stroke="currentColor" stroke-width="2">
        <path stroke-linecap="round" stroke-linejoin="round" d="M9 20l-5.447-2.724A1 1 0 013 16.382V5.618a1 1 0 011.447-.894L9 7m0 13l6-3m-6 3V7m6 10l4.553 2.276A1 1 0 0021 18.382V7.618a1 1 0 00-.553-.894L15 4m0 13V4m0 0L9 7" />
      </svg>
    </button>
  </div>
</div>
