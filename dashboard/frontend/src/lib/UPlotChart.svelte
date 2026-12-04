<script>
  import { onMount, onDestroy } from 'svelte';
  import uPlot from 'uplot';
  import 'uplot/dist/uPlot.min.css';

  let { data = [[], [], []], darkMode = false } = $props();

  let container;
  let chart = null;
  let resizeObserver = null;

  function buildChart() {
    if (!container) return;
    chart?.destroy();

    const width = Math.max(240, container.clientWidth || 400);
    const axisStroke = darkMode ? '#8A8A86' : '#6E6E6A';
    const gridStroke = darkMode ? 'rgba(255, 255, 255, 0.06)' : 'rgba(20, 20, 19, 0.07)';
    const linStroke = darkMode ? '#22A06B' : '#1F8A5B';
    const linFill = darkMode ? 'rgba(34, 160, 107, 0.12)' : 'rgba(31, 138, 91, 0.10)';
    const rpmStroke = darkMode ? '#F2F2F0' : '#141413';

    const opts = {
      width,
      height: 170,
      scales: {
        x: { time: true },
        y: { auto: true },
        rpm: { auto: true },
      },
      axes: [
        {
          stroke: axisStroke,
          grid: { stroke: gridStroke },
        },
        {
          stroke: linStroke,
          label: 'm/s',
          grid: { stroke: gridStroke },
        },
        {
          side: 1,
          scale: 'rpm',
          stroke: rpmStroke,
          label: 'RPM',
          grid: { show: false },
        },
      ],
      series: [
        {},
        {
          label: 'Linear (m/s)',
          stroke: linStroke,
          width: 2,
          fill: linFill,
        },
        {
          label: 'Motor Avg (RPM)',
          scale: 'rpm',
          stroke: rpmStroke,
          width: 1.5,
        },
      ],
    };

    const initialData = data && data[0]?.length > 0 ? data : [[Math.floor(Date.now() / 1000)], [0], [0]];
    chart = new uPlot(opts, initialData, container);
  }

  onMount(() => {
    buildChart();

    resizeObserver = new ResizeObserver((entries) => {
      if (!chart) return;
      for (const entry of entries) {
        const w = Math.floor(entry.contentRect.width);
        if (w > 0) {
          chart.setSize({ width: w, height: 170 });
        }
      }
    });
    resizeObserver.observe(container);
  });

  $effect(() => {
    // Recreate chart when light/dark theme toggles
    void darkMode;
    if (container) {
      buildChart();
    }
  });

  $effect(() => {
    if (chart && data && data[0]?.length > 0) {
      chart.setData(data);
    }
  });

  onDestroy(() => {
    resizeObserver?.disconnect();
    chart?.destroy();
  });
</script>

<div bind:this={container} class="w-full overflow-hidden"></div>
