<script>
  import { onMount, onDestroy } from 'svelte';
  import uPlot from 'uplot';

  let { data = [[], [], []] } = $props();

  let container;
  let chart = null;
  let resizeObserver = null;

  onMount(() => {
    const width = container.clientWidth || 400;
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
          stroke: '#78716c',
          grid: { stroke: 'rgba(215, 209, 176, 0.08)' },
        },
        {
          stroke: '#D7D1B0',
          label: 'm/s',
          grid: { stroke: 'rgba(215, 209, 176, 0.08)' },
        },
        {
          side: 1,
          scale: 'rpm',
          stroke: '#a8a29e',
          label: 'RPM',
          grid: { show: false },
        },
      ],
      series: [
        {},
        {
          label: 'Linear (m/s)',
          stroke: '#D7D1B0',
          width: 2,
          fill: 'rgba(215, 209, 176, 0.10)',
        },
        {
          label: 'Motor Avg (RPM)',
          scale: 'rpm',
          stroke: '#ffffff',
          width: 1.5,
        },
      ],
    };

    chart = new uPlot(opts, data, container);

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
