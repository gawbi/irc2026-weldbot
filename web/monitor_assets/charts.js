/* Chart.js 4.6.1 is loaded locally before this file. No control requests are made here. */
(() => {
  'use strict';

  const FONT = '"Pretendard Variable", Pretendard, sans-serif';
  const COLORS = {
    blue: '#3F72AF', navy: '#112D4E', line: '#DBE2EF', text: '#52657D',
    paper: '#F9F7F7', laser: '#A36A20', hand: '#C55046',
  };
  let chart = null;
  let canvas = null;
  let details = null;
  let frame = 0;
  let source = { t: [], err: [], laser: [], marks: [] };

  const finite = value => typeof value === 'number' && Number.isFinite(value);
  const seconds = value => `${value.toLocaleString('ko-KR', { maximumFractionDigits: 2 })}초`;
  const degrees = value => `${value.toLocaleString('ko-KR', { maximumFractionDigits: 2 })}°`;

  function measurements() {
    const byTime = new Map();
    source.t.forEach((time, index) => {
      if (!finite(time) || time < 0) return;
      const error = source.err[index];
      const laser = source.laser[index];
      byTime.set(time, {
        time,
        error: finite(error) && error >= 0 ? error : null,
        laser: laser === true || laser === 1 ? 1 : laser === false || laser === 0 ? 0 : null,
      });
    });
    const samples = [...byTime.values()].sort((a, b) => a.time - b.time);
    const marks = [...new Set(source.marks.filter(t => finite(t) && t >= 0))].sort((a, b) => a - b);
    const hasData = samples.some(sample => sample.error !== null || sample.laser !== null) || marks.length > 0;
    const last = Math.max(samples.at(-1)?.time || 0, marks.at(-1) || 0);
    const need = Math.max(last, 10);
    const step = [2.5, 5, 10, 15, 20, 30, 60, 120, 300].find(value => value * 4 >= need) || Math.ceil(need / 4);
    const top = Math.max(10, Math.ceil(samples.reduce((max, sample) => Math.max(max, sample.error || 0), 0) / 5) * 5);
    return { samples, marks, hasData, step, span: step * 4, top };
  }

  const handLines = {
    id: 'monitorHandEvents',
    afterDatasetsDraw(instance) {
      const { ctx, scales } = instance;
      const events = instance.data.datasets[2].data;
      if (!events.length) return;
      ctx.save();
      ctx.strokeStyle = COLORS.hand;
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 4]);
      for (const event of events) {
        const x = scales.x.getPixelForValue(event.x);
        if (x < scales.x.left || x > scales.x.right) continue;
        ctx.beginPath();
        ctx.moveTo(x, scales.y.top);
        ctx.lineTo(x, scales.y.bottom);
        ctx.stroke();
      }
      ctx.restore();
    },
  };

  function configuration() {
    const stackedAxis = {
      type: 'linear', position: 'left', stack: 'signals', offset: false,
      border: { display: false },
      grid: { color: COLORS.line, drawTicks: false },
      ticks: { color: COLORS.text, font: { family: FONT, size: 10 }, padding: 8 },
    };
    return {
      type: 'line',
      plugins: [handLines],
      data: {
        datasets: [
          {
            label: '추종 오차', yAxisID: 'y', data: [],
            borderColor: COLORS.blue, backgroundColor: 'rgba(63, 114, 175, 0.09)',
            borderWidth: 2, tension: 0, fill: 'origin', spanGaps: false,
            pointRadius: context => context.dataset.data.length === 1 ? 3 : 0,
            pointHoverRadius: 4, pointHitRadius: 8,
            pointBackgroundColor: COLORS.blue,
          },
          {
            label: '레이저', yAxisID: 'laser', data: [],
            borderColor: COLORS.laser, backgroundColor: 'rgba(163, 106, 32, 0.1)',
            borderWidth: 1.5, stepped: 'before', fill: 'origin', spanGaps: false,
            pointRadius: context => context.dataset.data.length === 1 ? 3 : 0,
            pointHoverRadius: 3, pointHitRadius: 8, pointBackgroundColor: COLORS.laser,
          },
          {
            type: 'scatter', label: '손 감지', yAxisID: 'hand', data: [],
            showLine: false, pointStyle: 'triangle', pointRadius: 4, pointHoverRadius: 6,
            pointHitRadius: 8, borderColor: COLORS.hand, backgroundColor: COLORS.hand,
          },
        ],
      },
      options: {
        responsive: true, maintainAspectRatio: false, animation: false, parsing: false,
        locale: 'ko-KR', layout: { padding: { top: 4, right: 6 } },
        interaction: { mode: 'nearest', axis: 'x', intersect: false },
        plugins: {
          legend: {
            position: 'top', align: 'start', onClick: () => {},
            labels: { color: COLORS.text, boxWidth: 16, boxHeight: 3, padding: 14, font: { family: FONT, size: 11 } },
          },
          tooltip: {
            backgroundColor: COLORS.navy, titleColor: COLORS.paper, bodyColor: COLORS.paper,
            titleFont: { family: FONT, size: 12, weight: '500' },
            bodyFont: { family: FONT, size: 12 }, padding: 10, cornerRadius: 6,
            callbacks: {
              title: items => items.length ? `실행 ${seconds(items[0].parsed.x)}` : '',
              label: item => {
                if (item.datasetIndex === 0) return `추종 오차: ${degrees(item.parsed.y)}`;
                if (item.datasetIndex === 1) return `레이저: ${item.parsed.y === 1 ? '켜짐' : '꺼짐'}`;
                return '손 감지 시점';
              },
            },
          },
        },
        scales: {
          x: {
            type: 'linear', min: 0, max: 10,
            border: { display: false }, grid: { display: false },
            ticks: { color: COLORS.text, font: { family: FONT, size: 10 }, maxRotation: 0, maxTicksLimit: 5, callback: seconds },
          },
          // Chart.js stacks left axes from bottom to top in declaration order.
          hand: {
            ...stackedAxis, min: 0, max: 2, stackWeight: 0.7,
            grid: { drawOnChartArea: false, drawTicks: false },
            afterBuildTicks: axis => { axis.ticks = [{ value: 1 }]; },
            ticks: { ...stackedAxis.ticks, callback: () => '손 감지' },
          },
          laser: {
            ...stackedAxis, min: -0.25, max: 1.25, stackWeight: 1.3,
            grid: { drawOnChartArea: false, drawTicks: false },
            afterBuildTicks: axis => { axis.ticks = [{ value: 0 }, { value: 1 }]; },
            ticks: { ...stackedAxis.ticks, callback: value => value === 1 ? '켜짐' : '꺼짐' },
          },
          y: {
            ...stackedAxis, min: 0, max: 10, stackWeight: 5,
            ticks: { ...stackedAxis.ticks, maxTicksLimit: 4, callback: degrees },
          },
        },
      },
    };
  }

  function bindCanvas() {
    const next = document.getElementById('run-chart');
    if (canvas === next) return Boolean(canvas);
    if (details) details.removeEventListener('toggle', onToggle);
    if (chart) chart.destroy();
    chart = null;
    canvas = next;
    details = canvas?.closest('details') || null;
    if (details) details.addEventListener('toggle', onToggle);
    return Boolean(canvas);
  }

  function refresh() {
    frame = 0;
    if (!bindCanvas()) return;
    const data = measurements();
    const empty = document.getElementById('chart-empty');
    if (empty) empty.hidden = data.hasData;
    canvas.hidden = !data.hasData;
    canvas.setAttribute('role', 'img');
    canvas.setAttribute('aria-label', data.hasData
      ? `실행 시간에 따른 추종 오차와 레이저 상태. 손 감지 ${data.marks.length}회.`
      : '실행 기록이 없습니다.');
    if (!data.hasData) {
      if (chart) chart.destroy();
      chart = null;
      return;
    }
    if (details && !details.open) return;
    if (!window.Chart || canvas.parentElement.clientWidth === 0) return;
    if (!chart) chart = new window.Chart(canvas, configuration());
    chart.data.datasets[0].data = data.samples.map(sample => ({ x: sample.time, y: sample.error }));
    chart.data.datasets[1].data = data.samples.map(sample => ({ x: sample.time, y: sample.laser }));
    chart.data.datasets[2].data = data.marks.map(time => ({ x: time, y: 1 }));
    chart.options.scales.x.max = data.span;
    chart.options.scales.x.ticks.stepSize = data.step;
    chart.options.scales.y.max = data.top;
    chart.update('none');
  }

  function schedule() {
    if (!frame) frame = requestAnimationFrame(refresh);
  }

  function onToggle() {
    if (details?.open) resize();
  }

  function render(series) {
    const input = series || {};
    source = Object.fromEntries(['t', 'err', 'laser', 'marks'].map(key => [key, Array.isArray(input[key]) ? input[key].slice() : []]));
    schedule();
  }

  function resize() {
    if (chart && (!details || details.open)) chart.resize();
    schedule();
  }

  function destroy() {
    if (frame) cancelAnimationFrame(frame);
    frame = 0;
    if (details) details.removeEventListener('toggle', onToggle);
    if (chart) chart.destroy();
    chart = canvas = details = null;
  }

  window.monitorCharts = { render, resize, destroy };
  if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', schedule, { once: true });
  if (document.fonts) document.fonts.ready.then(resize);
  window.dispatchEvent(new Event('monitor-charts-ready'));
})();
