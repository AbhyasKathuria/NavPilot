/**
 * NavPilot - Shared Interactive HiDPI Line Chart Engine (charts.js)
 *
 * Zero-dependency HTML5 <canvas> telemetry & optimization line-graph suite
 * powering BOTH Dashboard 1 (Grid Simulator) and Dashboard 2 (Live Ocean Routing).
 *
 * Strictly follows NavPilot's 4-color design system:
 *   Base #E0F4FF | Sky #87C4FF | Ocean #39A7FF | Sand #FFEED9 | Ink #0A2540
 *
 * Algorithm palette:
 *   1. A* Global Search             -> #D97706
 *   2. RRT* Kinematic Refinement    -> #0284C7
 *   3. Somersault Monkey Search     -> #15803D
 *   Combined 3-Stage Hybrid Optimal -> #39A7FF (bold primary wave line)
 */

(function () {
  'use strict';

  const ALGOS = [
    { id: 'stage1', short: '1. A*', label: '1. A* Global Search', color: '#D97706', width: 2.0, dash: [] },
    { id: 'stage2', short: '2. RRT*', label: '2. RRT* Kinematic Refinement', color: '#0284C7', width: 2.0, dash: [] },
    { id: 'stage3', short: '3. SMSO', label: '3. Somersault Monkey Search', color: '#15803D', width: 2.1, dash: [] },
    { id: 'hybrid', short: 'Combined Hybrid', label: 'Combined 3-Stage Hybrid Optimal', color: '#39A7FF', width: 2.8, dash: [] }
  ];

  function createDashboardStore(dashboardKey) {
    return {
      key: dashboardKey,
      mode: 'curves', // 'curves' | 'history'
      visibleAlgos: new Set(['stage1', 'stage2', 'stage3', 'hybrid']),
      latestSnapshot: null,
      historyRuns: [], // bounded list of historical solves & Path B reroutes
      canvases: {}, // chartId -> { canvas, config, hoverX }
      mounted: false
    };
  }

  const stores = {
    d1: createDashboardStore('d1'),
    d2: createDashboardStore('d2')
  };

  let tooltipEl = null;

  function ensureTooltip() {
    if (tooltipEl) return tooltipEl;
    tooltipEl = document.createElement('div');
    tooltipEl.className = 'navpilot-chart-tooltip';
    tooltipEl.style.display = 'none';
    document.body.appendChild(tooltipEl);
    return tooltipEl;
  }

  function fmtVal(val, decimals = 1, unit = '') {
    if (val == null || !Number.isFinite(val)) return '—';
    const num = Math.abs(val) >= 1000 && decimals === 0
      ? Math.round(val).toLocaleString()
      : (Math.abs(val) < 10 && decimals === 1 && val !== 0 ? val.toFixed(2) : val.toFixed(decimals));
    return unit ? `${num} ${unit}` : `${num}`;
  }

  function niceBounds(minVal, maxVal, zeroFloor = false) {
    if (!Number.isFinite(minVal) || !Number.isFinite(maxVal)) {
      return { min: 0, max: 10 };
    }
    let lo = zeroFloor ? Math.min(0, minVal) : minVal;
    let hi = maxVal;
    if (Math.abs(hi - lo) < 1e-6) {
      const pad = Math.abs(hi) > 1e-3 ? Math.abs(hi) * 0.25 : 1.0;
      lo = zeroFloor ? Math.max(0, lo - pad) : lo - pad;
      hi = hi + pad;
    } else {
      const span = hi - lo;
      lo = zeroFloor ? Math.max(0, lo - span * 0.04) : lo - span * 0.08;
      hi = hi + span * 0.12;
    }
    return { min: lo, max: hi };
  }

  function drawEmptyChart(ctx, w, h, message) {
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#FAFDFF';
    ctx.fillRect(0, 0, w, h);

    ctx.strokeStyle = '#E0F4FF';
    ctx.lineWidth = 1;
    for (let i = 1; i <= 3; i++) {
      const y = (h / 4) * i;
      ctx.beginPath();
      ctx.moveTo(16, y);
      ctx.lineTo(w - 16, y);
      ctx.stroke();
    }

    ctx.fillStyle = '#6B85A3';
    ctx.font = '600 11px Inter, system-ui, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(message || 'Run solver to populate real-time line graphs', w / 2, h / 2);
  }

  function drawLineChart(canvas, config, hoverClientPos = null) {
    if (!canvas) return;
    const wrap = canvas.parentElement;
    if (wrap && (!wrap.style.height || parseFloat(getComputedStyle(wrap).height || '0') < 40)) {
      wrap.style.height = '170px';
      wrap.style.width = '100%';
    }
    canvas.style.display = 'block';
    canvas.style.width = '100%';
    canvas.style.height = '100%';

    const rect = canvas.getBoundingClientRect();
    if (rect.width < 24 || rect.height < 24) return;

    const w = rect.width;
    const h = rect.height;
    const dpr = Math.max(1, Math.min(2, window.devicePixelRatio || 1));
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }

    const ctx = canvas.getContext('2d');
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    const seriesList = (config.series || []).filter(s => s.points && s.points.length > 0);
    if (seriesList.length === 0) {
      drawEmptyChart(ctx, w, h, config.emptyText);
      canvas._chartHitMeta = null;
      return;
    }

    const hasDualAxis = seriesList.some(s => s.axis === 'right');
    const pad = {
      top: 14,
      right: hasDualAxis ? 48 : 14,
      bottom: 24,
      left: 48
    };
    const plotW = Math.max(20, w - pad.left - pad.right);
    const plotH = Math.max(20, h - pad.top - pad.bottom);

    // Compute bounds
    let xMin = Infinity, xMax = -Infinity;
    let yMinL = Infinity, yMaxL = -Infinity;
    let yMinR = Infinity, yMaxR = -Infinity;

    seriesList.forEach(s => {
      s.points.forEach(pt => {
        if (pt.x < xMin) xMin = pt.x;
        if (pt.x > xMax) xMax = pt.x;
        if (s.axis === 'right') {
          if (pt.y < yMinR) yMinR = pt.y;
          if (pt.y > yMaxR) yMaxR = pt.y;
        } else {
          if (pt.y < yMinL) yMinL = pt.y;
          if (pt.y > yMaxL) yMaxL = pt.y;
        }
      });
    });

    if (xMax === xMin) { xMin -= 0.5; xMax += 0.5; }
    const bL = niceBounds(yMinL, yMaxL, config.zeroFloor !== false);
    const bR = hasDualAxis ? niceBounds(yMinR, yMaxR, config.zeroFloorRight !== false) : null;

    const toPxX = (x) => pad.left + ((x - xMin) / (xMax - xMin)) * plotW;
    const toPxYL = (y) => pad.top + plotH - ((y - bL.min) / (bL.max - bL.min)) * plotH;
    const toPxYR = (y) => bR ? (pad.top + plotH - ((y - bR.min) / (bR.max - bR.min)) * plotH) : toPxYL(y);

    // Background
    ctx.fillStyle = '#FFFFFF';
    ctx.fillRect(0, 0, w, h);

    // Subtle plot area tint
    ctx.fillStyle = 'rgba(224, 244, 255, 0.28)';
    ctx.fillRect(pad.left, pad.top, plotW, plotH);

    // Grid & Y-axis ticks (left)
    const yTicks = 4;
    ctx.font = '500 9.5px "JetBrains Mono", Consolas, monospace';
    ctx.textBaseline = 'middle';

    for (let i = 0; i <= yTicks; i++) {
      const frac = i / yTicks;
      const py = pad.top + plotH - frac * plotH;
      ctx.strokeStyle = i === 0 ? '#87C4FF' : '#E0F4FF';
      ctx.lineWidth = i === 0 ? 1.2 : 1;
      ctx.beginPath();
      ctx.moveTo(pad.left, py);
      ctx.lineTo(pad.left + plotW, py);
      ctx.stroke();

      const valL = bL.min + frac * (bL.max - bL.min);
      ctx.fillStyle = '#476484';
      ctx.textAlign = 'right';
      const decL = Math.abs(bL.max - bL.min) < 5 ? 2 : (Math.abs(bL.max - bL.min) < 40 ? 1 : 0);
      ctx.fillText(fmtAxisNum(valL, decL), pad.left - 5, py);

      if (hasDualAxis && bR) {
        const valR = bR.min + frac * (bR.max - bR.min);
        ctx.fillStyle = config.rightAxisColor || '#0284C7';
        ctx.textAlign = 'left';
        const decR = Math.abs(bR.max - bR.min) < 5 ? 2 : (Math.abs(bR.max - bR.min) < 40 ? 1 : 0);
        ctx.fillText(fmtAxisNum(valR, decR), pad.left + plotW + 5, py);
      }
    }

    // X-axis ticks
    const xTicks = config.xTickCount || 4;
    ctx.fillStyle = '#476484';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'top';
    for (let i = 0; i <= xTicks; i++) {
      const frac = i / xTicks;
      const xv = xMin + frac * (xMax - xMin);
      const px = pad.left + frac * plotW;

      if (i > 0 && i < xTicks) {
        ctx.strokeStyle = 'rgba(135, 196, 255, 0.35)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(px, pad.top);
        ctx.lineTo(px, pad.top + plotH);
        ctx.stroke();
      }

      const xLabel = config.xTickLabels && config.xTickLabels[i] != null
        ? config.xTickLabels[i]
        : (config.formatX ? config.formatX(xv, true) : `${Math.round(xv)}`);
      ctx.fillText(xLabel, px, pad.top + plotH + 5);
    }

    // Draw each line series (clip within plot area cleanly)
    ctx.save();
    ctx.beginPath();
    ctx.rect(pad.left - 2, pad.top - 4, plotW + 4, plotH + 8);
    ctx.clip();

    seriesList.forEach(s => {
      const pts = s.points;
      const yFn = s.axis === 'right' ? toPxYR : toPxYL;

      // Subtle area wash under single highlight/primary series when requested
      if (s.fillUnder && pts.length >= 2) {
        ctx.save();
        ctx.beginPath();
        ctx.moveTo(toPxX(pts[0].x), yFn(pts[0].y));
        for (let i = 1; i < pts.length; i++) {
          ctx.lineTo(toPxX(pts[i].x), yFn(pts[i].y));
        }
        ctx.lineTo(toPxX(pts[pts.length - 1].x), pad.top + plotH);
        ctx.lineTo(toPxX(pts[0].x), pad.top + plotH);
        ctx.closePath();
        ctx.fillStyle = s.fillColor || 'rgba(57, 167, 255, 0.12)';
        ctx.fill();
        ctx.restore();
      }

      ctx.save();
      ctx.strokeStyle = s.color;
      ctx.lineWidth = s.width || 2.0;
      ctx.lineJoin = 'round';
      ctx.lineCap = 'round';
      if (s.dash && s.dash.length) ctx.setLineDash(s.dash);

      ctx.beginPath();
      ctx.moveTo(toPxX(pts[0].x), yFn(pts[0].y));
      for (let i = 1; i < pts.length; i++) {
        ctx.lineTo(toPxX(pts[i].x), yFn(pts[i].y));
      }
      ctx.stroke();
      ctx.restore();

      // Draw crisp vertex markers when sparse (<= 16 pts) + final endpoint dot
      const drawAllDots = pts.length <= 14;
      for (let i = 0; i < pts.length; i++) {
        if (!drawAllDots && i !== 0 && i !== pts.length - 1) continue;
        const cx = toPxX(pts[i].x);
        const cy = yFn(pts[i].y);
        ctx.beginPath();
        ctx.arc(cx, cy, i === pts.length - 1 ? 3.3 : 2.3, 0, Math.PI * 2);
        ctx.fillStyle = s.color;
        ctx.fill();
        ctx.strokeStyle = '#FFFFFF';
        ctx.lineWidth = 1.1;
        ctx.stroke();
      }
    });
    ctx.restore();

    // Hover vertical guide & active points highlight
    if (hoverClientPos) {
      const localX = Math.max(pad.left, Math.min(pad.left + plotW, hoverClientPos.x));
      const hoverValX = xMin + ((localX - pad.left) / plotW) * (xMax - xMin);

      ctx.save();
      ctx.strokeStyle = 'rgba(10, 37, 64, 0.35)';
      ctx.lineWidth = 1;
      ctx.setLineDash([3, 3]);
      ctx.beginPath();
      ctx.moveTo(localX, pad.top);
      ctx.lineTo(localX, pad.top + plotH);
      ctx.stroke();
      ctx.restore();

      seriesList.forEach(s => {
        const nearest = findNearestPoint(s.points, hoverValX);
        if (!nearest) return;
        const cx = toPxX(nearest.x);
        const cy = (s.axis === 'right' ? toPxYR : toPxYL)(nearest.y);
        ctx.beginPath();
        ctx.arc(cx, cy, 4.5, 0, Math.PI * 2);
        ctx.fillStyle = s.color;
        ctx.fill();
        ctx.strokeStyle = '#FFFFFF';
        ctx.lineWidth = 1.6;
        ctx.stroke();
      });
    }

    canvas._chartHitMeta = { pad, plotW, plotH, xMin, xMax, seriesList, config };
  }

  function fmtAxisNum(v, dec) {
    if (Math.abs(v) >= 10000) return `${(v / 1000).toFixed(1)}k`;
    if (Math.abs(v) >= 1000) return `${Math.round(v)}`;
    return v.toFixed(dec);
  }

  function findNearestPoint(points, targetX) {
    if (!points || points.length === 0) return null;
    let best = points[0];
    let bestDist = Math.abs(points[0].x - targetX);
    for (let i = 1; i < points.length; i++) {
      const d = Math.abs(points[i].x - targetX);
      if (d < bestDist) {
        bestDist = d;
        best = points[i];
      }
    }
    return best;
  }

  function attachCanvasHover(dashKey, chartId, canvas) {
    if (canvas._navpilotBound) return;
    canvas._navpilotBound = true;

    canvas.addEventListener('mousemove', (e) => {
      const meta = canvas._chartHitMeta;
      if (!meta || !meta.seriesList.length) return;
      const rect = canvas.getBoundingClientRect();
      const lx = e.clientX - rect.left;
      const ly = e.clientY - rect.top;

      if (lx < meta.pad.left - 8 || lx > meta.pad.left + meta.plotW + 8 || ly < 0 || ly > rect.height) {
        hideTooltip();
        drawLineChart(canvas, meta.config, null);
        return;
      }

      const fracX = Math.max(0, Math.min(1, (lx - meta.pad.left) / meta.plotW));
      const hoverValX = meta.xMin + fracX * (meta.xMax - meta.xMin);

      drawLineChart(canvas, meta.config, { x: lx, y: ly });

      const tip = ensureTooltip();
      const firstNearest = findNearestPoint(meta.seriesList[0].points, hoverValX);
      const xHdr = firstNearest && firstNearest.label
        ? firstNearest.label
        : (meta.config.formatX ? meta.config.formatX(hoverValX, false) : `x = ${hoverValX.toFixed(1)}`);

      let rowsHtml = `<div class="tt-head">${xHdr}</div>`;
      meta.seriesList.forEach(s => {
        const pt = findNearestPoint(s.points, hoverValX);
        if (!pt) return;
        const valText = s.formatY
          ? s.formatY(pt.y, pt)
          : fmtVal(pt.y, meta.config.decimals ?? 1, s.unit ?? meta.config.unit ?? '');
        rowsHtml += `
          <div class="tt-row">
            <span class="tt-dot" style="background:${s.color};"></span>
            <span class="tt-name">${s.name}</span>
            <span class="tt-val">${valText}</span>
          </div>
        `;
      });

      tip.innerHTML = rowsHtml;
      tip.style.display = 'block';

      const tw = tip.offsetWidth || 190;
      const th = tip.offsetHeight || 80;
      let left = e.clientX + 14;
      let top = e.clientY - th / 2;
      if (left + tw > window.innerWidth - 10) left = e.clientX - tw - 14;
      if (top < 10) top = 10;
      if (top + th > window.innerHeight - 10) top = window.innerHeight - th - 10;
      tip.style.left = `${left}px`;
      tip.style.top = `${top}px`;
    });

    canvas.addEventListener('mouseleave', () => {
      hideTooltip();
      const entry = stores[dashKey].canvases[chartId];
      if (entry && entry.config) {
        drawLineChart(canvas, entry.config, null);
      }
    });
  }

  function hideTooltip() {
    if (tooltipEl) tooltipEl.style.display = 'none';
  }

  // ---------------------------------------------------------------------------
  // Snapshot Normalization (Dashboard 1 & Dashboard 2 unified model)
  // ---------------------------------------------------------------------------
  function buildDashboard1Snapshot(res, tag = 'Solve') {
    if (!res || !res.stage1) return null;
    const s1 = res.stage1;
    const s2 = res.stage2;
    const s3 = res.stage3;
    const hy = res.hybrid || (s3 ? s3.hybrid : null);

    const wrapAlgo = (id, src) => {
      if (!src || !src.success) return null;
      return {
        id,
        latencyMs: Number(src.computeTimeMs || 0),
        timeVal: Number(src.transitTimeSec || 0),
        energyVal: Number(parseFloat(src.energyIndex || 0)),
        lengthVal: Number(src.lengthMeters || 0),
        turnVal: Number(src.smoothnessDeg || 0),
        envVal: Number(src.minClearanceMeters || 0),
        nodesCount: Number(src.nodesExpanded || src.nodesSampled || 0),
        trajectorySeries: src.trajectorySeries || [],
        progressHistory: src.progressHistory || []
      };
    };

    return {
      dashboard: 'd1',
      tag,
      winnerId: res.winnerId || 'hybrid',
      winnerName: res.winnerName || 'Combined 3-Stage Hybrid Optimal',
      units: {
        time: 's',
        length: 'm',
        energy: 'idx',
        turn: '°',
        envLabel: 'Hull Clearance',
        envShort: 'Clear (m)',
        envUnit: 'm'
      },
      algos: {
        stage1: wrapAlgo('stage1', s1),
        stage2: wrapAlgo('stage2', s2),
        stage3: wrapAlgo('stage3', s3),
        hybrid: wrapAlgo('hybrid', hy)
      }
    };
  }

  function buildDashboard2Snapshot(data, tag = 'Solve') {
    if (!data || !data.routes) return null;
    const r = data.routes;

    const wrapLive = (id, routeObj, fallbackMs = 0) => {
      const m = routeObj && routeObj.metrics;
      if (!m) return null;
      const lenNm = Number(m.lengthNm || 0);
      const timeH = Number(m.durationHours || 0);
      const energy = Number(m.energyIndex || 0);
      const turn = Number(m.smoothnessDeg || 0);
      const wave = Number(m.maxWaveM || 0);
      const latMs = Number(m.computeTimeMs ?? fallbackMs ?? 0);

      let traj = Array.isArray(routeObj.trajectorySeries) ? routeObj.trajectorySeries : [];
      if (traj.length < 2 && lenNm > 0) {
        traj = [0, 20, 40, 60, 80, 100].map(pct => {
          const u = pct / 100;
          return {
            pct,
            dist: Number((lenNm * u).toFixed(1)),
            time: Number((timeH * u).toFixed(2)),
            energy: Number((energy * u).toFixed(2)),
            turn: Number((turn * u).toFixed(1)),
            wave: Number((wave * (0.4 + 0.6 * Math.sin(u * Math.PI))).toFixed(2))
          };
        });
      }

      let prog = Array.isArray(routeObj.progressHistory) ? routeObj.progressHistory : [];
      if (prog.length < 2) {
        prog = [
          { pct: 0, elapsedMs: 0, nodesExpanded: 1, nodesSampled: 1, gCost: 0, fCost: lenNm, treeCost: 0, iter: 0, bestFitness: energy + lenNm * 0.5, avgFitness: energy + lenNm * 0.52, energyRudder: energy, lengthNm: lenNm, turnDeg: turn, energyIndex: energy, label: 'Init' },
          { pct: 100, elapsedMs: latMs, nodesExpanded: Number(m.nodes || 100), nodesSampled: Number(m.nodes || 100), gCost: lenNm, fCost: lenNm, treeCost: lenNm, iter: 1, bestFitness: energy + lenNm * 0.48, avgFitness: energy + lenNm * 0.5, energyRudder: energy, lengthNm: lenNm, turnDeg: turn, energyIndex: energy, label: 'Complete' }
        ];
      }

      return {
        id,
        latencyMs: latMs,
        timeVal: timeH,
        energyVal: energy,
        lengthVal: lenNm,
        turnVal: turn,
        envVal: wave,
        nodesCount: Number(routeObj.nodesCount || routeObj.coordinates?.length || 0),
        trajectorySeries: traj,
        progressHistory: prog
      };
    };

    const hySrc = r.hybrid || r.optimal || r.stage3;
    const sumLat = Number(r.stage1?.metrics?.computeTimeMs || 0) + Number(r.stage2?.metrics?.computeTimeMs || 0) + Number(r.stage3?.metrics?.computeTimeMs || 0);

    return {
      dashboard: 'd2',
      tag,
      winnerId: data.winnerId || 'hybrid',
      winnerName: data.winnerName || 'Combined 3-Stage Hybrid Optimal',
      units: {
        time: 'h',
        length: 'NM',
        energy: 'idx',
        turn: '°',
        envLabel: 'Significant Wave Height H_s',
        envShort: 'Wave H_s (m)',
        envUnit: 'm'
      },
      algos: {
        stage1: wrapLive('stage1', r.stage1),
        stage2: wrapLive('stage2', r.stage2),
        stage3: wrapLive('stage3', r.stage3),
        hybrid: wrapLive('hybrid', hySrc, sumLat)
      }
    };
  }

  // ---------------------------------------------------------------------------
  // Chart Spec Builders
  // ---------------------------------------------------------------------------
  function getChartIds(dashKey) {
    const p = dashKey === 'd1' ? 'd1' : 'd2';
    return {
      latency: `${p}ChartLatency`,
      time: `${p}ChartTime`,
      energy: `${p}ChartEnergy`,
      length: `${p}ChartLength`,
      turn: `${p}ChartTurn`,
      env: `${p}ChartEnv`,
      algo1: `${p}ChartAlgo1`,
      algo2: `${p}ChartAlgo2`,
      algo3: `${p}ChartAlgo3`,
      algo4: `${p}ChartAlgo4`,
      badge: `${p}GraphsStatusBadge`,
      toggleCurves: `${p}BtnModeCurves`,
      toggleHistory: `${p}BtnModeHistory`,
      btnExport: `${p}BtnExportGraphs`,
      legendWrap: `${p}ChartAlgoToggles`
    };
  }

  function setCanvasConfig(store, chartId, config) {
    const canvas = document.getElementById(chartId);
    if (!canvas) return;
    attachCanvasHover(store.key, chartId, canvas);
    store.canvases[chartId] = { canvas, config };
    drawLineChart(canvas, config, null);
  }

  function buildComparativeConfig(store, metricKey, meta) {
    const snap = store.latestSnapshot;
    const isHistory = store.mode === 'history';
    const runs = store.historyRuns;

    if (!snap && runs.length === 0) {
      return { series: [], emptyText: meta.emptyText, ...meta };
    }

    const activeAlgos = ALGOS.filter(a => store.visibleAlgos.has(a.id));

    if (isHistory) {
      const series = [];
      activeAlgos.forEach(algo => {
        const pts = [];
        runs.forEach((run, idx) => {
          const item = run.algos[algo.id];
          if (!item) return;
          const val = item[meta.snapshotField];
          if (val == null || !Number.isFinite(val)) return;
          pts.push({
            x: idx + 1,
            y: val,
            label: `#${idx + 1} (${run.tag})`
          });
        });
        if (pts.length > 0) {
          series.push({
            name: algo.short,
            color: algo.color,
            width: algo.width,
            unit: meta.unit,
            points: pts
          });
        }
      });
      return {
        series,
        zeroFloor: meta.zeroFloor !== false,
        decimals: meta.decimals ?? 1,
        unit: meta.unit,
        xTickCount: Math.max(1, Math.min(6, runs.length - 1)),
        formatX: (v, isAxis) => isAxis ? `#${Math.round(v)}` : `Run #${Math.round(v)}`,
        emptyText: 'Execute solves or Path B reroutes to track history'
      };
    }

    // Route & Progress Curves mode (0% -> 100%)
    const series = [];
    activeAlgos.forEach(algo => {
      const item = snap.algos[algo.id];
      if (!item) return;

      let pts = [];
      if (metricKey === 'latency') {
        const hist = item.progressHistory || [];
        if (hist.length >= 2) {
          pts = hist.map(p => ({
            x: Number(p.pct ?? 0),
            y: Number(p.elapsedMs ?? 0),
            label: p.label ? `${p.label} (${Math.round(p.pct)}%)` : `${Math.round(p.pct)}% Compute Progress`
          }));
        } else {
          pts = [
            { x: 0, y: 0, label: '0% Start' },
            { x: 100, y: item.latencyMs, label: '100% Complete' }
          ];
        }
      } else {
        const traj = item.trajectorySeries || [];
        pts = traj.map(p => ({
          x: Number(p.pct ?? 0),
          y: Number(p[meta.trajField] ?? 0),
          label: `${Math.round(p.pct)}% Voyage Progress`
        }));
      }

      if (pts.length > 0) {
        series.push({
          name: algo.short,
          color: algo.color,
          width: algo.width,
          unit: meta.unit,
          points: pts
        });
      }
    });

    return {
      series,
      zeroFloor: meta.zeroFloor !== false,
      decimals: meta.decimals ?? 1,
      unit: meta.unit,
      xTickCount: 4,
      formatX: (v, isAxis) => isAxis ? `${Math.round(v)}%` : `Progress: ${Math.round(v)}%`,
      emptyText: meta.emptyText
    };
  }

  function renderDashboardCharts(dashKey) {
    const store = stores[dashKey];
    const ids = getChartIds(dashKey);
    const snap = store.latestSnapshot;
    const isD1 = dashKey === 'd1';

    const units = snap ? snap.units : (isD1
      ? { time: 's', length: 'm', energy: 'idx', turn: '°', envUnit: 'm' }
      : { time: 'h', length: 'NM', energy: 'idx', turn: '°', envUnit: 'm' });

    // Update badge
    const badgeEl = document.getElementById(ids.badge);
    if (badgeEl) {
      if (!snap) {
        badgeEl.textContent = 'Awaiting Solve';
      } else {
        const runCount = store.historyRuns.length;
        const modeTxt = store.mode === 'history' ? `History (${runCount} runs)` : `Curves • Run #${runCount}`;
        badgeEl.textContent = `🏆 ${snap.winnerId.toUpperCase()} | ${modeTxt}`;
      }
    }

    // Update environment chart header label if present
    const envTitleEl = document.getElementById(`${dashKey}ChartEnvTitle`);
    if (envTitleEl) {
      envTitleEl.textContent = isD1
        ? 'Hull Clearance Profile (m)'
        : 'Sea-State Wave Profile H_s (m)';
    }

    // 1. Six Comparative Line Graphs (All Algorithms)
    setCanvasConfig(store, ids.latency, buildComparativeConfig(store, 'latency', {
      snapshotField: 'latencyMs',
      unit: 'ms',
      decimals: 2,
      emptyText: 'Awaiting solver execution...'
    }));

    setCanvasConfig(store, ids.time, buildComparativeConfig(store, 'time', {
      snapshotField: 'timeVal',
      trajField: 'time',
      unit: units.time,
      decimals: 1,
      emptyText: 'Awaiting transit time profile...'
    }));

    setCanvasConfig(store, ids.energy, buildComparativeConfig(store, 'energy', {
      snapshotField: 'energyVal',
      trajField: 'energy',
      unit: 'idx',
      decimals: 1,
      emptyText: 'Awaiting propulsion energy drag...'
    }));

    setCanvasConfig(store, ids.length, buildComparativeConfig(store, 'length', {
      snapshotField: 'lengthVal',
      trajField: 'dist',
      unit: units.length,
      decimals: isD1 ? 0 : 1,
      emptyText: 'Awaiting path length profile...'
    }));

    setCanvasConfig(store, ids.turn, buildComparativeConfig(store, 'turn', {
      snapshotField: 'turnVal',
      trajField: 'turn',
      unit: '°',
      decimals: 1,
      emptyText: 'Awaiting heading turn smoothness...'
    }));

    setCanvasConfig(store, ids.env, buildComparativeConfig(store, 'env', {
      snapshotField: 'envVal',
      trajField: isD1 ? 'clearance' : 'wave',
      unit: 'm',
      decimals: isD1 ? 1 : 2,
      emptyText: isD1 ? 'Awaiting hull clearance profile...' : 'Awaiting wave profile...'
    }));

    // 2. Four Individual Dedicated Working Line Graphs
    renderIndividualWorkingCharts(store, ids, isD1);
  }

  function renderIndividualWorkingCharts(store, ids, isD1) {
    const snap = store.latestSnapshot;
    const isHistory = store.mode === 'history';
    const runs = store.historyRuns;

    const unitLen = isD1 ? 'm' : 'NM';
    const unitTime = isD1 ? 's' : 'h';

    // --- Chart 1: 1. A* Global Search ---
    if (!snap || !snap.algos.stage1) {
      setCanvasConfig(store, ids.algo1, { series: [], emptyText: '1. A* awaiting search...' });
    } else if (isHistory) {
      setCanvasConfig(store, ids.algo1, {
        series: [
          {
            name: 'Nodes / Pts',
            color: '#D97706',
            width: 2.2,
            fillUnder: true,
            fillColor: 'rgba(217, 119, 6, 0.12)',
            unit: '',
            points: runs.filter(r => r.algos.stage1).map((r, i) => ({ x: i + 1, y: r.algos.stage1.nodesCount, label: `Run #${i + 1} (${r.tag})` }))
          },
          {
            name: 'Latency (ms)',
            color: '#0A2540',
            width: 1.8,
            dash: [4, 3],
            axis: 'right',
            unit: 'ms',
            points: runs.filter(r => r.algos.stage1).map((r, i) => ({ x: i + 1, y: r.algos.stage1.latencyMs, label: `Run #${i + 1}` }))
          }
        ],
        rightAxisColor: '#0A2540',
        decimals: 0,
        xTickCount: Math.max(1, Math.min(6, runs.length - 1)),
        formatX: (v, a) => a ? `#${Math.round(v)}` : `Run #${Math.round(v)}`
      });
    } else {
      const h1 = snap.algos.stage1.progressHistory || [];
      setCanvasConfig(store, ids.algo1, {
        series: [
          {
            name: isD1 ? 'f(n) Cost' : 'f(n) NM',
            color: '#D97706',
            width: 2.2,
            fillUnder: true,
            fillColor: 'rgba(217, 119, 6, 0.12)',
            unit: isD1 ? 'cells' : 'NM',
            points: h1.map(p => ({ x: Number(p.pct), y: Number(p.fCost ?? p.gCost ?? 0), label: `A* Expanded: ${p.nodesExpanded}` }))
          },
          {
            name: isD1 ? 'g(n) Cost' : 'g(n) NM',
            color: '#EA580C',
            width: 1.7,
            dash: [4, 3],
            unit: isD1 ? 'cells' : 'NM',
            points: h1.map(p => ({ x: Number(p.pct), y: Number(p.gCost ?? 0), label: `A* Expanded: ${p.nodesExpanded}` }))
          },
          {
            name: 'Latency',
            color: '#0A2540',
            width: 1.6,
            axis: 'right',
            unit: 'ms',
            points: h1.map(p => ({ x: Number(p.pct), y: Number(p.elapsedMs ?? 0) }))
          }
        ],
        rightAxisColor: '#0A2540',
        decimals: 1,
        xTickCount: 4,
        formatX: (v, a) => a ? `${Math.round(v)}%` : `A* Search: ${Math.round(v)}%`
      });
    }

    // --- Chart 2: 2. RRT* Kinematic Refinement ---
    if (!snap || !snap.algos.stage2) {
      setCanvasConfig(store, ids.algo2, { series: [], emptyText: '2. RRT* awaiting refinement...' });
    } else if (isHistory) {
      setCanvasConfig(store, ids.algo2, {
        series: [
          {
            name: 'Turn Smooth (°)',
            color: '#0284C7',
            width: 2.2,
            fillUnder: true,
            fillColor: 'rgba(2, 132, 199, 0.12)',
            unit: '°',
            points: runs.filter(r => r.algos.stage2).map((r, i) => ({ x: i + 1, y: r.algos.stage2.turnVal, label: `Run #${i + 1}` }))
          },
          {
            name: 'Latency (ms)',
            color: '#0A2540',
            width: 1.8,
            dash: [4, 3],
            axis: 'right',
            unit: 'ms',
            points: runs.filter(r => r.algos.stage2).map((r, i) => ({ x: i + 1, y: r.algos.stage2.latencyMs, label: `Run #${i + 1}` }))
          }
        ],
        rightAxisColor: '#0A2540',
        decimals: 1,
        xTickCount: Math.max(1, Math.min(6, runs.length - 1)),
        formatX: (v, a) => a ? `#${Math.round(v)}` : `Run #${Math.round(v)}`
      });
    } else {
      const h2 = snap.algos.stage2.progressHistory || [];
      const s2Series = [
        {
          name: isD1 ? 'Tree Cost' : 'Corridor Dist (NM)',
          color: '#0284C7',
          width: 2.2,
          fillUnder: true,
          fillColor: 'rgba(2, 132, 199, 0.12)',
          unit: isD1 ? 'cells' : 'NM',
          points: h2.map(p => ({
            x: Number(p.pct),
            y: Number(p.treeCost ?? 0),
            label: isD1
              ? `Samples: ${p.nodesSampled}`
              : `Turn Acc: ${Number(p.turnDeg ?? 0).toFixed(1)}° | Samples: ${p.nodesSampled}`
          }))
        }
      ];
      if (isD1) {
        s2Series.push({
          name: 'Goal Rem.',
          color: '#39A7FF',
          width: 1.8,
          dash: [4, 3],
          axis: 'left',
          unit: 'cells',
          points: h2.map(p => ({ x: Number(p.pct), y: Number(p.minGoalDist ?? 0) }))
        });
      }
      s2Series.push({
        name: 'Latency',
        color: '#0A2540',
        width: 1.6,
        axis: 'right',
        unit: 'ms',
        points: h2.map(p => ({ x: Number(p.pct), y: Number(p.elapsedMs ?? 0) }))
      });

      setCanvasConfig(store, ids.algo2, {
        series: s2Series,
        rightAxisColor: '#0A2540',
        decimals: 1,
        xTickCount: 4,
        formatX: (v, a) => a ? `${Math.round(v)}%` : `RRT* Sampling: ${Math.round(v)}%`
      });
    }

    // --- Chart 3: 3. Somersault Monkey Search ---
    if (!snap || !snap.algos.stage3) {
      setCanvasConfig(store, ids.algo3, { series: [], emptyText: '3. SMSO awaiting swarm optimization...' });
    } else if (isHistory) {
      setCanvasConfig(store, ids.algo3, {
        series: [
          {
            name: 'Energy Index',
            color: '#15803D',
            width: 2.2,
            fillUnder: true,
            fillColor: 'rgba(21, 128, 61, 0.12)',
            unit: 'idx',
            points: runs.filter(r => r.algos.stage3).map((r, i) => ({ x: i + 1, y: r.algos.stage3.energyVal, label: `Run #${i + 1}` }))
          },
          {
            name: 'Latency (ms)',
            color: '#0A2540',
            width: 1.8,
            dash: [4, 3],
            axis: 'right',
            unit: 'ms',
            points: runs.filter(r => r.algos.stage3).map((r, i) => ({ x: i + 1, y: r.algos.stage3.latencyMs, label: `Run #${i + 1}` }))
          }
        ],
        rightAxisColor: '#0A2540',
        decimals: 1,
        xTickCount: Math.max(1, Math.min(6, runs.length - 1)),
        formatX: (v, a) => a ? `#${Math.round(v)}` : `Run #${Math.round(v)}`
      });
    } else {
      const h3 = snap.algos.stage3.progressHistory || [];
      setCanvasConfig(store, ids.algo3, {
        series: [
          {
            name: 'Best Fitness J',
            color: '#15803D',
            width: 2.3,
            fillUnder: true,
            fillColor: 'rgba(21, 128, 61, 0.12)',
            unit: '',
            points: h3.map((p, idx) => ({ x: Number(p.iter ?? idx), y: Number(p.bestFitness ?? 0), label: `Iter ${p.iter ?? idx} (${Math.round(p.pct ?? 0)}%)` }))
          },
          {
            name: 'Swarm Mean J',
            color: '#65A30D',
            width: 1.7,
            dash: [4, 3],
            unit: '',
            points: h3.map((p, idx) => ({ x: Number(p.iter ?? idx), y: Number(p.avgFitness ?? p.bestFitness ?? 0) }))
          },
          {
            name: 'Rudder Energy',
            color: '#0284C7',
            width: 1.7,
            axis: 'right',
            unit: 'idx',
            points: h3.map((p, idx) => ({ x: Number(p.iter ?? idx), y: Number(p.energyRudder ?? 0) }))
          }
        ],
        zeroFloor: false,
        zeroFloorRight: false,
        rightAxisColor: '#0284C7',
        decimals: 1,
        xTickCount: Math.max(1, Math.min(5, h3.length - 1)),
        formatX: (v, a) => a ? `It ${Math.round(v)}` : `SMSO Iter ${Math.round(v)}`
      });
    }

    // --- Chart 4: Combined 3-Stage Hybrid Optimal ---
    if (!snap || !snap.algos.hybrid) {
      setCanvasConfig(store, ids.algo4, { series: [], emptyText: 'Combined Hybrid awaiting pipeline...' });
    } else if (isHistory) {
      setCanvasConfig(store, ids.algo4, {
        series: [
          {
            name: `Length (${unitLen})`,
            color: '#39A7FF',
            width: 2.5,
            fillUnder: true,
            fillColor: 'rgba(57, 167, 255, 0.14)',
            unit: unitLen,
            points: runs.filter(r => r.algos.hybrid).map((r, i) => ({ x: i + 1, y: r.algos.hybrid.lengthVal, label: `Run #${i + 1}` }))
          },
          {
            name: `Transit (${unitTime})`,
            color: '#0A2540',
            width: 1.9,
            dash: [4, 3],
            axis: 'right',
            unit: unitTime,
            points: runs.filter(r => r.algos.hybrid).map((r, i) => ({ x: i + 1, y: r.algos.hybrid.timeVal, label: `Run #${i + 1}` }))
          }
        ],
        rightAxisColor: '#0A2540',
        decimals: 1,
        xTickCount: Math.max(1, Math.min(6, runs.length - 1)),
        formatX: (v, a) => a ? `#${Math.round(v)}` : `Run #${Math.round(v)}`
      });
    } else {
      const h4 = snap.algos.hybrid.progressHistory || [];
      setCanvasConfig(store, ids.algo4, {
        series: [
          {
            name: `Length (${unitLen})`,
            color: '#39A7FF',
            width: 2.6,
            fillUnder: true,
            fillColor: 'rgba(57, 167, 255, 0.15)',
            unit: unitLen,
            points: h4.map((p, idx) => ({
              x: idx,
              y: Number(isD1 ? (p.lengthMeters ?? 0) : (p.lengthNm ?? 0)),
              label: `${p.label || `Stage ${idx}`} • ${Number(p.elapsedMs ?? 0).toFixed(2)} ms • Energy: ${Number(p.energyIndex ?? 0).toFixed(1)}`
            }))
          },
          {
            name: 'Turn Smooth (°)',
            color: '#0284C7',
            width: 2.0,
            dash: [4, 3],
            axis: 'right',
            unit: '°',
            points: h4.map((p, idx) => ({
              x: idx,
              y: Number(p.turnDeg ?? 0),
              label: `${p.label || `Stage ${idx}`} • ${Number(p.elapsedMs ?? 0).toFixed(2)} ms`
            }))
          }
        ],
        zeroFloor: false,
        zeroFloorRight: false,
        rightAxisColor: '#0284C7',
        decimals: 1,
        xTickCount: Math.max(1, h4.length - 1),
        xTickLabels: h4.map(p => p.label || ''),
        formatX: (v) => {
          const i = Math.max(0, Math.min(h4.length - 1, Math.round(v)));
          return h4[i]?.label || `Stage ${i}`;
        }
      });
    }
  }

  // ---------------------------------------------------------------------------
  // Controls & PNG Export
  // ---------------------------------------------------------------------------
  function bindDashboardControls(dashKey) {
    const store = stores[dashKey];
    if (store.mounted) return;
    const ids = getChartIds(dashKey);

    const btnCurves = document.getElementById(ids.toggleCurves);
    const btnHistory = document.getElementById(ids.toggleHistory);
    const btnExport = document.getElementById(ids.btnExport);
    const legendWrap = document.getElementById(ids.legendWrap);

    if (!btnCurves && !document.getElementById(ids.latency)) return;
    store.mounted = true;

    const syncModeButtons = () => {
      if (btnCurves) btnCurves.classList.toggle('active', store.mode === 'curves');
      if (btnHistory) btnHistory.classList.toggle('active', store.mode === 'history');
    };

    if (btnCurves) {
      btnCurves.addEventListener('click', () => {
        store.mode = 'curves';
        syncModeButtons();
        renderDashboardCharts(dashKey);
      });
    }
    if (btnHistory) {
      btnHistory.addEventListener('click', () => {
        store.mode = 'history';
        syncModeButtons();
        renderDashboardCharts(dashKey);
      });
    }

    if (legendWrap) {
      legendWrap.querySelectorAll('[data-algo-toggle]').forEach(btn => {
        btn.addEventListener('click', () => {
          const id = btn.getAttribute('data-algo-toggle');
          if (store.visibleAlgos.has(id)) {
            if (store.visibleAlgos.size === 1) return; // keep at least one series active
            store.visibleAlgos.delete(id);
            btn.classList.add('is-muted');
          } else {
            store.visibleAlgos.add(id);
            btn.classList.remove('is-muted');
          }
          renderDashboardCharts(dashKey);
        });
      });
    }

    if (btnExport) {
      btnExport.addEventListener('click', () => exportDashboardReportPng(dashKey));
    }

    syncModeButtons();
  }

  function exportDashboardReportPng(dashKey) {
    const ids = getChartIds(dashKey);
    const chartKeys = [
      { id: ids.latency, title: 'Latency (ms)' },
      { id: ids.time, title: 'Transit Time' },
      { id: ids.energy, title: 'Energy Drag' },
      { id: ids.length, title: 'Path Length' },
      { id: ids.turn, title: 'Turn Angle (°)' },
      { id: ids.env, title: dashKey === 'd1' ? 'Hull Clearance (m)' : 'Wave Height H_s (m)' },
      { id: ids.algo1, title: '1. A* Working Curve' },
      { id: ids.algo2, title: '2. RRT* Working Curve' },
      { id: ids.algo3, title: '3. SMSO Working Curve' },
      { id: ids.algo4, title: 'Combined 3-Stage Hybrid Curve' }
    ];

    const valid = chartKeys
      .map(item => ({ ...item, el: document.getElementById(item.id) }))
      .filter(item => item.el && item.el.width > 0);
    if (valid.length === 0) return;

    const cols = 2;
    const cellW = 540;
    const cellH = 220;
    const pad = 20;
    const headerH = 56;
    const rows = Math.ceil(valid.length / cols);

    const out = document.createElement('canvas');
    out.width = cols * cellW + (cols + 1) * pad;
    out.height = headerH + rows * cellH + (rows + 1) * pad;

    const ctx = out.getContext('2d');
    ctx.fillStyle = '#E0F4FF';
    ctx.fillRect(0, 0, out.width, out.height);

    ctx.fillStyle = '#0A2540';
    ctx.font = '800 20px Inter, system-ui, sans-serif';
    ctx.fillText(
      dashKey === 'd1'
        ? 'NavPilot Dashboard 1 — Grid Simulator Multi-Algorithm Line Graphs'
        : 'NavPilot Dashboard 2 — Live Ocean Multi-Algorithm Line Graphs',
      pad,
      36
    );

    valid.forEach((item, idx) => {
      const c = idx % cols;
      const r = Math.floor(idx / cols);
      const x = pad + c * (cellW + pad);
      const y = headerH + pad + r * (cellH + pad);

      ctx.fillStyle = '#FFFFFF';
      ctx.strokeStyle = '#87C4FF';
      ctx.lineWidth = 2;
      ctx.fillRect(x, y, cellW, cellH);
      ctx.strokeRect(x, y, cellW, cellH);

      ctx.fillStyle = '#0A2540';
      ctx.font = '700 13px Inter, system-ui, sans-serif';
      ctx.fillText(item.title, x + 12, y + 20);

      ctx.drawImage(item.el, x + 8, y + 28, cellW - 16, cellH - 36);
    });

    const link = document.createElement('a');
    link.download = `navpilot-${dashKey}-line-graphs.png`;
    link.href = out.toDataURL('image/png');
    link.click();
  }

  // ---------------------------------------------------------------------------
  // Public API
  // ---------------------------------------------------------------------------
  function updateDashboard1(plannerResult, options = {}) {
    bindDashboardControls('d1');
    const store = stores.d1;
    const snap = buildDashboard1Snapshot(plannerResult, options.tag || 'Solve');
    if (!snap) return;

    store.latestSnapshot = snap;
    if (options.recordHistory !== false) {
      store.historyRuns.push(snap);
      if (store.historyRuns.length > 30) store.historyRuns.shift();
    }
    renderDashboardCharts('d1');
  }

  function clearDashboard1() {
    const store = stores.d1;
    store.latestSnapshot = null;
    store.historyRuns = [];
    renderDashboardCharts('d1');
  }

  function updateDashboard2(routeData, options = {}) {
    bindDashboardControls('d2');
    const store = stores.d2;
    const snap = buildDashboard2Snapshot(routeData, options.tag || 'Ocean Solve');
    if (!snap) return;

    store.latestSnapshot = snap;
    if (options.recordHistory !== false) {
      store.historyRuns.push(snap);
      if (store.historyRuns.length > 30) store.historyRuns.shift();
    }
    renderDashboardCharts('d2');
  }

  function clearDashboard2() {
    const store = stores.d2;
    store.latestSnapshot = null;
    store.historyRuns = [];
    renderDashboardCharts('d2');
  }

  function resizeAll() {
    ['d1', 'd2'].forEach(k => {
      bindDashboardControls(k);
      renderDashboardCharts(k);
    });
  }

  let resizeTimer = null;
  window.addEventListener('resize', () => {
    clearTimeout(resizeTimer);
    resizeTimer = setTimeout(resizeAll, 90);
  });

  function setupObservers() {
    bindDashboardControls('d1');
    bindDashboardControls('d2');
    if (typeof ResizeObserver !== 'undefined') {
      const ro = new ResizeObserver(() => {
        clearTimeout(resizeTimer);
        resizeTimer = setTimeout(resizeAll, 80);
      });
      ['d1ChartsSection', 'd2ChartsSection'].forEach(id => {
        const node = document.getElementById(id);
        if (node) ro.observe(node);
      });
    }
    resizeAll();
  }

  if (document.readyState === 'loading') {
    document.addEventListener('DOMContentLoaded', setupObservers);
  } else {
    setupObservers();
  }

  window.NavPilotCharts = {
    updateDashboard1,
    clearDashboard1,
    updateDashboard2,
    clearDashboard2,
    resizeAll
  };
})();
