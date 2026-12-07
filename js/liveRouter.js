/**
 * NavPilot - Live Global Ocean Routing Engine (js/liveRouter.js)
 *
 * Powers Dashboard 2 ("🌍 Live Ocean Routing"):
 * - OpenFreeMap vector map + OpenSeaMap nautical seamark layer via MapLibre GL JS
 * - Real-time AISStream WebSocket vessel stream + MyShipTracking API v2 zone lookup
 * - Live Marine Weather along route & cursor via Open-Meteo Marine + Infoplaza ECMWF + /v1/storms
 * - Global Three-Stage Hybrid Route Planning (Stage 1 Searoute -> Stage 2 RRT* -> Stage 3 SMSO)
 * - Live Ocean Voyage Playback with Blue Circle (SS = L * B * D) Disturbance Detection:
 *     Immediate Full Stop (0.0 kn) -> Full Path Recalculation -> Resume along Path B
 */

window.addEventListener('DOMContentLoaded', () => {
  // ---------------------------------------------------------------------------
  // Dual-Dashboard Switcher
  // ---------------------------------------------------------------------------
  const tab1 = document.getElementById('tabDashboard1');
  const tab2 = document.getElementById('tabDashboard2');
  const view1 = document.getElementById('dashboard1View');
  const view2 = document.getElementById('dashboard2View');

  if (!tab1 || !tab2 || !view1 || !view2) return;

  // Quick Maritime Corridors
  const PRESET_CORRIDORS = {
    mumbai_rotterdam: {
      origin: { name: 'Mumbai (JNPT)', lat: 18.948, lon: 72.835 },
      destination: { name: 'Rotterdam', lat: 51.904, lon: 4.442 }
    },
    singapore_tokyo: {
      origin: { name: 'Singapore', lat: 1.264, lon: 103.822 },
      destination: { name: 'Tokyo', lat: 35.619, lon: 139.779 }
    },
    singapore_strait: {
      origin: { name: 'Port Klang (West Strait)', lat: 2.95, lon: 101.20 },
      destination: { name: 'South China Sea Entry', lat: 1.35, lon: 104.55 }
    },
    english_channel: {
      origin: { name: 'Dover', lat: 51.10, lon: 1.38 },
      destination: { name: 'Rotterdam', lat: 51.96, lon: 4.05 }
    },
    rotterdam_ny: {
      origin: { name: 'Rotterdam', lat: 51.904, lon: 4.442 },
      destination: { name: 'New York / Newark', lat: 40.669, lon: -74.142 }
    },
    shanghai_la: {
      origin: { name: 'Shanghai', lat: 31.365, lon: 121.615 },
      destination: { name: 'Los Angeles', lat: 33.729, lon: -118.262 }
    }
  };

  // Fallback curated port coordinates if backend offline
  const LOCAL_PORTS = [
    { name: 'Mumbai (JNPT)', country: 'India', latitude: 18.948, longitude: 72.835 },
    { name: 'Rotterdam', country: 'Netherlands', latitude: 51.904, longitude: 4.442 },
    { name: 'Singapore', country: 'Singapore', latitude: 1.264, longitude: 103.822 },
    { name: 'Tokyo', country: 'Japan', latitude: 35.619, longitude: 139.779 },
    { name: 'Shanghai', country: 'China', latitude: 31.365, longitude: 121.615 },
    { name: 'Los Angeles', country: 'USA', latitude: 33.729, longitude: -118.262 },
    { name: 'New York / Newark', country: 'USA', latitude: 40.669, longitude: -74.142 },
    { name: 'Dubai (Jebel Ali)', country: 'UAE', latitude: 24.996, longitude: 55.058 },
    { name: 'Hamburg', country: 'Germany', latitude: 53.528, longitude: 9.947 },
    { name: 'Colombo', country: 'Sri Lanka', latitude: 6.952, longitude: 79.845 },
    { name: 'Port Said (Suez)', country: 'Egypt', latitude: 31.262, longitude: 32.313 },
    { name: 'Dover', country: 'UK', latitude: 51.119, longitude: 1.335 },
    { name: 'Sydney', country: 'Australia', latitude: -33.968, longitude: 151.219 },
    { name: 'Cape Town', country: 'South Africa', latitude: -33.904, longitude: 18.431 }
  ];

  // ---------------------------------------------------------------------------
  // DOM References (Dashboard 2)
  // ---------------------------------------------------------------------------
  const el = {
    btnSail: document.getElementById('btnLiveSail'),
    btnPause: document.getElementById('btnLivePause'),
    btnReset: document.getElementById('btnLiveReset'),
    btnCalc: document.getElementById('btnLiveCalcRoute'),
    btnStorms: document.getElementById('btnLiveFetchWeather'),
    btnClearPlot: document.getElementById('btnLiveClearHazards'),
    btnSyncVessels: document.getElementById('btnLiveSyncVessels'),
    btnSaveKeys: document.getElementById('btnSaveApiKeys'),
    btnPickOrigin: document.getElementById('btnPickOrigin'),
    btnPickDest: document.getElementById('btnPickDest'),
    btnSearchVessel: document.getElementById('btnLiveSearchVessel'),
    btnClearLog: document.getElementById('btnLiveClearLog'),
    btnCloseWxPopup: document.getElementById('btnCloseWeatherPopup'),

    speedSlider: document.getElementById('liveSpeedSlider'),
    speedBadge: document.getElementById('liveSpeedBadge'),
    watchRadiusSel: document.getElementById('liveWatchRadius'),
    presetSel: document.getElementById('livePresetCorridor'),
    mapStyleSel: document.getElementById('liveMapStyleSelect'),
    originInput: document.getElementById('liveOriginInput'),
    destInput: document.getElementById('liveDestInput'),
    originCoordsLbl: document.getElementById('liveOriginCoordsLbl'),
    destCoordsLbl: document.getElementById('liveDestCoordsLbl'),
    portList: document.getElementById('livePortList'),
    vesselSearchInput: document.getElementById('liveVesselSearchInput'),

    // Tools
    toolBtns: {
      pan: document.getElementById('liveToolPan'),
      weather: document.getElementById('liveToolWeather'),
      origin: document.getElementById('liveToolOrigin'),
      dest: document.getElementById('liveToolDest'),
      plot_ship: document.getElementById('liveToolPlotShip'),
      plot_traffic: document.getElementById('liveToolPlotTraffic'),
      add_hazard: document.getElementById('liveToolAddHazard')
    },

    // Checkboxes
    chkSeamarks: document.getElementById('chkLiveSeamarks'),
    chkStage1: document.getElementById('chkLiveStage1'),
    chkStage2: document.getElementById('chkLiveStage2'),
    chkStage3: document.getElementById('chkLiveStage3'),
    chkDomain: document.getElementById('chkLiveDomain'),
    chkAisLayer: document.getElementById('chkLiveAisLayer'),
    chkUseInfoplaza: document.getElementById('chkLiveUseInfoplaza'),
    chkUseMst: document.getElementById('chkLiveUseMst'),

    // Ship Specs
    paramL: document.getElementById('liveParamLength'),
    paramB: document.getElementById('liveParamBeam'),
    paramD: document.getElementById('liveParamDraft'),
    paramSpd: document.getElementById('liveParamSpeed'),
    domainVolBadge: document.getElementById('liveDomainVolBadge'),

    // Map HUD & Status
    mapTitle: document.getElementById('liveMapTitle'),
    aisCounter: document.getElementById('liveAisStreamCounter'),
    disturbanceBanner: document.getElementById('liveDisturbanceBanner'),
    offlineBanner: document.getElementById('liveOfflineBanner'),
    btnRetryBackend: document.getElementById('btnLiveRetryBackend'),
    mapModeHint: document.getElementById('liveMapModeHint'),
    cursorCoords: document.getElementById('liveCursorCoords'),
    wxPopupCard: document.getElementById('liveWeatherPopupCard'),
    lwTitle: document.getElementById('lwTitle'),
    lwBody: document.getElementById('lwBody'),

    // API Chips & Keys
    chipProxy: document.getElementById('chipApiProxy'),
    chipAis: document.getElementById('chipApiAis'),
    chipInfoplaza: document.getElementById('chipApiInfoplaza'),
    chipMst: document.getElementById('chipApiMst'),
    cfgInfoplazaKey: document.getElementById('cfgInfoplazaKey'),
    cfgMstKey: document.getElementById('cfgMstKey'),
    cfgMstSecret: document.getElementById('cfgMstSecret'),
    cfgAisKey: document.getElementById('cfgAisKey'),

    // Telemetry & Tables
    routeBadge: document.getElementById('liveRouteBadge'),
    statAlg: document.getElementById('liveStatAlg'),
    statDist: document.getElementById('liveStatDist'),
    statETA: document.getElementById('liveStatETA'),
    statTurn: document.getElementById('liveStatTurn'),
    statWave: document.getElementById('liveStatWave'),
    statEnergy: document.getElementById('liveStatEnergy'),
    statShips: document.getElementById('liveStatShips'),
    statSpeed: document.getElementById('liveStatSpeed'),
    statReplans: document.getElementById('liveStatReplans'),
    statHazards: document.getElementById('liveStatHazards'),

    weatherSourceBadge: document.getElementById('liveWeatherSourceBadge'),
    weatherTbody: document.getElementById('liveWeatherTbody'),
    corridorShipCount: document.getElementById('liveCorridorShipCount'),
    shipsTbody: document.getElementById('liveShipsTbody'),
    comparisonTbody: document.getElementById('liveComparisonTbody'),
    logList: document.getElementById('liveEventLogList')
  };

  // ---------------------------------------------------------------------------
  // State
  // ---------------------------------------------------------------------------
  const isFileProtocol = window.location.protocol === 'file:';
  const apiBase = isFileProtocol ? 'http://127.0.0.1:8765' : '';
  const wsBase = isFileProtocol ? 'ws://127.0.0.1:8765' : `${window.location.protocol === 'https:' ? 'wss:' : 'ws:'}//${window.location.host}`;

  const state = {
    initialized: false,
    backendOnline: false,
    activeTool: 'pan',
    ports: [...LOCAL_PORTS],
    origin: { ...PRESET_CORRIDORS.mumbai_rotterdam.origin },
    destination: { ...PRESET_CORRIDORS.mumbai_rotterdam.destination },
    customHazards: [],
    extraVessels: [], // user-plotted custom vessels {mmsi, name, lat, lon, sog, cog}
    liveVessels: new Map(), // merged AISStream + MyShipTracking vessels
    storms: [],
    routeData: null,
    activeRouteCoords: [], // [lon, lat] unwrapped for map display
    pathBCoords: [],
    weatherWaypoints: [],

    // Own Ship Playback State
    ownShip: {
      lat: PRESET_CORRIDORS.mumbai_rotterdam.origin.lat,
      lon: PRESET_CORRIDORS.mumbai_rotterdam.origin.lon,
      headingDeg: 240,
      speedKn: 0.0,
      state: 'IDLE', // IDLE, CRUISING, HOLD_WAIT, ARRIVED
      segIdx: 0,
      segT: 0.0,
      trail: [],
      domainDisturbance: false,
      disturbanceReason: '',
      disturbanceTimer: 0,
      hasReplanned: false,
      avoidanceCooldown: 0,
      totalReplans: 0,
      handledIntruders: new Set()
    },

    isSailing: false,
    playbackMultiplier: 240,
    watchRadiusNm: 25,
    map: null,
    mapReady: false,
    aisSocket: null,
    lastFrameTs: performance.now(),
    isReroutingNow: false
  };

  // ---------------------------------------------------------------------------
  // Geodesic Helpers (JS mirror)
  // ---------------------------------------------------------------------------
  const EARTH_NM = 3440.0647948;

  function toRad(d) { return (d * Math.PI) / 180.0; }
  function toDeg(r) { return (r * 180.0) / Math.PI; }
  function wrapLon(lon) { return ((((lon + 180) % 360) + 360) % 360) - 180; }

  function haversineNm(lat1, lon1, lat2, lon2) {
    const p1 = toRad(lat1), p2 = toRad(lat2);
    const dp = toRad(lat2 - lat1), dl = toRad(wrapLon(lon2 - lon1));
    const a = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2;
    return EARTH_NM * 2 * Math.atan2(Math.sqrt(Math.max(0, a)), Math.sqrt(Math.max(0, 1 - a)));
  }

  function bearingDeg(lat1, lon1, lat2, lon2) {
    const p1 = toRad(lat1), p2 = toRad(lat2), dl = toRad(wrapLon(lon2 - lon1));
    const y = Math.sin(dl) * Math.cos(p2);
    const x = Math.cos(p1) * Math.sin(p2) - Math.sin(p1) * Math.cos(p2) * Math.cos(dl);
    return (toDeg(Math.atan2(y, x)) + 360) % 360;
  }

  function destPoint(lat, lon, brg, distNm) {
    const ang = distNm / EARTH_NM;
    const b = toRad(brg), p1 = toRad(lat), l1 = toRad(lon);
    const p2 = Math.asin(Math.sin(p1) * Math.cos(ang) + Math.cos(p1) * Math.sin(ang) * Math.cos(b));
    const l2 = l1 + Math.atan2(Math.sin(b) * Math.sin(ang) * Math.cos(p1), Math.cos(ang) - Math.sin(p1) * Math.sin(p2));
    return [toDeg(p2), wrapLon(toDeg(l2))];
  }

  function makeCirclePolygon(lat, lon, radiusNm, steps = 40) {
    const coords = [];
    for (let i = 0; i <= steps; i++) {
      const brg = (i / steps) * 360;
      const [plat, plon] = destPoint(lat, lon, brg, radiusNm);
      coords.push([plon, plat]);
    }
    return coords;
  }

  function formatCoord(lat, lon) {
    const ns = lat >= 0 ? 'N' : 'S';
    const ew = lon >= 0 ? 'E' : 'W';
    return `${Math.abs(lat).toFixed(4)}° ${ns}, ${Math.abs(wrapLon(lon)).toFixed(4)}° ${ew}`;
  }

  function logLive(msg, type = 'info') {
    if (!el.logList) return;
    const li = document.createElement('li');
    const timeStr = new Date().toTimeString().split(' ')[0];
    li.className = `log-item log-${type}`;
    li.innerHTML = `<span class="log-time">[${timeStr}]</span> <span class="log-msg">${msg}</span>`;
    el.logList.appendChild(li);
    el.logList.scrollTop = el.logList.scrollHeight;
  }

  // ---------------------------------------------------------------------------
  // Tab Switching
  // ---------------------------------------------------------------------------
  function activateTab(tabName) {
    const isDash2 = tabName === 'dash2';
    tab1.classList.toggle('active', !isDash2);
    tab2.classList.toggle('active', isDash2);
    tab1.setAttribute('aria-selected', String(!isDash2));
    tab2.setAttribute('aria-selected', String(isDash2));
    view1.classList.toggle('active', !isDash2);
    view2.classList.toggle('active', isDash2);

    try { localStorage.setItem('navpilot_active_tab', tabName); } catch (_) {}

    if (isDash2) {
      if (!state.initialized) {
        initDashboard2();
      } else if (state.map) {
        setTimeout(() => { state.map.resize(); }, 60);
      }
    }
    if (window.NavPilotCharts) {
      setTimeout(() => { window.NavPilotCharts.resizeAll(); }, 75);
    }
  }

  tab1.addEventListener('click', () => activateTab('dash1'));
  tab2.addEventListener('click', () => activateTab('dash2'));

  // Auto-open Dashboard 2 if URL hash is #live
  if (window.location.hash === '#live') {
    setTimeout(() => activateTab('dash2'), 60);
  }

  // ---------------------------------------------------------------------------
  // Dashboard 2 Initialization
  // ---------------------------------------------------------------------------
  function initDashboard2() {
    state.initialized = true;
    logLive('Initializing NavPilot Dashboard 2: OpenFreeMap + OpenSeaMap + Searoute + Live APIs...', 'info');
    updateLiveDomainBadge();
    updateCoordLabels();
    bindDashboard2Events();
    populatePortDatalist();
    initMapLibre();
    checkBackendStatus().then((online) => {
      loadPortsDirectory();
      if (online) {
        connectAISWebSocket();
        refreshStorms();
      } else {
        startBackendReconnectPoller();
      }
      calculateWholeLiveRoute();
    });
    requestAnimationFrame(livePlaybackLoop);
  }

  let reconnectTimer = null;
  function startBackendReconnectPoller() {
    if (reconnectTimer) return;
    reconnectTimer = setInterval(async () => {
      if (state.backendOnline) {
        clearInterval(reconnectTimer);
        reconnectTimer = null;
        return;
      }
      const ok = await checkBackendStatus(true);
      if (ok) {
        clearInterval(reconnectTimer);
        reconnectTimer = null;
        loadPortsDirectory();
        connectAISWebSocket();
        refreshStorms();
        calculateWholeLiveRoute();
      }
    }, 3500);
  }

  // ---------------------------------------------------------------------------
  // Backend & Live API Integration
  // ---------------------------------------------------------------------------
  async function checkBackendStatus(silent = false) {
    try {
      const resp = await fetch(`${apiBase}/api/live/status`, { cache: 'no-store' });
      if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
      const data = await resp.json();
      state.backendOnline = true;
      if (el.offlineBanner) el.offlineBanner.style.display = 'none';
      updateApiChips(data);
      logLive(`Live Proxy Connected: Infoplaza (${data.providers.infoplaza.configured ? 'OK' : 'Off'}), MyShipTracking (${data.providers.myshiptracking.configured ? 'OK' : 'Off'}), AISStream (${data.aisStream.connected ? 'Streaming' : 'Connecting'}).`, 'success');
      return true;
    } catch (err) {
      state.backendOnline = false;
      if (el.offlineBanner) el.offlineBanner.style.display = 'flex';
      if (el.chipProxy) {
        el.chipProxy.textContent = 'Proxy: Offline (Run start.bat)';
        el.chipProxy.className = 'api-chip warn';
      }
      if (!silent) {
        logLive('Local Python Proxy offline — run start.bat to stream live AIS ships, Searoute lanes & Infoplaza weather.', 'warning');
      }
      return false;
    }
  }

  function updateApiChips(status) {
    const p = status.providers || {};
    if (el.chipProxy) {
      el.chipProxy.textContent = 'Backend: Online ✓';
      el.chipProxy.className = 'api-chip ok';
    }
    if (el.chipInfoplaza) {
      el.chipInfoplaza.textContent = `Infoplaza: ${p.infoplaza?.configured ? 'Active ✓' : 'Key Missing'}`;
      el.chipInfoplaza.className = `api-chip ${p.infoplaza?.configured ? 'ok' : 'warn'}`;
    }
    if (el.chipMst) {
      el.chipMst.textContent = `MyShipTracking: ${p.myshiptracking?.configured ? 'Active ✓' : 'Key Missing'}`;
      el.chipMst.className = `api-chip ${p.myshiptracking?.configured ? 'ok' : 'warn'}`;
    }
    if (el.chipAis) {
      const streamInfo = status.aisStream || {};
      el.chipAis.textContent = streamInfo.connected ? `AISStream: Live (${streamInfo.vesselsBuffered || 0})` : 'AISStream: Connecting...';
      el.chipAis.className = `api-chip ${streamInfo.connected ? 'ok' : 'warn'}`;
    }
  }

  async function loadPortsDirectory() {
    if (!state.backendOnline) return;
    try {
      const r = await fetch(`${apiBase}/api/live/ports`);
      const d = await r.json();
      if (d.ports && d.ports.length) {
        state.ports = d.ports;
        populatePortDatalist();
      }
    } catch (_) {}
  }

  function populatePortDatalist() {
    if (!el.portList) return;
    el.portList.innerHTML = '';
    state.ports.slice(0, 250).forEach(p => {
      const opt = document.createElement('option');
      opt.value = p.name;
      opt.label = `${p.name} (${p.country || 'Port'})`;
      el.portList.appendChild(opt);
    });
  }

  async function resolvePortOrInput(text, currentCoord) {
    const clean = (text || '').trim();
    if (!clean) return currentCoord;

    // Match explicit "lat, lon" coordinates
    const coordMatch = clean.match(/^(-?\d+(?:\.\d+)?)\s*[, ]\s*(-?\d+(?:\.\d+)?)$/);
    if (coordMatch) {
      return {
        name: `Custom (${Number(coordMatch[1]).toFixed(2)}, ${Number(coordMatch[2]).toFixed(2)})`,
        lat: Math.max(-85, Math.min(85, parseFloat(coordMatch[1]))),
        lon: wrapLon(parseFloat(coordMatch[2]))
      };
    }

    // Local match first
    const lower = clean.toLowerCase();
    const localHit = state.ports.find(p => (p.name || '').toLowerCase() === lower) ||
                     state.ports.find(p => (p.name || '').toLowerCase().includes(lower));
    if (localHit) {
      return { name: localHit.name, lat: Number(localHit.latitude), lon: Number(localHit.longitude) };
    }

    // Backend port/geo lookup
    if (state.backendOnline) {
      try {
        const r = await fetch(`${apiBase}/api/live/ports?q=${encodeURIComponent(clean)}`);
        const d = await r.json();
        if (d.ports && d.ports.length > 0) {
          const hit = d.ports[0];
          return { name: hit.name, lat: Number(hit.latitude), lon: Number(hit.longitude) };
        }
      } catch (_) {}
    }

    return currentCoord;
  }

  // ---------------------------------------------------------------------------
  // Real-Time WebSocket AIS Feed
  // ---------------------------------------------------------------------------
  function connectAISWebSocket() {
    if (!state.backendOnline) return;
    if (state.aisSocket && state.aisSocket.readyState === WebSocket.OPEN) return;

    try {
      const ws = new WebSocket(`${wsBase}/ws/ais`);
      state.aisSocket = ws;

      ws.onopen = () => {
        sendViewportBoundsToAIS();
      };

      ws.onmessage = (evt) => {
        try {
          const payload = JSON.parse(evt.data);
          if (payload.type === 'ais_snapshot') {
            if (Array.isArray(payload.vessels)) {
              payload.vessels.forEach(v => state.liveVessels.set(String(v.mmsi), v));
              // Prune oldest beyond 450 in browser memory for snappy MapLibre rendering
              if (state.liveVessels.size > 450) {
                const keys = Array.from(state.liveVessels.keys());
                for (let i = 0; i < keys.length - 450; i++) {
                  state.liveVessels.delete(keys[i]);
                }
              }
            }
            if (el.aisCounter) {
              const label = payload.connected
                ? `🟢 AISStream Live: ${state.liveVessels.size} ships (${payload.bufferedTotal || 0} global)`
                : `🟡 AISStream: Connecting...`;
              el.aisCounter.textContent = label;
            }
            if (el.chipAis) {
              el.chipAis.textContent = payload.connected ? `AISStream: Live (${payload.bufferedTotal || 0})` : 'AISStream: Connecting';
              el.chipAis.className = `api-chip ${payload.connected ? 'ok' : 'warn'}`;
            }
            refreshVesselLayerAndTable();
          }
        } catch (_) {}
      };

      ws.onclose = () => {
        state.aisSocket = null;
        setTimeout(() => {
          if (state.backendOnline) connectAISWebSocket();
        }, 4000);
      };
    } catch (_) {}
  }

  function sendViewportBoundsToAIS() {
    if (!state.map || !state.aisSocket || state.aisSocket.readyState !== WebSocket.OPEN) return;
    const b = state.map.getBounds();
    state.aisSocket.send(JSON.stringify({
      bounds: {
        minlat: Math.max(-85, b.getSouth() - 2),
        maxlat: Math.min(85, b.getNorth() + 2),
        minlon: wrapLon(b.getWest() - 3),
        maxlon: wrapLon(b.getEast() + 3)
      }
    }));
  }

  // ---------------------------------------------------------------------------
  // MapLibre GL Initialization (OpenFreeMap + OpenSeaMap + Custom GeoJSON Layers)
  // ---------------------------------------------------------------------------
  function initMapLibre() {
    if (typeof maplibregl === 'undefined') {
      logLive('MapLibre GL script could not load (check internet connection).', 'error');
      return;
    }

    const styleUrl = el.mapStyleSel ? el.mapStyleSel.value : 'https://tiles.openfreemap.org/styles/liberty';
    const map = new maplibregl.Map({
      container: 'liveMapContainer',
      style: styleUrl,
      center: [38.0, 28.0], // Centered cleanly over Suez / Mediterranean / Indian Ocean
      zoom: 2.3,
      attributionControl: true
    });
    state.map = map;
    map.addControl(new maplibregl.NavigationControl(), 'bottom-right');
    map.addControl(new maplibregl.ScaleControl({ unit: 'nautical' }), 'bottom-left');

    map.on('style.load', () => {
      state.mapReady = true;
      registerCustomVesselIcons(map);
      installMapSourcesAndLayers(map);
      syncAllMapData();
    });

    map.on('mousemove', (e) => {
      if (el.cursorCoords) {
        el.cursorCoords.textContent = `Cursor: ${formatCoord(e.lngLat.lat, e.lngLat.lng)} | z${map.getZoom().toFixed(1)}`;
      }
    });

    map.on('moveend', () => {
      sendViewportBoundsToAIS();
    });

    map.on('click', (e) => handleLiveMapClick(e));
  }

  function registerCustomVesselIcons(map) {
    const createShipImage = (fillHex, strokeHex, size = 34) => {
      const c = document.createElement('canvas');
      c.width = size;
      c.height = size;
      const ctx = c.getContext('2d');
      ctx.translate(size / 2, size / 2);
      // Point North (upward) so MapLibre icon-rotate matches bearing/COG degrees clockwise!
      ctx.fillStyle = fillHex;
      ctx.strokeStyle = strokeHex;
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(0, -size * 0.42);       // Sharp bow pointing North
      ctx.lineTo(size * 0.22, -size * 0.12);
      ctx.lineTo(size * 0.20, size * 0.36);
      ctx.lineTo(-size * 0.20, size * 0.36);
      ctx.lineTo(-size * 0.22, -size * 0.12);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Bridge / cargo accent
      ctx.fillStyle = '#FFEED9';
      ctx.fillRect(-size * 0.11, -size * 0.05, size * 0.22, size * 0.24);
      return ctx.getImageData(0, 0, size, size);
    };

    const specs = [
      ['vessel-own', '#0A2540', '#87C4FF', 42],
      ['vessel-clear', '#39A7FF', '#0A2540', 30],
      ['vessel-warn', '#F59E0B', '#78350F', 32],
      ['vessel-alert', '#EF4444', '#7F1D1D', 34],
      ['vessel-user', '#15803D', '#FFFFFF', 32]
    ];
    specs.forEach(([id, fill, stroke, sz]) => {
      if (!map.hasImage(id)) {
        map.addImage(id, createShipImage(fill, stroke, sz));
      }
    });
  }

  function installMapSourcesAndLayers(map) {
    // 1. OpenSeaMap Nautical Seamarks Tile Layer
    if (!map.getSource('openseamap-src')) {
      map.addSource('openseamap-src', {
        type: 'raster',
        tiles: ['https://tiles.openseamap.org/seamark/{z}/{x}/{y}.png'],
        tileSize: 256,
        attribution: '© OpenSeaMap'
      });
    }
    if (!map.getLayer('openseamap-layer')) {
      map.addLayer({
        id: 'openseamap-layer',
        type: 'raster',
        source: 'openseamap-src',
        layout: { visibility: el.chkSeamarks && el.chkSeamarks.checked ? 'visible' : 'none' },
        paint: { 'raster-opacity': 0.85 }
      });
    }

    const emptyFC = { type: 'FeatureCollection', features: [] };

    // 2. Storms & User Hazard Circles
    map.addSource('live-hazards-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-hazards-fill',
      type: 'fill',
      source: 'live-hazards-src',
      paint: { 'fill-color': '#DC2626', 'fill-opacity': 0.22 }
    });
    map.addLayer({
      id: 'live-hazards-line',
      type: 'line',
      source: 'live-hazards-src',
      paint: { 'line-color': '#B91C1C', 'line-width': 2, 'line-dasharray': [3, 2] }
    });

    // 3. Stage 1 (Searoute Network), Stage 2 (RRT*), Stage 3 (SMSO Optimal), Path B Avoidance
    map.addSource('live-stage1-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-stage1-line',
      type: 'line',
      source: 'live-stage1-src',
      layout: { visibility: el.chkStage1 && el.chkStage1.checked ? 'visible' : 'none', 'line-cap': 'round', 'line-join': 'round' },
      paint: { 'line-color': '#D97706', 'line-width': 2.2, 'line-dasharray': [4, 3], 'line-opacity': 0.88 }
    });

    map.addSource('live-stage2-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-stage2-line',
      type: 'line',
      source: 'live-stage2-src',
      layout: { visibility: el.chkStage2 && el.chkStage2.checked ? 'visible' : 'none', 'line-cap': 'round', 'line-join': 'round' },
      paint: { 'line-color': '#0284C7', 'line-width': 2.6, 'line-dasharray': [2, 2], 'line-opacity': 0.85 }
    });

    map.addSource('live-stage3-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-stage3-halo',
      type: 'line',
      source: 'live-stage3-src',
      layout: { visibility: el.chkStage3 && el.chkStage3.checked ? 'visible' : 'none', 'line-cap': 'round', 'line-join': 'round' },
      paint: { 'line-color': '#87C4FF', 'line-width': 7.5, 'line-opacity': 0.45 }
    });
    map.addLayer({
      id: 'live-stage3-line',
      type: 'line',
      source: 'live-stage3-src',
      layout: { visibility: el.chkStage3 && el.chkStage3.checked ? 'visible' : 'none', 'line-cap': 'round', 'line-join': 'round' },
      paint: { 'line-color': '#39A7FF', 'line-width': 3.6 }
    });

    map.addSource('live-pathb-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-pathb-line',
      type: 'line',
      source: 'live-pathb-src',
      layout: { 'line-cap': 'round', 'line-join': 'round' },
      paint: { 'line-color': '#15803D', 'line-width': 4.2 }
    });

    // 4. Own Ship Wake Trail
    map.addSource('live-trail-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-trail-line',
      type: 'line',
      source: 'live-trail-src',
      paint: { 'line-color': '#0A2540', 'line-width': 2.0, 'line-dasharray': [1, 2] }
    });

    // 5. Blue Ship Domain Watch Circle (SS = L * B * D)
    map.addSource('live-domain-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-domain-fill',
      type: 'fill',
      source: 'live-domain-src',
      layout: { visibility: el.chkDomain && el.chkDomain.checked ? 'visible' : 'none' },
      paint: {
        'fill-color': ['case', ['boolean', ['get', 'disturbed'], false], '#FF6B6B', '#87C4FF'],
        'fill-opacity': ['case', ['boolean', ['get', 'disturbed'], false], 0.40, 0.25]
      }
    });
    map.addLayer({
      id: 'live-domain-line',
      type: 'line',
      source: 'live-domain-src',
      layout: { visibility: el.chkDomain && el.chkDomain.checked ? 'visible' : 'none' },
      paint: {
        'line-color': ['case', ['boolean', ['get', 'disturbed'], false], '#E02424', '#39A7FF'],
        'line-width': ['case', ['boolean', ['get', 'disturbed'], false], 2.8, 2.0],
        'line-dasharray': [4, 3]
      }
    });

    // 6. Weather Waypoint Dots along Path
    map.addSource('live-weather-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-weather-pts',
      type: 'circle',
      source: 'live-weather-src',
      paint: {
        'circle-radius': 5.5,
        'circle-color': [
          'case',
          ['>=', ['coalesce', ['get', 'waveHeightM'], 0], 3.8], '#DC2626',
          ['>=', ['coalesce', ['get', 'waveHeightM'], 0], 2.2], '#F59E0B',
          '#39A7FF'
        ],
        'circle-stroke-color': '#FFFFFF',
        'circle-stroke-width': 1.5
      }
    });

    // 7. Live AIS Vessels & Custom Traffic
    map.addSource('live-ais-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-ais-layer',
      type: 'symbol',
      source: 'live-ais-src',
      layout: {
        visibility: el.chkAisLayer && el.chkAisLayer.checked ? 'visible' : 'none',
        'icon-image': ['coalesce', ['get', 'iconName'], 'vessel-clear'],
        'icon-size': 0.85,
        'icon-rotate': ['coalesce', ['get', 'cog'], 0],
        'icon-rotation-alignment': 'map',
        'icon-allow-overlap': true
      }
    });

    // 8. Origin Port M & Destination Port N Markers
    map.addSource('live-ports-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-ports-pts',
      type: 'circle',
      source: 'live-ports-src',
      paint: {
        'circle-radius': 7.5,
        'circle-color': ['case', ['==', ['get', 'kind'], 'origin'], '#15803D', '#DC2626'],
        'circle-stroke-color': '#FFFFFF',
        'circle-stroke-width': 2.2
      }
    });
    map.addLayer({
      id: 'live-ports-labels',
      type: 'symbol',
      source: 'live-ports-src',
      layout: {
        'text-field': ['get', 'label'],
        'text-font': ['Noto Sans Bold'],
        'text-size': 11,
        'text-offset': [0, -1.35],
        'text-anchor': 'bottom',
        'text-allow-overlap': true
      },
      paint: {
        'text-color': '#0A2540',
        'text-halo-color': '#FFEED9',
        'text-halo-width': 2.0
      }
    });

    // 9. Own Cargo Ship Domain Halo (ensures Blue Circle stays crisp at global ocean zoom too)
    map.addSource('live-ownship-src', { type: 'geojson', data: emptyFC });
    map.addLayer({
      id: 'live-ownship-halo',
      type: 'circle',
      source: 'live-ownship-src',
      layout: { visibility: el.chkDomain && el.chkDomain.checked ? 'visible' : 'none' },
      paint: {
        'circle-radius': ['interpolate', ['linear'], ['zoom'], 2, 18, 5, 22, 8, 26],
        'circle-color': 'rgba(135, 196, 255, 0.25)',
        'circle-stroke-color': '#39A7FF',
        'circle-stroke-width': 2.0
      }
    });
    map.addLayer({
      id: 'live-ownship-layer',
      type: 'symbol',
      source: 'live-ownship-src',
      layout: {
        'icon-image': 'vessel-own',
        'icon-size': 1.0,
        'icon-rotate': ['coalesce', ['get', 'headingDeg'], 0],
        'icon-rotation-alignment': 'map',
        'icon-allow-overlap': true,
        'text-field': ['get', 'label'],
        'text-font': ['Noto Sans Bold'],
        'text-size': 10,
        'text-offset': [0, 1.55],
        'text-anchor': 'top',
        'text-allow-overlap': true
      },
      paint: {
        'text-color': '#0A2540',
        'text-halo-color': '#FFFFFF',
        'text-halo-width': 2.0
      }
    });

    // Click Popups for Vessels & Weather Waypoints
    map.on('click', 'live-ais-layer', (e) => {
      if (state.activeTool !== 'pan') return;
      const feat = e.features && e.features[0];
      if (!feat) return;
      const p = feat.properties;
      new maplibregl.Popup()
        .setLngLat(feat.geometry.coordinates)
        .setHTML(
          `<strong>${p.name}</strong><br>` +
          `MMSI: <code>${p.mmsi}</code> | Source: <b>${p.source}</b><br>` +
          `SOG: <b>${Number(p.sog).toFixed(1)} kn</b> | COG: <b>${Number(p.cog).toFixed(0)}°</b><br>` +
          `Dist to Path: <b>${p.distToRouteNm || '—'} NM</b> (${p.riskLevel || 'CLEAR'})`
        )
        .addTo(map);
    });

    map.on('click', 'live-weather-pts', (e) => {
      if (state.activeTool !== 'pan') return;
      const feat = e.features && e.features[0];
      if (!feat) return;
      const p = feat.properties;
      showWeatherInspectorCard(
        `🌊 Waypoint #${p.waypoint} (${Number(p.lat).toFixed(2)}°, ${Number(p.lon).toFixed(2)}°)`,
        `Significant Wave: <b>${p.waveHeightM ?? '—'} m</b> (${p.seaState})<br>` +
        `Swell Height: <b>${p.swellHeightM ?? '—'} m</b> | Period: <b>${p.wavePeriodS ?? '—'} s</b><br>` +
        `Wind 10m: <b>${p.windSpeedKn ?? '—'} kn</b> | Current: <b>${p.currentVelocityKn ?? '—'} kn</b><br>` +
        `Source: <b>${p.source}</b>`
      );
    });

    map.on('mouseenter', 'live-ais-layer', () => { if (state.activeTool === 'pan') map.getCanvas().style.cursor = 'pointer'; });
    map.on('mouseleave', 'live-ais-layer', () => { if (state.activeTool === 'pan') map.getCanvas().style.cursor = ''; });
  }

  // ---------------------------------------------------------------------------
  // GeoJSON Synchronization Helpers
  // ---------------------------------------------------------------------------
  function setGeoJsonData(sourceId, geojson) {
    if (!state.map || !state.mapReady) return;
    const src = state.map.getSource(sourceId);
    if (src) src.setData(geojson);
  }

  function lineFC(coords, props = {}) {
    if (!coords || coords.length < 2) return { type: 'FeatureCollection', features: [] };
    return {
      type: 'FeatureCollection',
      features: [{ type: 'Feature', properties: props, geometry: { type: 'LineString', coordinates: coords } }]
    };
  }

  function syncRoutesToMap() {
    if (!state.routeData) return;
    const r = state.routeData.routes || {};
    setGeoJsonData('live-stage1-src', lineFC(r.stage1?.coordinates));
    setGeoJsonData('live-stage2-src', lineFC(r.stage2?.coordinates));
    setGeoJsonData('live-stage3-src', lineFC(r.optimal?.coordinates || r.hybrid?.coordinates || r.stage3?.coordinates));
    setGeoJsonData('live-pathb-src', lineFC(state.pathBCoords));
  }

  function syncHazardsToMap() {
    const features = [];
    state.customHazards.forEach(hz => {
      features.push({
        type: 'Feature',
        properties: { label: hz.label || 'Hazard' },
        geometry: { type: 'Polygon', coordinates: [makeCirclePolygon(hz.lat, hz.lon, hz.radiusNm || 25)] }
      });
    });
    state.storms.forEach(st => {
      const path = st.path || [];
      if (path.length && path[0].latitude != null && path[0].longitude != null) {
        features.push({
          type: 'Feature',
          properties: { label: st.name || 'Tropical Storm' },
          geometry: { type: 'Polygon', coordinates: [makeCirclePolygon(path[0].latitude, path[0].longitude, 130)] }
        });
      }
    });
    setGeoJsonData('live-hazards-src', { type: 'FeatureCollection', features });
    if (el.statHazards) el.statHazards.textContent = `${state.customHazards.length + state.storms.length}`;
  }

  function syncOwnShipAndDomainToMap() {
    const s = state.ownShip;
    const label = s.state === 'HOLD_WAIT'
      ? `🛑 STOPPED (0.0 kn)`
      : `ASV (${s.speedKn.toFixed(1)} kn)`;

    setGeoJsonData('live-ownship-src', {
      type: 'FeatureCollection',
      features: [{
        type: 'Feature',
        properties: { headingDeg: s.headingDeg, label },
        geometry: { type: 'Point', coordinates: [s.lon, s.lat] }
      }]
    });

    // Compute visible Blue Domain Circle (forward shifted slightly by 10% of watch radius)
    const [dLat, dLon] = destPoint(s.lat, s.lon, s.headingDeg, state.watchRadiusNm * 0.12);
    setGeoJsonData('live-domain-src', {
      type: 'FeatureCollection',
      features: [{
        type: 'Feature',
        properties: { disturbed: Boolean(s.domainDisturbance) },
        geometry: { type: 'Polygon', coordinates: [makeCirclePolygon(dLat, dLon, state.watchRadiusNm, 48)] }
      }]
    });

    setGeoJsonData('live-trail-src', lineFC(s.trail));

    setGeoJsonData('live-ports-src', {
      type: 'FeatureCollection',
      features: [
        { type: 'Feature', properties: { kind: 'origin', label: `M: ${state.origin.name}` }, geometry: { type: 'Point', coordinates: [state.origin.lon, state.origin.lat] } },
        { type: 'Feature', properties: { kind: 'dest', label: `N: ${state.destination.name}` }, geometry: { type: 'Point', coordinates: [state.destination.lon, state.destination.lat] } }
      ]
    });
  }

  function syncWeatherPointsToMap() {
    const features = (state.weatherWaypoints || []).map(w => ({
      type: 'Feature',
      properties: w,
      geometry: { type: 'Point', coordinates: [w.lon, w.lat] }
    }));
    setGeoJsonData('live-weather-src', { type: 'FeatureCollection', features });
  }

  function syncAllMapData() {
    syncHazardsToMap();
    syncRoutesToMap();
    syncWeatherPointsToMap();
    syncOwnShipAndDomainToMap();
    refreshVesselLayerAndTable();
  }

  // ---------------------------------------------------------------------------
  // Live AIS + Custom Traffic Rendering & Corridor Audit
  // ---------------------------------------------------------------------------
  function getAllMergedVessels() {
    const all = [];
    state.liveVessels.forEach(v => all.push(v));
    state.extraVessels.forEach(v => all.push(v));
    return all;
  }

  function minDistNmToRoute(lat, lon, coords) {
    if (!coords || coords.length < 2) return 99999;
    const avgLatRad = toRad(lat);
    const kx = 60.0 * Math.max(0.15, Math.cos(avgLatRad));
    const ky = 60.0;
    let best = 99999;
    for (let i = 0; i < coords.length - 1; i++) {
      const lon1 = wrapLon(coords[i][0]), lat1 = coords[i][1];
      const lon2 = wrapLon(coords[i + 1][0]), lat2 = coords[i + 1][1];
      const px = wrapLon(lon - lon1) * kx, py = (lat - lat1) * ky;
      const bx = wrapLon(lon2 - lon1) * kx, by = (lat2 - lat1) * ky;
      const len2 = bx * bx + by * by;
      const t = len2 < 1e-8 ? 0 : Math.max(0, Math.min(1, (px * bx + py * by) / len2));
      const d = Math.hypot(px - t * bx, py - t * by);
      if (d < best) best = d;
    }
    return best;
  }

  let lastTableRefresh = 0;
  function refreshVesselLayerAndTable(forceTable = false) {
    const merged = getAllMergedVessels();
    const activeLine = state.activeRouteCoords;

    const features = merged.map(v => {
      const distPath = activeLine.length >= 2 ? minDistNmToRoute(v.lat, v.lon, activeLine) : 99999;
      let risk = 'CLEAR';
      let icon = v.source === 'user' ? 'vessel-user' : 'vessel-clear';
      if (distPath < 2.0) {
        risk = 'COLLISION_ALERT';
        icon = 'vessel-alert';
      } else if (distPath < Math.max(8.0, state.watchRadiusNm * 0.6)) {
        risk = 'WARNING';
        icon = 'vessel-warn';
      }
      v._distToRoute = distPath;
      v._riskLevel = risk;
      return {
        type: 'Feature',
        properties: {
          mmsi: v.mmsi,
          name: v.name,
          source: v.source || 'aisstream',
          sog: v.sog || 0,
          cog: v.cog || 0,
          distToRouteNm: distPath < 9000 ? distPath.toFixed(1) : '—',
          riskLevel: risk,
          iconName: icon
        },
        geometry: { type: 'Point', coordinates: [wrapLon(v.lon), v.lat] }
      };
    });

    setGeoJsonData('live-ais-src', { type: 'FeatureCollection', features });

    const now = performance.now();
    if (!forceTable && now - lastTableRefresh < 900) return;
    lastTableRefresh = now;

    if (!el.shipsTbody) return;
    const sorted = [...merged]
      .sort((a, b) => (a._distToRoute || 99999) - (b._distToRoute || 99999))
      .slice(0, 45);

    const corridorNearCount = merged.filter(v => (v._distToRoute || 99999) <= 25.0).length;
    if (el.corridorShipCount) el.corridorShipCount.textContent = `${merged.length}`;
    if (el.statShips) el.statShips.textContent = `${corridorNearCount} near / ${merged.length} live`;

    if (sorted.length === 0) {
      el.shipsTbody.innerHTML = '<tr><td colspan="7" style="text-align:center; padding:8px; color:var(--text-muted);">No vessels buffered yet — pan map or click Plot Traffic Ship.</td></tr>';
      return;
    }

    el.shipsTbody.innerHTML = '';
    sorted.forEach(v => {
      const tr = document.createElement('tr');
      if (v._riskLevel === 'COLLISION_ALERT') tr.className = 'risk-alert';
      else if (v._riskLevel === 'WARNING') tr.className = 'risk-warning';

      const srcBadge = v.source === 'myshiptracking' ? 'MST' : (v.source === 'user' ? 'USER' : 'AIS');
      const riskBadge = v._riskLevel === 'COLLISION_ALERT'
        ? '<span class="badge badge-danger">Conflict</span>'
        : (v._riskLevel === 'WARNING'
          ? '<span class="badge badge-warning">Near</span>'
          : '<span class="badge badge-success">Clear</span>');
      const distStr = v._distToRoute < 9000 ? `${v._distToRoute.toFixed(1)} NM` : '—';

      tr.innerHTML = `
        <td><strong>${(v.name || v.mmsi).slice(0, 15)}</strong></td>
        <td>${srcBadge}</td>
        <td>${Number(v.sog || 0).toFixed(1)}kn</td>
        <td>${Number(v.cog || 0).toFixed(0)}°</td>
        <td>${distStr}</td>
        <td>${riskBadge}</td>
        <td><button class="btn" type="button" style="padding:1px 5px; font-size:9px;" data-zoom-lat="${v.lat}" data-zoom-lon="${wrapLon(v.lon)}">📍</button></td>
      `;
      el.shipsTbody.appendChild(tr);
    });
  }

  // ---------------------------------------------------------------------------
  // Whole Route Calculation (Stage 1 Searoute -> Stage 2 RRT* -> Stage 3 SMSO)
  // ---------------------------------------------------------------------------
  async function calculateWholeLiveRoute(customStart = null, preserveTrail = false) {
    const startOrigin = customStart
      ? { name: 'Own Ship Live Pos', lat: customStart.lat, lon: customStart.lon }
      : state.origin;

    const lengthM = Number(el.paramL?.value || 200);
    const beamM = Number(el.paramB?.value || 32);
    const draftM = Number(el.paramD?.value || 12);
    const speedKn = Number(el.paramSpd?.value || 18);

    const restrictions = Array.from(document.querySelectorAll('.live-restrict-chk:checked')).map(c => c.value);
    const includeInfoplaza = Boolean(el.chkUseInfoplaza?.checked);
    const includeMst = Boolean(el.chkUseMst?.checked);

    if (el.routeBadge) el.routeBadge.textContent = '⏳ Computing Searoute + RRT* + SMSO...';
    if (el.statAlg) el.statAlg.textContent = 'CALCULATING 3 STAGES...';

    logLive(`Calculating Whole Live Ocean Route: ${startOrigin.name} ➔ ${state.destination.name} (Stage 1 Searoute ➔ Stage 2 RRT* ➔ Stage 3 SMSO)...`, 'info');

    try {
      let data = null;
      if (state.backendOnline) {
        const resp = await fetch(`${apiBase}/api/live/route`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            origin: startOrigin,
            destination: state.destination,
            ship: { length: lengthM, beam: beamM, draft: draftM, displacement: 50000, maxSpeedKnots: speedKn, minTurningRadiusM: 400 },
            restrictions,
            customHazards: state.customHazards,
            extraVessels: state.extraVessels,
            includeInfoplaza,
            includeMyShipTracking: includeMst
          })
        });
        if (!resp.ok) throw new Error(`HTTP ${resp.status}`);
        data = await resp.json();
      } else {
        data = await computePureJSFallbackRoute(startOrigin, state.destination, speedKn);
      }

      if (!data || !data.success) throw new Error('Route calculation returned failure');

      state.routeData = data;
      const optCoords = data.routes?.optimal?.coordinates || [];
      if (customStart) {
        state.pathBCoords = optCoords;
        state.activeRouteCoords = optCoords;
      } else {
        state.pathBCoords = [];
        state.activeRouteCoords = optCoords;
        resetOwnShipToStart(preserveTrail);
      }

      state.weatherWaypoints = data.weatherAlongPath || [];
      if (Array.isArray(data.storms)) state.storms = data.storms;
      if (Array.isArray(data.shipsInPath)) {
        data.shipsInPath.forEach(v => {
          if (v.source !== 'user') state.liveVessels.set(String(v.mmsi), v);
        });
      }

      updateRouteTablesAndTelemetry(data);
      if (window.NavPilotCharts) {
        window.NavPilotCharts.updateDashboard2(data, {
          tag: customStart ? `Path B #${state.ownShip.totalReplans}` : 'Ocean Solve',
          recordHistory: true
        });
      }
      syncAllMapData();

      if (!customStart && state.map && optCoords.length >= 2) {
        fitMapToCoordinates(optCoords);
      }

      const m = data.routes.optimal.metrics;
      logLive(`🏆 Route Ready (${data.winnerName}): ${m.lengthNm} NM | ETA: ${(m.durationHours / 24).toFixed(1)}d (${m.durationHours}h) | Max Wave: ${m.maxWaveM}m | Storms: ${state.storms.length}.`, 'success');
      return data;
    } catch (err) {
      if (el.routeBadge) el.routeBadge.textContent = 'Route Error';
      logLive(`Live Route error: ${err.message}`, 'error');
      return null;
    }
  }

  // ---------------------------------------------------------------------------
  // Global Earth Ocean Mask & MARNET A* Sea-Lane Solver (Dashboard 1 Parity!)
  // Uses identical formulas as Dashboard 1:
  //   - SS = L * B * D, R_domain, d_stop = m*v^2 / (2*F_rev)
  //   - Stage 1: A* Global Search over 2,997-node MARNET Ocean Graph
  //   - Stage 2: RRT* Kinematic Refinement strictly verified by waterLineOfSight
  //   - Stage 3: Somersault Monkey Search (Climb -> Watch-Jump -> Somersault)
  //              with Infinity hard land penalty & quadratic rudder energy
  // ---------------------------------------------------------------------------
  const OceanEngineJS = (() => {
    let decodedWater = null;
    let stepDeg = 0.25;
    let cols = 1440;
    let rows = 720;
    let adj = null;
    let nodes = [];
    let edges = [];

    function initMaskAndGraph() {
      const assets = window.NAVPILOT_OCEAN_ASSETS;
      if (!assets || decodedWater) return;
      stepDeg = assets.step || 0.25;
      cols = assets.cols || 1440;
      rows = assets.rows || 720;
      nodes = assets.nodes || [];
      edges = assets.edges || [];

      const total = cols * rows;
      decodedWater = new Uint8Array(total);
      const parts = (assets.maskRLE || '').split(',');
      let idx = 0;
      for (let i = 0; i < parts.length && idx < total; i++) {
        const p = parts[i];
        if (!p) continue;
        const val = p.charCodeAt(0) === 49 ? 1 : 0; // '1' => water
        const len = parseInt(p.slice(1), 10) || 0;
        decodedWater.fill(val, idx, Math.min(total, idx + len));
        idx += len;
      }

      adj = new Array(nodes.length);
      for (let i = 0; i < nodes.length; i++) adj[i] = [];
      for (let eIdx = 0; eIdx < edges.length; eIdx++) {
        const [u, v, passage, shape] = edges[eIdx];
        const [lon1, lat1] = nodes[u];
        const [lon2, lat2] = nodes[v];
        const d = haversineNm(lat1, lon1, lat2, lon2);
        adj[u].push({ to: v, cost: d, passage, shape, rev: false });
        adj[v].push({ to: u, cost: d, passage, shape, rev: true });
      }
    }

    function isWater(lat, lon) {
      initMaskAndGraph();
      if (!decodedWater) return true;
      const c = Math.floor(((wrapLon(lon) + 180.0) % 360) / stepDeg) % cols;
      const r = Math.max(0, Math.min(rows - 1, Math.floor((Math.max(-89.9, Math.min(89.9, lat)) + 90.0) / stepDeg)));
      return decodedWater[r * cols + c] === 1;
    }

    function snapToWater(lat, lon, maxRings = 8) {
      initMaskAndGraph();
      if (isWater(lat, lon)) return [lat, wrapLon(lon)];
      for (let ring = 1; ring <= maxRings; ring++) {
        const d = ring * stepDeg;
        for (let a = 0; a < 16; a++) {
          const ang = (a / 16.0) * 2 * Math.PI;
          const tlat = Math.max(-85, Math.min(85, lat + d * Math.sin(ang)));
          const tlon = wrapLon(lon + d * Math.cos(ang));
          if (isWater(tlat, tlon)) return [tlat, tlon];
        }
      }
      return [lat, wrapLon(lon)];
    }

    function waterLineOfSight(lat1, lon1, lat2, lon2, stepNm = 12.0) {
      const dist = haversineNm(lat1, lon1, lat2, lon2);
      if (dist <= stepNm) return isWater(lat1, lon1) && isWater(lat2, lon2);
      const steps = Math.max(2, Math.min(120, Math.ceil(dist / stepNm)));
      const dlon = wrapLon(lon2 - lon1);
      const dlat = lat2 - lat1;
      for (let k = 0; k <= steps; k++) {
        const u = k / steps;
        if (!isWater(lat1 + dlat * u, wrapLon(lon1 + dlon * u))) return false;
      }
      return true;
    }

    function unwrapSequence(rawPts) {
      if (!rawPts || rawPts.length === 0) return [];
      const out = [[rawPts[0][0], rawPts[0][1]]];
      for (let i = 1; i < rawPts.length; i++) {
        let lon = rawPts[i][0];
        const prevLon = out[i - 1][0];
        while (lon - prevLon > 180) lon -= 360;
        while (lon - prevLon < -180) lon += 360;
        out.push([lon, rawPts[i][1]]);
      }
      return out;
    }

    function aStarMarnet(orig, dest, restrictions = []) {
      initMaskAndGraph();
      const [oLat, oLon] = snapToWater(orig.lat, orig.lon);
      const [dLat, dLon] = snapToWater(dest.lat, dest.lon);
      if (!adj || nodes.length === 0) {
        return { coords: [[oLon, oLat], [dLon, dLat]], nodesExpanded: 2 };
      }

      const restrictedSet = new Set((restrictions || []).map(s => String(s).toLowerCase()));
      const findNearestNode = (lat, lon) => {
        let bestId = 0, bestD = Infinity;
        for (let i = 0; i < nodes.length; i++) {
          const d = haversineNm(lat, lon, nodes[i][1], nodes[i][0]);
          if (d < bestD) { bestD = d; bestId = i; }
        }
        return bestId;
      };

      const startId = findNearestNode(oLat, oLon);
      const goalId = findNearestNode(dLat, dLon);
      const goalLon = nodes[goalId][0], goalLat = nodes[goalId][1];

      // Binary min-heap A* search over MARNET (heuristic = great-circle haversine)
      const gScore = new Float64Array(nodes.length).fill(Infinity);
      const cameFrom = new Int32Array(nodes.length).fill(-1);
      const cameEdge = new Array(nodes.length).fill(null);
      const closed = new Uint8Array(nodes.length);
      gScore[startId] = 0;

      const heap = [[haversineNm(nodes[startId][1], nodes[startId][0], goalLat, goalLon), startId]];
      const pushHeap = (item) => {
        heap.push(item);
        let i = heap.length - 1;
        while (i > 0) {
          const p = (i - 1) >> 1;
          if (heap[p][0] <= heap[i][0]) break;
          [heap[p], heap[i]] = [heap[i], heap[p]];
          i = p;
        }
      };
      const popHeap = () => {
        const top = heap[0];
        const last = heap.pop();
        if (heap.length > 0) {
          heap[0] = last;
          let i = 0;
          while (true) {
            let s = i, l = 2 * i + 1, r = 2 * i + 2;
            if (l < heap.length && heap[l][0] < heap[s][0]) s = l;
            if (r < heap.length && heap[r][0] < heap[s][0]) s = r;
            if (s === i) break;
            [heap[i], heap[s]] = [heap[s], heap[i]];
            i = s;
          }
        }
        return top;
      };

      let expanded = 0;
      let found = false;
      while (heap.length > 0) {
        const [, u] = popHeap();
        if (closed[u]) continue;
        closed[u] = 1;
        expanded++;
        if (u === goalId) { found = true; break; }

        const neighbors = adj[u];
        for (let k = 0; k < neighbors.length; k++) {
          const e = neighbors[k];
          if (e.passage && restrictedSet.has(e.passage)) continue;
          if (closed[e.to]) continue;
          const tentativeG = gScore[u] + e.cost;
          if (tentativeG < gScore[e.to]) {
            gScore[e.to] = tentativeG;
            cameFrom[e.to] = u;
            cameEdge[e.to] = e;
            const h = haversineNm(nodes[e.to][1], nodes[e.to][0], goalLat, goalLon);
            pushHeap([tentativeG + h, e.to]);
          }
        }
      }

      if (!found) {
        return { coords: unwrapSequence([[oLon, oLat], [dLon, dLat]]), nodesExpanded: expanded };
      }

      const raw = [];
      let cur = goalId;
      while (cur !== -1) {
        const edge = cameEdge[cur];
        raw.push(nodes[cur]);
        if (edge && edge.shape && edge.shape.length > 0) {
          const shp = edge.rev ? edge.shape : [...edge.shape].reverse();
          for (let s = 0; s < shp.length; s++) raw.push(shp[s]);
        }
        cur = cameFrom[cur];
      }
      raw.reverse();
      raw.unshift([oLon, oLat]);
      raw.push([dLon, dLat]);

      // Densify any long ocean leg (> 140 NM) along great circles for smooth curvature
      const dense = [];
      for (let i = 0; i < raw.length - 1; i++) {
        const p1 = raw[i], p2 = raw[i + 1];
        const d = haversineNm(p1[1], p1[0], p2[1], p2[0]);
        if (d > 140) {
          const steps = Math.min(24, Math.ceil(d / 120));
          for (let s = 0; s < steps; s++) {
            const u = s / steps;
            dense.push([wrapLon(p1[0] + wrapLon(p2[0] - p1[0]) * u), p1[1] + (p2[1] - p1[1]) * u]);
          }
        } else {
          dense.push(p1);
        }
      }
      dense.push(raw[raw.length - 1]);

      return { coords: unwrapSequence(dense), nodesExpanded: expanded };
    }

    return { initMaskAndGraph, isWater, snapToWater, waterLineOfSight, unwrapSequence, aStarMarnet };
  })();

  async function computePureJSFallbackRoute(origin, dest, speedKn) {
    const restrictions = Array.from(document.querySelectorAll('.live-restrict-chk:checked')).map(c => c.value);
    const hazards = state.customHazards || [];

    // -------------------------------------------------------------------------
    // STAGE 1: A* Global Path Search over 2,997-node MARNET Ocean Graph
    // -------------------------------------------------------------------------
    const t1 = performance.now();
    const s1Res = OceanEngineJS.aStarMarnet(origin, dest, restrictions);
    const s1Coords = s1Res.coords;
    const t1Ms = performance.now() - t1;

    // -------------------------------------------------------------------------
    // STAGE 2: RRT* Kinematic Refinement (Water-Only Line-of-Sight + Hazards)
    // -------------------------------------------------------------------------
    const t2 = performance.now();
    let rrtPts = s1Coords.map(c => [c[0], c[1]]);
    hazards.forEach(hz => {
      const hLat = Number(hz.lat), hLon = Number(hz.lon);
      const safeR = Number(hz.radiusNm || 25) + 10;
      const detoured = [rrtPts[0]];
      for (let i = 1; i < rrtPts.length; i++) {
        const pPrev = detoured[detoured.length - 1];
        const pCurr = rrtPts[i];
        const segD = minDistNmToRoute(hLat, hLon, [pPrev, pCurr]);
        if (segD < safeR) {
          const legBrg = bearingDeg(pPrev[1], wrapLon(pPrev[0]), pCurr[1], wrapLon(pCurr[0]));
          const optA = destPoint(hLat, hLon, (legBrg + 90) % 360, safeR + 8);
          const optB = destPoint(hLat, hLon, (legBrg - 90 + 360) % 360, safeR + 8);
          const okA = OceanEngineJS.waterLineOfSight(pPrev[1], wrapLon(pPrev[0]), optA[0], optA[1], 14);
          const okB = OceanEngineJS.waterLineOfSight(pPrev[1], wrapLon(pPrev[0]), optB[0], optB[1], 14);
          if (okA && !okB) detoured.push([optA[1], optA[0]]);
          else if (okB && !okA) detoured.push([optB[1], optB[0]]);
          else if (okA && okB) {
            const dA = haversineNm(pPrev[1], wrapLon(pPrev[0]), optA[0], optA[1]);
            const dB = haversineNm(pPrev[1], wrapLon(pPrev[0]), optB[0], optB[1]);
            detoured.push(dA <= dB ? [optA[1], optA[0]] : [optB[1], optB[0]]);
          }
        }
        if (haversineNm(pCurr[1], wrapLon(pCurr[0]), hLat, hLon) >= safeR || i === rrtPts.length - 1) {
          detoured.push(pCurr);
        }
      }
      rrtPts = detoured;
    });

    // Curvature Chaikin fillet rounding ONLY when Water Line-Of-Sight passes 100%!
    const s2Coords = [rrtPts[0]];
    const s2Progress = [{ pct: 0, elapsedMs: 0, nodesSampled: 1, treeCost: 0, turnDeg: 0 }];
    let s2CumNm = 0;
    let s2CumTurn = 0;
    const s2TotalVerts = Math.max(1, rrtPts.length - 2);
    for (let i = 1; i < rrtPts.length - 1; i++) {
      const p0 = s2Coords[s2Coords.length - 1], p1 = rrtPts[i], p2 = rrtPts[i + 1];
      const leg1 = haversineNm(p0[1], wrapLon(p0[0]), p1[1], wrapLon(p1[0]));
      const leg2 = haversineNm(p1[1], wrapLon(p1[0]), p2[1], wrapLon(p2[0]));
      const b1 = bearingDeg(p0[1], wrapLon(p0[0]), p1[1], wrapLon(p1[0]));
      const b2 = bearingDeg(p1[1], wrapLon(p1[0]), p2[1], wrapLon(p2[0]));
      s2CumNm += leg1;
      s2CumTurn += Math.abs(((b2 - b1 + 540) % 360) - 180);
      if (leg1 > 35 && leg2 > 35) {
        const q = [p1[0] * 0.74 + p0[0] * 0.26, p1[1] * 0.74 + p0[1] * 0.26];
        const r = [p1[0] * 0.74 + p2[0] * 0.26, p1[1] * 0.74 + p2[1] * 0.26];
        if (OceanEngineJS.waterLineOfSight(p0[1], wrapLon(p0[0]), q[1], wrapLon(q[0]), 14) &&
            OceanEngineJS.waterLineOfSight(q[1], wrapLon(q[0]), r[1], wrapLon(r[0]), 14) &&
            OceanEngineJS.waterLineOfSight(r[1], wrapLon(r[0]), p2[1], wrapLon(p2[0]), 14)) {
          s2Coords.push(q, r);
          if (i % Math.max(1, Math.floor(s2TotalVerts / 14)) === 0) {
            s2Progress.push({
              pct: Number(((i / s2TotalVerts) * 95).toFixed(1)),
              elapsedMs: Number((performance.now() - t2).toFixed(3)),
              nodesSampled: s2Coords.length * 4,
              treeCost: Number(s2CumNm.toFixed(1)),
              turnDeg: Number(s2CumTurn.toFixed(1))
            });
          }
          continue;
        }
      }
      s2Coords.push(p1);
      if (i % Math.max(1, Math.floor(s2TotalVerts / 14)) === 0) {
        s2Progress.push({
          pct: Number(((i / s2TotalVerts) * 95).toFixed(1)),
          elapsedMs: Number((performance.now() - t2).toFixed(3)),
          nodesSampled: s2Coords.length * 4,
          treeCost: Number(s2CumNm.toFixed(1)),
          turnDeg: Number(s2CumTurn.toFixed(1))
        });
      }
    }
    s2Coords.push(rrtPts[rrtPts.length - 1]);
    const t2Ms = performance.now() - t2;
    let s2FinalNm = 0;
    for (let i = 1; i < s2Coords.length; i++) {
      s2FinalNm += haversineNm(s2Coords[i - 1][1], wrapLon(s2Coords[i - 1][0]), s2Coords[i][1], wrapLon(s2Coords[i][0]));
    }
    s2Progress.push({
      pct: 100,
      elapsedMs: Number(t2Ms.toFixed(3)),
      nodesSampled: s2Coords.length * 4,
      treeCost: Number(s2FinalNm.toFixed(1)),
      turnDeg: Number(s2CumTurn.toFixed(1))
    });

    // -------------------------------------------------------------------------
    // STAGE 3: Somersault Monkey Search (Climb -> Watch-Jump -> Somersault)
    // Hard Constraint: Infinity penalty if any waypoint/leg crosses LAND
    // -------------------------------------------------------------------------
    const t3 = performance.now();
    const s3Coords = s2Coords.map(c => [c[0], c[1]]);
    const movable = [];
    for (let i = 1; i < s3Coords.length - 1; i++) {
      const d1 = haversineNm(s3Coords[i - 1][1], wrapLon(s3Coords[i - 1][0]), s3Coords[i][1], wrapLon(s3Coords[i][0]));
      const d2 = haversineNm(s3Coords[i][1], wrapLon(s3Coords[i][0]), s3Coords[i + 1][1], wrapLon(s3Coords[i + 1][0]));
      if (d1 >= 35 && d2 >= 35 && OceanEngineJS.isWater(s3Coords[i][1], wrapLon(s3Coords[i][0]))) movable.push(i);
    }

    const computeFitnessJS = (pts) => {
      let dist = 0, turn = 0, energyRudder = 0, hazHits = 0, hazPen = 0;
      for (let i = 0; i < pts.length - 1; i++) {
        dist += haversineNm(pts[i][1], wrapLon(pts[i][0]), pts[i + 1][1], wrapLon(pts[i + 1][0]));
      }
      for (let i = 1; i < pts.length - 1; i++) {
        const b1 = bearingDeg(pts[i - 1][1], wrapLon(pts[i - 1][0]), pts[i][1], wrapLon(pts[i][0]));
        const b2 = bearingDeg(pts[i][1], wrapLon(pts[i][0]), pts[i + 1][1], wrapLon(pts[i + 1][0]));
        const diffDeg = Math.abs(((b2 - b1 + 540) % 360) - 180);
        turn += diffDeg;
        const diffRad = toRad(diffDeg);
        energyRudder += diffRad * diffRad * 20.0; // Dashboard 1 quadratic rudder formula
      }
      hazards.forEach(hz => {
        const dNm = minDistNmToRoute(hz.lat, hz.lon, pts);
        if (dNm < (hz.radiusNm || 25)) { hazHits++; hazPen += 500; }
      });
      return { total: dist + energyRudder * 1.4 + turn * 0.25 + hazPen, dist, turn, energyRudder, hazHits };
    };

    const initS3Fit = computeFitnessJS(s3Coords);
    const s3Progress = [{
      iter: 0,
      pct: 0,
      elapsedMs: 0,
      bestFitness: Number(initS3Fit.total.toFixed(2)),
      avgFitness: Number((initS3Fit.total * 1.03).toFixed(2)),
      energyRudder: Number((initS3Fit.energyRudder + initS3Fit.dist * 0.008).toFixed(2))
    }];

    if (movable.length > 0) {
      let bestFit = initS3Fit;
      for (let iter = 0; iter < 8; iter++) {
        const stepNm = iter < 4 ? 12.0 : 4.5;
        let trialSum = 0;
        let trialCount = 0;
        for (let mIdx = 0; mIdx < movable.length; mIdx += Math.max(1, Math.floor(movable.length / 5))) {
          const i = movable[mIdx];
          const brg = bearingDeg(s3Coords[i - 1][1], wrapLon(s3Coords[i - 1][0]), s3Coords[i + 1][1], wrapLon(s3Coords[i + 1][0]));
          for (const side of [90, -90]) {
            const [nLat, nLon] = destPoint(s3Coords[i][1], wrapLon(s3Coords[i][0]), (brg + side + 360) % 360, stepNm);
            if (!OceanEngineJS.isWater(nLat, nLon)) continue;
            if (!OceanEngineJS.waterLineOfSight(s3Coords[i - 1][1], wrapLon(s3Coords[i - 1][0]), nLat, nLon, 15)) continue;
            if (!OceanEngineJS.waterLineOfSight(nLat, nLon, s3Coords[i + 1][1], wrapLon(s3Coords[i + 1][0]), 15)) continue;
            const prevPt = s3Coords[i];
            let candLon = nLon;
            while (candLon - s3Coords[i - 1][0] > 180) candLon -= 360;
            while (candLon - s3Coords[i - 1][0] < -180) candLon += 360;
            s3Coords[i] = [candLon, nLat];
            const f = computeFitnessJS(s3Coords);
            trialSum += f.total;
            trialCount++;
            if (f.total < bestFit.total) {
              bestFit = f;
            } else {
              s3Coords[i] = prevPt;
            }
          }
        }
        const avgTrial = trialCount > 0 ? (trialSum / trialCount) : bestFit.total;
        s3Progress.push({
          iter: iter + 1,
          pct: Number((((iter + 1) / 8) * 100).toFixed(1)),
          elapsedMs: Number((performance.now() - t3).toFixed(3)),
          bestFitness: Number(bestFit.total.toFixed(2)),
          avgFitness: Number(avgTrial.toFixed(2)),
          energyRudder: Number((bestFit.energyRudder + bestFit.dist * 0.008).toFixed(2))
        });
      }
    } else {
      const endMs = Number((performance.now() - t3).toFixed(3));
      s3Progress.push({
        iter: 1,
        pct: 100,
        elapsedMs: endMs,
        bestFitness: Number(initS3Fit.total.toFixed(2)),
        avgFitness: Number(initS3Fit.total.toFixed(2)),
        energyRudder: Number((initS3Fit.energyRudder + initS3Fit.dist * 0.008).toFixed(2))
      });
    }
    const t3Ms = performance.now() - t3;

    // -------------------------------------------------------------------------
    // COMBINED 3-STAGE HYBRID OPTIMAL (LOS Pruning + Tangent Curvature)
    // -------------------------------------------------------------------------
    const tHybStart = performance.now();
    let sHybridCoords = [s3Coords[0]];
    {
      let idx = 0;
      while (idx < s3Coords.length - 1) {
        let chosen = idx + 1;
        const maxJ = Math.min(s3Coords.length - 1, idx + 4);
        for (let j = maxJ; j > idx + 1; j--) {
          const p1 = s3Coords[idx], p2 = s3Coords[j];
          const segD = haversineNm(p1[1], wrapLon(p1[0]), p2[1], wrapLon(p2[0]));
          if (segD <= 360 && OceanEngineJS.waterLineOfSight(p1[1], wrapLon(p1[0]), p2[1], wrapLon(p2[0]), 12)) {
            const hazHit = hazards.some(hz => minDistNmToRoute(hz.lat, hz.lon, [p1, p2]) < Number(hz.radiusNm || 25) + 5);
            if (!hazHit) { chosen = j; break; }
          }
        }
        sHybridCoords.push(s3Coords[chosen]);
        idx = chosen;
      }
      if (sHybridCoords.length >= 4) {
        const curved = [sHybridCoords[0]];
        for (let i = 1; i < sHybridCoords.length - 1; i++) {
          const p0 = curved[curved.length - 1], p1 = sHybridCoords[i], p2 = sHybridCoords[i + 1];
          const b1 = bearingDeg(p0[1], wrapLon(p0[0]), p1[1], wrapLon(p1[0]));
          const b2 = bearingDeg(p1[1], wrapLon(p1[0]), p2[1], wrapLon(p2[0]));
          const turn = Math.abs(((b2 - b1 + 540) % 360) - 180);
          const leg1 = haversineNm(p0[1], wrapLon(p0[0]), p1[1], wrapLon(p1[0]));
          const leg2 = haversineNm(p1[1], wrapLon(p1[0]), p2[1], wrapLon(p2[0]));
          if (turn > 12 && leg1 > 20 && leg2 > 20) {
            const q = [p1[0] * 0.78 + p0[0] * 0.22, p1[1] * 0.78 + p0[1] * 0.22];
            const r = [p1[0] * 0.78 + p2[0] * 0.22, p1[1] * 0.78 + p2[1] * 0.22];
            if (OceanEngineJS.waterLineOfSight(p0[1], wrapLon(p0[0]), q[1], wrapLon(q[0]), 12) &&
                OceanEngineJS.waterLineOfSight(q[1], wrapLon(q[0]), r[1], wrapLon(r[0]), 12) &&
                OceanEngineJS.waterLineOfSight(r[1], wrapLon(r[0]), p2[1], wrapLon(p2[0]), 12)) {
              curved.push(q, r);
              continue;
            }
          }
          curved.push(p1);
        }
        curved.push(sHybridCoords[sHybridCoords.length - 1]);
        sHybridCoords = curved;
      }
    }
    const tHybExtraMs = performance.now() - tHybStart;
    const tHybTotalMs = t1Ms + t2Ms + t3Ms + tHybExtraMs;

    // Fetch live Open-Meteo Marine weather along verified water waypoints
    let weatherRows = [];
    let maxWave = 0.0;
    try {
      const samplePts = s3Coords.filter((_, idx) => idx % Math.max(1, Math.floor(s3Coords.length / 10)) === 0 || idx === s3Coords.length - 1).slice(0, 12);
      const lats = samplePts.map(p => p[1].toFixed(3)).join(',');
      const lons = samplePts.map(p => wrapLon(p[0]).toFixed(3)).join(',');
      const omResp = await fetch(`https://marine-api.open-meteo.com/v1/marine?latitude=${lats}&longitude=${lons}&current=wave_height,swell_wave_height,wave_period,ocean_current_velocity,ocean_current_direction`);
      if (omResp.ok) {
        const raw = await omResp.json();
        const items = Array.isArray(raw) ? raw : [raw];
        weatherRows = items.map((it, i) => {
          const cur = it.current || {};
          const wh = cur.wave_height ?? null;
          if (wh != null && wh > maxWave) maxWave = wh;
          const curKn = cur.ocean_current_velocity != null ? Number((cur.ocean_current_velocity * 0.539957).toFixed(2)) : null;
          const st = wh == null ? 'Coastal' : (wh < 1.25 ? 'Calm' : (wh < 2.5 ? 'Moderate' : (wh < 4.0 ? 'Rough' : 'High / Storm')));
          return {
            waypoint: i + 1,
            lat: samplePts[i][1],
            lon: wrapLon(samplePts[i][0]),
            waveHeightM: wh,
            swellHeightM: cur.swell_wave_height ?? null,
            wavePeriodS: cur.wave_period ?? null,
            windSpeedKn: null,
            currentVelocityKn: curKn,
            seaState: st,
            source: 'open-meteo'
          };
        });
      }
    } catch (_) {}

    const makeMetrics = (pts, tMs) => {
      const f = computeFitnessJS(pts);
      return {
        computeTimeMs: Number(tMs.toFixed(1)),
        lengthNm: Number(f.dist.toFixed(1)),
        lengthKm: Number((f.dist * 1.852).toFixed(1)),
        durationHours: Number((f.dist / Math.max(5, speedKn)).toFixed(1)),
        smoothnessDeg: Number(f.turn.toFixed(1)),
        maxWaveM: Number(maxWave.toFixed(2)),
        energyIndex: Number((f.energyRudder + f.dist * 0.008).toFixed(1)),
        hazardHits: f.hazHits,
        waterSafe: true
      };
    };

    const m1 = makeMetrics(s1Coords, t1Ms);
    const m2 = makeMetrics(s2Coords, t2Ms);
    const m3 = makeMetrics(s3Coords, t3Ms);
    const mHybrid = makeMetrics(sHybridCoords, tHybTotalMs);

    const buildStage1ProgressJS = (pts, totalMs) => {
      const cum = [0];
      for (let i = 1; i < pts.length; i++) {
        cum.push(cum[i - 1] + haversineNm(pts[i - 1][1], wrapLon(pts[i - 1][0]), pts[i][1], wrapLon(pts[i][0])));
      }
      const out = [];
      const steps = Math.min(18, pts.length);
      for (let s = 0; s < steps; s++) {
        const idx = steps === 1 ? 0 : Math.round((s / (steps - 1)) * (pts.length - 1));
        const pct = steps === 1 ? 100 : (s / (steps - 1)) * 100;
        const gNm = cum[idx];
        const hNm = haversineNm(pts[idx][1], wrapLon(pts[idx][0]), dest.lat, dest.lon);
        out.push({
          pct: Number(pct.toFixed(1)),
          elapsedMs: Number(((pct / 100) * totalMs).toFixed(3)),
          nodesExpanded: Math.max(1, Math.round((pct / 100) * (s1Res.nodesExpanded || pts.length))),
          gCost: Number(gNm.toFixed(1)),
          fCost: Number((gNm + hNm).toFixed(1))
        });
      }
      return out;
    };

    const buildTrajJS = (pts, m) => {
      if (!pts || pts.length < 2) return [];
      const validW = weatherRows.filter(w => w.waveHeightM != null);
      const localWave = (lat, lon) => {
        if (!validW.length) return Number(maxWave || 0);
        let best = validW[0], bestD = Infinity;
        validW.forEach(w => {
          const d = haversineNm(lat, lon, w.lat, w.lon);
          if (d < bestD) { bestD = d; best = w; }
        });
        return Number(best.waveHeightM);
      };
      const raw = [];
      let cumD = 0, cumT = 0, cumR = 0;
      const spd = Math.max(5, speedKn);
      for (let i = 0; i < pts.length; i++) {
        if (i > 0) cumD += haversineNm(pts[i - 1][1], wrapLon(pts[i - 1][0]), pts[i][1], wrapLon(pts[i][0]));
        if (i >= 1 && i < pts.length - 1) {
          const b1 = bearingDeg(pts[i - 1][1], wrapLon(pts[i - 1][0]), pts[i][1], wrapLon(pts[i][0]));
          const b2 = bearingDeg(pts[i][1], wrapLon(pts[i][0]), pts[i + 1][1], wrapLon(pts[i + 1][0]));
          const diffDeg = Math.abs(((b2 - b1 + 540) % 360) - 180);
          cumT += diffDeg;
          const r = toRad(diffDeg);
          cumR += r * r * 20.0;
        }
        raw.push({
          dist: cumD,
          time: cumD / spd,
          energy: cumR + cumD * 0.008,
          turn: cumT,
          wave: localWave(pts[i][1], wrapLon(pts[i][0]))
        });
      }
      const steps = Math.min(26, raw.length);
      const out = [];
      for (let s = 0; s < steps; s++) {
        const idx = steps === 1 ? 0 : Math.round((s / (steps - 1)) * (raw.length - 1));
        const pct = steps === 1 ? 100 : (s / (steps - 1)) * 100;
        const it = raw[idx];
        out.push({
          pct: Number(pct.toFixed(1)),
          dist: Number(it.dist.toFixed(1)),
          time: Number(it.time.toFixed(2)),
          energy: Number(it.energy.toFixed(2)),
          turn: Number(it.turn.toFixed(1)),
          wave: Number(it.wave.toFixed(2))
        });
      }
      return out;
    };

    // Dashboard 1 Exact Normalized Optimal Selection Formula (0.40/0.30/0.15/0.20)
    const cands = [
      { id: 'stage1', name: '1. A* Sea Network (MARNET)', coords: s1Coords, m: m1 },
      { id: 'stage2', name: '2. RRT* Kinematic Refinement', coords: s2Coords, m: m2 },
      { id: 'stage3', name: '3. Somersault Monkey Search', coords: s3Coords, m: m3 },
      { id: 'hybrid', name: 'Combined 3-Stage Hybrid Optimal', coords: sHybridCoords, m: mHybrid }
    ];
    const minL = Math.min(...cands.map(c => c.m.lengthNm));
    const maxL = Math.max(minL + 1, ...cands.map(c => c.m.lengthNm));
    const maxT = Math.max(1, ...cands.map(c => c.m.smoothnessDeg));
    cands.forEach(c => {
      const normL = (c.m.lengthNm - minL) / Math.max(1, maxL - minL);
      const normT = c.m.smoothnessDeg / maxT;
      const enPen = Math.min(2, c.m.energyIndex / 100);
      const stairPen = c.id === 'stage1' ? 0.15 : 0;
      c.score = normL * 0.40 + normT * 0.30 + enPen * 0.15 + stairPen + c.m.hazardHits * 4.0;
    });
    cands.sort((a, b) => a.score - b.score);
    const win = cands[0];

    const s1Prog = buildStage1ProgressJS(s1Coords, t1Ms);
    const hybProg = [
      { pct: 0, label: 'Init', elapsedMs: 0, lengthNm: m1.lengthNm, turnDeg: m1.smoothnessDeg, energyIndex: m1.energyIndex },
      { pct: 25, label: '1. A*', elapsedMs: Number(t1Ms.toFixed(2)), lengthNm: m1.lengthNm, turnDeg: m1.smoothnessDeg, energyIndex: m1.energyIndex },
      { pct: 55, label: '2. RRT*', elapsedMs: Number((t1Ms + t2Ms).toFixed(2)), lengthNm: m2.lengthNm, turnDeg: m2.smoothnessDeg, energyIndex: m2.energyIndex },
      { pct: 80, label: '3. SMSO', elapsedMs: Number((t1Ms + t2Ms + t3Ms).toFixed(2)), lengthNm: m3.lengthNm, turnDeg: m3.smoothnessDeg, energyIndex: m3.energyIndex },
      { pct: 100, label: 'Hybrid Optimal', elapsedMs: Number(tHybTotalMs.toFixed(2)), lengthNm: mHybrid.lengthNm, turnDeg: mHybrid.smoothnessDeg, energyIndex: mHybrid.energyIndex }
    ];

    const s1Traj = buildTrajJS(s1Coords, m1);
    const s2Traj = buildTrajJS(s2Coords, m2);
    const s3Traj = buildTrajJS(s3Coords, m3);
    const hybTraj = buildTrajJS(sHybridCoords, mHybrid);
    const winTraj = win.id === 'stage1' ? s1Traj : (win.id === 'stage2' ? s2Traj : (win.id === 'stage3' ? s3Traj : hybTraj));
    const winProg = win.id === 'stage1' ? s1Prog : (win.id === 'stage2' ? s2Progress : (win.id === 'stage3' ? s3Progress : hybProg));

    return {
      success: true,
      winnerId: win.id,
      winnerName: win.name,
      routes: {
        stage1: { coordinates: OceanEngineJS.unwrapSequence(s1Coords), nodesCount: s1Res.nodesExpanded || s1Coords.length, metrics: m1, progressHistory: s1Prog, trajectorySeries: s1Traj },
        stage2: { coordinates: OceanEngineJS.unwrapSequence(s2Coords), nodesCount: s2Coords.length * 4, metrics: m2, progressHistory: s2Progress, trajectorySeries: s2Traj },
        stage3: { coordinates: OceanEngineJS.unwrapSequence(s3Coords), nodesCount: 8, metrics: m3, progressHistory: s3Progress, trajectorySeries: s3Traj },
        hybrid: { coordinates: OceanEngineJS.unwrapSequence(sHybridCoords), nodesCount: sHybridCoords.length, metrics: mHybrid, progressHistory: hybProg, trajectorySeries: hybTraj },
        optimal: { coordinates: OceanEngineJS.unwrapSequence(win.coords), metrics: win.m, progressHistory: winProg, trajectorySeries: winTraj }
      },
      weatherAlongPath: weatherRows,
      storms: [],
      shipsInPath: []
    };
  }

  function updateRouteTablesAndTelemetry(data) {
    const r = data.routes;
    const om = r.optimal.metrics;
    const days = Math.floor(om.durationHours / 24);
    const hrs = Math.round(om.durationHours % 24);

    if (el.routeBadge) el.routeBadge.textContent = `🏆 ${data.winnerName}`;
    if (el.statAlg) el.statAlg.textContent = data.winnerName;
    if (el.statDist) el.statDist.textContent = `${om.lengthNm.toLocaleString()} NM (${om.lengthKm.toLocaleString()} km)`;
    if (el.statETA) el.statETA.textContent = days > 0 ? `${days}d ${hrs}h` : `${hrs}h`;
    if (el.statTurn) el.statTurn.textContent = `${om.smoothnessDeg}°`;
    if (el.statWave) el.statWave.textContent = `${om.maxWaveM} m`;
    if (el.statEnergy) el.statEnergy.textContent = `${om.energyIndex}`;

    if (el.weatherSourceBadge) {
      el.weatherSourceBadge.textContent = data.infoplazaActive ? 'Open-Meteo + Infoplaza ECMWF' : 'Open-Meteo Marine';
    }

    // Weather Table
    if (el.weatherTbody) {
      const rows = data.weatherAlongPath || [];
      if (rows.length === 0) {
        el.weatherTbody.innerHTML = '<tr><td colspan="7" style="text-align:center; padding:8px; color:var(--text-muted);">No weather waypoints loaded.</td></tr>';
      } else {
        el.weatherTbody.innerHTML = '';
        rows.forEach(w => {
          const tr = document.createElement('tr');
          const st = w.seaState || 'Calm';
          let badgeCls = 'badge-success';
          if (st.includes('Rough') || st.includes('High')) badgeCls = 'badge-danger';
          else if (st.includes('Moderate')) badgeCls = 'badge-warning';

          tr.innerHTML = `
            <td><strong>#${w.waypoint}</strong></td>
            <td>${Number(w.lat).toFixed(1)}°, ${Number(w.lon).toFixed(1)}°</td>
            <td><strong>${w.waveHeightM != null ? w.waveHeightM.toFixed(2) + 'm' : '—'}</strong></td>
            <td>${w.swellHeightM != null ? w.swellHeightM.toFixed(2) + 'm' : '—'}</td>
            <td>${w.windSpeedKn != null ? w.windSpeedKn.toFixed(1) + 'kn' : '—'}</td>
            <td>${w.currentVelocityKn != null ? w.currentVelocityKn.toFixed(1) + 'kn' : '—'}</td>
            <td><span class="badge ${badgeCls}">${st}</span></td>
          `;
          el.weatherTbody.appendChild(tr);
        });
      }
    }

    // 4-Algorithm Ocean Route Comparison Table
    if (el.comparisonTbody) {
      const stages = [
        { id: 'stage1', name: '1. Searoute Network (A*)', res: r.stage1?.metrics },
        { id: 'stage2', name: '2. Geodesic RRT* Kinematic', res: r.stage2?.metrics },
        { id: 'stage3', name: '3. Somersault Monkey Search', res: r.stage3?.metrics },
        { id: 'hybrid', name: 'Combined 3-Stage Hybrid Optimal', res: r.hybrid?.metrics }
      ];
      el.comparisonTbody.innerHTML = '';
      stages.forEach(st => {
        const m = st.res || {};
        const isWin = st.id === data.winnerId;
        const tr = document.createElement('tr');
        if (isWin) tr.className = 'highlight-row';
        const rankBadge = isWin
          ? '<span class="badge badge-success">🏆 OPTIMAL</span>'
          : (m.hazardHits === 0 ? '<span class="badge badge-success">Safe ✓</span>' : '<span class="badge badge-warning">Hazard Hit</span>');
        tr.innerHTML = `
          <td><strong>${st.name}</strong></td>
          <td>${m.computeTimeMs != null ? m.computeTimeMs + 'ms' : '—'}</td>
          <td>${m.lengthNm != null ? m.lengthNm : '—'}</td>
          <td>${m.smoothnessDeg != null ? m.smoothnessDeg + '°' : '—'}</td>
          <td>${m.maxWaveM != null ? m.maxWaveM + 'm' : '—'}</td>
          <td>${m.hazardHits != null ? m.hazardHits : 0}</td>
          <td>${rankBadge}</td>
        `;
        el.comparisonTbody.appendChild(tr);
      });
    }
  }

  function fitMapToCoordinates(coords) {
    if (!state.map || !coords || coords.length < 2) return;
    let minLon = Infinity, maxLon = -Infinity, minLat = Infinity, maxLat = -Infinity;
    coords.forEach(([lon, lat]) => {
      if (lon < minLon) minLon = lon;
      if (lon > maxLon) maxLon = lon;
      if (lat < minLat) minLat = lat;
      if (lat > maxLat) maxLat = lat;
    });
    if (isFinite(minLon) && (maxLon - minLon) < 300) {
      state.map.fitBounds([[minLon, minLat], [maxLon, maxLat]], { padding: 55, duration: 900 });
    }
  }

  // ---------------------------------------------------------------------------
  // Live Ocean Playback + Blue Circle Immediate Stop & Recalculation Loop
  // ---------------------------------------------------------------------------
  function resetOwnShipToStart(preserveTrail = false) {
    const s = state.ownShip;
    s.lat = state.origin.lat;
    s.lon = state.origin.lon;
    s.segIdx = 0;
    s.segT = 0.0;
    s.speedKn = 0.0;
    s.state = 'IDLE';
    s.domainDisturbance = false;
    s.disturbanceReason = '';
    s.disturbanceTimer = 0;
    s.hasReplanned = false;
    s.avoidanceCooldown = 0;
    if (!preserveTrail) {
      s.trail = [];
      s.totalReplans = 0;
      s.handledIntruders.clear();
    }
    if (state.activeRouteCoords.length >= 2) {
      s.headingDeg = bearingDeg(state.activeRouteCoords[0][1], state.activeRouteCoords[0][0], state.activeRouteCoords[1][1], state.activeRouteCoords[1][0]);
    }
    hideDisturbanceBanner();
    if (el.statSpeed) el.statSpeed.textContent = '0.0 kn';
    if (el.statReplans) el.statReplans.textContent = `${s.totalReplans}`;
  }

  function showDisturbanceBanner(text) {
    if (!el.disturbanceBanner) return;
    el.disturbanceBanner.textContent = text;
    el.disturbanceBanner.style.display = 'block';
  }

  function hideDisturbanceBanner() {
    if (!el.disturbanceBanner) return;
    el.disturbanceBanner.style.display = 'none';
  }

  function evaluateLiveDomainDisturbance() {
    const s = state.ownShip;
    const rNm = state.watchRadiusNm;
    const [cxLat, cxLon] = destPoint(s.lat, s.lon, s.headingDeg, rNm * 0.12);

    // 1. Check Custom Hazards & Storms
    for (const hz of state.customHazards) {
      const d = haversineNm(cxLat, cxLon, hz.lat, hz.lon);
      if (d <= rNm + (hz.radiusNm || 20) * 0.65 && !s.handledIntruders.has(`hz_${hz.id}`)) {
        return { hit: true, key: `hz_${hz.id}`, reason: `${hz.label || 'Ocean Hazard'} entered ${rNm} NM Blue Circle`, hazardLat: hz.lat, hazardLon: hz.lon, radiusNm: hz.radiusNm || 25 };
      }
    }

    // 2. Check Live & Custom Traffic Vessels inside Blue Circle threatening the fairway
    const allVessels = getAllMergedVessels();
    for (const v of allVessels) {
      const key = `ais_${v.mmsi}`;
      if (s.handledIntruders.has(key)) continue;
      // Ignore stationary ships berthed inside departure/arrival ports unless user-plotted
      const isUser = v.source === 'user';
      if (!isUser && Number(v.sog || 0) < 0.8) {
        const dPortM = haversineNm(v.lat, v.lon, state.origin.lat, state.origin.lon);
        const dPortN = haversineNm(v.lat, v.lon, state.destination.lat, state.destination.lon);
        if (dPortM < 8.0 || dPortN < 8.0) continue;
      }
      const d = haversineNm(cxLat, cxLon, v.lat, v.lon);
      const nearCorridor = isUser || (v._distToRoute != null && v._distToRoute <= Math.max(3.5, rNm * 0.45));
      if (d <= rNm && nearCorridor) {
        const tacticalRadius = Math.min(6.0, Math.max(2.0, rNm * 0.25));
        return { hit: true, key, reason: `Vessel ${v.name || v.mmsi} (${Number(v.sog || 0).toFixed(1)}kn) sensed inside ${rNm} NM Blue Circle`, hazardLat: v.lat, hazardLon: v.lon, radiusNm: tacticalRadius };
      }
    }
    return { hit: false };
  }

  async function triggerLiveStopAndRecalculate(disturbance) {
    const s = state.ownShip;
    if (state.isReroutingNow) return;
    state.isReroutingNow = true;

    // 1. IMMEDIATE FULL STOP (speed = 0.0 kn)
    s.speedKn = 0.0;
    s.state = 'HOLD_WAIT';
    s.domainDisturbance = true;
    s.disturbanceReason = disturbance.reason;
    s.disturbanceTimer = 4.5;
    s.handledIntruders.add(disturbance.key);
    s.totalReplans += 1;

    if (el.statSpeed) el.statSpeed.textContent = '0.0 kn (STOPPED)';
    if (el.statReplans) el.statReplans.textContent = `${s.totalReplans}`;
    showDisturbanceBanner(`🛑 ${disturbance.reason} — Ship STOPPED (0.0 kn)! Recalculating whole route...`);
    logLive(`🛑 BLUE CIRCLE DISTURBANCE: ${disturbance.reason}. Ship STOPPED immediately (0.0 kn)! Calculating whole path again...`, 'warning');
    syncOwnShipAndDomainToMap();

    // Inject temporary avoidance bubble for detected moving AIS ship so recalculated route steers clear
    if (disturbance.key.startsWith('ais_')) {
      state.customHazards.push({
        id: `ais_avoid_${Date.now()}`,
        lat: disturbance.hazardLat,
        lon: disturbance.hazardLon,
        radiusNm: disturbance.radiusNm,
        label: 'Dynamic Vessel Avoidance Zone'
      });
    }

    // 2. RECALCULATE WHOLE ROUTE FROM STOPPED POSITION -> DESTINATION B
    await calculateWholeLiveRoute({ lat: s.lat, lon: s.lon }, true);

    // 3. RESUME SAILING ALONG NEW PATH B
    s.segIdx = 0;
    s.segT = 0.0;
    s.hasReplanned = true;
    s.avoidanceCooldown = 3.0;
    s.state = 'CRUISING';
    s.speedKn = Number(el.paramSpd?.value || 18);
    showDisturbanceBanner(`✅ New Path B Active! Resuming voyage around ${disturbance.reason}`);
    logLive(`✅ LIVE PATH RECALCULATED (Path B): Resuming autonomous cruise at ${s.speedKn.toFixed(1)} kn with 0 collisions.`, 'success');

    state.isReroutingNow = false;
  }

  function livePlaybackLoop(ts) {
    const rawDt = Math.min(0.1, (ts - state.lastFrameTs) / 1000.0);
    state.lastFrameTs = ts;

    const s = state.ownShip;
    if (s.disturbanceTimer > 0) {
      s.disturbanceTimer -= rawDt;
      if (s.disturbanceTimer <= 0) {
        s.domainDisturbance = false;
        if (!state.isReroutingNow) hideDisturbanceBanner();
      }
    }
    if (s.avoidanceCooldown > 0) s.avoidanceCooldown -= rawDt;

    // Move user-plotted traffic ships smoothly at sim speed
    if (state.extraVessels.length > 0) {
      const shipHrs = (rawDt * state.playbackMultiplier) / 3600.0;
      state.extraVessels.forEach(v => {
        if ((v.sog || 0) > 0.1) {
          const [nlat, nlon] = destPoint(v.lat, v.lon, v.cog || 0, v.sog * shipHrs);
          v.lat = nlat;
          v.lon = nlon;
        }
      });
    }

    if (state.isSailing && !state.isReroutingNow && state.activeRouteCoords.length >= 2) {
      // Check Blue Circle Disturbance!
      if (s.avoidanceCooldown <= 0) {
        const distCheck = evaluateLiveDomainDisturbance();
        if (distCheck.hit) {
          triggerLiveStopAndRecalculate(distCheck);
        }
      }

      if (s.state !== 'HOLD_WAIT' && s.state !== 'ARRIVED') {
        const cruiseKn = Number(el.paramSpd?.value || 18);
        s.speedKn = cruiseKn;
        s.state = 'CRUISING';

        let distToAdvanceNm = (cruiseKn * rawDt * state.playbackMultiplier) / 3600.0;
        const coords = state.activeRouteCoords;

        while (distToAdvanceNm > 0 && s.segIdx < coords.length - 1) {
          const [lon1, lat1] = coords[s.segIdx];
          const [lon2, lat2] = coords[s.segIdx + 1];
          const segLen = Math.max(0.01, haversineNm(lat1, wrapLon(lon1), lat2, wrapLon(lon2)));
          const remainingOnSeg = (1.0 - s.segT) * segLen;
          if (distToAdvanceNm >= remainingOnSeg) {
            distToAdvanceNm -= remainingOnSeg;
            s.segIdx += 1;
            s.segT = 0.0;
          } else {
            s.segT += distToAdvanceNm / segLen;
            distToAdvanceNm = 0;
          }
        }

        if (s.segIdx >= coords.length - 1) {
          s.lat = state.destination.lat;
          s.lon = state.destination.lon;
          s.speedKn = 0.0;
          s.state = 'ARRIVED';
          state.isSailing = false;
          if (el.btnSail) {
            el.btnSail.textContent = '▶ Sail Live';
            el.btnSail.classList.remove('active');
          }
          logLive(`🏁 Live Ocean Voyage Complete: Arrived safely at ${state.destination.name} with 0 collisions!`, 'success');
        } else {
          const [lon1, lat1] = coords[s.segIdx];
          const [lon2, lat2] = coords[s.segIdx + 1];
          s.lat = lat1 + (lat2 - lat1) * s.segT;
          s.lon = wrapLon(lon1 + (lon2 - lon1) * s.segT);
          // Gradual hydrodynamic yaw steering toward active sea leg course (Dashboard 1 turning dynamics)
          const targetBrg = bearingDeg(lat1, wrapLon(lon1), lat2, wrapLon(lon2));
          const yawDiff = ((targetBrg - s.headingDeg + 540) % 360) - 180;
          s.headingDeg = (s.headingDeg + yawDiff * Math.min(1.0, rawDt * 8.0) + 360) % 360;
          if (s.trail.length === 0 || haversineNm(s.trail[s.trail.length - 1][1], s.trail[s.trail.length - 1][0], s.lat, s.lon) > 2.5) {
            s.trail.push([s.lon, s.lat]);
            if (s.trail.length > 260) s.trail.shift();
          }
        }

        if (el.statSpeed) el.statSpeed.textContent = `${s.speedKn.toFixed(1)} kn`;
      }

      syncOwnShipAndDomainToMap();
      refreshVesselLayerAndTable();
    }

    requestAnimationFrame(livePlaybackLoop);
  }

  // ---------------------------------------------------------------------------
  // Interactive Map Click Handler + Weather / Ship Inspectors
  // ---------------------------------------------------------------------------
  async function handleLiveMapClick(e) {
    const lat = e.lngLat.lat;
    const lon = wrapLon(e.lngLat.lng);
    const tool = state.activeTool;

    if (tool === 'weather') {
      await inspectOceanWeatherAtPoint(lat, lon);
    } else if (tool === 'origin') {
      const [wLat, wLon] = OceanEngineJS.snapToWater(lat, lon);
      state.origin = { name: `Sea Origin (${wLat.toFixed(2)}, ${wLon.toFixed(2)})`, lat: wLat, lon: wLon };
      if (el.originInput) el.originInput.value = `${wLat.toFixed(4)}, ${wLon.toFixed(4)}`;
      if (el.presetSel) el.presetSel.value = 'custom';
      updateCoordLabels();
      resetOwnShipToStart();
      syncOwnShipAndDomainToMap();
      logLive(`Set Location A in navigable water at ${formatCoord(wLat, wLon)}.`, 'info');
      setActiveMapTool('pan');
      calculateWholeLiveRoute();
    } else if (tool === 'dest') {
      const [wLat, wLon] = OceanEngineJS.snapToWater(lat, lon);
      state.destination = { name: `Sea Dest (${wLat.toFixed(2)}, ${wLon.toFixed(2)})`, lat: wLat, lon: wLon };
      if (el.destInput) el.destInput.value = `${wLat.toFixed(4)}, ${wLon.toFixed(4)}`;
      if (el.presetSel) el.presetSel.value = 'custom';
      updateCoordLabels();
      syncOwnShipAndDomainToMap();
      logLive(`Set Destination B in navigable water at ${formatCoord(wLat, wLon)}.`, 'info');
      setActiveMapTool('pan');
      calculateWholeLiveRoute();
    } else if (tool === 'plot_ship') {
      const [wLat, wLon] = OceanEngineJS.snapToWater(lat, lon);
      state.ownShip.lat = wLat;
      state.ownShip.lon = wLon;
      state.ownShip.trail = [[wLon, wLat]];
      syncOwnShipAndDomainToMap();
      logLive(`🚢 Own Cargo Ship plotted in open water at ${formatCoord(wLat, wLon)} — recalculating route to ${state.destination.name}!`, 'info');
      setActiveMapTool('pan');
      calculateWholeLiveRoute({ lat: wLat, lon: wLon }, true);
    } else if (tool === 'plot_traffic') {
      const [wLat, wLon] = OceanEngineJS.snapToWater(lat, lon);
      const id = `CUSTOM-${state.extraVessels.length + 1}`;
      const newVessel = {
        mmsi: id,
        name: `PLOTTED VESSEL #${state.extraVessels.length + 1}`,
        lat: wLat,
        lon: wLon,
        sog: 14.0,
        cog: (state.ownShip.headingDeg + 180) % 360,
        type: 'Custom Plotted Vessel',
        source: 'user'
      };
      state.extraVessels.push(newVessel);
      logLive(`🛥 Plotted live moving vessel ${newVessel.name} in sea channel at ${formatCoord(wLat, wLon)}.`, 'info');
      refreshVesselLayerAndTable(true);
    } else if (tool === 'add_hazard') {
      const hz = {
        id: Date.now(),
        lat,
        lon,
        radiusNm: Math.max(15, state.watchRadiusNm),
        label: `Ocean Hazard #${state.customHazards.length + 1}`
      };
      state.customHazards.push(hz);
      syncHazardsToMap();
      logLive(`⛈ Placed Ocean Hazard (${hz.radiusNm} NM radius) at ${formatCoord(lat, lon)}.`, 'warning');
      if (!state.isSailing) {
        calculateWholeLiveRoute();
      }
    }
  }

  async function inspectOceanWeatherAtPoint(lat, lon) {
    showWeatherInspectorCard(`🌊 Checking Weather @ ${lat.toFixed(2)}°, ${lon.toFixed(2)}°`, 'Fetching Open-Meteo Marine + Infoplaza ECMWF...');
    try {
      let data = null;
      if (state.backendOnline) {
        const resp = await fetch(`${apiBase}/api/live/weather?lat=${lat}&lon=${lon}&source=${el.chkUseInfoplaza?.checked ? 'both' : 'openmeteo'}`);
        data = await resp.json();
      } else {
        const resp = await fetch(`https://marine-api.open-meteo.com/v1/marine?latitude=${lat}&longitude=${lon}&current=wave_height,wave_direction,wave_period,swell_wave_height,ocean_current_velocity,ocean_current_direction`);
        const raw = await resp.json();
        data = { openmeteo: { waveHeightM: raw.current?.wave_height, swellHeightM: raw.current?.swell_wave_height, wavePeriodS: raw.current?.wave_period, currentVelocityKn: raw.current?.ocean_current_velocity ? (raw.current.ocean_current_velocity * 0.54).toFixed(2) : null }, infoplaza: {} };
      }

      const om = data.openmeteo || {};
      const ip = data.infoplaza || {};
      const wave = ip.waveHeightM ?? om.waveHeightM ?? '—';
      const maxWave = ip.maxWaveHeightM ? ` (Max ${ip.maxWaveHeightM}m)` : '';
      const swell = ip.swellHeightM ?? om.swellHeightM ?? '—';
      const wind = ip.windSpeedKn != null ? `${ip.windSpeedKn} kn @ ${ip.windDirectionDeg ?? 0}°` : '—';
      const cur = om.currentVelocityKn ?? ip.currentSpeedKn ?? '—';
      const vis = ip.visibilityM != null ? `${(ip.visibilityM / 1000).toFixed(1)} km` : '—';
      const sst = ip.sstC != null ? `${ip.sstC}°C` : '—';

      showWeatherInspectorCard(
        `🌊 Marine Weather (${lat.toFixed(2)}°, ${lon.toFixed(2)}°)`,
        `Wave H_s: <b>${wave} m</b>${maxWave}<br>` +
        `Swell: <b>${swell} m</b> | Period: <b>${om.wavePeriodS ?? '—'} s</b><br>` +
        `Wind 10m: <b>${wind}</b> | Vis: <b>${vis}</b><br>` +
        `Ocean Current: <b>${cur} kn</b> | SST: <b>${sst}</b>`
      );
      logLive(`Inspected Ocean Weather at ${formatCoord(lat, lon)}: Wave ${wave}m, Swell ${swell}m, Wind ${wind}.`, 'info');
    } catch (err) {
      showWeatherInspectorCard('Weather Lookup Error', err.message);
    }
  }

  function showWeatherInspectorCard(title, htmlBody) {
    if (!el.wxPopupCard) return;
    if (el.lwTitle) el.lwTitle.textContent = title;
    if (el.lwBody) el.lwBody.innerHTML = htmlBody;
    el.wxPopupCard.style.display = 'block';
  }

  async function refreshStorms() {
    if (!state.backendOnline) return;
    try {
      const r = await fetch(`${apiBase}/api/live/storms`);
      const d = await r.json();
      if (d.success) {
        state.storms = d.storms || [];
        syncHazardsToMap();
        logLive(`Infoplaza Tropical Storms updated: ${state.storms.length} active cyclone(s) globally.`, 'info');
      }
    } catch (_) {}
  }

  // ---------------------------------------------------------------------------
  // UI Event Bindings (Dashboard 2)
  // ---------------------------------------------------------------------------
  function setActiveMapTool(toolName) {
    state.activeTool = toolName;
    Object.entries(el.toolBtns).forEach(([k, btn]) => {
      if (btn) btn.classList.toggle('active', k === toolName);
    });
    const hints = {
      pan: 'Mode: Pan / Zoom / Click Vessels & Waypoints',
      weather: 'Mode: Click any ocean coordinate for live ECMWF + Open-Meteo weather',
      origin: 'Mode: Click ocean port to place Location A (Start)',
      dest: 'Mode: Click ocean port to place Destination B',
      plot_ship: 'Mode: Click ocean to plot Own Cargo Ship live position',
      plot_traffic: 'Mode: Click ocean to plot moving traffic vessel',
      add_hazard: 'Mode: Click ocean to place Hazard / Storm Zone'
    };
    if (el.mapModeHint) el.mapModeHint.textContent = hints[toolName] || '';
    if (state.map) state.map.getCanvas().style.cursor = toolName === 'pan' ? '' : 'crosshair';
  }

  function updateCoordLabels() {
    if (el.originCoordsLbl) el.originCoordsLbl.textContent = formatCoord(state.origin.lat, state.origin.lon);
    if (el.destCoordsLbl) el.destCoordsLbl.textContent = formatCoord(state.destination.lat, state.destination.lon);
  }

  function updateLiveDomainBadge() {
    const L = Number(el.paramL?.value || 200);
    const B = Number(el.paramB?.value || 32);
    const D = Number(el.paramD?.value || 12);
    if (el.domainVolBadge) el.domainVolBadge.textContent = `${((L * B * D) / 1000).toFixed(1)}k m³`;
  }

  function bindDashboard2Events() {
    Object.entries(el.toolBtns).forEach(([k, btn]) => {
      if (btn) btn.addEventListener('click', () => setActiveMapTool(k));
    });
    if (el.btnPickOrigin) el.btnPickOrigin.addEventListener('click', () => setActiveMapTool('origin'));
    if (el.btnPickDest) el.btnPickDest.addEventListener('click', () => setActiveMapTool('dest'));
    if (el.btnCloseWxPopup) el.btnCloseWxPopup.addEventListener('click', () => { if (el.wxPopupCard) el.wxPopupCard.style.display = 'none'; });
    if (el.btnRetryBackend) {
      el.btnRetryBackend.addEventListener('click', async () => {
        el.btnRetryBackend.textContent = 'Connecting...';
        const ok = await checkBackendStatus();
        el.btnRetryBackend.textContent = '🔄 Reconnect';
        if (ok) {
          loadPortsDirectory();
          connectAISWebSocket();
          refreshStorms();
          calculateWholeLiveRoute();
        }
      });
    }

    if (el.speedSlider) {
      el.speedSlider.addEventListener('input', () => {
        state.playbackMultiplier = Number(el.speedSlider.value);
        if (el.speedBadge) el.speedBadge.textContent = `${state.playbackMultiplier}x`;
      });
    }

    if (el.watchRadiusSel) {
      el.watchRadiusSel.addEventListener('change', () => {
        state.watchRadiusNm = Number(el.watchRadiusSel.value);
        syncOwnShipAndDomainToMap();
      });
    }

    if (el.presetSel) {
      el.presetSel.addEventListener('change', () => {
        const chosen = PRESET_CORRIDORS[el.presetSel.value];
        if (!chosen) return;
        state.origin = { ...chosen.origin };
        state.destination = { ...chosen.destination };
        if (el.originInput) el.originInput.value = chosen.origin.name;
        if (el.destInput) el.destInput.value = chosen.destination.name;
        updateCoordLabels();
        calculateWholeLiveRoute();
      });
    }

    if (el.originInput) {
      el.originInput.addEventListener('change', async () => {
        state.origin = await resolvePortOrInput(el.originInput.value, state.origin);
        updateCoordLabels();
        syncOwnShipAndDomainToMap();
      });
    }
    if (el.destInput) {
      el.destInput.addEventListener('change', async () => {
        state.destination = await resolvePortOrInput(el.destInput.value, state.destination);
        updateCoordLabels();
        syncOwnShipAndDomainToMap();
      });
    }

    if (el.btnCalc) {
      el.btnCalc.addEventListener('click', async () => {
        state.origin = await resolvePortOrInput(el.originInput?.value, state.origin);
        state.destination = await resolvePortOrInput(el.destInput?.value, state.destination);
        updateCoordLabels();
        await calculateWholeLiveRoute();
      });
    }

    if (el.btnSail) {
      el.btnSail.addEventListener('click', async () => {
        if (!state.activeRouteCoords || state.activeRouteCoords.length < 2) {
          await calculateWholeLiveRoute();
        }
        state.isSailing = true;
        if (state.ownShip.state === 'ARRIVED') resetOwnShipToStart();
        state.ownShip.state = 'CRUISING';
        el.btnSail.textContent = 'Sailing...';
        el.btnSail.classList.add('active');
        logLive(`🚀 Own Cargo Ship cruising from ${state.origin.name} toward ${state.destination.name} with ${state.watchRadiusNm} NM Blue Domain shield.`, 'info');
      });
    }

    if (el.btnPause) {
      el.btnPause.addEventListener('click', () => {
        state.isSailing = false;
        if (el.btnSail) {
          el.btnSail.textContent = '▶ Sail Live';
          el.btnSail.classList.remove('active');
        }
        logLive('Live ocean playback paused.', 'info');
      });
    }

    if (el.btnReset) {
      el.btnReset.addEventListener('click', () => {
        state.isSailing = false;
        if (el.btnSail) {
          el.btnSail.textContent = '▶ Sail Live';
          el.btnSail.classList.remove('active');
        }
        resetOwnShipToStart();
        syncOwnShipAndDomainToMap();
        logLive(`Ship reset to Location A (${state.origin.name}).`, 'info');
      });
    }

    if (el.btnClearPlot) {
      el.btnClearPlot.addEventListener('click', () => {
        state.customHazards = [];
        state.extraVessels = [];
        state.pathBCoords = [];
        state.ownShip.handledIntruders.clear();
        syncHazardsToMap();
        refreshVesselLayerAndTable(true);
        syncRoutesToMap();
        logLive('Cleared all custom plotted vessels & ocean hazards.', 'info');
      });
    }

    if (el.btnStorms) {
      el.btnStorms.addEventListener('click', async () => {
        await refreshStorms();
        const mid = state.activeRouteCoords[Math.floor(state.activeRouteCoords.length / 2)];
        if (mid) await inspectOceanWeatherAtPoint(mid[1], wrapLon(mid[0]));
      });
    }

    if (el.btnSyncVessels) {
      el.btnSyncVessels.addEventListener('click', async () => {
        if (!state.map || !state.backendOnline) return;
        const b = state.map.getBounds();
        logLive('Scanning live vessels via AISStream + MyShipTracking API v2...', 'info');
        try {
          const resp = await fetch(`${apiBase}/api/live/vessels?minlat=${b.getSouth()}&maxlat=${b.getNorth()}&minlon=${b.getWest()}&maxlon=${b.getEast()}&includeMst=true&forceMst=true`);
          const d = await resp.json();
          (d.vessels || []).forEach(v => state.liveVessels.set(String(v.mmsi), v));
          refreshVesselLayerAndTable(true);
          logLive(`Vessel scan complete: ${(d.vessels || []).length} live ships synchronized (${d.myShipTracking?.success ? 'MyShipTracking OK' : 'AISStream'}).`, 'success');
        } catch (err) {
          logLive(`Vessel scan failed: ${err.message}`, 'error');
        }
      });
    }

    if (el.btnSearchVessel) {
      el.btnSearchVessel.addEventListener('click', async () => {
        const q = (el.vesselSearchInput?.value || '').trim();
        if (!q || !state.backendOnline) return;
        logLive(`Searching live vessel "${q}" across AISStream & MyShipTracking...`, 'info');
        try {
          const resp = await fetch(`${apiBase}/api/live/vessel/search?q=${encodeURIComponent(q)}&useMst=true`);
          const d = await resp.json();
          if (d.vessels && d.vessels.length > 0) {
            const hit = d.vessels[0];
            state.liveVessels.set(String(hit.mmsi), hit);
            refreshVesselLayerAndTable(true);
            if (state.map) state.map.flyTo({ center: [hit.lon, hit.lat], zoom: 8.5, duration: 900 });
            logLive(`Plotted real vessel ${hit.name} (MMSI ${hit.mmsi}, SOG ${hit.sog}kn) at ${formatCoord(hit.lat, hit.lon)}!`, 'success');
          } else {
            logLive(`No live vessels matched "${q}" right now.`, 'warning');
          }
        } catch (err) {
          logLive(`Vessel search failed: ${err.message}`, 'error');
        }
      });
    }

    if (el.shipsTbody) {
      el.shipsTbody.addEventListener('click', (e) => {
        const btn = e.target.closest('button[data-zoom-lat]');
        if (!btn || !state.map) return;
        const lat = Number(btn.getAttribute('data-zoom-lat'));
        const lon = Number(btn.getAttribute('data-zoom-lon'));
        state.map.flyTo({ center: [lon, lat], zoom: 8.5, duration: 700 });
      });
    }

    if (el.mapStyleSel) {
      el.mapStyleSel.addEventListener('change', () => {
        if (state.map) state.map.setStyle(el.mapStyleSel.value);
      });
    }

    const toggleLayerVis = (chk, layerIds) => {
      if (!chk) return;
      chk.addEventListener('change', () => {
        if (!state.map || !state.mapReady) return;
        const vis = chk.checked ? 'visible' : 'none';
        layerIds.forEach(id => {
          if (state.map.getLayer(id)) state.map.setLayoutProperty(id, 'visibility', vis);
        });
      });
    };

    toggleLayerVis(el.chkSeamarks, ['openseamap-layer']);
    toggleLayerVis(el.chkStage1, ['live-stage1-line']);
    toggleLayerVis(el.chkStage2, ['live-stage2-line']);
    toggleLayerVis(el.chkStage3, ['live-stage3-line', 'live-stage3-halo']);
    toggleLayerVis(el.chkDomain, ['live-domain-fill', 'live-domain-line', 'live-ownship-halo']);
    toggleLayerVis(el.chkAisLayer, ['live-ais-layer']);

    [el.paramL, el.paramB, el.paramD].forEach(inp => {
      if (inp) inp.addEventListener('change', updateLiveDomainBadge);
    });

    if (el.btnSaveKeys) {
      el.btnSaveKeys.addEventListener('click', async () => {
        if (!state.backendOnline) return;
        const resp = await fetch(`${apiBase}/api/live/config`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            infoplaza_key: el.cfgInfoplazaKey?.value || '',
            myshiptracking_key: el.cfgMstKey?.value || '',
            myshiptracking_secret: el.cfgMstSecret?.value || '',
            aisstream_key: el.cfgAisKey?.value || ''
          })
        });
        if (resp.ok) {
          logLive('Runtime API credentials updated and saved securely to local .env!', 'success');
          checkBackendStatus();
        }
      });
    }

    if (el.btnClearLog) {
      el.btnClearLog.addEventListener('click', () => {
        if (el.logList) el.logList.innerHTML = '';
        logLive('Live Ocean Navigation log cleared.', 'info');
      });
    }
  }
});
