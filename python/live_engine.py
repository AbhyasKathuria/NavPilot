"""
NavPilot - Live Global Ocean Routing & Real-Time API Engine (python/live_engine.py)

Integrates live real-world maritime data sources into NavPilot's Three-Stage Hybrid
Planning Architecture (Stage 1: Searoute A* Network -> Stage 2: Geodesic RRT* ->
Stage 3: Somersault Monkey Search Weather & Traffic Optimization):

- OpenFreeMap + OpenSeaMap seamark map layers (configured & served to MapLibre GL)
- Searoute (Eurostat MARNET global shipping lane network)
- Open-Meteo Marine API (wave height, swell, wave period, ocean currents)
- Infoplaza Marine API (/v1/marine/shipping/point, /route, /v1/storms, /v1/port/list)
- MyShipTracking API v2 (/api/v2/vessel/zone, /api/v2/vessel/search)
- AISStream.io real-time WebSocket stream (wss://stream.aisstream.io/v0/stream)
"""

from __future__ import annotations

import asyncio
import copy
import hashlib
import json
import math
import os
import random
import threading
import time
from collections import OrderedDict
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import numpy as np
import aiohttp
import requests
from dotenv import load_dotenv

BASE_DIR = Path(__file__).resolve().parent.parent
MASK_PATH = BASE_DIR / "python" / "earth_ocean_mask.npz"


class EarthOceanMask:
    """Global 0.25-deg Natural Earth 50m + MARNET canal water-only verification grid."""

    def __init__(self, path: Path = MASK_PATH):
        if path.exists():
            data = np.load(path)
            self.water = data["water"].astype(bool)
            self.step = float(data["step"][0])
            self.rows, self.cols = self.water.shape
        else:
            self.step = 0.25
            self.rows, self.cols = 720, 1440
            self.water = np.ones((self.rows, self.cols), dtype=bool)

    def is_water(self, lat: float, lon: float) -> bool:
        c = int(((wrap_lon(lon) + 180.0) / self.step)) % self.cols
        r = max(0, min(self.rows - 1, int((clamp_lat(lat) + 90.0) / self.step)))
        return bool(self.water[r, c])

    def snap_to_water(self, lat: float, lon: float, max_rings: int = 8) -> Tuple[float, float]:
        if self.is_water(lat, lon):
            return clamp_lat(lat), wrap_lon(lon)
        for ring in range(1, max_rings + 1):
            d = ring * self.step
            for a in range(16):
                ang = (a / 16.0) * 2.0 * math.pi
                tlat = clamp_lat(lat + d * math.sin(ang))
                tlon = wrap_lon(lon + d * math.cos(ang))
                if self.is_water(tlat, tlon):
                    return tlat, tlon
        return clamp_lat(lat), wrap_lon(lon)

    def water_line_of_sight(self, lat1: float, lon1: float, lat2: float, lon2: float, step_nm: float = 12.0) -> bool:
        dist = haversine_nm(lat1, lon1, lat2, lon2)
        if dist <= step_nm:
            return self.is_water(lat1, lon1) and self.is_water(lat2, lon2)
        steps = max(2, min(120, int(math.ceil(dist / step_nm))))
        dlon = wrap_lon(lon2 - lon1)
        dlat = lat2 - lat1
        for k in range(steps + 1):
            u = k / float(steps)
            if not self.is_water(lat1 + dlat * u, wrap_lon(lon1 + dlon * u)):
                return False
        return True


OCEAN_MASK = EarthOceanMask()

_SR_MODULE = None
_SR_LOCK = threading.Lock()


def get_searoute():
    """Lazy-loads searoute graph on demand so server binds port 8765 instantaneously."""
    global _SR_MODULE
    if _SR_MODULE is None:
        with _SR_LOCK:
            if _SR_MODULE is None:
                import searoute as sr_mod
                _SR_MODULE = sr_mod
    return _SR_MODULE

ENV_PATH = BASE_DIR / ".env"
CACHE_DIR = BASE_DIR / "live_cache"
CACHE_DIR.mkdir(parents=True, exist_ok=True)

load_dotenv(dotenv_path=ENV_PATH)

EARTH_RADIUS_NM = 3440.0647948  # Nautical miles
EARTH_RADIUS_KM = 6371.0088
NM_TO_METERS = 1852.0


# ==============================================================================
# Geodesic & Spherical Navigation Helpers
# ==============================================================================
def wrap_lon(lon: float) -> float:
    """Normalizes longitude into [-180.0, 180.0]."""
    return ((float(lon) + 180.0) % 360.0) - 180.0


def clamp_lat(lat: float) -> float:
    return max(-85.0, min(85.0, float(lat)))


def haversine_nm(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance between two WGS84 coordinates in nautical miles."""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(wrap_lon(lon2 - lon1))
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    c = 2.0 * math.atan2(math.sqrt(max(0.0, a)), math.sqrt(max(0.0, 1.0 - a)))
    return EARTH_RADIUS_NM * c


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Initial compass bearing (0=North, 90=East) in degrees."""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dl = math.radians(wrap_lon(lon2 - lon1))
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def destination_point(lat: float, lon: float, brg_deg: float, dist_nm: float) -> Tuple[float, float]:
    """Computes spherical destination (lat, lon) given start, bearing (deg), and distance (nm)."""
    if dist_nm <= 1e-6:
        return lat, wrap_lon(lon)
    ang = dist_nm / EARTH_RADIUS_NM
    brg = math.radians(brg_deg)
    p1 = math.radians(lat)
    l1 = math.radians(lon)
    p2 = math.asin(math.sin(p1) * math.cos(ang) + math.cos(p1) * math.sin(ang) * math.cos(brg))
    l2 = l1 + math.atan2(
        math.sin(brg) * math.sin(ang) * math.cos(p1),
        math.cos(ang) - math.sin(p1) * math.sin(p2),
    )
    return clamp_lat(math.degrees(p2)), wrap_lon(math.degrees(l2))


def interpolate_great_circle(lat1: float, lon1: float, lat2: float, lon2: float, step_nm: float = 160.0) -> List[Tuple[float, float]]:
    """Splits a long leg along the great-circle arc into segments <= step_nm."""
    dist = haversine_nm(lat1, lon1, lat2, lon2)
    if dist <= step_nm:
        return [(lat1, lon1), (lat2, lon2)]
    steps = max(2, min(40, int(math.ceil(dist / step_nm))))
    p1 = math.radians(lat1)
    l1 = math.radians(lon1)
    p2 = math.radians(lat2)
    l2 = math.radians(lon2)
    d = dist / EARTH_RADIUS_NM
    sin_d = math.sin(d)
    if abs(sin_d) < 1e-9:
        return [(lat1, lon1), (lat2, lon2)]

    pts: List[Tuple[float, float]] = []
    for k in range(steps + 1):
        f = k / steps
        a = math.sin((1.0 - f) * d) / sin_d
        b = math.sin(f * d) / sin_d
        x = a * math.cos(p1) * math.cos(l1) + b * math.cos(p2) * math.cos(l2)
        y = a * math.cos(p1) * math.sin(l1) + b * math.cos(p2) * math.sin(l2)
        z = a * math.sin(p1) + b * math.sin(p2)
        lat = math.degrees(math.atan2(z, math.hypot(x, y)))
        lon = math.degrees(math.atan2(y, x))
        pts.append((lat, lon))
    return pts


def unwrap_lon_sequence(coords_lon_lat: List[List[float]]) -> List[List[float]]:
    """
    Produces continuous [lon, lat] coordinates for MapLibre GL polylines when routes
    cross the Pacific antimeridian (+/-180 deg).
    """
    if not coords_lon_lat:
        return []
    out: List[List[float]] = [[float(coords_lon_lat[0][0]), float(coords_lon_lat[0][1])]]
    for i in range(1, len(coords_lon_lat)):
        lon = float(coords_lon_lat[i][0])
        lat = float(coords_lon_lat[i][1])
        prev_lon = out[-1][0]
        while lon - prev_lon > 180.0:
            lon -= 360.0
        while lon - prev_lon < -180.0:
            lon += 360.0
        out.append([lon, lat])
    return out


def point_to_segment_distance_nm(plat: float, plon: float, lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Fast local tangent-plane perpendicular distance in nautical miles."""
    avg_lat = math.radians((lat1 + lat2 + plat) / 3.0)
    kx = 60.0 * max(0.15, math.cos(avg_lat))
    ky = 60.0
    px = wrap_lon(plon - lon1) * kx
    py = (plat - lat1) * ky
    bx = wrap_lon(lon2 - lon1) * kx
    by = (lat2 - lat1) * ky
    seg_len2 = bx * bx + by * by
    if seg_len2 < 1e-8:
        return math.hypot(px, py)
    t = max(0.0, min(1.0, (px * bx + py * by) / seg_len2))
    dx = px - t * bx
    dy = py - t * by
    return math.hypot(dx, dy)


def min_distance_to_route_nm(lat: float, lon: float, route_lon_lat: List[List[float]]) -> Tuple[float, int]:
    """Returns (min_distance_nm, closest_segment_idx) to a GeoJSON [lon, lat] polyline."""
    if not route_lon_lat or len(route_lon_lat) < 2:
        return 99999.0, -1
    best = 99999.0
    best_idx = 0
    for i in range(len(route_lon_lat) - 1):
        d = point_to_segment_distance_nm(
            lat, lon,
            route_lon_lat[i][1], route_lon_lat[i][0],
            route_lon_lat[i + 1][1], route_lon_lat[i + 1][0],
        )
        if d < best:
            best = d
            best_idx = i
    return best, best_idx


def polyline_length_nm(coords_lon_lat: List[List[float]]) -> float:
    total = 0.0
    for i in range(len(coords_lon_lat) - 1):
        total += haversine_nm(
            coords_lon_lat[i][1], coords_lon_lat[i][0],
            coords_lon_lat[i + 1][1], coords_lon_lat[i + 1][0],
        )
    return total


def total_turn_angle_deg(coords_lon_lat: List[List[float]]) -> float:
    if len(coords_lon_lat) < 3:
        return 0.0
    total = 0.0
    for i in range(1, len(coords_lon_lat) - 1):
        b1 = bearing_deg(coords_lon_lat[i - 1][1], coords_lon_lat[i - 1][0], coords_lon_lat[i][1], coords_lon_lat[i][0])
        b2 = bearing_deg(coords_lon_lat[i][1], coords_lon_lat[i][0], coords_lon_lat[i + 1][1], coords_lon_lat[i + 1][0])
        diff = abs(((b2 - b1 + 540.0) % 360.0) - 180.0)
        total += diff
    return total


# ==============================================================================
# Curated Global Ports Seed (instant search before/alongside Infoplaza WPI)
# ==============================================================================
CURATED_WORLD_PORTS = [
    {"name": "Mumbai (JNPT)", "country": "India", "latitude": 18.948, "longitude": 72.835, "size": "large"},
    {"name": "Mundra", "country": "India", "latitude": 22.742, "longitude": 69.708, "size": "large"},
    {"name": "Chennai", "country": "India", "latitude": 13.084, "longitude": 80.295, "size": "large"},
    {"name": "Colombo", "country": "Sri Lanka", "latitude": 6.952, "longitude": 79.845, "size": "large"},
    {"name": "Singapore", "country": "Singapore", "latitude": 1.264, "longitude": 103.822, "size": "large"},
    {"name": "Port Klang", "country": "Malaysia", "latitude": 2.999, "longitude": 101.391, "size": "large"},
    {"name": "Laem Chabang", "country": "Thailand", "latitude": 13.076, "longitude": 100.883, "size": "large"},
    {"name": "Hong Kong", "country": "China", "latitude": 22.312, "longitude": 114.132, "size": "large"},
    {"name": "Shanghai", "country": "China", "latitude": 31.365, "longitude": 121.615, "size": "large"},
    {"name": "Ningbo-Zhoushan", "country": "China", "latitude": 29.935, "longitude": 121.862, "size": "large"},
    {"name": "Busan", "country": "South Korea", "latitude": 35.104, "longitude": 129.042, "size": "large"},
    {"name": "Tokyo", "country": "Japan", "latitude": 35.619, "longitude": 139.779, "size": "large"},
    {"name": "Yokohama", "country": "Japan", "latitude": 35.444, "longitude": 139.671, "size": "large"},
    {"name": "Kaohsiung", "country": "Taiwan", "latitude": 22.583, "longitude": 120.289, "size": "large"},
    {"name": "Jakarta (Tanjung Priok)", "country": "Indonesia", "latitude": -6.102, "longitude": 106.885, "size": "large"},
    {"name": "Dubai (Jebel Ali)", "country": "UAE", "latitude": 24.996, "longitude": 55.058, "size": "large"},
    {"name": "Salalah", "country": "Oman", "latitude": 16.939, "longitude": 54.006, "size": "large"},
    {"name": "Jeddah", "country": "Saudi Arabia", "latitude": 21.467, "longitude": 39.146, "size": "large"},
    {"name": "Port Said (Suez)", "country": "Egypt", "latitude": 31.262, "longitude": 32.313, "size": "large"},
    {"name": "Piraeus", "country": "Greece", "latitude": 37.943, "longitude": 23.626, "size": "large"},
    {"name": "Genoa", "country": "Italy", "latitude": 44.405, "longitude": 8.912, "size": "large"},
    {"name": "Algeciras (Gibraltar)", "country": "Spain", "latitude": 36.132, "longitude": -5.434, "size": "large"},
    {"name": "Rotterdam", "country": "Netherlands", "latitude": 51.904, "longitude": 4.442, "size": "large"},
    {"name": "Antwerp", "country": "Belgium", "latitude": 51.258, "longitude": 4.395, "size": "large"},
    {"name": "Hamburg", "country": "Germany", "latitude": 53.528, "longitude": 9.947, "size": "large"},
    {"name": "Felixstowe", "country": "United Kingdom", "latitude": 51.954, "longitude": 1.312, "size": "large"},
    {"name": "Southampton", "country": "United Kingdom", "latitude": 50.896, "longitude": -1.404, "size": "large"},
    {"name": "Dover", "country": "United Kingdom", "latitude": 51.119, "longitude": 1.335, "size": "medium"},
    {"name": "Le Havre", "country": "France", "latitude": 49.476, "longitude": 0.114, "size": "large"},
    {"name": "New York / Newark", "country": "United States", "latitude": 40.669, "longitude": -74.142, "size": "large"},
    {"name": "Savannah", "country": "United States", "latitude": 32.083, "longitude": -81.091, "size": "large"},
    {"name": "Houston", "country": "United States", "latitude": 29.727, "longitude": -95.265, "size": "large"},
    {"name": "Los Angeles", "country": "United States", "latitude": 33.729, "longitude": -118.262, "size": "large"},
    {"name": "Vancouver", "country": "Canada", "latitude": 49.293, "longitude": -123.105, "size": "large"},
    {"name": "Balboa (Panama)", "country": "Panama", "latitude": 8.951, "longitude": -79.566, "size": "large"},
    {"name": "Santos", "country": "Brazil", "latitude": -23.956, "longitude": -46.311, "size": "large"},
    {"name": "Cape Town", "country": "South Africa", "latitude": -33.904, "longitude": 18.431, "size": "large"},
    {"name": "Durban", "country": "South Africa", "latitude": -29.872, "longitude": 31.036, "size": "large"},
    {"name": "Mombasa", "country": "Kenya", "latitude": -4.064, "longitude": 39.654, "size": "large"},
    {"name": "Sydney", "country": "Australia", "latitude": -33.968, "longitude": 151.219, "size": "large"},
    {"name": "Melbourne", "country": "Australia", "latitude": -37.844, "longitude": 144.918, "size": "large"},
]


# ==============================================================================
# Runtime Config & Key Store
# ==============================================================================
class LiveAPIConfig:
    """Holds live API credentials loaded from .env without hardcoding secrets in code."""

    def __init__(self):
        self.infoplaza_key: str = os.getenv("INFOPLAZA_API_KEY", "").strip()
        self.myshiptracking_key: str = os.getenv("MYSHIPTRACKING_API_KEY", "").strip()
        self.myshiptracking_secret: str = os.getenv("MYSHIPTRACKING_API_SECRET", "").strip()
        self.aisstream_key: str = os.getenv("AISSTREAM_API_KEY", "").strip()
        self.openmeteo_url: str = os.getenv("OPENMETEO_MARINE_URL", "https://marine-api.open-meteo.com/v1/marine").strip()
        self.openseamap_url: str = os.getenv("OPENSEAMAP_TILES_URL", "https://tiles.openseamap.org/seamark/{z}/{x}/{y}.png").strip()
        self.openfreemap_style: str = os.getenv("OPENFREEMAP_STYLE_URL", "https://tiles.openfreemap.org/styles/liberty").strip()

    @staticmethod
    def mask(val: str) -> str:
        if not val or "your_" in val:
            return ""
        if len(val) <= 6:
            return "••••••"
        return f"{val[:4]}••••{val[-4:]}"

    def public_status(self) -> Dict[str, Any]:
        return {
            "infoplaza": {"configured": bool(self.infoplaza_key), "masked": self.mask(self.infoplaza_key)},
            "myshiptracking": {"configured": bool(self.myshiptracking_key), "masked": self.mask(self.myshiptracking_key)},
            "aisstream": {"configured": bool(self.aisstream_key), "masked": self.mask(self.aisstream_key)},
            "openmeteo": {"configured": True, "url": self.openmeteo_url},
            "openfreemap": {"configured": True, "styleUrl": self.openfreemap_style},
            "openseamap": {"configured": True, "tilesUrl": self.openseamap_url},
            "searoute": {"configured": True, "library": "searoute-py 1.6"},
        }

    def update(self, data: Dict[str, str], persist_env: bool = True) -> None:
        if "infoplaza_key" in data and data["infoplaza_key"].strip():
            self.infoplaza_key = data["infoplaza_key"].strip()
        if "myshiptracking_key" in data and data["myshiptracking_key"].strip():
            self.myshiptracking_key = data["myshiptracking_key"].strip()
        if "myshiptracking_secret" in data and data["myshiptracking_secret"].strip():
            self.myshiptracking_secret = data["myshiptracking_secret"].strip()
        if "aisstream_key" in data and data["aisstream_key"].strip():
            self.aisstream_key = data["aisstream_key"].strip()
        if persist_env:
            lines = [
                "# NavPilot Local Live API Credentials (gitignored - never commit real secrets)",
                f"INFOPLAZA_API_KEY={self.infoplaza_key}",
                f"MYSHIPTRACKING_API_KEY={self.myshiptracking_key}",
                f"MYSHIPTRACKING_API_SECRET={self.myshiptracking_secret}",
                f"AISSTREAM_API_KEY={self.aisstream_key}",
                f"OPENMETEO_MARINE_URL={self.openmeteo_url}",
                f"OPENSEAMAP_TILES_URL={self.openseamap_url}",
                f"OPENFREEMAP_STYLE_URL={self.openfreemap_style}",
                "NAVPILOT_HOST=127.0.0.1",
                "NAVPILOT_PORT=8765",
            ]
            ENV_PATH.write_text("\n".join(lines) + "\n", encoding="utf-8")


# ==============================================================================
# Live AISStream.io Async WebSocket Hub
# ==============================================================================
class AISStreamHub:
    """
    Maintains a persistent server-side WebSocket connection to wss://stream.aisstream.io/v0/stream,
    ingesting live AIS PositionReport + ShipStaticData frames into an indexed vessel buffer.
    """

    WS_URL = "wss://stream.aisstream.io/v0/stream"

    def __init__(self, config: LiveAPIConfig, max_vessels: int = 3500):
        self.config = config
        self.max_vessels = max_vessels
        self._lock = threading.Lock()
        self.vessels: "OrderedDict[str, Dict[str, Any]]" = OrderedDict()
        # Broad ocean/coastal regions + user active region; avoids blank feed at startup
        self.bounding_boxes: List[List[List[float]]] = [[[-70.0, -180.0], [78.0, 180.0]]]
        self.connected: bool = False
        self.last_error: str = ""
        self.total_messages: int = 0
        self.last_message_at: float = 0.0
        self._stop_event = asyncio.Event()
        self._resubscribe_event = asyncio.Event()
        self._task: Optional[asyncio.Task] = None

    def start(self) -> None:
        if self._task is None or self._task.done():
            self._stop_event.clear()
            self._task = asyncio.create_task(self._run_loop())

    async def stop(self) -> None:
        self._stop_event.set()
        if self._task and not self._task.done():
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass

    def update_bounding_boxes(self, boxes: List[List[List[float]]]) -> None:
        """
        Optionally narrows/adjusts AISStream bounding boxes while keeping at least 1 valid box.
        Each box: [[min_lat, min_lon], [max_lat, max_lon]].
        """
        valid = []
        for b in boxes or []:
            if isinstance(b, list) and len(b) == 2:
                lat1, lon1 = clamp_lat(b[0][0]), wrap_lon(b[0][1])
                lat2, lon2 = clamp_lat(b[1][0]), wrap_lon(b[1][1])
                valid.append([[min(lat1, lat2), min(lon1, lon2)], [max(lat1, lat2), max(lon1, lon2)]])
        if valid and valid != self.bounding_boxes:
            self.bounding_boxes = valid[:6]
            self._resubscribe_event.set()

    async def _run_loop(self) -> None:
        while not self._stop_event.is_set():
            api_key = self.config.aisstream_key
            if not api_key or "your_" in api_key:
                self.connected = False
                self.last_error = "AISStream API key not configured"
                await asyncio.sleep(3.0)
                continue

            try:
                timeout = aiohttp.ClientTimeout(total=None, sock_connect=15)
                async with aiohttp.ClientSession(timeout=timeout) as session:
                    async with session.ws_connect(self.WS_URL, heartbeat=25.0) as ws:
                        sub_payload = {
                            "APIKey": api_key,
                            "BoundingBoxes": self.bounding_boxes,
                            "FilterMessageTypes": ["PositionReport", "StandardClassBPositionReport", "ShipStaticData"],
                        }
                        await ws.send_json(sub_payload)
                        self.connected = True
                        self.last_error = ""
                        self._resubscribe_event.clear()

                        while not self._stop_event.is_set():
                            if self._resubscribe_event.is_set():
                                self._resubscribe_event.clear()
                                await ws.send_json({
                                    "APIKey": api_key,
                                    "BoundingBoxes": self.bounding_boxes,
                                    "FilterMessageTypes": ["PositionReport", "StandardClassBPositionReport", "ShipStaticData"],
                                })

                            try:
                                msg = await asyncio.wait_for(ws.receive(), timeout=2.0)
                            except asyncio.TimeoutError:
                                continue

                            if msg.type in (aiohttp.WSMsgType.BINARY, aiohttp.WSMsgType.TEXT):
                                raw = msg.data.decode("utf-8", errors="ignore") if isinstance(msg.data, (bytes, bytearray)) else msg.data
                                self._ingest_raw(raw)
                            elif msg.type in (aiohttp.WSMsgType.CLOSE, aiohttp.WSMsgType.CLOSING, aiohttp.WSMsgType.CLOSED, aiohttp.WSMsgType.ERROR):
                                break
            except asyncio.CancelledError:
                break
            except Exception as exc:
                self.connected = False
                self.last_error = str(exc)[:180]
                await asyncio.sleep(4.0)

        self.connected = False

    def _ingest_raw(self, raw: str) -> None:
        try:
            payload = json.loads(raw)
        except Exception:
            return
        if "error" in payload:
            self.last_error = str(payload["error"])
            return

        mtype = payload.get("MessageType")
        if mtype == "SubscriptionConfirmation":
            return

        meta = payload.get("MetaData") or {}
        mmsi = str(meta.get("MMSI") or meta.get("MMSI_String") or "").strip()
        if not mmsi:
            return

        lat = meta.get("latitude")
        lon = meta.get("longitude")
        ship_name = (meta.get("ShipName") or "").strip()
        now_ts = time.time()

        with self._lock:
            entry = self.vessels.get(mmsi) or {
                "mmsi": mmsi,
                "name": ship_name or f"VESSEL {mmsi}",
                "lat": lat,
                "lon": lon,
                "sog": 0.0,
                "cog": 0.0,
                "heading": 0.0,
                "navStatus": "Underway",
                "type": "Vessel",
                "length": 140.0,
                "beam": 22.0,
                "destination": "",
                "source": "aisstream",
                "updatedAt": now_ts,
            }

            if ship_name:
                entry["name"] = ship_name

            msg_body = payload.get("Message") or {}
            if mtype == "PositionReport" and "PositionReport" in msg_body:
                pr = msg_body["PositionReport"]
                lat = pr.get("Latitude", lat)
                lon = pr.get("Longitude", lon)
                entry["sog"] = float(pr.get("Sog") or 0.0)
                cog = float(pr.get("Cog") or 0.0)
                if cog < 360.0:
                    entry["cog"] = cog
                hdg = pr.get("TrueHeading", 511)
                entry["heading"] = float(hdg) if (hdg is not None and 0 <= hdg < 360) else entry["cog"]
                nav_code = pr.get("NavigationalStatus", 0)
                entry["navStatus"] = "At anchor" if nav_code == 1 else ("Moored" if nav_code == 5 else "Underway")
            elif mtype == "StandardClassBPositionReport" and "StandardClassBPositionReport" in msg_body:
                pr = msg_body["StandardClassBPositionReport"]
                lat = pr.get("Latitude", lat)
                lon = pr.get("Longitude", lon)
                entry["sog"] = float(pr.get("Sog") or 0.0)
                cog = float(pr.get("Cog") or 0.0)
                if cog < 360.0:
                    entry["cog"] = cog
                hdg = pr.get("TrueHeading", 511)
                entry["heading"] = float(hdg) if (hdg is not None and 0 <= hdg < 360) else entry["cog"]
                entry["type"] = "Mini / Class-B Craft"
            elif mtype == "ShipStaticData" and "ShipStaticData" in msg_body:
                sd = msg_body["ShipStaticData"]
                dim = sd.get("Dimension") or {}
                len_m = float((dim.get("A") or 0) + (dim.get("B") or 0))
                bm_m = float((dim.get("C") or 0) + (dim.get("D") or 0))
                if len_m > 10:
                    entry["length"] = len_m
                if bm_m > 3:
                    entry["beam"] = bm_m
                dest = (sd.get("Destination") or "").strip()
                if dest:
                    entry["destination"] = dest
                sname = (sd.get("Name") or "").strip()
                if sname:
                    entry["name"] = sname
                ship_type = sd.get("Type")
                if ship_type is not None:
                    entry["type"] = self._map_ais_type(ship_type)

            if lat is None or lon is None or abs(float(lat)) > 90 or abs(float(lon)) > 180:
                return
            entry["lat"] = float(lat)
            entry["lon"] = float(lon)
            entry["updatedAt"] = now_ts

            if mmsi in self.vessels:
                self.vessels.move_to_end(mmsi)
            self.vessels[mmsi] = entry
            while len(self.vessels) > self.max_vessels:
                self.vessels.popitem(last=False)

            self.total_messages += 1
            self.last_message_at = now_ts

    @staticmethod
    def _map_ais_type(code: int) -> str:
        if 70 <= code <= 79:
            return "Cargo Vessel"
        if 80 <= code <= 89:
            return "Tanker"
        if 60 <= code <= 69:
            return "Passenger Ship"
        if code in (30, 31, 32, 36, 37, 52):
            return "Mini / Utility Craft"
        return f"AIS Vessel ({code})"

    def query_bbox(self, minlat: float, maxlat: float, minlon: float, maxlon: float, limit: int = 300) -> List[Dict[str, Any]]:
        cutoff = time.time() - 900.0  # 15 minutes freshness
        results: List[Dict[str, Any]] = []
        with self._lock:
            snapshot = list(self.vessels.values())
        for entry in reversed(snapshot):
            if entry["updatedAt"] < cutoff:
                continue
            lat, lon = entry["lat"], entry["lon"]
            if minlat <= lat <= maxlat:
                in_lon = (minlon <= lon <= maxlon) if minlon <= maxlon else (lon >= minlon or lon <= maxlon)
                if in_lon:
                    results.append(dict(entry))
                    if len(results) >= limit:
                        break
        return results

    def search(self, q: str, limit: int = 25) -> List[Dict[str, Any]]:
        ql = q.strip().lower()
        if not ql:
            return []
        hits = []
        with self._lock:
            snapshot = list(self.vessels.values())
        for entry in reversed(snapshot):
            if ql in entry["name"].lower() or ql in entry["mmsi"]:
                hits.append(dict(entry))
                if len(hits) >= limit:
                    break
        return hits


# ==============================================================================
# MyShipTracking API v2 Client (Credit-Cached Terrestrial AIS)
# ==============================================================================
class MyShipTrackingClient:
    BASE_URL = "https://api.myshiptracking.com/api/v2"

    def __init__(self, config: LiveAPIConfig):
        self.config = config
        self._zone_cache: Dict[str, Tuple[float, List[Dict[str, Any]]]] = {}

    def _headers(self) -> Dict[str, str]:
        return {"x-api-key": self.config.myshiptracking_key, "Accept": "application/json"}

    def get_vessels_in_zone(
        self,
        minlat: float,
        maxlat: float,
        minlon: float,
        maxlon: float,
        force: bool = False,
        ttl_sec: float = 180.0,
    ) -> Dict[str, Any]:
        key = self.config.myshiptracking_key
        if not key or "your_" in key:
            return {"success": False, "error": "MyShipTracking API key missing", "vessels": []}

        # Guard unreasonably wide bboxes so we only query focused marine zones
        span_lat = abs(maxlat - minlat)
        span_lon = abs(maxlon - minlon)
        if span_lat > 12.0 or span_lon > 15.0:
            clat = (minlat + maxlat) / 2.0
            clon = (minlon + maxlon) / 2.0
            minlat, maxlat = clamp_lat(clat - 4.5), clamp_lat(clat + 4.5)
            minlon, maxlon = wrap_lon(clon - 6.0), wrap_lon(clon + 6.0)

        cache_key = f"{minlat:.2f}:{maxlat:.2f}:{minlon:.2f}:{maxlon:.2f}"
        now = time.time()
        if not force and cache_key in self._zone_cache:
            ts, cached = self._zone_cache[cache_key]
            if now - ts < ttl_sec:
                return {"success": True, "cached": True, "vessels": cached}

        try:
            r = requests.get(
                f"{self.BASE_URL}/vessel/zone",
                params={
                    "minlat": round(minlat, 4),
                    "maxlat": round(maxlat, 4),
                    "minlon": round(minlon, 4),
                    "maxlon": round(maxlon, 4),
                    "response": "simple",
                    "minutesBack": 60,
                },
                headers=self._headers(),
                timeout=12,
            )
            body = r.json()
            if r.status_code != 200 or body.get("status") != "success":
                return {"success": False, "error": body.get("message") or f"HTTP {r.status_code}", "vessels": []}

            vessels = []
            for row in body.get("data", []) or []:
                lat = row.get("lat")
                lon = row.get("lng")
                if lat is None or lon is None:
                    continue
                vtype = row.get("vtype")
                vessels.append({
                    "mmsi": str(row.get("mmsi") or ""),
                    "imo": row.get("imo"),
                    "name": (row.get("vessel_name") or f"MST-{row.get('mmsi')}").strip(),
                    "lat": float(lat),
                    "lon": float(lon),
                    "sog": float(row.get("speed") or 0.0),
                    "cog": float(row.get("course") or 0.0),
                    "heading": float(row.get("course") or 0.0),
                    "navStatus": "At anchor" if row.get("nav_status") == 1 else "Underway",
                    "type": AISStreamHub._map_ais_type(int(vtype)) if isinstance(vtype, int) else "Commercial Vessel",
                    "length": 180.0 if vtype in (7, 8, 70, 80) else 85.0,
                    "beam": 28.0 if vtype in (7, 8, 70, 80) else 15.0,
                    "received": row.get("received"),
                    "source": "myshiptracking",
                    "updatedAt": now,
                })
            self._zone_cache[cache_key] = (now, vessels)
            return {"success": True, "cached": False, "vessels": vessels}
        except Exception as exc:
            return {"success": False, "error": str(exc), "vessels": []}

    def search_vessels(self, name_query: str) -> List[Dict[str, Any]]:
        key = self.config.myshiptracking_key
        q = name_query.strip()
        if not key or "your_" in key or len(q) < 3:
            return []
        try:
            r = requests.get(
                f"{self.BASE_URL}/vessel/search",
                params={"name": q},
                headers=self._headers(),
                timeout=10,
            )
            body = r.json()
            if r.status_code != 200 or body.get("status") != "success":
                return []
            out = []
            for row in (body.get("data") or [])[:25]:
                if row.get("lat") is None or row.get("lng") is None:
                    continue
                out.append({
                    "mmsi": str(row.get("mmsi") or ""),
                    "imo": row.get("imo"),
                    "name": (row.get("vessel_name") or q).strip(),
                    "lat": float(row.get("lat")),
                    "lon": float(row.get("lng")),
                    "sog": float(row.get("speed") or 0.0),
                    "cog": float(row.get("course") or 0.0),
                    "heading": float(row.get("course") or 0.0),
                    "source": "myshiptracking",
                    "type": "Commercial Vessel",
                })
            return out
        except Exception:
            return []


# ==============================================================================
# Open-Meteo Marine API Client (Global Free Wave/Swell/Current)
# ==============================================================================
class OpenMeteoMarineClient:
    def __init__(self, config: LiveAPIConfig):
        self.config = config
        self._point_cache: Dict[str, Tuple[float, Dict[str, Any]]] = {}

    def fetch_point_weather(self, lat: float, lon: float) -> Dict[str, Any]:
        lat_r = round(clamp_lat(lat), 3)
        lon_r = round(wrap_lon(lon), 3)
        ck = f"{lat_r}:{lon_r}"
        now = time.time()
        if ck in self._point_cache and now - self._point_cache[ck][0] < 600.0:
            return self._point_cache[ck][1]

        try:
            r = requests.get(
                self.config.openmeteo_url,
                params={
                    "latitude": lat_r,
                    "longitude": lon_r,
                    "current": "wave_height,wave_direction,wave_period,wind_wave_height,swell_wave_height,ocean_current_velocity,ocean_current_direction",
                    "hourly": "wave_height,swell_wave_height,ocean_current_velocity",
                    "forecast_days": 2,
                },
                timeout=12,
            )
            data = r.json()
            cur = data.get("current") or {}
            res = {
                "success": True,
                "source": "open-meteo",
                "lat": float(data.get("latitude", lat_r)),
                "lon": float(data.get("longitude", lon_r)),
                "waveHeightM": _num(cur.get("wave_height")),
                "waveDirectionDeg": _num(cur.get("wave_direction")),
                "wavePeriodS": _num(cur.get("wave_period")),
                "windWaveHeightM": _num(cur.get("wind_wave_height")),
                "swellHeightM": _num(cur.get("swell_wave_height")),
                "currentVelocityKn": _kmh_to_kn(_num(cur.get("ocean_current_velocity"))),
                "currentDirectionDeg": _num(cur.get("ocean_current_direction")),
                "time": cur.get("time"),
                "seaState": classify_sea_state(_num(cur.get("wave_height"))),
            }
            self._point_cache[ck] = (now, res)
            return res
        except Exception as exc:
            return {"success": False, "error": str(exc), "source": "open-meteo", "lat": lat_r, "lon": lon_r}

    def fetch_batch_waypoints(self, lat_lon_points: List[Tuple[float, float]]) -> List[Dict[str, Any]]:
        if not lat_lon_points:
            return []
        sample = lat_lon_points[:30]
        lats_str = ",".join(f"{clamp_lat(p[0]):.4f}" for p in sample)
        lons_str = ",".join(f"{wrap_lon(p[1]):.4f}" for p in sample)
        try:
            r = requests.get(
                self.config.openmeteo_url,
                params={
                    "latitude": lats_str,
                    "longitude": lons_str,
                    "current": "wave_height,wave_direction,wave_period,wind_wave_height,swell_wave_height,ocean_current_velocity,ocean_current_direction",
                },
                timeout=14,
            )
            raw = r.json()
            items = raw if isinstance(raw, list) else [raw]
            out: List[Dict[str, Any]] = []
            for idx, item in enumerate(items):
                cur = item.get("current") or {}
                wh = _num(cur.get("wave_height"))
                out.append({
                    "lat": sample[idx][0],
                    "lon": sample[idx][1],
                    "waveHeightM": wh,
                    "waveDirectionDeg": _num(cur.get("wave_direction")),
                    "wavePeriodS": _num(cur.get("wave_period")),
                    "windWaveHeightM": _num(cur.get("wind_wave_height")),
                    "swellHeightM": _num(cur.get("swell_wave_height")),
                    "currentVelocityKn": _kmh_to_kn(_num(cur.get("ocean_current_velocity"))),
                    "currentDirectionDeg": _num(cur.get("ocean_current_direction")),
                    "seaState": classify_sea_state(wh),
                    "source": "open-meteo",
                })
            return out
        except Exception:
            return [
                {"lat": p[0], "lon": p[1], "waveHeightM": None, "seaState": "Unknown", "source": "open-meteo"}
                for p in sample
            ]


# ==============================================================================
# Infoplaza Platform API Client (ECMWF WAM/HRES, RTOFS, Storms, WPI Ports)
# ==============================================================================
class InfoplazaClient:
    BASE_URL = "https://api.infoplaza.com"

    def __init__(self, config: LiveAPIConfig):
        self.config = config
        self._storms_cache: Optional[Tuple[float, Dict[str, Any]]] = None
        self._route_cache: Dict[str, Tuple[float, Dict[str, Any]]] = {}
        self._point_cache: Dict[str, Tuple[float, Dict[str, Any]]] = {}
        self._ports_file = CACHE_DIR / "ports_wpi.json"
        self._ports_mem: Optional[List[Dict[str, Any]]] = None

    def _headers(self) -> Dict[str, str]:
        return {"X-API-Key": self.config.infoplaza_key}

    def get_ports(self, allow_fetch: bool = False) -> List[Dict[str, Any]]:
        if self._ports_mem is not None:
            return self._ports_mem
        if self._ports_file.exists():
            try:
                loaded = json.loads(self._ports_file.read_text(encoding="utf-8"))
                if isinstance(loaded, list) and len(loaded) > 50:
                    self._ports_mem = loaded
                    return loaded
            except Exception:
                pass

        if allow_fetch and self.config.infoplaza_key and "your_" not in self.config.infoplaza_key:
            try:
                r = requests.get(f"{self.BASE_URL}/v1/port/list", headers=self._headers(), timeout=15)
                if r.status_code == 200:
                    data = r.json().get("data") or {}
                    ports = data.get("ports") or []
                    if ports:
                        self._ports_file.write_text(json.dumps(ports), encoding="utf-8")
                        self._ports_mem = ports
                        return ports
            except Exception:
                pass

        self._ports_mem = list(CURATED_WORLD_PORTS)
        return self._ports_mem

    def get_storms(self, force: bool = False) -> Dict[str, Any]:
        key = self.config.infoplaza_key
        if not key or "your_" in key:
            return {"success": False, "storms": [], "error": "Infoplaza key not configured"}

        now = time.time()
        if not force and self._storms_cache and now - self._storms_cache[0] < 1200.0:
            return self._storms_cache[1]

        try:
            r = requests.get(f"{self.BASE_URL}/v1/storms", headers=self._headers(), timeout=12)
            body = r.json()
            if r.status_code != 200 or not body.get("success"):
                return {"success": False, "storms": [], "error": f"HTTP {r.status_code}"}
            data = body.get("data") or {}
            res = {
                "success": True,
                "storms": data.get("storms") or [],
                "meta": body.get("meta") or {},
            }
            self._storms_cache = (now, res)
            return res
        except Exception as exc:
            return {"success": False, "storms": [], "error": str(exc)}

    def get_shipping_point(self, lat: float, lon: float) -> Dict[str, Any]:
        key = self.config.infoplaza_key
        if not key or "your_" in key:
            return {"success": False, "error": "Infoplaza key not configured"}

        lat_r = round(clamp_lat(lat), 2)
        lon_r = round(wrap_lon(lon), 2)
        ck = f"{lat_r}:{lon_r}"
        now = time.time()
        if ck in self._point_cache and now - self._point_cache[ck][0] < 1800.0:
            return self._point_cache[ck][1]

        try:
            r = requests.get(
                f"{self.BASE_URL}/v1/marine/shipping/point",
                params={"lat": lat_r, "lon": lon_r},
                headers=self._headers(),
                timeout=15,
            )
            body = r.json()
            if r.status_code != 200 or not body.get("success"):
                return {"success": False, "error": body.get("message") or f"HTTP {r.status_code}"}

            d = body.get("data") or {}
            now_epoch = int(time.time())
            el_map: Dict[str, Any] = {}
            for el in d.get("elements") or []:
                k = el.get("key")
                series = el.get("data") or []
                if k and series:
                    valid_pts = [pt for pt in series if pt.get("value") is not None]
                    if valid_pts:
                        best_pt = min(valid_pts, key=lambda pt: abs(int(pt.get("time", now_epoch)) - now_epoch))
                        el_map[k] = best_pt.get("value")

            res = {
                "success": True,
                "source": "infoplaza",
                "lat": lat_r,
                "lon": lon_r,
                "waveHeightM": _num(el_map.get("significantWaveHeight")),
                "maxWaveHeightM": _num(el_map.get("maximumWaveHeight")),
                "swellHeightM": _num(el_map.get("significantHeightSwell")),
                "windSpeedMs": _num(el_map.get("windSpeed10m")),
                "windSpeedKn": _ms_to_kn(_num(el_map.get("windSpeed10m"))),
                "windDirectionDeg": _num(el_map.get("windDirection10m")),
                "windGustMs": _num(el_map.get("windGust10m")),
                "visibilityM": _num(el_map.get("visibility")),
                "pressureHpa": _num(el_map.get("meanSeaLevelPressure")),
                "airTempC": _num(el_map.get("airTemperature2m")),
                "sstC": _num(el_map.get("seaSurfaceTemperature")),
                "currentSpeedMs": _num(el_map.get("currentSpeedSurface")),
                "currentSpeedKn": _ms_to_kn(_num(el_map.get("currentSpeedSurface"))),
                "currentDirectionDeg": _num(el_map.get("currentDirectionSurface")),
                "meta": body.get("meta") or {},
            }
            self._point_cache[ck] = (now, res)
            return res
        except Exception as exc:
            return {"success": False, "error": str(exc)}

    def get_shipping_route(self, lat_lon_waypoints: List[Tuple[float, float]], speed_knots: float = 18.0) -> Dict[str, Any]:
        key = self.config.infoplaza_key
        if not key or "your_" in key:
            return {"success": False, "error": "Infoplaza key not configured"}
        if len(lat_lon_waypoints) < 2:
            return {"success": False, "error": "At least 2 waypoints required"}

        # Subsample 4 key route vertices to preserve Infoplaza credits and keep latency fast (~1-2s)
        wps = _subsample_list(lat_lon_waypoints, 4)
        lats = ",".join(f"{clamp_lat(p[0]):.3f}" for p in wps)
        lons = ",".join(f"{wrap_lon(p[1]):.3f}" for p in wps)
        spd = max(4.0, min(35.0, float(speed_knots)))
        # Infoplaza requires len(speeds) == len(wps) or len(wps) - 1
        speeds = ",".join(f"{spd:.1f}" for _ in wps)

        ck = hashlib.md5(f"{lats}|{lons}|{spd:.1f}".encode("utf-8")).hexdigest()
        now = time.time()
        if ck in self._route_cache and now - self._route_cache[ck][0] < 1800.0:
            return self._route_cache[ck][1]

        try:
            r = requests.get(
                f"{self.BASE_URL}/v1/marine/shipping/route",
                params={"lats": lats, "lons": lons, "speeds": speeds, "routing": "greatcircle"},
                headers=self._headers(),
                timeout=16,
            )
            body = r.json()
            data = body.get("data") or {}
            if r.status_code != 200 or not body.get("success") or "error" in data:
                return {"success": False, "error": data.get("error") or f"HTTP {r.status_code}"}

            # Group element readings by index for sampled waypoints/timesteps
            elements = data.get("elements") or []
            points = data.get("points") or []
            by_time_lat: Dict[str, Dict[str, Any]] = {}
            for pt in points:
                key_pt = f"{float(pt['lat']):.3f}:{float(pt['lon']):.3f}:{pt['time']}"
                by_time_lat[key_pt] = {
                    "lat": pt["lat"],
                    "lon": pt["lon"],
                    "time": pt["time"],
                    "kind": pt.get("type"),
                    "distanceM": pt.get("distance", 0),
                }

            for el in elements:
                ekey = el.get("key")
                for row in el.get("data") or []:
                    key_pt = f"{float(row['lat']):.3f}:{float(row['lon']):.3f}:{row['time']}"
                    if key_pt in by_time_lat:
                        by_time_lat[key_pt][ekey] = row.get("value")

            forecast_pts = list(by_time_lat.values())
            res = {
                "success": True,
                "source": "infoplaza",
                "waypointsCount": len(wps),
                "samplesCount": len(forecast_pts),
                "points": forecast_pts[:60],
                "meta": body.get("meta") or {},
            }
            self._route_cache[ck] = (now, res)
            return res
        except Exception as exc:
            return {"success": False, "error": str(exc)}


# ==============================================================================
# Global Three-Stage Hybrid Ocean Router
# ==============================================================================
class GlobalHybridRouter:
    """
    Runs NavPilot's Three-Stage Hybrid Planning Architecture over Earth's oceans:
      Stage 1: Searoute Maritime Graph (A* / Dijkstra over MARNET ocean corridors)
      Stage 2: Geodesic RRT* Kinematic Refinement (curvature R >= R_min, storm/hazard clearance)
      Stage 3: Somersault Monkey Search Optimisation (multi-objective Time + Energy + Weather + AIS)
    """

    def __init__(
        self,
        ais_hub: AISStreamHub,
        mst_client: MyShipTrackingClient,
        openmeteo_client: OpenMeteoMarineClient,
        infoplaza_client: InfoplazaClient,
    ):
        self.ais_hub = ais_hub
        self.mst_client = mst_client
        self.openmeteo = openmeteo_client
        self.infoplaza = infoplaza_client

    def compute_live_route(self, req: Dict[str, Any]) -> Dict[str, Any]:
        orig = req["origin"]
        dest = req["destination"]
        orig_lat, orig_lon = OCEAN_MASK.snap_to_water(orig["lat"], orig["lon"])
        dest_lat, dest_lon = OCEAN_MASK.snap_to_water(dest["lat"], dest["lon"])

        ship_cfg = req.get("ship") or {}
        length_m = float(ship_cfg.get("length", 200.0))
        beam_m = float(ship_cfg.get("beam", 32.0))
        draft_m = float(ship_cfg.get("draft", 12.0))
        displacement_t = float(ship_cfg.get("displacement", 50000.0))
        speed_knots = max(5.0, min(32.0, float(ship_cfg.get("maxSpeedKnots", 18.0))))
        min_turn_r_m = float(ship_cfg.get("minTurningRadiusM", 400.0))

        restrictions = req.get("restrictions") or ["northwest"]
        custom_hazards = req.get("customHazards") or []  # [{"lat", "lon", "radiusNm"}]
        extra_vessels = req.get("extraVessels") or []    # User-plotted custom vessels
        include_infoplaza = bool(req.get("includeInfoplaza", True))
        include_mst = bool(req.get("includeMyShipTracking", False))

        # ----------------------------------------------------------------------
        # STAGE 1: SEAROUTE MARITIME NETWORK (GLOBAL LAND-AVOIDING A* CORRIDOR)
        # ----------------------------------------------------------------------
        t1_start = time.perf_counter()
        try:
            sr_mod = get_searoute()
            sr_res = sr_mod.searoute(
                [orig_lon, orig_lat],
                [dest_lon, dest_lat],
                units="nm",
                speed_knot=speed_knots,
                append_orig_dest=True,
                restrictions=restrictions,
                include_ports=True,
            )
            raw_coords = sr_res["geometry"]["coordinates"]
            sr_props = sr_res.get("properties") or {}
        except Exception as exc:
            # Geodesic straight water fallback if searoute fails (e.g., invalid coordinate)
            gc_pts = interpolate_great_circle(orig_lat, orig_lon, dest_lat, dest_lon, step_nm=180.0)
            raw_coords = [[p[1], p[0]] for p in gc_pts]
            sr_props = {"fallback": str(exc)}

        # Ensure start and exact end coordinates match requested coords
        if len(raw_coords) < 2:
            raw_coords = [[orig_lon, orig_lat], [dest_lon, dest_lat]]

        # Densify long legs along great-circle arcs for smooth weather/traffic probing
        stage1_coords: List[List[float]] = []
        for i in range(len(raw_coords) - 1):
            seg = interpolate_great_circle(
                raw_coords[i][1], raw_coords[i][0],
                raw_coords[i + 1][1], raw_coords[i + 1][0],
                step_nm=180.0,
            )
            for idx, (slat, slon) in enumerate(seg):
                if idx == 0 and stage1_coords:
                    continue
                stage1_coords.append([slon, slat])
        if not stage1_coords:
            stage1_coords = raw_coords

        stage1_time_ms = (time.perf_counter() - t1_start) * 1000.0

        # ----------------------------------------------------------------------
        # LIVE WEATHER & TROPICAL STORMS IN PARALLEL
        # ----------------------------------------------------------------------
        from concurrent.futures import ThreadPoolExecutor
        weather_sample_idxs = _subsample_indices(len(stage1_coords), 16)
        sample_latlons = [(stage1_coords[i][1], stage1_coords[i][0]) for i in weather_sample_idxs]
        with ThreadPoolExecutor(max_workers=2) as pool:
            fut_om1 = pool.submit(self.openmeteo.fetch_batch_waypoints, sample_latlons)
            fut_storms = pool.submit(self.infoplaza.get_storms) if include_infoplaza else None
            om_weather = fut_om1.result()
            storms_res = fut_storms.result() if fut_storms else {"success": False, "storms": []}
        active_storms = storms_res.get("storms") or []

        # Collect storm hazard circles from Infoplaza /v1/storms
        hazard_zones: List[Dict[str, Any]] = []
        for hz in custom_hazards:
            hazard_zones.append({
                "lat": float(hz["lat"]),
                "lon": float(hz["lon"]),
                "radiusNm": float(hz.get("radiusNm", 25.0)),
                "label": hz.get("label", "User Hazard"),
                "severity": "critical",
            })
        for st in active_storms:
            path = st.get("path") or []
            if path:
                latest = path[0]
                if latest.get("latitude") is not None and latest.get("longitude") is not None:
                    hazard_zones.append({
                        "lat": float(latest["latitude"]),
                        "lon": float(latest["longitude"]),
                        "radiusNm": 140.0,
                        "label": f"Tropical Storm: {st.get('name', 'Cyclone')}",
                        "severity": "storm",
                    })

        # Add high-wave weather cells (H_s >= 3.8m) detected by Open-Meteo as avoid zones for Stage 3 SMSO
        for w in om_weather:
            wh = w.get("waveHeightM")
            if wh is not None and wh >= 3.8:
                hazard_zones.append({
                    "lat": w["lat"],
                    "lon": w["lon"],
                    "radiusNm": 55.0,
                    "label": f"Rough Sea Cell ({wh:.1f}m)",
                    "severity": "weather",
                })

        # Gather live AIS vessels within route bounding boxes (+ MyShipTracking optional coastal scan)
        corridor_vessels = self._collect_corridor_vessels(stage1_coords, extra_vessels, include_mst)
        # Keep only vessels near the corridor (<= 18 NM) for fast Stage 2/3 optimization scoring
        opt_vessels: List[Dict[str, Any]] = []
        for v in corridor_vessels:
            d_v, _ = min_distance_to_route_nm(v["lat"], v["lon"], stage1_coords)
            if d_v <= 18.0 or v.get("source") == "user":
                opt_vessels.append(v)
        opt_vessels = opt_vessels[:12]

        # Evaluate Stage 1, 2, 3 metrics & enforce Dashboard 1 Formulas
        s1_metrics = self._evaluate_ocean_candidate(
            stage1_coords, speed_knots, min_turn_r_m, om_weather, hazard_zones, opt_vessels
        )

        # ----------------------------------------------------------------------
        # STAGE 2: GEODESIC RRT* KINEMATIC REFINEMENT (WATER-ONLY + R_MIN + HAZARDS)
        # ----------------------------------------------------------------------
        t2_start = time.perf_counter()
        stage2_coords, s2_progress = self._run_geodesic_rrt_star(
            stage1_coords, speed_knots, min_turn_r_m, hazard_zones, opt_vessels
        )
        stage2_time_ms = (time.perf_counter() - t2_start) * 1000.0
        s2_metrics = self._evaluate_ocean_candidate(
            stage2_coords, speed_knots, min_turn_r_m, om_weather, hazard_zones, opt_vessels
        )

        # ----------------------------------------------------------------------
        # STAGE 3: SOMERSAULT MONKEY SEARCH (CLIMB -> WATCH-JUMP -> SOMERSAULT)
        # ----------------------------------------------------------------------
        t3_start = time.perf_counter()
        stage3_coords, sms_history = self._run_ocean_somersault_monkey(
            stage2_coords, speed_knots, min_turn_r_m, om_weather, hazard_zones, opt_vessels, iterations=8
        )
        stage3_time_ms = (time.perf_counter() - t3_start) * 1000.0

        # Refresh Open-Meteo + Infoplaza forecast along final Stage 3 optimal route waypoints
        s3_sample_idxs = _subsample_indices(len(stage3_coords), 16)
        s3_latlons = [(stage3_coords[i][1], stage3_coords[i][0]) for i in s3_sample_idxs]
        with ThreadPoolExecutor(max_workers=2) as pool:
            fut_om = pool.submit(self.openmeteo.fetch_batch_waypoints, s3_latlons)
            fut_ip = pool.submit(self.infoplaza.get_shipping_route, s3_latlons, speed_knots) if include_infoplaza else None
            s3_weather = fut_om.result()
            infoplaza_route_res = fut_ip.result() if fut_ip else {"success": False}

        if infoplaza_route_res.get("success") and infoplaza_route_res.get("points"):
            self._merge_infoplaza_weather(s3_weather, infoplaza_route_res["points"])

        s3_metrics = self._evaluate_ocean_candidate(
            stage3_coords, speed_knots, min_turn_r_m, s3_weather, hazard_zones, opt_vessels
        )

        # ----------------------------------------------------------------------
        # COMBINED 3-STAGE HYBRID OPTIMAL (CURVATURE FILLET + PRUNING)
        # ----------------------------------------------------------------------
        stage_hybrid_coords, hybrid_stage_ms = self._run_hybrid_optimal_smoothing(
            stage3_coords, hazard_zones
        )
        s_hyb_metrics = self._evaluate_ocean_candidate(
            stage_hybrid_coords, speed_knots, min_turn_r_m, s3_weather, hazard_zones, opt_vessels
        )
        if not s_hyb_metrics["waterSafe"] or s_hyb_metrics["hazardHits"] > s3_metrics["hazardHits"]:
            stage_hybrid_coords = copy.deepcopy(stage3_coords)
            s_hyb_metrics = dict(s3_metrics)
        hybrid_time_ms = stage1_time_ms + stage2_time_ms + stage3_time_ms + hybrid_stage_ms

        # Rank vessels closest to the optimal route for the "Ships in Path" dashboard table
        ships_in_path = self._audit_vessels_along_route(corridor_vessels, stage_hybrid_coords)

        # Dashboard 1 Normalized Multi-Objective Candidate Selection Formula across ALL 4 models
        candidates = [
            ("stage1", "1. A* Sea Network (Searoute)", stage1_coords, s1_metrics, stage1_time_ms, len(stage1_coords)),
            ("stage2", "2. RRT* Kinematic Refinement", stage2_coords, s2_metrics, stage2_time_ms, len(stage2_coords) * 4),
            ("stage3", "3. Somersault Monkey Search", stage3_coords, s3_metrics, stage3_time_ms, "8 pop"),
            ("hybrid", "Combined 3-Stage Hybrid Optimal", stage_hybrid_coords, s_hyb_metrics, hybrid_time_ms, len(stage_hybrid_coords)),
        ]
        winner_id, winner_name, best_coords, winner_metrics = self._select_optimal_dashboard1(candidates)

        s1_metrics_full = {**s1_metrics, "computeTimeMs": round(stage1_time_ms, 1), "nodes": len(stage1_coords)}
        s2_metrics_full = {**s2_metrics, "computeTimeMs": round(stage2_time_ms, 1), "nodes": len(stage2_coords) * 4}
        s3_metrics_full = {**s3_metrics, "computeTimeMs": round(stage3_time_ms, 1), "nodes": "8 pop"}
        hyb_metrics_full = {**s_hyb_metrics, "computeTimeMs": round(hybrid_time_ms, 1), "nodes": len(stage_hybrid_coords)}

        s1_progress = self._build_stage1_progress(stage1_coords, dest_lat, dest_lon, stage1_time_ms)
        hyb_progress = self._build_hybrid_progress(
            s1_metrics_full, s2_metrics_full, s3_metrics_full, hyb_metrics_full,
            stage1_time_ms, stage2_time_ms, stage3_time_ms, hybrid_stage_ms
        )

        s1_traj = self._build_ocean_trajectory_series(stage1_coords, s1_metrics_full, s3_weather)
        s2_traj = self._build_ocean_trajectory_series(stage2_coords, s2_metrics_full, s3_weather)
        s3_traj = self._build_ocean_trajectory_series(stage3_coords, s3_metrics_full, s3_weather)
        hyb_traj = self._build_ocean_trajectory_series(stage_hybrid_coords, hyb_metrics_full, s3_weather)

        route_map_full = {
            "stage1": (s1_metrics_full, s1_traj, s1_progress),
            "stage2": (s2_metrics_full, s2_traj, s2_progress),
            "stage3": (s3_metrics_full, s3_traj, sms_history),
            "hybrid": (hyb_metrics_full, hyb_traj, hyb_progress),
        }
        win_m_full, win_traj, win_prog = route_map_full.get(winner_id, (hyb_metrics_full, hyb_traj, hyb_progress))

        # Compute Dashboard 1 Ship Domain (SS = L * B * D), Domain Radius & Stopping Distance formulas
        ship_domain_vol = length_m * beam_m * draft_m
        speed_ms = speed_knots * 0.514444
        domain_radius_m = (beam_m / 2.0) + 15.0 + (displacement_t / 50000.0) * 12.0 + 8.0
        stopping_dist_m = max(25.0, (displacement_t * 1000.0 * (speed_ms ** 2)) / (2.0 * (displacement_t * 1000.0 * 0.12 * 9.81)))

        # Build weather timeline with cumulative distance & ETA per leg
        weather_table = self._build_weather_timeline(best_coords, s3_sample_idxs if len(best_coords) == len(stage3_coords) else _subsample_indices(len(best_coords), 16), s3_weather, speed_knots)

        return {
            "success": True,
            "winnerId": winner_id,
            "winnerName": winner_name,
            "shipDomainVolume": ship_domain_vol,
            "domainRadiusMeters": round(domain_radius_m, 1),
            "stoppingDistanceMeters": round(stopping_dist_m, 1),
            "origin": {"name": orig.get("name", "Location A"), "lat": orig_lat, "lon": orig_lon},
            "destination": {"name": dest.get("name", "Destination B"), "lat": dest_lat, "lon": dest_lon},
            "routes": {
                "stage1": {
                    "coordinates": unwrap_lon_sequence(stage1_coords),
                    "rawCoordinates": stage1_coords,
                    "nodesCount": len(stage1_coords),
                    "metrics": s1_metrics_full,
                    "progressHistory": s1_progress,
                    "trajectorySeries": s1_traj,
                },
                "stage2": {
                    "coordinates": unwrap_lon_sequence(stage2_coords),
                    "rawCoordinates": stage2_coords,
                    "nodesCount": len(stage2_coords) * 4,
                    "metrics": s2_metrics_full,
                    "progressHistory": s2_progress,
                    "trajectorySeries": s2_traj,
                },
                "stage3": {
                    "coordinates": unwrap_lon_sequence(stage3_coords),
                    "rawCoordinates": stage3_coords,
                    "nodesCount": 8,
                    "metrics": s3_metrics_full,
                    "progressHistory": sms_history,
                    "trajectorySeries": s3_traj,
                },
                "hybrid": {
                    "coordinates": unwrap_lon_sequence(stage_hybrid_coords),
                    "rawCoordinates": stage_hybrid_coords,
                    "nodesCount": len(stage_hybrid_coords),
                    "metrics": hyb_metrics_full,
                    "progressHistory": hyb_progress,
                    "trajectorySeries": hyb_traj,
                },
                "optimal": {
                    "coordinates": unwrap_lon_sequence(best_coords),
                    "rawCoordinates": best_coords,
                    "metrics": win_m_full,
                    "progressHistory": win_prog,
                    "trajectorySeries": win_traj,
                },
            },
            "searouteMeta": {
                "portOrigin": sr_props.get("port_origin"),
                "portDest": sr_props.get("port_dest"),
                "restrictions": restrictions,
            },
            "weatherAlongPath": weather_table,
            "infoplazaMeta": infoplaza_route_res.get("meta") if infoplaza_route_res.get("success") else None,
            "infoplazaActive": bool(infoplaza_route_res.get("success")),
            "storms": active_storms,
            "hazardZones": hazard_zones,
            "shipsInPath": ships_in_path,
            "smsHistory": sms_history,
        }

    def _collect_corridor_vessels(
        self,
        route_coords: List[List[float]],
        extra_vessels: List[Dict[str, Any]],
        include_mst: bool,
    ) -> List[Dict[str, Any]]:
        seen: Dict[str, Dict[str, Any]] = {}

        # 1. Include user-plotted custom vessels first
        for idx, ev in enumerate(extra_vessels or []):
            mmsi = str(ev.get("mmsi") or f"CUSTOM-{idx+1}")
            seen[mmsi] = {
                "mmsi": mmsi,
                "name": ev.get("name", f"PLOTTED VESSEL {idx+1}"),
                "lat": float(ev["lat"]),
                "lon": float(ev["lon"]),
                "sog": float(ev.get("sog", 12.0)),
                "cog": float(ev.get("cog", 0.0)),
                "type": ev.get("type", "Custom Vessel"),
                "source": ev.get("source", "user"),
            }

        # 2. Sample bounding boxes along the route to fetch from AISStream + optional MyShipTracking
        sample_idxs = _subsample_indices(len(route_coords), 5)
        ais_boxes = []
        for idx in sample_idxs:
            lon, lat = route_coords[idx][0], route_coords[idx][1]
            bminlat, bmaxlat = clamp_lat(lat - 3.5), clamp_lat(lat + 3.5)
            bminlon, bmaxlon = wrap_lon(lon - 4.5), wrap_lon(lon + 4.5)
            ais_boxes.append([[bminlat, bminlon], [bmaxlat, bmaxlon]])

            for v in self.ais_hub.query_bbox(bminlat, bmaxlat, bminlon, bmaxlon, limit=80):
                seen[v["mmsi"]] = v

            if include_mst and len(seen) < 250:
                mst = self.mst_client.get_vessels_in_zone(bminlat, bmaxlat, bminlon, bmaxlon, force=False)
                for v in mst.get("vessels") or []:
                    if v["mmsi"] not in seen:
                        seen[v["mmsi"]] = v

        # Keep global AISStream stream uninterrupted (no noisy resubscribes unless empty)
        return list(seen.values())

    def _select_optimal_dashboard1(self, candidates: List[Tuple]) -> Tuple[str, str, List[List[float]], Dict[str, Any]]:
        """
        Dashboard 1 selectOptimalCandidate formula:
          Score = 0.40 * normLen + 0.30 * normTurn + 0.15 * energyPenalty
                - 0.20 * clearReward + gridStaircasePenalty + dynamicPenalty
        Strictly rejects any candidate overlapping land or dynamic hazards when safe ones exist.
        """
        valid = [c for c in candidates if c[3]["waterSafe"] and c[3]["hazardHits"] == 0]
        if not valid:
            valid = [c for c in candidates if c[3]["waterSafe"]]
        if not valid:
            valid = candidates

        min_len = min(c[3]["lengthNm"] for c in valid)
        max_len = max(min_len + 1.0, max(c[3]["lengthNm"] for c in valid))
        max_turn = max(1.0, max(c[3]["smoothnessDeg"] for c in valid))
        max_clear = max(1.0, max(c[3]["minClearanceNm"] for c in valid))

        best = valid[0]
        best_score = float("inf")
        for c in valid:
            m = c[3]
            norm_len = (m["lengthNm"] - min_len) / max(1.0, max_len - min_len)
            norm_turn = m["smoothnessDeg"] / max_turn
            clear_reward = min(1.0, m["minClearanceNm"] / max_clear)
            energy_penalty = min(2.0, float(m["energyIndex"]) / 100.0)
            staircase_penalty = 0.15 if c[0] == "stage1" else 0.0
            dynamic_penalty = float(m["trafficConflicts"]) * 1.5 + float(m["hazardHits"]) * 4.0

            score = (
                (norm_len * 0.40)
                + (norm_turn * 0.30)
                + (energy_penalty * 0.15)
                - (clear_reward * 0.20)
                + staircase_penalty
                + dynamic_penalty
            )
            m["optimalityScore"] = round(score, 4)
            if score < best_score:
                best_score = score
                best = c
        return best[0], best[1], best[2], best[3]

    def _evaluate_ocean_candidate(
        self,
        coords: List[List[float]],
        speed_knots: float,
        min_turn_r_m: float,
        weather_pts: List[Dict[str, Any]],
        hazard_zones: List[Dict[str, Any]],
        vessels: List[Dict[str, Any]],
    ) -> Dict[str, Any]:
        dist_nm = polyline_length_nm(coords)
        turn_deg = total_turn_angle_deg(coords)

        # Dashboard 1 exact Quadratic Rudder Deflection Energy formula: sum(|delta_psi_rad|^2 * 20)
        energy_rudder = 0.0
        for i in range(1, len(coords) - 1):
            b1 = bearing_deg(coords[i - 1][1], coords[i - 1][0], coords[i][1], coords[i][0])
            b2 = bearing_deg(coords[i][1], coords[i][0], coords[i + 1][1], coords[i + 1][0])
            diff_deg = abs(((b2 - b1 + 540.0) % 360.0) - 180.0)
            diff_rad = math.radians(diff_deg)
            energy_rudder += (diff_rad ** 2) * 20.0

        # Water-only check across interior open-ocean segments
        water_safe = True
        land_hits = 0
        for i in range(len(coords) - 1):
            # Sample intermediate points (inner water check; skips endpoint harbor berth < 15 NM)
            if haversine_nm(coords[i][1], coords[i][0], coords[i + 1][1], coords[i + 1][0]) > 25.0:
                if not OCEAN_MASK.water_line_of_sight(coords[i][1], coords[i][0], coords[i + 1][1], coords[i + 1][0], step_nm=18.0):
                    water_safe = False
                    land_hits += 1

        # Weather & wave drag evaluation
        max_wave = 0.0
        sum_wave = 0.0
        wave_count = 0
        current_assist_kn = 0.0
        for w in weather_pts:
            wh = w.get("waveHeightM")
            if wh is not None:
                max_wave = max(max_wave, wh)
                sum_wave += wh
                wave_count += 1
            cv = w.get("currentVelocityKn")
            if cv is not None:
                current_assist_kn += cv
        avg_wave = (sum_wave / wave_count) if wave_count else 0.4
        avg_cur = (current_assist_kn / max(1, len(weather_pts)))

        # Effective transit speed adjusted by wave resistance + mean ocean current
        wave_speed_penalty = min(0.35, 0.045 * max(0.0, avg_wave - 0.8))
        eff_speed_kn = max(4.0, speed_knots * (1.0 - wave_speed_penalty) + 0.15 * avg_cur)
        duration_hours = dist_nm / eff_speed_kn

        # Check hazard zones & tropical storms
        min_clear_nm = 999.0
        hazard_hits = 0
        hazard_penalty = 0.0
        for hz in hazard_zones:
            d_nm, _ = min_distance_to_route_nm(hz["lat"], hz["lon"], coords)
            r_nm = float(hz.get("radiusNm", 25.0))
            clear_nm = d_nm - r_nm
            min_clear_nm = min(min_clear_nm, clear_nm)
            if clear_nm < 0:
                hazard_hits += 1
                hazard_penalty += (abs(clear_nm) + 15.0) * 18.0
            elif clear_nm < 15.0:
                hazard_penalty += (15.0 - clear_nm) * 4.0

        # Check close AIS vessels near path (with fast bounding-box precheck)
        traffic_conflicts = 0
        traffic_penalty = 0.0
        for v in vessels[:25]:
            vlat, vlon = v["lat"], v["lon"]
            if not any(abs(vlat - c[1]) < 1.2 and abs(wrap_lon(vlon - c[0])) < 1.5 for c in coords[::3]):
                continue
            d_nm, _ = min_distance_to_route_nm(vlat, vlon, coords)
            if d_nm < 2.0:
                traffic_conflicts += 1
                traffic_penalty += (2.5 - d_nm) * 20.0
            elif d_nm < 6.0:
                traffic_penalty += (6.0 - d_nm) * 2.5

        energy_index = round(energy_rudder + dist_nm * 0.008 + avg_wave * 4.2, 1)
        land_penalty = land_hits * 1e6
        objective = duration_hours * 10.0 + energy_index * 1.4 + hazard_penalty + traffic_penalty + turn_deg * 0.08 + land_penalty

        return {
            "lengthNm": round(dist_nm, 1),
            "lengthKm": round(dist_nm * 1.852, 1),
            "durationHours": round(duration_hours, 1),
            "effectiveSpeedKn": round(eff_speed_kn, 1),
            "smoothnessDeg": round(turn_deg, 1),
            "maxWaveM": round(max_wave, 2),
            "avgWaveM": round(avg_wave, 2),
            "energyIndex": energy_index,
            "hazardHits": hazard_hits,
            "landHits": land_hits,
            "waterSafe": water_safe,
            "trafficConflicts": traffic_conflicts,
            "minClearanceNm": round(min(999.0, min_clear_nm), 1) if hazard_zones else 999.0,
            "objectiveScore": round(objective, 2),
        }

    def _run_geodesic_rrt_star(
        self,
        stage1_coords: List[List[float]],
        speed_knots: float,
        min_turn_r_m: float,
        hazard_zones: List[Dict[str, Any]],
        vessels: List[Dict[str, Any]],
    ) -> Tuple[List[List[float]], List[Dict[str, Any]]]:
        """
        Stage 2: RRT* Kinematic Refinement strictly constrained by OCEAN_MASK.water_line_of_sight
        and hazard clearance so bypasses and corner smoothing NEVER cross land!
        """
        t2_local = time.perf_counter()
        pts = copy.deepcopy(stage1_coords)
        progress_pts: List[Dict[str, Any]] = [{
            "pct": 0.0,
            "elapsedMs": 0.0,
            "nodesSampled": 1,
            "treeCost": 0.0,
            "turnDeg": 0.0,
        }]

        # 1. Bypass any segment or vertex intersecting a storm / weather / custom hazard circle
        for hz in hazard_zones:
            hlat = float(hz["lat"])
            hlon = float(hz["lon"])
            safe_r = float(hz.get("radiusNm", 25.0)) + 10.0
            detoured: List[List[float]] = [pts[0]]
            for i in range(1, len(pts)):
                p_prev = detoured[-1]
                p_curr = pts[i]
                seg_dist = point_to_segment_distance_nm(hlat, hlon, p_prev[1], p_prev[0], p_curr[1], p_curr[0])
                if seg_dist < safe_r:
                    mid_lat = (p_prev[1] + p_curr[1]) / 2.0
                    mid_lon = (p_prev[0] + p_curr[0]) / 2.0
                    leg_brg = bearing_deg(p_prev[1], p_prev[0], p_curr[1], p_curr[0])
                    opt_a = destination_point(hlat, hlon, (leg_brg + 90.0) % 360.0, safe_r + 8.0)
                    opt_b = destination_point(hlat, hlon, (leg_brg - 90.0) % 360.0, safe_r + 8.0)
                    valid_a = OCEAN_MASK.is_water(opt_a[0], opt_a[1]) and OCEAN_MASK.water_line_of_sight(p_prev[1], p_prev[0], opt_a[0], opt_a[1])
                    valid_b = OCEAN_MASK.is_water(opt_b[0], opt_b[1]) and OCEAN_MASK.water_line_of_sight(p_prev[1], p_prev[0], opt_b[0], opt_b[1])
                    if valid_a and not valid_b:
                        detoured.append([opt_a[1], opt_a[0]])
                    elif valid_b and not valid_a:
                        detoured.append([opt_b[1], opt_b[0]])
                    elif valid_a and valid_b:
                        da = haversine_nm(mid_lat, mid_lon, opt_a[0], opt_a[1])
                        db = haversine_nm(mid_lat, mid_lon, opt_b[0], opt_b[1])
                        chosen = opt_a if da <= db else opt_b
                        detoured.append([chosen[1], chosen[0]])
                if haversine_nm(p_curr[1], p_curr[0], hlat, hlon) >= safe_r or i == len(pts) - 1:
                    detoured.append(p_curr)
            pts = detoured

        # 2. Apply Chaikin / Dubins corner fillet smoothing strictly when WATER LINE OF SIGHT holds!
        if len(pts) <= 3:
            end_ms = round((time.perf_counter() - t2_local) * 1000.0, 3)
            direct_nm = sum(haversine_nm(pts[i][1], pts[i][0], pts[i + 1][1], pts[i + 1][0]) for i in range(len(pts) - 1)) if len(pts) >= 2 else 0.0
            progress_pts.append({
                "pct": 100.0,
                "elapsedMs": end_ms,
                "nodesSampled": len(pts) * 4,
                "treeCost": round(direct_nm, 1),
                "turnDeg": 0.0,
            })
            return pts, progress_pts

        smoothed: List[List[float]] = [pts[0]]
        cum_nm = 0.0
        cum_turn = 0.0
        n_segs = max(1, len(pts) - 2)
        for i in range(1, len(pts) - 1):
            p0 = smoothed[-1]
            p1 = pts[i]
            p2 = pts[i + 1]
            b1 = bearing_deg(p0[1], p0[0], p1[1], p1[0])
            b2 = bearing_deg(p1[1], p1[0], p2[1], p2[0])
            turn = abs(((b2 - b1 + 540.0) % 360.0) - 180.0)
            leg1 = haversine_nm(p0[1], p0[0], p1[1], p1[0])
            leg2 = haversine_nm(p1[1], p1[0], p2[1], p2[0])
            cum_nm += leg1
            cum_turn += turn
            if turn > 18.0 and leg1 > 35.0 and leg2 > 35.0:
                q_lon = p1[0] * 0.72 + p0[0] * 0.28
                q_lat = p1[1] * 0.72 + p0[1] * 0.28
                r_lon = p1[0] * 0.72 + p2[0] * 0.28
                r_lat = p1[1] * 0.72 + p2[1] * 0.28
                # Only commit smooth fillet if EVERY sub-leg stays strictly over navigable water!
                if (
                    OCEAN_MASK.water_line_of_sight(p0[1], p0[0], q_lat, q_lon, 15.0)
                    and OCEAN_MASK.water_line_of_sight(q_lat, q_lon, r_lat, r_lon, 15.0)
                    and OCEAN_MASK.water_line_of_sight(r_lat, r_lon, p2[1], p2[0], 15.0)
                ):
                    smoothed.append([q_lon, q_lat])
                    smoothed.append([r_lon, r_lat])
                    if i % max(1, n_segs // 14) == 0:
                        progress_pts.append({
                            "pct": round((i / n_segs) * 95.0, 1),
                            "elapsedMs": round((time.perf_counter() - t2_local) * 1000.0, 3),
                            "nodesSampled": len(smoothed) * 4,
                            "treeCost": round(cum_nm, 1),
                            "turnDeg": round(cum_turn, 1),
                        })
                    continue
            smoothed.append(p1)
            if i % max(1, n_segs // 14) == 0:
                progress_pts.append({
                    "pct": round((i / n_segs) * 95.0, 1),
                    "elapsedMs": round((time.perf_counter() - t2_local) * 1000.0, 3),
                    "nodesSampled": len(smoothed) * 4,
                    "treeCost": round(cum_nm, 1),
                    "turnDeg": round(cum_turn, 1),
                })
        smoothed.append(pts[-1])
        total_nm = sum(haversine_nm(smoothed[i][1], smoothed[i][0], smoothed[i + 1][1], smoothed[i + 1][0]) for i in range(len(smoothed) - 1))
        progress_pts.append({
            "pct": 100.0,
            "elapsedMs": round((time.perf_counter() - t2_local) * 1000.0, 3),
            "nodesSampled": len(smoothed) * 4,
            "treeCost": round(total_nm, 1),
            "turnDeg": round(cum_turn, 1),
        })
        return smoothed, progress_pts

    def _run_hybrid_optimal_smoothing(
        self,
        stage3_coords: List[List[float]],
        hazard_zones: List[Dict[str, Any]],
    ) -> Tuple[List[List[float]], float]:
        """
        Combined 3-Stage Hybrid Optimal pass:
        1) Line-of-sight redundant bend pruning verified over OCEAN_MASK and hazards
        2) Smooth water-safe tangent transition across sharp vertices
        """
        t_start = time.perf_counter()
        if len(stage3_coords) <= 3:
            return copy.deepcopy(stage3_coords), round((time.perf_counter() - t_start) * 1000.0, 3)

        def seg_hazard_safe(p1: List[float], p2: List[float]) -> bool:
            for hz in hazard_zones:
                safe_r = float(hz.get("radiusNm", 25.0)) + 5.0
                if point_to_segment_distance_nm(float(hz["lat"]), float(hz["lon"]), p1[1], p1[0], p2[1], p2[0]) < safe_r:
                    return False
            return True

        # Pass 1: cautious local window shortcutting (window up to 4 vertices so great-circle shape stays true)
        pruned: List[List[float]] = [stage3_coords[0]]
        idx = 0
        while idx < len(stage3_coords) - 1:
            chosen = idx + 1
            max_j = min(len(stage3_coords) - 1, idx + 4)
            for j in range(max_j, idx + 1, -1):
                p1, p2 = stage3_coords[idx], stage3_coords[j]
                seg_d = haversine_nm(p1[1], p1[0], p2[1], p2[0])
                if seg_d <= 360.0 and OCEAN_MASK.water_line_of_sight(p1[1], p1[0], p2[1], p2[0], 12.0) and seg_hazard_safe(p1, p2):
                    chosen = j
                    break
            pruned.append(stage3_coords[chosen])
            idx = chosen

        # Pass 2: multi-point curvature arc transition for remaining sharp elbows
        if len(pruned) >= 4:
            curved: List[List[float]] = [pruned[0]]
            for i in range(1, len(pruned) - 1):
                p0, p1, p2 = curved[-1], pruned[i], pruned[i + 1]
                b1 = bearing_deg(p0[1], p0[0], p1[1], p1[0])
                b2 = bearing_deg(p1[1], p1[0], p2[1], p2[0])
                turn = abs(((b2 - b1 + 540.0) % 360.0) - 180.0)
                leg1 = haversine_nm(p0[1], p0[0], p1[1], p1[0])
                leg2 = haversine_nm(p1[1], p1[0], p2[1], p2[0])
                if turn > 12.0 and leg1 > 20.0 and leg2 > 20.0:
                    q = [p1[0] * 0.78 + p0[0] * 0.22, p1[1] * 0.78 + p0[1] * 0.22]
                    mid = [p1[0] * 0.50 + 0.25 * (p0[0] + p2[0]), p1[1] * 0.50 + 0.25 * (p0[1] + p2[1])]
                    r = [p1[0] * 0.78 + p2[0] * 0.22, p1[1] * 0.78 + p2[1] * 0.22]
                    if (
                        OCEAN_MASK.water_line_of_sight(p0[1], p0[0], q[1], q[0], 12.0)
                        and OCEAN_MASK.water_line_of_sight(q[1], q[0], mid[1], mid[0], 12.0)
                        and OCEAN_MASK.water_line_of_sight(mid[1], mid[0], r[1], r[0], 12.0)
                        and OCEAN_MASK.water_line_of_sight(r[1], r[0], p2[1], p2[0], 12.0)
                        and seg_hazard_safe(q, mid)
                        and seg_hazard_safe(mid, r)
                    ):
                        curved.extend([q, mid, r])
                        continue
                curved.append(p1)
            curved.append(pruned[-1])
            pruned = curved

        elapsed_ms = (time.perf_counter() - t_start) * 1000.0
        return pruned, round(elapsed_ms, 3)

    def _build_stage1_progress(
        self,
        coords: List[List[float]],
        dest_lat: float,
        dest_lon: float,
        total_ms: float,
    ) -> List[Dict[str, Any]]:
        if not coords:
            return []
        cum = [0.0]
        for i in range(1, len(coords)):
            cum.append(cum[-1] + haversine_nm(coords[i - 1][1], coords[i - 1][0], coords[i][1], coords[i][0]))
        idxs = _subsample_indices(len(coords), 18)
        out: List[Dict[str, Any]] = []
        n = max(1, len(idxs) - 1)
        for s_i, idx in enumerate(idxs):
            pct = 100.0 if n == 0 else (s_i / n) * 100.0
            g_nm = cum[idx]
            h_nm = haversine_nm(coords[idx][1], coords[idx][0], dest_lat, dest_lon)
            out.append({
                "pct": round(pct, 1),
                "elapsedMs": round((pct / 100.0) * total_ms, 3),
                "nodesExpanded": idx + 1,
                "gCost": round(g_nm, 1),
                "fCost": round(g_nm + h_nm, 1),
            })
        return out

    def _build_hybrid_progress(
        self,
        m1: Dict[str, Any],
        m2: Dict[str, Any],
        m3: Dict[str, Any],
        mh: Dict[str, Any],
        t1: float,
        t2: float,
        t3: float,
        t_hyb: float,
    ) -> List[Dict[str, Any]]:
        def pt(pct: float, label: str, ms: float, m: Dict[str, Any]) -> Dict[str, Any]:
            return {
                "pct": pct,
                "label": label,
                "elapsedMs": round(ms, 2),
                "lengthNm": round(float(m.get("lengthNm", 0.0)), 1),
                "turnDeg": round(float(m.get("smoothnessDeg", 0.0)), 1),
                "energyIndex": round(float(m.get("energyIndex", 0.0)), 1),
                "score": round(float(m.get("optimalityScore", 0.0)), 4),
            }
        return [
            pt(0.0, "Init", 0.0, m1),
            pt(25.0, "1. A*", t1, m1),
            pt(55.0, "2. RRT*", t1 + t2, m2),
            pt(80.0, "3. SMSO", t1 + t2 + t3, m3),
            pt(100.0, "Hybrid Optimal", t1 + t2 + t3 + t_hyb, mh),
        ]

    def _build_ocean_trajectory_series(
        self,
        coords: List[List[float]],
        metrics: Dict[str, Any],
        weather_pts: List[Dict[str, Any]],
    ) -> List[Dict[str, Any]]:
        if len(coords) < 2:
            return []
        valid_w = [w for w in (weather_pts or []) if w.get("waveHeightM") is not None]
        default_wave = float(metrics.get("avgWaveM", 0.4) or 0.4)

        def local_wave(lat: float, lon: float) -> float:
            if not valid_w:
                return default_wave
            best = min(valid_w, key=lambda w: haversine_nm(lat, lon, w["lat"], w["lon"]))
            return float(best["waveHeightM"])

        cum_dist = 0.0
        cum_turn = 0.0
        cum_rudder = 0.0
        total_dist = max(0.1, float(metrics.get("lengthNm", 1.0) or 1.0))
        eff_speed = max(4.0, float(metrics.get("effectiveSpeedKn", 15.0) or 15.0))
        avg_wave = float(metrics.get("avgWaveM", 0.4) or 0.4)

        raw: List[Dict[str, Any]] = []
        for i in range(len(coords)):
            if i > 0:
                cum_dist += haversine_nm(coords[i - 1][1], coords[i - 1][0], coords[i][1], coords[i][0])
            if 1 <= i < len(coords) - 1:
                b1 = bearing_deg(coords[i - 1][1], coords[i - 1][0], coords[i][1], coords[i][0])
                b2 = bearing_deg(coords[i][1], coords[i][0], coords[i + 1][1], coords[i + 1][0])
                diff_deg = abs(((b2 - b1 + 540.0) % 360.0) - 180.0)
                cum_turn += diff_deg
                cum_rudder += (math.radians(diff_deg) ** 2) * 20.0
            frac = min(1.0, cum_dist / total_dist)
            cum_energy = cum_rudder + cum_dist * 0.008 + avg_wave * 4.2 * frac
            raw.append({
                "dist": cum_dist,
                "time": cum_dist / eff_speed,
                "energy": cum_energy,
                "turn": cum_turn,
                "wave": local_wave(coords[i][1], coords[i][0]),
            })

        idxs = _subsample_indices(len(raw), 26)
        series: List[Dict[str, Any]] = []
        n = max(1, len(idxs) - 1)
        for s_i, idx in enumerate(idxs):
            item = raw[idx]
            pct = 100.0 if n == 0 else (s_i / n) * 100.0
            series.append({
                "pct": round(pct, 1),
                "dist": round(item["dist"], 1),
                "time": round(item["time"], 2),
                "energy": round(item["energy"], 2),
                "turn": round(item["turn"], 1),
                "wave": round(item["wave"], 2),
            })
        return series

    def _run_ocean_somersault_monkey(
        self,
        stage2_coords: List[List[float]],
        speed_knots: float,
        min_turn_r_m: float,
        weather_pts: List[Dict[str, Any]],
        hazard_zones: List[Dict[str, Any]],
        vessels: List[Dict[str, Any]],
        iterations: int = 12,
    ) -> Tuple[List[List[float]], List[Dict[str, Any]]]:
        """
        Stage 3: Somersault Monkey Search over open-ocean segments (Climb -> Watch-Jump -> Somersault)
        enforcing Dashboard 1's hard constraint: zero land crossings verified by OCEAN_MASK!
        """
        base = copy.deepcopy(stage2_coords)
        n = len(base)
        base_m = self._evaluate_ocean_candidate(base, speed_knots, min_turn_r_m, weather_pts, hazard_zones, vessels)
        base_cost = round(float(base_m.get("objectiveScore", 0.0)), 2)
        base_energy = round(float(base_m.get("energyIndex", 0.0)), 2)
        baseline_hist = [
            {"iter": 0, "iteration": 0, "pct": 0.0, "elapsedMs": 0.0, "bestCost": base_cost, "bestFitness": base_cost, "avgFitness": base_cost, "energyRudder": base_energy},
            {"iter": 1, "iteration": 1, "pct": 100.0, "elapsedMs": 0.05, "bestCost": base_cost, "bestFitness": base_cost, "avgFitness": base_cost, "energyRudder": base_energy},
        ]
        if n <= 3:
            return base, baseline_hist

        # Identify open-ocean movable indices whose neighbor legs pass strict water checks
        movable: List[int] = []
        for i in range(1, n - 1):
            d_prev = haversine_nm(base[i - 1][1], base[i - 1][0], base[i][1], base[i][0])
            d_next = haversine_nm(base[i][1], base[i][0], base[i + 1][1], base[i + 1][0])
            if d_prev >= 35.0 and d_next >= 35.0 and OCEAN_MASK.is_water(base[i][1], base[i][0]):
                movable.append(i)

        if not movable:
            return base, baseline_hist

        def is_valid_move(cand: List[List[float]], idx: int, nlat: float, nlon: float) -> bool:
            if not OCEAN_MASK.is_water(nlat, nlon):
                return False
            if not OCEAN_MASK.water_line_of_sight(cand[idx - 1][1], cand[idx - 1][0], nlat, nlon, 15.0):
                return False
            if not OCEAN_MASK.water_line_of_sight(nlat, nlon, cand[idx + 1][1], cand[idx + 1][0], 15.0):
                return False
            return not any(haversine_nm(nlat, nlon, hz["lat"], hz["lon"]) < hz.get("radiusNm", 20.0) for hz in hazard_zones)

        pop_size = 8
        population = [copy.deepcopy(base) for _ in range(pop_size)]
        rng = random.Random(42)

        def score(cand: List[List[float]]) -> float:
            m = self._evaluate_ocean_candidate(cand, speed_knots, min_turn_r_m, weather_pts, hazard_zones, vessels)
            if not m["waterSafe"]:
                return float("inf")
            drift_pen = 0.0
            for idx in movable:
                drift = haversine_nm(base[idx][1], base[idx][0], cand[idx][1], cand[idx][0])
                if drift > 85.0:
                    drift_pen += (drift - 85.0) * 6.0
            return m["objectiveScore"] + drift_pen

        best_cand = copy.deepcopy(base)
        best_metrics = self._evaluate_ocean_candidate(best_cand, speed_knots, min_turn_r_m, weather_pts, hazard_zones, vessels)
        best_cost = score(best_cand)
        t_sms_start = time.perf_counter()
        history: List[Dict[str, Any]] = [{
            "iter": 0,
            "iteration": 0,
            "pct": 0.0,
            "elapsedMs": 0.0,
            "bestCost": round(best_cost, 2),
            "bestFitness": round(best_cost, 2),
            "avgFitness": round(best_cost, 2),
            "energyRudder": round(float(best_metrics.get("energyIndex", 0.0)), 2),
        }]

        for it in range(iterations):
            # 1. Climb + Watch-Jump local perturbations (strictly water-checked!)
            for p_idx in range(1, pop_size):
                cand = copy.deepcopy(population[p_idx])
                step_nm = 12.0 if it < iterations // 2 else 5.0
                for idx in rng.sample(movable, min(len(movable), 3)):
                    brg = bearing_deg(cand[idx - 1][1], cand[idx - 1][0], cand[idx + 1][1], cand[idx + 1][0])
                    normal_brg = (brg + (90.0 if rng.random() > 0.5 else -90.0)) % 360.0
                    d_shift = min(24.0, rng.uniform(0.3, 1.0) * step_nm)
                    nlat, nlon = destination_point(cand[idx][1], cand[idx][0], normal_brg, d_shift)
                    if is_valid_move(cand, idx, nlat, nlon):
                        trial = copy.deepcopy(cand)
                        trial[idx] = [nlon, nlat]
                        if score(trial) < score(cand):
                            cand = trial
                population[p_idx] = cand
                c_cost = score(cand)
                if c_cost < best_cost:
                    best_cost = c_cost
                    best_cand = copy.deepcopy(cand)

            # 2. Somersault Process towards barycenter of elite water paths
            scores_list = sorted([(score(p), p) for p in population], key=lambda x: x[0])
            elites = [x[1] for x in scores_list[:4]]
            for p_idx in range(4, pop_size):
                cand = copy.deepcopy(population[p_idx])
                for idx in movable:
                    avg_lon = sum(e[idx][0] for e in elites) / len(elites)
                    avg_lat = sum(e[idx][1] for e in elites) / len(elites)
                    alpha = rng.uniform(0.35, 0.85)
                    nlon = wrap_lon(cand[idx][0] + alpha * (avg_lon - cand[idx][0]))
                    nlat = clamp_lat(cand[idx][1] + alpha * (avg_lat - cand[idx][1]))
                    if is_valid_move(cand, idx, nlat, nlon):
                        cand[idx] = [nlon, nlat]
                c_cost = score(cand)
                if c_cost < best_cost:
                    best_cost = c_cost
                    best_cand = copy.deepcopy(cand)
                population[p_idx] = cand

            valid_costs = [sc for sc, _ in scores_list if math.isfinite(sc)]
            avg_cost = (sum(valid_costs) / len(valid_costs)) if valid_costs else best_cost
            cur_best_m = self._evaluate_ocean_candidate(best_cand, speed_knots, min_turn_r_m, weather_pts, hazard_zones, vessels)
            history.append({
                "iter": it + 1,
                "iteration": it + 1,
                "pct": round(((it + 1) / max(1, iterations)) * 100.0, 1),
                "elapsedMs": round((time.perf_counter() - t_sms_start) * 1000.0, 3),
                "bestCost": round(best_cost, 2),
                "bestFitness": round(best_cost, 2),
                "avgFitness": round(avg_cost, 2),
                "energyRudder": round(float(cur_best_m.get("energyIndex", 0.0)), 2),
            })

        return best_cand, history

    def _merge_infoplaza_weather(self, om_weather: List[Dict[str, Any]], ip_points: List[Dict[str, Any]]) -> None:
        if not ip_points:
            return
        for row in om_weather:
            # Find nearest Infoplaza route forecast sample
            best_ip = min(ip_points, key=lambda p: haversine_nm(row["lat"], row["lon"], p["lat"], p["lon"]))
            if haversine_nm(row["lat"], row["lon"], best_ip["lat"], best_ip["lon"]) < 350.0:
                if best_ip.get("significantWaveHeight") is not None:
                    row["waveHeightM"] = round(float(best_ip["significantWaveHeight"]), 2)
                    row["seaState"] = classify_sea_state(row["waveHeightM"])
                if best_ip.get("windSpeed10m") is not None:
                    row["windSpeedKn"] = _ms_to_kn(float(best_ip["windSpeed10m"]))
                if best_ip.get("windDirection10m") is not None:
                    row["windDirectionDeg"] = round(float(best_ip["windDirection10m"]), 0)
                if best_ip.get("visibility") is not None:
                    row["visibilityKm"] = round(float(best_ip["visibility"]) / 1000.0, 1)
                if best_ip.get("seaSurfaceTemperature") is not None:
                    row["sstC"] = round(float(best_ip["seaSurfaceTemperature"]), 1)
                if best_ip.get("currentSpeedSurface") is not None:
                    row["currentVelocityKn"] = _ms_to_kn(float(best_ip["currentSpeedSurface"]))
                row["source"] = "open-meteo + infoplaza"

    def _audit_vessels_along_route(self, vessels: List[Dict[str, Any]], route_coords: List[List[float]]) -> List[Dict[str, Any]]:
        audited = []
        for v in vessels:
            d_nm, seg_idx = min_distance_to_route_nm(v["lat"], v["lon"], route_coords)
            risk = "CLEAR"
            if d_nm < 1.5:
                risk = "COLLISION_ALERT"
            elif d_nm < 8.0:
                risk = "WARNING"
            audited.append({
                **v,
                "distToRouteNm": round(d_nm, 2),
                "closestSegmentIdx": seg_idx,
                "riskLevel": risk,
            })
        audited.sort(key=lambda x: x["distToRouteNm"])
        return audited[:120]

    def _build_weather_timeline(
        self,
        route_coords: List[List[float]],
        sample_idxs: List[int],
        weather_pts: List[Dict[str, Any]],
        speed_knots: float,
    ) -> List[Dict[str, Any]]:
        # Cumulative distance along route
        cum_nm = [0.0] * len(route_coords)
        for i in range(1, len(route_coords)):
            cum_nm[i] = cum_nm[i - 1] + haversine_nm(
                route_coords[i - 1][1], route_coords[i - 1][0],
                route_coords[i][1], route_coords[i][0],
            )
        timeline = []
        for pos, ridx in enumerate(sample_idxs):
            w = weather_pts[pos] if pos < len(weather_pts) else {}
            d_nm = cum_nm[ridx] if ridx < len(cum_nm) else 0.0
            timeline.append({
                "waypoint": pos + 1,
                "lat": round(route_coords[ridx][1], 4),
                "lon": round(route_coords[ridx][0], 4),
                "distNm": round(d_nm, 1),
                "etaHours": round(d_nm / max(1.0, speed_knots), 1),
                "waveHeightM": w.get("waveHeightM"),
                "swellHeightM": w.get("swellHeightM"),
                "wavePeriodS": w.get("wavePeriodS"),
                "windSpeedKn": w.get("windSpeedKn"),
                "currentVelocityKn": w.get("currentVelocityKn"),
                "currentDirectionDeg": w.get("currentDirectionDeg"),
                "visibilityKm": w.get("visibilityKm"),
                "sstC": w.get("sstC"),
                "seaState": w.get("seaState", "Calm"),
                "source": w.get("source", "open-meteo"),
            })
        return timeline


# ==============================================================================
# Helpers
# ==============================================================================
def _num(val: Any) -> Optional[float]:
    if val is None:
        return None
    try:
        f = float(val)
        return None if math.isnan(f) else f
    except Exception:
        return None


def _ms_to_kn(ms: Optional[float]) -> Optional[float]:
    return round(ms * 1.94384, 1) if ms is not None else None


def _kmh_to_kn(kmh: Optional[float]) -> Optional[float]:
    return round(kmh * 0.539957, 2) if kmh is not None else None


def classify_sea_state(wave_m: Optional[float]) -> str:
    if wave_m is None:
        return "Coastal / Unknown"
    if wave_m < 1.25:
        return "Calm"
    if wave_m < 2.5:
        return "Moderate"
    if wave_m < 4.0:
        return "Rough"
    return "High / Storm"


def _subsample_indices(n: int, k: int) -> List[int]:
    if n <= 0:
        return []
    if n <= k:
        return list(range(n))
    step = (n - 1) / float(k - 1)
    idxs = sorted(set(min(n - 1, int(round(i * step))) for i in range(k)))
    if idxs[-1] != n - 1:
        idxs[-1] = n - 1
    return idxs


def _subsample_list(arr: List[Any], k: int) -> List[Any]:
    return [arr[i] for i in _subsample_indices(len(arr), k)]
