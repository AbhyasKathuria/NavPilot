"""
NavPilot Unified Local Server & Live Maritime API Proxy (server.py)

Serves both:
  1. Dashboard 1: 50x50 Grid Simulator (index.html, style.css, js/*)
  2. Dashboard 2: Live Global Ocean Routing (/api/live/* + /ws/ais)
     Proxies Searoute, Open-Meteo Marine, Infoplaza Marine, MyShipTracking v2,
     and AISStream.io live WebSocket feeds securely using local .env credentials.
"""

from __future__ import annotations

import asyncio
import json
import os
import sys
import time
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any, Dict, List

import requests
import uvicorn
from fastapi import FastAPI, HTTPException, Query, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

BASE_DIR = Path(__file__).resolve().parent
if str(BASE_DIR) not in sys.path:
    sys.path.insert(0, str(BASE_DIR))

from python.live_engine import (  # noqa: E402
    AISStreamHub,
    GlobalHybridRouter,
    InfoplazaClient,
    LiveAPIConfig,
    MyShipTrackingClient,
    OpenMeteoMarineClient,
    clamp_lat,
    haversine_nm,
    wrap_lon,
)

config = LiveAPIConfig()
ais_hub = AISStreamHub(config)
mst_client = MyShipTrackingClient(config)
openmeteo_client = OpenMeteoMarineClient(config)
infoplaza_client = InfoplazaClient(config)
router_engine = GlobalHybridRouter(ais_hub, mst_client, openmeteo_client, infoplaza_client)


@asynccontextmanager
async def lifespan(app: FastAPI):
    ais_hub.start()
    yield
    await ais_hub.stop()


app = FastAPI(title="NavPilot Dual-Dashboard Navigation Server", lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.middleware("http")
async def disable_static_cache(request, call_next):
    response = await call_next(request)
    path = request.url.path or "/"
    if path == "/" or path.endswith((".html", ".css", ".js")):
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
        response.headers["Pragma"] = "no-cache"
    return response


# ------------------------------------------------------------------------------
# Request Schemas
# ------------------------------------------------------------------------------
class PointCoord(BaseModel):
    lat: float
    lon: float
    name: str = "Waypoint"


class LiveRouteRequest(BaseModel):
    origin: PointCoord
    destination: PointCoord
    ship: Dict[str, Any] = Field(default_factory=dict)
    restrictions: List[str] = Field(default_factory=lambda: ["northwest"])
    customHazards: List[Dict[str, Any]] = Field(default_factory=list)
    extraVessels: List[Dict[str, Any]] = Field(default_factory=list)
    includeInfoplaza: bool = True
    includeMyShipTracking: bool = False


class ConfigUpdateRequest(BaseModel):
    infoplaza_key: str = ""
    myshiptracking_key: str = ""
    myshiptracking_secret: str = ""
    aisstream_key: str = ""


# ------------------------------------------------------------------------------
# Live API Endpoints
# ------------------------------------------------------------------------------
@app.get("/api/live/status")
async def live_status():
    ports = infoplaza_client.get_ports(allow_fetch=False)
    return {
        "server": "online",
        "providers": config.public_status(),
        "aisStream": {
            "connected": ais_hub.connected,
            "vesselsBuffered": len(ais_hub.vessels),
            "totalMessages": ais_hub.total_messages,
            "lastMessageAt": ais_hub.last_message_at,
            "error": ais_hub.last_error,
        },
        "portsAvailable": len(ports),
    }


@app.post("/api/live/config")
async def update_config(req: ConfigUpdateRequest):
    payload = req.model_dump()
    old_ais = config.aisstream_key
    config.update(payload, persist_env=True)
    if config.aisstream_key != old_ais:
        await ais_hub.stop()
        ais_hub.start()
    return {"success": True, "providers": config.public_status()}


@app.get("/api/live/ports")
async def search_ports(q: str = Query("", max_length=80), fetchWpi: bool = False):
    ports = infoplaza_client.get_ports(allow_fetch=fetchWpi)
    ql = q.strip().lower()
    if ql:
        matches = [
            p for p in ports
            if ql in (p.get("name") or "").lower() or ql in (p.get("country") or "").lower()
        ][:35]
        # Also query Nominatim / Infoplaza geo search if fewer than 3 matches & query looks like a city/port
        if len(matches) < 3 and len(ql) >= 3 and config.infoplaza_key and "your_" not in config.infoplaza_key:
            try:
                r = requests.get(
                    "https://api.infoplaza.com/v1/geo/search",
                    params={"query": q.strip(), "language": "en"},
                    headers={"X-API-Key": config.infoplaza_key},
                    timeout=6,
                )
                if r.status_code == 200:
                    locs = (r.json().get("data") or {}).get("locations") or []
                    for loc in locs[:8]:
                        lat = loc.get("latitude") or loc.get("lat")
                        lon = loc.get("longitude") or loc.get("lon") or loc.get("lng")
                        if lat is not None and lon is not None:
                            matches.append({
                                "name": loc.get("name") or q.strip(),
                                "country": loc.get("country") or loc.get("admin1") or "Geo Search",
                                "latitude": float(lat),
                                "longitude": float(lon),
                                "size": "geo",
                            })
            except Exception:
                pass
        return {"ports": matches[:35], "total": len(ports)}
    return {"ports": ports[:60], "total": len(ports)}


@app.post("/api/live/route")
async def compute_route(req: LiveRouteRequest):
    try:
        result = await asyncio.to_thread(router_engine.compute_live_route, req.model_dump())
        return result
    except Exception as exc:
        raise HTTPException(status_code=500, detail=f"Live routing error: {exc}")


@app.get("/api/live/weather")
async def get_point_weather(lat: float, lon: float, source: str = "both"):
    om = await asyncio.to_thread(openmeteo_client.fetch_point_weather, lat, lon)
    ip = {}
    if source in ("both", "infoplaza"):
        ip = await asyncio.to_thread(infoplaza_client.get_shipping_point, lat, lon)
    return {
        "lat": clamp_lat(lat),
        "lon": wrap_lon(lon),
        "openmeteo": om,
        "infoplaza": ip,
    }


@app.get("/api/live/storms")
async def get_storms(force: bool = False):
    return await asyncio.to_thread(infoplaza_client.get_storms, force)


@app.get("/api/live/vessels")
async def get_vessels(
    minlat: float = -65.0,
    maxlat: float = 75.0,
    minlon: float = -180.0,
    maxlon: float = 180.0,
    includeMst: bool = False,
    forceMst: bool = False,
):
    ais_list = ais_hub.query_bbox(minlat, maxlat, minlon, maxlon, limit=300)
    merged: Dict[str, Dict[str, Any]] = {v["mmsi"]: v for v in ais_list}
    mst_meta: Dict[str, Any] = {"used": False}

    if includeMst or forceMst:
        mst_res = await asyncio.to_thread(
            mst_client.get_vessels_in_zone, minlat, maxlat, minlon, maxlon, force=forceMst
        )
        mst_meta = {"used": True, "success": mst_res.get("success"), "cached": mst_res.get("cached"), "error": mst_res.get("error")}
        for v in mst_res.get("vessels") or []:
            merged[v["mmsi"]] = v

    return {
        "vessels": list(merged.values()),
        "aisStreamConnected": ais_hub.connected,
        "aisBufferedTotal": len(ais_hub.vessels),
        "myShipTracking": mst_meta,
    }


@app.get("/api/live/vessel/search")
async def search_vessel(q: str = Query(..., min_length=2, max_length=60), useMst: bool = True):
    ais_hits = ais_hub.search(q, limit=20)
    by_mmsi = {v["mmsi"]: v for v in ais_hits}
    if useMst and len(q.strip()) >= 3:
        mst_hits = await asyncio.to_thread(mst_client.search_vessels, q)
        for v in mst_hits:
            if v["mmsi"] not in by_mmsi:
                by_mmsi[v["mmsi"]] = v
    return {"vessels": list(by_mmsi.values())}


# ------------------------------------------------------------------------------
# Real-Time WebSocket AIS Broadcast to Dashboard 2
# ------------------------------------------------------------------------------
@app.websocket("/ws/ais")
async def websocket_ais(websocket: WebSocket):
    await websocket.accept()
    bounds = {"minlat": -65.0, "maxlat": 75.0, "minlon": -180.0, "maxlon": 180.0}

    async def read_client_bounds():
        try:
            while True:
                txt = await websocket.receive_text()
                data = json.loads(txt)
                if "bounds" in data and isinstance(data["bounds"], dict):
                    b = data["bounds"]
                    bounds["minlat"] = clamp_lat(b.get("minlat", -65.0))
                    bounds["maxlat"] = clamp_lat(b.get("maxlat", 75.0))
                    bounds["minlon"] = wrap_lon(b.get("minlon", -180.0))
                    bounds["maxlon"] = wrap_lon(b.get("maxlon", 180.0))
        except WebSocketDisconnect:
            pass
        except Exception:
            pass

    reader_task = asyncio.create_task(read_client_bounds())
    try:
        while True:
            vessels = ais_hub.query_bbox(
                bounds["minlat"], bounds["maxlat"], bounds["minlon"], bounds["maxlon"], limit=260
            )
            await websocket.send_json({
                "type": "ais_snapshot",
                "connected": ais_hub.connected,
                "bufferedTotal": len(ais_hub.vessels),
                "totalMessages": ais_hub.total_messages,
                "error": ais_hub.last_error,
                "vessels": vessels,
                "timestamp": time.time(),
            })
            await asyncio.sleep(1.2)
    except WebSocketDisconnect:
        pass
    except Exception:
        pass
    finally:
        reader_task.cancel()


# ------------------------------------------------------------------------------
# Static Frontend Serving (Preserving Root Index & Assets)
# ------------------------------------------------------------------------------
@app.get("/")
async def serve_index():
    return FileResponse(BASE_DIR / "index.html")


@app.get("/style.css")
async def serve_css():
    return FileResponse(BASE_DIR / "style.css")


@app.get("/sample_sea_map.png")
async def serve_sample_map():
    return FileResponse(BASE_DIR / "sample_sea_map.png")


app.mount("/js", StaticFiles(directory=str(BASE_DIR / "js")), name="js")


if __name__ == "__main__":
    host = os.getenv("NAVPILOT_HOST", "127.0.0.1")
    port = int(os.getenv("NAVPILOT_PORT", "8765"))
    uvicorn.run("server:app", host=host, port=port, log_level="info")
