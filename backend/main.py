
import asyncio
import math
import os
import re

from contextlib import asynccontextmanager
from datetime import datetime, timezone
from pathlib import Path

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel, Field

from .auth import require_operator, require_viewer_or_operator
from .database import execute_write, fetch_all, fetch_one
from .fire_assessment import analyze_fire_condition, reading_mq2_voltage

from .routes.auth import router as auth_router
from .routes.monitoring import router as monitoring_router
from .routes.maps import router as maps_router
from .routes.spatial import router as spatial_router
from .routes.demo_missions import router as demo_missions_router
from .routes.demo_evidence import router as demo_evidence_router
from .routes.demo_routes import router as demo_routes_router
from .routes.demo_incidents import router as demo_incidents_router
from .routes.robots import (
    evaluate_auto_alert_dispatch,
    fetch_robot_rows,
    router as robots_router,
)
from .routes.guidance import router as guidance_router

DASHBOARD_DIST_DIR = Path(__file__).resolve().parents[1] / "dashboard" / "dist"


async def _auto_alert_response_loop():
    while True:
        try:
            rows = fetch_robot_rows()
            robot_ids = [r[0]["robot_id"] for r in rows] or ["robot01"]
            for rid in robot_ids:
                result = evaluate_auto_alert_dispatch(rid)
                if result.get("dispatched"):
                    print(
                        f"[AUTO-RESPONSE] Dispatched {rid} -> {result['node_id']} "
                        f"on {result['alert_label']} (cmd={result['command_id']})"
                    )
        except Exception as exc:
            print(f"[AUTO-RESPONSE ERROR] {exc}")
        await asyncio.sleep(2.0)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    task = asyncio.create_task(_auto_alert_response_loop())
    try:
        yield
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass


app = FastAPI(
    title="FIRE SCOUT API",
    description="Fire Monitoring and Robot Management",
    version="1.0.0",
    lifespan=lifespan,
)

app.include_router(auth_router)
app.include_router(maps_router)
app.include_router(monitoring_router)
app.include_router(spatial_router)
app.include_router(demo_missions_router)
app.include_router(demo_evidence_router)
app.include_router(demo_routes_router)
app.include_router(demo_incidents_router)
app.include_router(robots_router)
app.include_router(guidance_router)

_PUBLIC_API_PATHS = {
    "/api/health",
    "/api/auth/login",
    "/api/auth/logout",
    "/api/auth/me",
}

_OPERATOR_ONLY_READ_PATHS = (
    "/api/events",
    "/api/statistics",
    "/api/alerts/active",
)


def _is_operator_only_read(path: str) -> bool:
    return any(
        path == prefix or path.startswith(prefix + "/")
        for prefix in _OPERATOR_ONLY_READ_PATHS
    )


@app.middleware("http")
async def enforce_rbac_middleware(request: Request, call_next):
    path = request.url.path
    if (
        path.startswith("/api/")
        and path not in _PUBLIC_API_PATHS
        and request.method != "OPTIONS"
    ):
        try:
            if (
                request.method in ("POST", "PUT", "PATCH", "DELETE")
                or _is_operator_only_read(path)
            ):
                require_operator(request)
            else:
                require_viewer_or_operator(request)
        except HTTPException as exc:
            return JSONResponse(
                status_code=exc.status_code,
                content={"detail": exc.detail},
            )
    return await call_next(request)


app.add_middleware(
    CORSMiddleware,
    allow_origins=[
        "http://localhost:5173",
        "http://127.0.0.1:5173"
    ],
    allow_credentials=True,
    allow_methods=["GET", "POST", "DELETE"],
    allow_headers=["*"]
)

NODE_TIMEOUT = int(
    os.getenv("NODE_TIMEOUT_SECONDS", "15")
)
TELEMETRY_TIMEOUT = int(
    os.getenv("TELEMETRY_TIMEOUT_SECONDS", "8")
)

HEARTBEAT_TIMEOUT = int(
    os.getenv("HEARTBEAT_TIMEOUT_SECONDS", "15")
)

def get_age_seconds(value):
    if not value:
        return None

    try:
        if isinstance(value, str):
            value = datetime.fromisoformat(
                value.replace("Z", "+00:00")
            )

        if value.tzinfo is None:
            value = value.replace(tzinfo=timezone.utc)

        return (
            datetime.now(timezone.utc)
            - value.astimezone(timezone.utc)
        ).total_seconds()

    except (ValueError, TypeError, AttributeError):
        return None


def calculate_node_states(node):
    telemetry_age = get_age_seconds(
        node.get("last_seen")
    )

    heartbeat_age = get_age_seconds(
        node.get("last_heartbeat_at")
    )

    valid_ages = [
        age
        for age in (telemetry_age, heartbeat_age)
        if age is not None and age >= -5
    ]

    # Connectivity: use both telemetry and heartbeat
    if node.get("status") == "offline":
        connection_status = "offline"

    elif not valid_ages:
        connection_status = "unknown"

    elif min(valid_ages) <= NODE_TIMEOUT:
        connection_status = "online"

    else:
        connection_status = "offline"

    # Telemetry freshness
    if telemetry_age is None:
        telemetry_status = "no_data"

    elif -5 <= telemetry_age <= TELEMETRY_TIMEOUT:
        telemetry_status = "fresh"

    else:
        telemetry_status = "stale"

    # Sensor health from recent heartbeat
    sht31_ok = node.get("sht31_ok")

    heartbeat_is_fresh = (
        heartbeat_age is not None
        and -5 <= heartbeat_age <= HEARTBEAT_TIMEOUT
    )

    if (
        connection_status != "online"
        or not heartbeat_is_fresh
        or sht31_ok is None
    ):
        sensor_health = "unknown"

    elif sht31_ok == 1:
        sensor_health = "ok"

    else:
        sensor_health = "fault"

    return {
        "connection_status": connection_status,
        "telemetry_status": telemetry_status,
        "sensor_health": sensor_health,
}

def get_node_or_404(node_id):

    node = fetch_one("""
        SELECT *
        FROM sensor_nodes
        WHERE node_id = :node_id
    """, {"node_id": node_id})

    if node is None:
        raise HTTPException(
            status_code=404,
            detail="Node not found"
        )

    node.update(calculate_node_states(node))

    node["current_status"] = node["connection_status"]

    return node


@app.get("/")
def root(request: Request):
    index_file = DASHBOARD_DIST_DIR / "index.html"
    accept = (request.headers.get("accept") or "").lower()
    if index_file.is_file() and "text/html" in accept:
        return FileResponse(index_file, media_type="text/html")
    return {
        "project": "FIRE SCOUT",
        "api_version": "1.0.0",
        "status": "running"
    }


@app.get("/favicon.svg")
def dashboard_favicon():
    favicon = DASHBOARD_DIST_DIR / "favicon.svg"
    if favicon.is_file():
        return FileResponse(favicon, media_type="image/svg+xml")
    raise HTTPException(status_code=404, detail="Not found")


@app.get("/assets/{asset_path:path}")
def dashboard_asset(asset_path: str):
    assets_root = (DASHBOARD_DIST_DIR / "assets").resolve()
    target = (assets_root / asset_path).resolve()
    if not target.is_relative_to(assets_root) or not target.is_file():
        raise HTTPException(status_code=404, detail="Asset not found")
    return FileResponse(target)


@app.get("/api/health")
def health():

    fetch_one("SELECT 1 AS connected")

    return {
        "api": "online",
        "database": "connected"
    }


@app.get("/api/nodes")
def get_nodes():

    nodes = fetch_all("""
        SELECT *
        FROM sensor_nodes
        ORDER BY node_id
    """)

    for node in nodes:
        node.update(calculate_node_states(node))
        node["current_status"] = node["connection_status"]

        recent = fetch_all("""
            SELECT *
            FROM sensor_readings
            WHERE node_id = :node_id
            ORDER BY id DESC
            LIMIT 20
        """, {"node_id": node["node_id"]})

        chronological = list(reversed(recent))
        for item in chronological:
            item["mq2_voltage"] = reading_mq2_voltage(item)

        if chronological:
            latest_item = chronological[-1]
            node["latest_reading"] = {
                "temperature_c": latest_item["temperature_c"],
                "humidity_pct": latest_item["humidity_pct"],
                "mq2_raw": latest_item["mq2_raw"],
                "mq2_voltage": latest_item["mq2_voltage"],
                "received_at": latest_item["received_at"],
            }
        else:
            node["latest_reading"] = None

        assessment = analyze_fire_condition(node, chronological)
        node["fire_assessment"] = {
            "state": assessment["state"],
            "label": assessment["label"],
            "severity": assessment["severity"],
            "confidence": assessment["confidence"],
        }

    return nodes


@app.get("/api/nodes/{node_id}")
def get_node(node_id: str):

    return get_node_or_404(node_id)


class NodePlacement(BaseModel):
    map_id: str = Field(min_length=1, max_length=64)
    map_x: float
    map_y: float
    map_frame: str = Field(default="map", min_length=1, max_length=32)


@app.post("/api/nodes/{node_id}/placement")
def set_node_placement(
    node_id: str,
    body: NodePlacement,
    request: Request
):
    require_operator(request)

    if not re.fullmatch(r"^[a-zA-Z0-9_-]+$", body.map_id):
        raise HTTPException(status_code=422, detail="Invalid map_id")

    if not (math.isfinite(body.map_x) and math.isfinite(body.map_y)):
        raise HTTPException(status_code=422, detail="Invalid map coordinates")

    get_node_or_404(node_id)

    execute_write("""
        UPDATE sensor_nodes
        SET map_id = :map_id,
            map_x = :map_x,
            map_y = :map_y,
            map_frame = :map_frame
        WHERE node_id = :node_id
    """, {
        "node_id": node_id,
        "map_id": body.map_id,
        "map_x": round(body.map_x, 4),
        "map_y": round(body.map_y, 4),
        "map_frame": body.map_frame,
    })

    return get_node_or_404(node_id)


@app.delete("/api/nodes/placements")
def clear_all_node_placements(request: Request):
    require_operator(request)
    cleared = execute_write("""
        UPDATE sensor_nodes
        SET map_id = NULL,
            map_x = NULL,
            map_y = NULL
        WHERE map_x IS NOT NULL OR map_y IS NOT NULL OR map_id IS NOT NULL
    """)
    return {"status": "CLEARED", "cleared_count": cleared}


@app.delete("/api/nodes/{node_id}/placement")
def remove_node_placement(node_id: str, request: Request):
    require_operator(request)
    get_node_or_404(node_id)
    execute_write("""
        UPDATE sensor_nodes
        SET map_id = NULL,
            map_x = NULL,
            map_y = NULL
        WHERE node_id = :node_id
    """, {"node_id": node_id})
    return get_node_or_404(node_id)


@app.get("/api/nodes/{node_id}/latest")
def get_latest(node_id: str):

    get_node_or_404(node_id)

    reading = fetch_one("""
        SELECT *
        FROM sensor_readings
        WHERE node_id = :node_id
        ORDER BY id DESC
        LIMIT 1
    """, {"node_id": node_id})

    if reading is None:
        raise HTTPException(
            status_code=404,
            detail="No sensor readings"
        )

    reading["mq2_voltage"] = reading_mq2_voltage(reading)
    return reading


@app.get("/api/nodes/{node_id}/assessment")
def get_node_assessment(
    node_id: str,
    limit: int = Query(20, ge=1, le=100)
):
    node = get_node_or_404(node_id)

    readings = fetch_all("""
        SELECT *
        FROM sensor_readings
        WHERE node_id = :node_id
        ORDER BY id DESC
        LIMIT :limit
    """, {
        "node_id": node_id,
        "limit": limit
    })

    chronological = list(reversed(readings))
    for item in chronological:
        item["mq2_voltage"] = reading_mq2_voltage(item)

    return analyze_fire_condition(node, chronological)


@app.get("/api/nodes/{node_id}/history")
def get_history(
    node_id: str,
    limit: int = Query(100, ge=1, le=1000)
):

    get_node_or_404(node_id)

    readings = fetch_all("""
        SELECT *
        FROM sensor_readings
        WHERE node_id = :node_id
        ORDER BY id DESC
        LIMIT :limit
    """, {
        "node_id": node_id,
        "limit": limit
    })

    chronological = list(reversed(readings))
    for item in chronological:
        item["mq2_voltage"] = reading_mq2_voltage(item)
    return chronological


@app.get("/api/overview")
def get_overview():

    nodes = get_nodes()

    readings = fetch_one("""
        SELECT COUNT(*) AS total
        FROM sensor_readings
    """)

    return {
        "total_nodes": len(nodes),

        "online_nodes": sum(
            n["current_status"] == "online"
            for n in nodes
        ),

        "offline_nodes": sum(
            n["current_status"] == "offline"
            for n in nodes
        ),

        "unknown_nodes": sum(
            n["current_status"] == "unknown"
            for n in nodes
        ),

        "total_readings": readings["total"]
    }
