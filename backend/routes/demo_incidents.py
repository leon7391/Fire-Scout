
import sqlite3
import uuid

from datetime import datetime, timezone
from typing import Literal

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, Field

from .spatial import get_current_spatial_model

from .demo_missions import (
    MissionCreate,
    create_mission,
    database,
    require_demo_write,
)


router = APIRouter(
    prefix="/api/demo",
    tags=["FIRE SCOUT Demo Incidents"]
)


class DemoAlert(BaseModel):
    node_id: str = Field(min_length=1, max_length=80)
    alert_type: Literal[
        "temperature_anomaly",
        "gas_anomaly"
    ] = "temperature_anomaly"


def init_incident_table(db):
    db.execute("""
        CREATE TABLE IF NOT EXISTS demo_incidents (
            incident_id TEXT PRIMARY KEY,
            node_id TEXT NOT NULL,
            zone_id TEXT NOT NULL,
            edge_id TEXT NOT NULL,
            alert_type TEXT NOT NULL,
            mission_id TEXT NOT NULL UNIQUE,
            created_at TEXT NOT NULL,
            is_simulated INTEGER NOT NULL DEFAULT 1
        )
    """)


@router.post("/incidents", status_code=201)
def create_demo_incident(
    body: DemoAlert,
    request: Request
):
    require_demo_write(request)

    spatial = get_current_spatial_model()

    if (
        not spatial.get("available")
        or spatial.get("map_id") != "demo_room"
        or spatial.get("is_simulated") is not True
    ):
        raise HTTPException(
            status_code=409,
            detail="Demo spatial model is not active"
        )

    zone = next(
        (
            z for z in spatial["zones"]
            if body.node_id in z["sensor_node_ids"]
        ),
        None
    )

    if zone is None:
        raise HTTPException(
            status_code=422,
            detail="Node is not registered to any demo zone"
        )

    available_poses = {
        p["edge_id"]
        for p in spatial["observation_poses"]
        if p.get("is_simulated") is True
    }

    edge_id = next(
        (
            eid for eid in zone["related_edge_ids"]
            if eid in available_poses
        ),
        None
    )

    if edge_id is None:
        raise HTTPException(
            status_code=409,
            detail="No observation pose for this zone"
        )

    mission = create_mission(
        MissionCreate(
            zone_id=zone["zone_id"],
            edge_id=edge_id,
            robot_id="robot01",
            ttl_seconds=900
        ),
        request
    )

    incident_id = "demo_alert_" + uuid.uuid4().hex[:12]

    created_at = datetime.now(
        timezone.utc
    ).isoformat(timespec="seconds")

    with database() as db:
        init_incident_table(db)

        db.execute("""
            INSERT INTO demo_incidents (
                incident_id,
                node_id,
                zone_id,
                edge_id,
                alert_type,
                mission_id,
                created_at,
                is_simulated
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, 1)
        """, (
            incident_id,
            body.node_id,
            zone["zone_id"],
            edge_id,
            body.alert_type,
            mission["mission_id"],
            created_at
        ))

    return {
        "incident": {
            "incident_id": incident_id,
            "node_id": body.node_id,
            "zone_id": zone["zone_id"],
            "edge_id": edge_id,
            "alert_type": body.alert_type,
            "created_at": created_at,
            "is_simulated": True
        },
        "mission": mission
    }


@router.get("/incidents")
def list_demo_incidents():
    with database() as db:
        init_incident_table(db)

        rows = db.execute("""
            SELECT
                i.*,
                m.status AS mission_status,
                m.evidence_status
            FROM demo_incidents AS i
            LEFT JOIN demo_missions AS m
              ON i.mission_id = m.mission_id
            ORDER BY i.created_at DESC, i.rowid DESC
            LIMIT 20
        """).fetchall()

        items = []

        for row in rows:
            result = dict(row)
            result["is_simulated"] = bool(
                result["is_simulated"]
            )
            items.append(result)

        return {
            "count": len(items),
            "items": items
        }
