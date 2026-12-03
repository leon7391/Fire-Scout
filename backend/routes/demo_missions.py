
import json
import os
import sqlite3
import uuid

from contextlib import contextmanager
from datetime import datetime, timedelta, timezone
from pathlib import Path
from typing import Literal

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, Field

from .spatial import get_current_spatial_model


router = APIRouter(
    prefix="/api/demo",
    tags=["FIRE SCOUT Demo Missions"]
)

DB_PATH = (
    Path(__file__).resolve().parents[2]
    / "data"
    / "demo_missions.sqlite3"
)


class MissionCreate(BaseModel):
    zone_id: str
    edge_id: str
    robot_id: Literal["robot01"] = "robot01"
    ttl_seconds: int = Field(default=600, ge=30, le=3600)


class MissionFailure(BaseModel):
    reason: str = Field(
        default="Simulated mission failure",
        min_length=1,
        max_length=200
    )


def utcnow():
    return datetime.now(timezone.utc)


def timestamp(value=None):
    return (value or utcnow()).isoformat(
        timespec="seconds"
    )


def require_demo_write(request: Request):
    if os.getenv("FIRE_SCOUT_DEMO_MODE") != "1":
        raise HTTPException(
            status_code=403,
            detail="Demo writes are disabled"
        )

    host = request.client.host if request.client else ""

    if host not in ("127.0.0.1", "::1"):
        raise HTTPException(
            status_code=403,
            detail="Demo writes are restricted to localhost"
        )


@contextmanager
def database():
    DB_PATH.parent.mkdir(
        parents=True,
        exist_ok=True
    )

    db = sqlite3.connect(
        DB_PATH,
        timeout=10
    )
    db.row_factory = sqlite3.Row

    try:
        db.execute("""
            CREATE TABLE IF NOT EXISTS demo_missions (
                mission_id TEXT PRIMARY KEY,
                robot_id TEXT NOT NULL,
                map_id TEXT NOT NULL,
                zone_id TEXT NOT NULL,
                edge_id TEXT NOT NULL,
                observation_pose_id TEXT NOT NULL,
                target_pose_json TEXT NOT NULL,
                status TEXT NOT NULL,
                evidence_status TEXT NOT NULL,
                is_simulated INTEGER NOT NULL,
                created_at TEXT NOT NULL,
                started_at TEXT,
                finished_at TEXT,
                expires_at TEXT NOT NULL,
                failure_reason TEXT
            )
        """)

        yield db
        db.commit()

    except Exception:
        db.rollback()
        raise

    finally:
        db.close()


def expire_missions(db):
    now = timestamp()

    db.execute("""
        UPDATE demo_missions
        SET status = 'EXPIRED',
            finished_at = ?
        WHERE status IN ('PENDING', 'IN_PROGRESS')
          AND expires_at <= ?
    """, (now, now))


def serialize(row):
    result = dict(row)

    result["is_simulated"] = bool(
        result["is_simulated"]
    )

    result["target_pose"] = json.loads(
        result.pop("target_pose_json")
    )

    return result


@router.post("/missions", status_code=201)
def create_mission(body: MissionCreate, request: Request):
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
            if z["zone_id"] == body.zone_id
        ),
        None
    )

    if zone is None:
        raise HTTPException(
            status_code=422,
            detail="Unknown zone"
        )

    if body.edge_id not in zone["related_edge_ids"]:
        raise HTTPException(
            status_code=422,
            detail="Edge is not assigned to this zone"
        )

    pose = next(
        (
            p for p in spatial["observation_poses"]
            if p["edge_id"] == body.edge_id
        ),
        None
    )

    if pose is None or pose.get("is_simulated") is not True:
        raise HTTPException(
            status_code=422,
            detail="No simulated observation pose"
        )

    target_pose = {
        "x": pose["x"],
        "y": pose["y"],
        "yaw": pose["yaw"],
        "frame_id": pose["frame_id"]
    }

    created = utcnow()
    mission_id = "demo_" + uuid.uuid4().hex[:12]

    with database() as db:
        db.execute("""
            INSERT INTO demo_missions (
                mission_id,
                robot_id,
                map_id,
                zone_id,
                edge_id,
                observation_pose_id,
                target_pose_json,
                status,
                evidence_status,
                is_simulated,
                created_at,
                expires_at
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, (
            mission_id,
            body.robot_id,
            spatial["map_id"],
            body.zone_id,
            body.edge_id,
            pose["id"],
            json.dumps(target_pose),
            "PENDING",
            "NOT_VERIFIED",
            1,
            timestamp(created),
            timestamp(
                created + timedelta(
                    seconds=body.ttl_seconds
                )
            )
        ))

        row = db.execute(
            """
            SELECT * FROM demo_missions
            WHERE mission_id = ?
            """,
            (mission_id,)
        ).fetchone()

        return serialize(row)


@router.get("/missions")
def list_missions():
    with database() as db:
        expire_missions(db)

        rows = db.execute("""
            SELECT * FROM demo_missions
            ORDER BY created_at DESC, mission_id DESC
            LIMIT 50
        """).fetchall()

        return {
            "count": len(rows),
            "items": [serialize(row) for row in rows]
        }


@router.get("/missions/{mission_id}")
def get_mission(mission_id: str):
    with database() as db:
        expire_missions(db)

        row = db.execute(
            """
            SELECT * FROM demo_missions
            WHERE mission_id = ?
            """,
            (mission_id,)
        ).fetchone()

        if row is None:
            raise HTTPException(
                status_code=404,
                detail="Mission not found"
            )

        return serialize(row)


@router.post("/missions/{mission_id}/start")
def start_mission(mission_id: str, request: Request):
    require_demo_write(request)

    with database() as db:
        expire_missions(db)

        changed = db.execute("""
            UPDATE demo_missions
            SET status = 'IN_PROGRESS',
                started_at = ?
            WHERE mission_id = ?
              AND status = 'PENDING'
        """, (timestamp(), mission_id))

        row = db.execute(
            """
            SELECT * FROM demo_missions
            WHERE mission_id = ?
            """,
            (mission_id,)
        ).fetchone()

        if row is None:
            raise HTTPException(404, "Mission not found")

        if changed.rowcount != 1:
            raise HTTPException(
                409,
                f"Cannot start mission in state {row['status']}"
            )

        return serialize(row)


@router.post("/missions/{mission_id}/fail")
def fail_mission(
    mission_id: str,
    body: MissionFailure,
    request: Request
):
    require_demo_write(request)

    with database() as db:
        expire_missions(db)

        changed = db.execute("""
            UPDATE demo_missions
            SET status = 'FAILED',
                finished_at = ?,
                failure_reason = ?
            WHERE mission_id = ?
              AND status = 'IN_PROGRESS'
        """, (
            timestamp(),
            body.reason,
            mission_id
        ))

        row = db.execute(
            """
            SELECT * FROM demo_missions
            WHERE mission_id = ?
            """,
            (mission_id,)
        ).fetchone()

        if row is None:
            raise HTTPException(404, "Mission not found")

        if changed.rowcount != 1:
            raise HTTPException(
                409,
                f"Cannot fail mission in state {row['status']}"
            )

        return serialize(row)
