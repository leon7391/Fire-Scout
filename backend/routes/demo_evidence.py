
import sqlite3
import uuid

from datetime import datetime, timedelta, timezone

from fastapi import APIRouter, HTTPException, Request
from pydantic import BaseModel, Field

from .demo_missions import (
    database,
    expire_missions,
    require_demo_write,
    serialize,
    timestamp,
    utcnow,
)
from .spatial import get_current_spatial_model


router = APIRouter(
    prefix="/api/demo",
    tags=["FIRE SCOUT Demo Evidence"]
)

MAX_EVIDENCE_AGE = 30
MIN_CONFIDENCE = 0.80

# DEMO thresholds only; NOT human safety standards.
BLOCKED_BELOW_M = 0.60
OPEN_FROM_M = 0.90


class EvidenceInput(BaseModel):
    mission_id: str
    robot_id: str
    edge_id: str
    observation_pose_id: str
    observed_at: datetime

    clearance_m: float | None = Field(
        default=None, ge=0, le=10
    )

    health: float = Field(ge=0, le=1)
    completeness: float = Field(ge=0, le=1)
    agreement: float = Field(ge=0, le=1)


def initialize_evidence_table(db):
    db.execute("""
        CREATE TABLE IF NOT EXISTS demo_evidence (
            evidence_id TEXT PRIMARY KEY,
            mission_id TEXT NOT NULL UNIQUE,
            robot_id TEXT NOT NULL,
            edge_id TEXT NOT NULL,
            observation_pose_id TEXT NOT NULL,
            observed_at TEXT NOT NULL,
            received_at TEXT NOT NULL,
            clearance_m REAL,
            health REAL NOT NULL,
            freshness REAL NOT NULL,
            completeness REAL NOT NULL,
            agreement REAL NOT NULL,
            confidence REAL NOT NULL,
            edge_state TEXT NOT NULL,
            accepted INTEGER NOT NULL,
            is_simulated INTEGER NOT NULL
        )
    """)


def classify_edge(clearance_m, confidence):
    if clearance_m is None:
        return "UNKNOWN"

    if confidence < MIN_CONFIDENCE:
        return "UNKNOWN"

    if clearance_m < BLOCKED_BELOW_M:
        return "BLOCKED"

    if clearance_m < OPEN_FROM_M:
        return "RESTRICTED"

    return "OPEN"


@router.post("/missions/{mission_id}/verify")
def verify_evidence(
    mission_id: str,
    body: EvidenceInput,
    request: Request
):
    require_demo_write(request)

    if body.mission_id != mission_id:
        raise HTTPException(
            status_code=422,
            detail="Mission ID mismatch"
        )

    now = utcnow()

    if (
        body.observed_at.tzinfo is None
        or body.observed_at.utcoffset() is None
    ):
        raise HTTPException(
            status_code=422,
            detail="Timestamp must include timezone"
        )

    observed = body.observed_at.astimezone(timezone.utc)
    age_seconds = (now - observed).total_seconds()

    if age_seconds < -5:
        raise HTTPException(
            status_code=422,
            detail="Observation timestamp is in the future"
        )

    if age_seconds > MAX_EVIDENCE_AGE:
        raise HTTPException(
            status_code=422,
            detail="Evidence is stale"
        )

    spatial = get_current_spatial_model()

    with database() as db:
        initialize_evidence_table(db)
        expire_missions(db)

        mission = db.execute("""
            SELECT * FROM demo_missions
            WHERE mission_id = ?
        """, (mission_id,)).fetchone()

        if mission is None:
            raise HTTPException(404, "Mission not found")

        if mission["status"] != "IN_PROGRESS":
            raise HTTPException(
                409,
                "Mission is not IN_PROGRESS"
            )

        if (
            spatial.get("available") is not True
            or spatial.get("is_simulated") is not True
            or spatial.get("map_id") != mission["map_id"]
        ):
            raise HTTPException(
                409,
                "Active demo spatial model mismatch"
            )

        if (
            body.robot_id != mission["robot_id"]
            or body.edge_id != mission["edge_id"]
            or body.observation_pose_id
                != mission["observation_pose_id"]
        ):
            raise HTTPException(
                422,
                "Evidence does not match mission"
            )

        started = datetime.fromisoformat(
            mission["started_at"]
        )
        expires = datetime.fromisoformat(
            mission["expires_at"]
        )

        if observed < started or observed > expires:
            raise HTTPException(
                422,
                "Observation outside mission time window"
            )

        # Freshness is evaluated by the server.
        freshness = 1.0

        confidence = min(
            body.health,
            freshness,
            body.completeness,
            body.agreement
        )

        edge_state = classify_edge(
            body.clearance_m,
            confidence
        )

        accepted = edge_state != "UNKNOWN"

        evidence_status = (
            "SIMULATED_ACCEPTED"
            if accepted
            else "SIMULATED_INSUFFICIENT"
        )

        evidence_id = (
            "demo_ev_" + uuid.uuid4().hex[:12]
        )

        changed = db.execute("""
            UPDATE demo_missions
            SET status = 'COMPLETED',
                finished_at = ?,
                evidence_status = ?
            WHERE mission_id = ?
              AND status = 'IN_PROGRESS'
        """, (
            timestamp(),
            evidence_status,
            mission_id
        ))

        if changed.rowcount != 1:
            raise HTTPException(
                409,
                "Mission state changed"
            )

        db.execute("""
            INSERT INTO demo_evidence (
                evidence_id,
                mission_id,
                robot_id,
                edge_id,
                observation_pose_id,
                observed_at,
                received_at,
                clearance_m,
                health,
                freshness,
                completeness,
                agreement,
                confidence,
                edge_state,
                accepted,
                is_simulated
            )
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)
        """, (
            evidence_id,
            mission_id,
            body.robot_id,
            body.edge_id,
            body.observation_pose_id,
            timestamp(observed),
            timestamp(),
            body.clearance_m,
            body.health,
            freshness,
            body.completeness,
            body.agreement,
            confidence,
            edge_state,
            int(accepted),
            1
        ))

        updated = db.execute("""
            SELECT * FROM demo_missions
            WHERE mission_id = ?
        """, (mission_id,)).fetchone()

        return {
            "mission": serialize(updated),
            "evidence": {
                "evidence_id": evidence_id,
                "edge_state": edge_state,
                "confidence": confidence,
                "accepted": accepted,
                "is_simulated": True
            },
            "message": (
                "Simulated evidence recorded"
            )
        }


@router.get("/missions/{mission_id}/evidence")
def get_evidence(mission_id: str):
    with database() as db:
        initialize_evidence_table(db)

        row = db.execute("""
            SELECT * FROM demo_evidence
            WHERE mission_id = ?
        """, (mission_id,)).fetchone()

        if row is None:
            raise HTTPException(
                404,
                "No evidence found"
            )

        result = dict(row)
        result["accepted"] = bool(result["accepted"])
        result["is_simulated"] = bool(
            result["is_simulated"]
        )

        return result
