
import heapq
import sqlite3

from datetime import datetime, timezone
from math import hypot
from typing import Literal

from fastapi import APIRouter

from .spatial import get_current_spatial_model
from .demo_missions import database


router = APIRouter(
    prefix="/api/demo",
    tags=["FIRE SCOUT Demo Route Decision"]
)

EDGE_STATES = {
    "OPEN",
    "RESTRICTED",
    "BLOCKED",
    "UNKNOWN"
}

EVIDENCE_TTL_SECONDS = 300
MIN_CONFIDENCE = 0.80
RESTRICTED_PENALTY = 3.0


def scenario_states(spatial, scenario):
    """Generate explicitly simulated edge states."""

    states = {
        edge["id"]: "OPEN"
        for edge in spatial["graph"]["edges"]
    }

    if scenario == "D2":
        states["edge_A1_A2"] = "BLOCKED"

    elif scenario == "D3":
        states["edge_A1_A2"] = "UNKNOWN"

    elif scenario == "D4":
        states["edge_A1_A2"] = "BLOCKED"
        states["edge_B1_B2"] = "BLOCKED"

    return states


def evidence_states(spatial):
    """Read validated CP5 demo evidence from SQLite."""

    states = {
        edge["id"]: "UNKNOWN"
        for edge in spatial["graph"]["edges"]
    }

    with database() as db:
        exists = db.execute("""
            SELECT name FROM sqlite_master
            WHERE type = 'table'
              AND name = 'demo_evidence'
        """).fetchone()

        if exists is None:
            return states

        rows = db.execute("""
            SELECT
                e.edge_id,
                e.edge_state,
                e.accepted,
                e.confidence,
                e.observed_at,
                e.is_simulated,
                m.status AS mission_status,
                m.evidence_status
            FROM demo_evidence AS e
            JOIN demo_missions AS m
              ON m.mission_id = e.mission_id
            WHERE m.map_id = ?
            ORDER BY e.observed_at DESC,
                     e.received_at DESC,
                     e.rowid DESC
        """, (spatial["map_id"],)).fetchall()

    now = datetime.now(timezone.utc)
    inspected = set()

    for row in rows:
        edge_id = row["edge_id"]

        if edge_id not in states:
            continue

        # Only evaluate the most recent report per edge.
        if edge_id in inspected:
            continue

        inspected.add(edge_id)

        if (
            row["accepted"] != 1
            or row["is_simulated"] != 1
            or row["confidence"] < MIN_CONFIDENCE
            or row["mission_status"] != "COMPLETED"
            or row["evidence_status"] != "SIMULATED_ACCEPTED"
            or row["edge_state"] not in EDGE_STATES
        ):
            continue

        try:
            observed = datetime.fromisoformat(
                row["observed_at"].replace("Z", "+00:00")
            )

            if observed.tzinfo is None:
                continue

            age = (
                now - observed.astimezone(timezone.utc)
            ).total_seconds()

        except (ValueError, TypeError, AttributeError):
            continue

        if not 0 <= age <= EVIDENCE_TTL_SECONDS:
            continue

        states[edge_id] = row["edge_state"]

    return states


def decide_route(spatial, states, danger_edge_ids=None):
    """Calculate an admissible path on the demo graph."""

    blocked_by_danger = set(danger_edge_ids or ())

    nodes = {
        node["id"]: node
        for node in spatial["graph"]["nodes"]
    }

    adjacency = {
        node_id: []
        for node_id in nodes
    }

    for edge in spatial["graph"]["edges"]:
        # Slide 7 policy: OPEN edge may be admitted UNLESS its zone is in DANGER.
        if edge["id"] in blocked_by_danger:
            continue

        state = states.get(edge["id"], "UNKNOWN")

        # Never route through unknown or blocked edges.
        if state not in ("OPEN", "RESTRICTED"):
            continue

        a = edge["source"]
        b = edge["target"]

        distance = hypot(
            nodes[a]["u"] - nodes[b]["u"],
            nodes[a]["v"] - nodes[b]["v"]
        )

        cost = distance

        if state == "RESTRICTED":
            cost += RESTRICTED_PENALTY

        adjacency[a].append(
            (b, edge["id"], cost)
        )

        adjacency[b].append(
            (a, edge["id"], cost)
        )

    # (cost, node, node_path, edge_path)
    queue = [(0.0, "S", ["S"], [])]
    best = {"S": 0.0}

    while queue:
        cost, current, node_path, edge_path = (
            heapq.heappop(queue)
        )

        if cost > best.get(current, float("inf")):
            continue

        if current == "E":
            edge_lookup = {
                edge["id"]: edge
                for edge in spatial["graph"]["edges"]
            }

            route_ids = {
                edge_lookup[eid]["route_id"]
                for eid in edge_path
            }

            selected = (
                next(iter(route_ids))
                if len(route_ids) == 1
                else None
            )

            return {
                "status": "ROUTE_SELECTED",
                "selected_route": selected,
                "node_path": node_path,
                "edge_path": edge_path,
                "route_cost_demo": round(cost, 4)
            }

        for neighbor, edge_id, weight in sorted(
            adjacency[current]
        ):
            new_cost = cost + weight

            if new_cost < best.get(
                neighbor, float("inf")
            ):
                best[neighbor] = new_cost

                heapq.heappush(
                    queue,
                    (
                        new_cost,
                        neighbor,
                        node_path + [neighbor],
                        edge_path + [edge_id]
                    )
                )

    return {
        "status": "NO_VERIFIED_ROUTE",
        "selected_route": None,
        "node_path": [],
        "edge_path": [],
        "route_cost_demo": None
    }


@router.get("/routes/evaluate")
def evaluate_route(
    mode: Literal["scenario", "evidence"] = "scenario",
    scenario: Literal["D1", "D2", "D3", "D4"] = "D1"
):
    spatial = get_current_spatial_model()

    if not spatial.get("available"):
        return {
            "available": False,
            "status": "SPATIAL_MODEL_NOT_AVAILABLE"
        }

    if mode == "scenario":
        states = scenario_states(spatial, scenario)
    else:
        states = evidence_states(spatial)

    decision = decide_route(spatial, states)

    return {
        "available": True,
        "is_simulated": True,
        "map_id": spatial["map_id"],
        "mode": mode,
        "scenario": scenario if mode == "scenario" else None,
        "edge_states": states,
        **decision,
        "disclaimer": (
            "Research simulation only. "
            "Not approved for real evacuation."
        )
    }
