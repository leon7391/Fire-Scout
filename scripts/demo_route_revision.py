
import json
import sys

from datetime import datetime, timezone
from urllib.request import Request, urlopen
from urllib.error import HTTPError

BASE = "http://127.0.0.1:8000"


def api(method, path, payload=None):
    data = (
        json.dumps(payload).encode("utf-8")
        if payload is not None else None
    )

    request = Request(
        BASE + path,
        data=data,
        method=method,
        headers=(
            {"Content-Type": "application/json"}
            if payload is not None else {}
        )
    )

    try:
        with urlopen(request, timeout=10) as response:
            return json.load(response)
    except HTTPError as exc:
        detail = exc.read().decode("utf-8")
        raise RuntimeError(
            f"HTTP {exc.code}: {detail}"
        ) from exc


spatial = api("GET", "/api/spatial/current")

assert spatial["available"] is True
assert spatial["map_id"] == "demo_room"
assert spatial["is_simulated"] is True

pose_by_edge = {
    pose["edge_id"]: pose["id"]
    for pose in spatial["observation_poses"]
}


def inspect_edge(edge_id, clearance):
    mission = api(
        "POST",
        "/api/demo/missions",
        {
            "zone_id": "zone_demo_route",
            "edge_id": edge_id,
            "robot_id": "robot01",
            "ttl_seconds": 600
        }
    )

    mission_id = mission["mission_id"]

    api(
        "POST",
        f"/api/demo/missions/{mission_id}/start"
    )

    result = api(
        "POST",
        f"/api/demo/missions/{mission_id}/verify",
        {
            "mission_id": mission_id,
            "robot_id": "robot01",
            "edge_id": edge_id,
            "observation_pose_id": pose_by_edge[edge_id],
            "observed_at": datetime.now(
                timezone.utc
            ).isoformat(),
            "clearance_m": clearance,
            "health": 0.96,
            "completeness": 0.95,
            "agreement": 0.90
        }
    )

    evidence = result["evidence"]

    print(
        f"  {edge_id}: {evidence['edge_state']} "
        f"(confidence={evidence['confidence']:.2f})"
    )


def evaluate(title, expected):
    result = api(
        "GET",
        "/api/demo/routes/evaluate?mode=evidence"
    )

    selected = result["selected_route"]
    decision = selected or "NO VERIFIED ROUTE"

    print(f"\n{title}")
    print("Decision:", decision)
    print("Path:", result["node_path"])

    assert selected == expected, (
        f"Expected {expected}, got {selected}"
    )

    print("PASS")
    return result


def pause():
    input("\nView Dashboard, then press Enter...")


print("FIRE SCOUT — ROUTE REVISION DEMO")
print("SIMULATION ONLY\n")

print("Stage 1 — Verify all edges as OPEN")

for edge in spatial["graph"]["edges"]:
    inspect_edge(edge["id"], 1.10)

evaluate("D1 — All edges OPEN", "A")

if "--reset-open" in sys.argv:
    print("\nBaseline OPEN restored.")
    sys.exit(0)

pause()

print("\nStage 2 — Block A1-A2")
inspect_edge("edge_A1_A2", 0.40)
evaluate("D2 — Route A blocked", "B")

pause()

print("\nStage 3 — Insufficient evidence for A1-A2")
inspect_edge("edge_A1_A2", None)
evaluate("D3 — Route A unknown", "B")

pause()

print("\nStage 4 — Block B1-B2")
inspect_edge("edge_B1_B2", 0.40)
evaluate("D4 — No verified route", None)

print("\nCP7-C ROUTE REVISION: PASSED")
