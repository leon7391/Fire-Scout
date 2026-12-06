
import json
from datetime import datetime, timedelta, timezone
from urllib.request import Request, urlopen
from urllib.error import HTTPError

BASE = "http://127.0.0.1:8000"


def api(method, path, payload=None):
    body = None if payload is None else json.dumps(payload).encode()

    request = Request(
        BASE + path,
        data=body,
        method=method,
        headers={"Content-Type": "application/json"}
    )

    try:
        with urlopen(request, timeout=10) as response:
            return response.status, json.load(response)
    except HTTPError as error:
        return error.code, json.load(error)


def new_mission():
    status, data = api("POST", "/api/demo/missions", {
        "zone_id": "zone_01",
        "edge_id": "edge_A1_A2",
        "robot_id": "robot01",
        "ttl_seconds": 600
    })

    assert status == 201, (status, data)

    mid = data["mission_id"]

    status, result = api(
        "POST", f"/api/demo/missions/{mid}/start"
    )

    assert status == 200, (status, result)
    assert result["status"] == "IN_PROGRESS"

    return mid


def verify(mid, clearance, health=0.96, observed_at=None,
           edge_id="edge_A1_A2"):
    if observed_at is None:
        observed_at = datetime.now(timezone.utc)

    return api(
        "POST",
        f"/api/demo/missions/{mid}/verify",
        {
            "mission_id": mid,
            "robot_id": "robot01",
            "edge_id": edge_id,
            "observation_pose_id": "obs_A1_A2",
            "observed_at": observed_at.isoformat(),
            "clearance_m": clearance,
            "health": health,
            "completeness": 0.95,
            "agreement": 0.90
        }
    )


status, spatial = api("GET", "/api/spatial/current")

assert status == 200
assert spatial["available"] is True
assert spatial["map_id"] == "demo_room"
assert spatial["is_simulated"] is True

cases = [
    ("EV1", 1.10, 0.96, "OPEN", True),
    ("EV2", 0.75, 0.96, "RESTRICTED", True),
    ("EV3", 0.40, 0.96, "BLOCKED", True),
    ("EV4", 1.10, 0.40, "UNKNOWN", False),
    ("EV5", None, 0.96, "UNKNOWN", False),
]

first_mid = None

for name, clearance, health, expected, accepted in cases:
    mid = new_mission()
    if first_mid is None:
        first_mid = mid

    code, result = verify(mid, clearance, health)

    assert code == 200, (name, code, result)
    evidence = result["evidence"]

    assert evidence["edge_state"] == expected
    assert evidence["accepted"] is accepted
    assert result["mission"]["status"] == "COMPLETED"

    print(f"PASS {name}: {expected}")


mid = new_mission()
code, result = verify(mid, 1.10, edge_id="wrong_edge")
assert code == 422, (code, result)
print("PASS EV6: Wrong Edge ID rejected")


mid = new_mission()
old_time = datetime.now(timezone.utc) - timedelta(seconds=60)
code, result = verify(mid, 1.10, observed_at=old_time)
assert code == 422, (code, result)
print("PASS EV7: Stale evidence rejected")


code, result = verify(first_mid, 1.10)
assert code == 409, (code, result)
print("PASS EV8: Completed mission rejected")

print("\nCP5 EVIDENCE VALIDATION: 8/8 PASSED")
