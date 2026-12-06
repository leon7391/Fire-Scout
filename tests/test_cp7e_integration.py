
import json
import unittest
from datetime import datetime, timezone
from urllib.request import Request, urlopen
from urllib.error import HTTPError

BASE = "http://127.0.0.1:8000"


def api(method, path, payload=None):
    body = (
        json.dumps(payload).encode("utf-8")
        if payload is not None else None
    )

    req = Request(
        BASE + path,
        data=body,
        method=method,
        headers=(
            {"Content-Type": "application/json"}
            if body is not None else {}
        )
    )

    try:
        with urlopen(req, timeout=10) as response:
            return response.status, json.load(response)

    except HTTPError as error:
        return error.code, json.loads(
            error.read().decode("utf-8")
        )


class TestFireScoutIntegration(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        code, spatial = api(
            "GET", "/api/spatial/current"
        )

        if (
            code != 200
            or spatial.get("available") is not True
            or spatial.get("map_id") != "demo_room"
            or spatial.get("is_simulated") is not True
        ):
            raise AssertionError(
                "Activate demo_room Spatial Model first"
            )

        if not any(
            zone["zone_id"] == "zone_demo_route"
            for zone in spatial["zones"]
        ):
            raise AssertionError(
                "CP7-C spatial extension is missing"
            )

        cls.spatial = spatial

    def evaluate(self, mode="evidence", scenario="D1"):
        code, result = api(
            "GET",
            f"/api/demo/routes/evaluate"
            f"?mode={mode}&scenario={scenario}"
        )

        self.assertEqual(code, 200, result)
        self.assertTrue(result["is_simulated"])

        return result

    def create_and_verify(self, edge_id, clearance):
        code, mission = api(
            "POST",
            "/api/demo/missions",
            {
                "zone_id": "zone_demo_route",
                "edge_id": edge_id,
                "robot_id": "robot01",
                "ttl_seconds": 900
            }
        )

        self.assertEqual(code, 201, mission)

        mission_id = mission["mission_id"]

        code, started = api(
            "POST",
            f"/api/demo/missions/{mission_id}/start"
        )

        self.assertEqual(code, 200, started)
        self.assertEqual(started["status"], "IN_PROGRESS")

        return self.verify(mission, clearance)

    def verify(self, mission, clearance):
        mission_id = mission["mission_id"]

        code, result = api(
            "POST",
            f"/api/demo/missions/{mission_id}/verify",
            {
                "mission_id": mission_id,
                "robot_id": mission["robot_id"],
                "edge_id": mission["edge_id"],
                "observation_pose_id":
                    mission["observation_pose_id"],
                "observed_at": datetime.now(
                    timezone.utc
                ).isoformat(),
                "clearance_m": clearance,
                "health": 0.96,
                "completeness": 0.95,
                "agreement": 0.90
            }
        )

        self.assertEqual(code, 200, result)
        self.assertEqual(
            result["mission"]["status"],
            "COMPLETED"
        )

        return result

    def test_01_scenarios(self):
        expected = {
            "D1": "A",
            "D2": "B",
            "D3": "B",
            "D4": None
        }

        for scenario, route in expected.items():
            with self.subTest(scenario=scenario):
                result = self.evaluate(
                    "scenario", scenario
                )
                self.assertEqual(
                    result["selected_route"], route
                )

    def test_02_end_to_end_revision(self):

        # Stage 1: establish DEMO OPEN baseline
        for edge in self.spatial["graph"]["edges"]:
            result = self.create_and_verify(
                edge["id"], 1.10
            )
            self.assertEqual(
                result["evidence"]["edge_state"],
                "OPEN"
            )

        result = self.evaluate()
        self.assertEqual(result["selected_route"], "A")

        # Stage 2: alert generates a mission
        code, incident_result = api(
            "POST",
            "/api/demo/incidents",
            {
                "node_id": "firescout_node_01",
                "alert_type": "temperature_anomaly"
            }
        )

        self.assertEqual(code, 201, incident_result)

        incident = incident_result["incident"]
        mission = incident_result["mission"]

        self.assertEqual(incident["zone_id"], "zone_01")
        self.assertEqual(
            incident["edge_id"], "edge_A1_A2"
        )
        self.assertEqual(mission["status"], "PENDING")
        self.assertTrue(mission["is_simulated"])

        # Stage 3: start the incident mission
        code, started = api(
            "POST",
            f"/api/demo/missions/{mission['mission_id']}/start"
        )

        self.assertEqual(code, 200, started)
        self.assertEqual(started["status"], "IN_PROGRESS")

        # Stage 4: BLOCKED evidence forces Route B
        verified = self.verify(mission, 0.40)

        self.assertEqual(
            verified["evidence"]["edge_state"],
            "BLOCKED"
        )

        self.assertTrue(
            verified["evidence"]["accepted"]
        )

        result = self.evaluate()
        self.assertEqual(result["selected_route"], "B")

        # Stage 5: insufficient evidence for A
        self.create_and_verify("edge_A1_A2", None)

        result = self.evaluate()
        self.assertEqual(
            result["edge_states"]["edge_A1_A2"],
            "UNKNOWN"
        )
        self.assertEqual(result["selected_route"], "B")

        # Stage 6: block Route B
        self.create_and_verify("edge_B1_B2", 0.40)

        result = self.evaluate()

        self.assertEqual(
            result["status"], "NO_VERIFIED_ROUTE"
        )
        self.assertIsNone(result["selected_route"])

        # Confirm incident and mission are linked
        code, history = api(
            "GET", "/api/demo/incidents"
        )

        self.assertEqual(code, 200, history)

        matches = [
            item for item in history["items"]
            if item["incident_id"] == incident["incident_id"]
        ]

        self.assertEqual(len(matches), 1)
        self.assertEqual(
            matches[0]["mission_id"],
            mission["mission_id"]
        )

    def test_03_invalid_node(self):
        code, response = api(
            "POST",
            "/api/demo/incidents",
            {
                "node_id": "unknown_test_node",
                "alert_type": "gas_anomaly"
            }
        )

        self.assertEqual(code, 422, response)


if __name__ == "__main__":
    unittest.main(verbosity=2)
