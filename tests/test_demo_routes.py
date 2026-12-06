
import json
import unittest

from pathlib import Path

from backend.routes.demo_routes import (
    scenario_states,
    decide_route
)


BASE_DIR = Path(__file__).resolve().parents[1]

SPATIAL_FILE = (
    BASE_DIR
    / "backend"
    / "demo_data"
    / "spatial"
    / "demo_room.json"
)


class TestDemoRoutes(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.spatial = json.loads(
            SPATIAL_FILE.read_text(encoding="utf-8")
        )

    def evaluate(self, scenario):
        states = scenario_states(
            self.spatial, scenario
        )

        return decide_route(
            self.spatial, states
        )

    def test_D1_open(self):
        result = self.evaluate("D1")

        self.assertEqual(
            result["selected_route"], "A"
        )

    def test_D2_blocked(self):
        result = self.evaluate("D2")

        self.assertEqual(
            result["selected_route"], "B"
        )

    def test_D3_unknown(self):
        result = self.evaluate("D3")

        self.assertEqual(
            result["selected_route"], "B"
        )

    def test_D4_no_route(self):
        result = self.evaluate("D4")

        self.assertEqual(
            result["status"], "NO_VERIFIED_ROUTE"
        )

        self.assertIsNone(
            result["selected_route"]
        )

    def test_restricted_penalty(self):
        states = scenario_states(
            self.spatial, "D1"
        )

        states["edge_A1_A2"] = "RESTRICTED"

        result = decide_route(
            self.spatial, states
        )

        self.assertEqual(
            result["selected_route"], "B"
        )

    def test_all_unknown(self):
        states = {
            edge["id"]: "UNKNOWN"
            for edge in self.spatial["graph"]["edges"]
        }

        result = decide_route(
            self.spatial, states
        )

        self.assertEqual(
            result["status"], "NO_VERIFIED_ROUTE"
        )


if __name__ == "__main__":
    unittest.main()
