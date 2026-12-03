
import json
import re

from pathlib import Path
from fastapi import APIRouter, HTTPException

router = APIRouter(
    prefix="/api/spatial",
    tags=["FIRE SCOUT Spatial Model"]
)

BASE_DIR = Path(__file__).resolve().parents[2]

MAP_LATEST = BASE_DIR / "data" / "maps" / "latest.json"

SPATIAL_DIR = (
    BASE_DIR / "backend" / "demo_data" / "spatial"
)

VALID_MAP_ID = re.compile(r"^[a-zA-Z0-9_-]+$")


@router.get("/current")
def get_current_spatial_model():
    if not MAP_LATEST.is_file():
        return {
            "available": False,
            "status": "waiting_for_map"
        }

    try:
        map_info = json.loads(
            MAP_LATEST.read_text(encoding="utf-8")
        )

        map_id = map_info["map_id"]
        frame_id = map_info["frame_id"]

        if (
            not isinstance(map_id, str)
            or not VALID_MAP_ID.fullmatch(map_id)
        ):
            raise ValueError("Invalid map ID")

        spatial_file = SPATIAL_DIR / f"{map_id}.json"

        if not spatial_file.is_file():
            return {
                "available": False,
                "status": "spatial_model_not_configured",
                "map_id": map_id
            }

        model = json.loads(
            spatial_file.read_text(encoding="utf-8")
        )

        if (
            model.get("schema_version") != 1
            or model.get("map_id") != map_id
            or model.get("frame_id") != frame_id
            or model.get("is_simulated") is not True
        ):
            raise ValueError("Spatial model metadata mismatch")

        graph = model["graph"]
        nodes = graph["nodes"]
        edges = graph["edges"]

        node_ids = [node["id"] for node in nodes]
        edge_ids = [edge["id"] for edge in edges]

        if (
            len(node_ids) != len(set(node_ids))
            or len(edge_ids) != len(set(edge_ids))
        ):
            raise ValueError("Duplicate graph identifiers")

        known_nodes = set(node_ids)
        known_edges = set(edge_ids)

        for edge in edges:
            if (
                edge["source"] not in known_nodes
                or edge["target"] not in known_nodes
            ):
                raise ValueError("Edge references unknown node")

        for zone in model["zones"]:
            for edge_id in zone["related_edge_ids"]:
                if edge_id not in known_edges:
                    raise ValueError("Zone references unknown edge")

        for pose in model["observation_poses"]:
            if (
                pose["edge_id"] not in known_edges
                or pose["frame_id"] != frame_id
            ):
                raise ValueError("Invalid observation pose reference")

        return {
            "available": True,
            "status": "demo_spatial_ready",
            **model
        }

    except (
        OSError,
        ValueError,
        KeyError,
        TypeError,
        AttributeError
    ) as exc:
        raise HTTPException(
            status_code=503,
            detail=f"Spatial model configuration error: {exc}"
        )
