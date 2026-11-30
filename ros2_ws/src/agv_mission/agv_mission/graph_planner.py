"""Modul perencana rute graf topologi (heading-aware Dijkstra) untuk AGV."""

from dataclasses import dataclass
import heapq
from typing import Dict, List, Optional, Tuple
import yaml

HEADING_TO_IDX = {"N": 0, "E": 1, "S": 2, "W": 3}
TURN_PENALTY = {
    "straight": 0.0,
    "left": 0.3,
    "right": 0.3,
    "u_turn": 2.0,
}


def compute_turn_action(current_heading: str, next_heading: str) -> str:
    """Hitung aksi manuver dari arah kompas saat ini ke arah keluar berikutnya."""
    cur = HEADING_TO_IDX[current_heading.strip().upper()]
    nxt = HEADING_TO_IDX[next_heading.strip().upper()]
    diff = (nxt - cur) % 4
    if diff == 0:
        return "straight"
    if diff == 1:
        return "right"
    if diff == 2:
        return "u_turn"
    return "left"


@dataclass
class PlannedRoute:
    """Hasil perencanaan rute topologi dari posisi dan arah robot saat ini."""

    departure_action: str
    departure_heading: str
    route_ids: List[int]
    route_actions: List[str]
    route_headings: List[str]


class TrackGraphPlanner:
    """Perencana rute berbasis graf topologi berarah dan arah hadap robot."""

    def __init__(self, graph_dict: Dict[int, Dict[int, dict]]):
        self.graph: Dict[int, Dict[int, dict]] = {
            int(u): {int(v): dict(info or {}) for v, info in neighbors.items()}
            for u, neighbors in (graph_dict or {}).items()
        }

    @classmethod
    def from_yaml(cls, yaml_path: str) -> "TrackGraphPlanner":
        """Muat definisi graf dari file YAML (key root: track_graph)."""
        with open(yaml_path, "r", encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        graph_dict = data.get("track_graph", data)
        return cls(graph_dict)

    def has_node(self, node_id: int) -> bool:
        return int(node_id) in self.graph

    def plan_path(
        self, start_id: int, goal_id: int, start_heading: str = "N"
    ) -> Optional[PlannedRoute]:
        """Cari rute terpendek dengan biaya belok minimal dari (start_id, start_heading) ke goal_id."""
        start_id = int(start_id)
        goal_id = int(goal_id)
        start_heading = start_heading.strip().upper()

        if start_id == goal_id:
            return PlannedRoute(
                departure_action="straight",
                departure_heading=start_heading,
                route_ids=[],
                route_actions=[],
                route_headings=[],
            )

        if start_id not in self.graph or goal_id not in self.graph:
            return None

        if start_heading not in HEADING_TO_IDX:
            raise ValueError(f"Heading awal tidak valid: {start_heading}")

        # Dijkstra pada state (node_id, heading)
        counter = 0
        pq: List[Tuple[float, int, int, str, List[Tuple[int, str, str, str]]]] = [
            (0.0, counter, start_id, start_heading, [])
        ]
        best_cost: Dict[Tuple[int, str], float] = {(start_id, start_heading): 0.0}

        while pq:
            cost, _, u, h_in, steps = heapq.heappop(pq)
            if cost > best_cost.get((u, h_in), float("inf")):
                continue

            if u == goal_id:
                return self._build_plan(steps)

            for v, edge in self.graph.get(u, {}).items():
                out_h = str(edge.get("heading", h_in)).strip().upper()
                arr_h = str(edge.get("arrival_heading", out_h)).strip().upper()
                if "action" in edge and "heading" not in edge:
                    action = str(edge["action"]).strip().lower()
                else:
                    action = compute_turn_action(h_in, out_h)

                dist = float(edge.get("distance_m", 1.0))
                new_cost = cost + dist + TURN_PENALTY.get(action, 0.5)
                state = (v, arr_h)

                if new_cost < best_cost.get(state, float("inf")):
                    best_cost[state] = new_cost
                    counter += 1
                    new_steps = steps + [(v, action, out_h, arr_h)]
                    heapq.heappush(pq, (new_cost, counter, v, arr_h, new_steps))

        return None

    @staticmethod
    def _build_plan(steps: List[Tuple[int, str, str, str]]) -> PlannedRoute:
        """Konversi daftar transisi edge menjadi aksi keberangkatan & aksi tiap checkpoint."""
        departure_action = steps[0][1]
        departure_heading = steps[0][2]
        route_ids = [step[0] for step in steps]
        route_actions: List[str] = []
        route_headings: List[str] = []

        for idx in range(len(steps)):
            if idx == len(steps) - 1:
                route_actions.append("stop")
                route_headings.append(steps[idx][3])
            else:
                route_actions.append(steps[idx + 1][1])
                route_headings.append(steps[idx + 1][2])

        return PlannedRoute(
            departure_action=departure_action,
            departure_heading=departure_heading,
            route_ids=route_ids,
            route_actions=route_actions,
            route_headings=route_headings,
        )
