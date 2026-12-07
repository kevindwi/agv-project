"""Pengelola urutan rute ArUco, debouncing konfirmasi N-frame, latch visited IDs, & centering."""

import time
from typing import List, Optional, Set, Tuple

VALID_ACTIONS = ("straight", "left", "right", "u_turn", "stop")


class RouteManager:
    def __init__(
        self,
        route_ids: List[int],
        route_actions: List[str],
        confirm_frames: int = 3,
        detection_timeout_sec: float = 1.5,
        trigger_distance_m: float = 0.70,
        slow_distance_m: float = 2.00,
        center_tolerance_m: float = 0.05,
    ):
        self._validate(route_ids, route_actions)
        self.route = [int(i) for i in route_ids]
        self.actions = [str(a).strip().lower() for a in route_actions]
        self.confirm_frames = max(1, confirm_frames)
        self.detection_timeout = max(0.05, detection_timeout_sec)
        self.trigger_distance = trigger_distance_m
        self.slow_distance = slow_distance_m
        self.center_tolerance = center_tolerance_m

        self.route_idx = 0
        self.visited_ids: Set[int] = set()
        self.candidate_id: Optional[int] = None
        self.candidate_count = 0
        self.candidate_last_seen = 0.0

    @staticmethod
    def _validate(route_ids: List[int], route_actions: List[str]):
        if len(route_ids) != len(route_actions):
            raise ValueError(
                f"route_actions ({len(route_actions)}) != route_ids ({len(route_ids)})"
            )
        for idx, act in enumerate(route_actions):
            act_clean = str(act).strip().lower()
            if act_clean not in VALID_ACTIONS:
                raise ValueError(f"Aksi {act_clean} pada index {idx} tidak valid.")

    @property
    def current_waypoint(self) -> int:
        if self.is_completed or not self.route:
            return -1
        return self.route[self.route_idx]

    @property
    def current_action(self) -> str:
        if self.is_completed or not self.route:
            return "stop"
        return self.actions[self.route_idx]

    @property
    def is_completed(self) -> bool:
        return self.route_idx >= len(self.route)

    def advance(self) -> bool:
        self.route_idx += 1
        self.reset_candidate()
        return not self.is_completed

    def set_dynamic_route(self, route_ids: List[int], route_actions: List[str]):
        self._validate(route_ids, route_actions)
        self.route = [int(i) for i in route_ids]
        self.actions = [str(a).strip().lower() for a in route_actions]
        self.route_idx = 0
        self.visited_ids.clear()
        self.reset_candidate()

    def clear_route(self):
        self.route = []
        self.actions = []
        self.route_idx = 0
        self.visited_ids.clear()
        self.reset_candidate()

    def reset_candidate(self):
        self.candidate_id = None
        self.candidate_count = 0

    def check_timeout(self, now: float):
        if (
            self.candidate_id is not None
            and (now - self.candidate_last_seen) > self.detection_timeout
        ):
            self.reset_candidate()

    def process_detection(
        self,
        marker_id: int,
        distance_m: float,
        offset_x: Optional[float] = None,
        now: Optional[float] = None,
    ) -> Tuple[str, Optional[str]]:
        if self.is_completed:
            return "IGNORED", None
        if marker_id in self.visited_ids or marker_id != self.current_waypoint:
            return "IGNORED", None
        if distance_m <= 0.05:
            return "IGNORED", None

        ts = time.monotonic() if now is None else now
        if (
            marker_id == self.candidate_id
            and (ts - self.candidate_last_seen) <= self.detection_timeout
        ):
            self.candidate_count += 1
        else:
            self.candidate_id = marker_id
            self.candidate_count = 1
        self.candidate_last_seen = ts

        if self.candidate_count < self.confirm_frames:
            return "IGNORED", None

        if offset_x is not None and abs(offset_x) > self.center_tolerance:
            return "NEED_CENTERING", None

        if distance_m <= self.trigger_distance:
            self.visited_ids.add(marker_id)
            self.reset_candidate()
            action = (
                "stop"
                if self.route_idx == len(self.route) - 1
                else self.current_action
            )
            return "TRIGGER", action

        if distance_m <= self.slow_distance:
            return "SLOW", None
        return "IGNORED", None
