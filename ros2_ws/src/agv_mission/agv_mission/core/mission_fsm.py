"""Finite State Machine misi murni Python (zero rclpy) berbasis MotionOrder & command_id."""

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

from agv_mission.core.graph_planner import TrackGraphPlanner
from agv_mission.core.route_manager import RouteManager

# Kode perintah selaras dengan agv_interfaces/msg/MotionCommand
CMD_STOP = 0
CMD_FOLLOW_LINE = 1
CMD_FOLLOW_SLOW = 2
CMD_CREEP_LINE = 3
CMD_TURN_LEFT = 4
CMD_TURN_RIGHT = 5
CMD_U_TURN = 6

# Kode status selaras dengan agv_interfaces/msg/MotionStatus
STATUS_COMPLETED = 7
STATUS_FAILED = 8
STATUS_LINE_LOST = 9

ACTION_TO_TURN_CMD = {
    "left": CMD_TURN_LEFT,
    "right": CMD_TURN_RIGHT,
    "u_turn": CMD_U_TURN,
}


@dataclass(frozen=True)
class MissionConfig:
    topological_mode: bool = True
    initial_checkpoint: int = 1
    initial_heading: str = "S"
    creep_distance_m: float = 0.66
    use_dynamic_creep: bool = True
    camera_offset_m: float = 0.45
    camera_pitch_deg: float = 65.0
    transit_hold_sec: float = 0.8
    fail_on_line_lost: bool = False
    slow_down_on_approach: bool = False
    creep_with_slow_speed: bool = False


@dataclass(frozen=True)
class MotionOrder:
    command_id: int
    command: int
    target_distance_m: float = 0.0
    use_slow_speed: bool = False


class MissionFSM:
    """State machine rute AGV dengan pelacakan command_id agar bebas race condition."""

    def __init__(
        self,
        cfg: MissionConfig,
        route_mgr: RouteManager,
        planner: Optional[TrackGraphPlanner] = None,
    ):
        self.cfg = cfg
        self.route_mgr = route_mgr
        self.planner = planner

        self.current_checkpoint = int(cfg.initial_checkpoint)
        self.current_heading = cfg.initial_heading.strip().upper()
        self.planned_headings: List[str] = []
        self.turning_on_departure = False

        self.state = (
            "IDLE"
            if cfg.topological_mode
            else ("NAVIGATING" if route_mgr.route else "IDLE")
        )
        self.transit_resume_at: Optional[float] = None
        self.pending_creep_action: Optional[str] = None
        self.pending_creep_marker_id: Optional[int] = None

        self._next_cmd_id = 1
        self.active_cmd_id = 0

    def _issue(
        self, command: int, target_distance_m: float = 0.0, use_slow_speed: bool = False
    ) -> MotionOrder:
        cmd_id = self._next_cmd_id
        self._next_cmd_id += 1
        self.active_cmd_id = cmd_id
        return MotionOrder(
            command_id=cmd_id,
            command=command,
            target_distance_m=target_distance_m,
            use_slow_speed=use_slow_speed,
        )

    @property
    def active_waypoint(self) -> int:
        if self.state in ("ARRIVED", "ERROR", "IDLE"):
            return self.current_checkpoint if self.cfg.topological_mode else -1
        return self.route_mgr.current_waypoint

    def startup_order(self) -> MotionOrder:
        if self.state == "NAVIGATING":
            return self._issue(CMD_FOLLOW_LINE)
        return self._issue(CMD_STOP)

    def request_goal(self, target_id: int) -> Tuple[Optional[MotionOrder], str]:
        if not self.cfg.topological_mode or self.planner is None:
            return None, "Perintah goal diabaikan (topological_mode=false)."
        if self.state not in ("IDLE", "ARRIVED", "ERROR"):
            return None, f"Robot sedang sibuk (state={self.state}); target CP {target_id} diabaikan."

        target_id = int(target_id)
        if target_id == self.current_checkpoint:
            return None, f"Robot sudah berada di CP {target_id}."

        plan = self.planner.plan_path(
            self.current_checkpoint, target_id, self.current_heading
        )
        if plan is None or not plan.route_ids:
            return (
                None,
                f"Jalur dari CP {self.current_checkpoint} ({self.current_heading}) ke CP {target_id} tidak ditemukan.",
            )

        self.route_mgr.set_dynamic_route(plan.route_ids, plan.route_actions)
        self.planned_headings = list(plan.route_headings)
        self.current_heading = plan.departure_heading
        self.transit_resume_at = None
        self.pending_creep_action = None
        self.pending_creep_marker_id = None

        if plan.departure_action in ACTION_TO_TURN_CMD:
            self.turning_on_departure = True
            self.state = "TURNING"
            return (
                self._issue(ACTION_TO_TURN_CMD[plan.departure_action]),
                f"Target CP {target_id}: belok awal {plan.departure_action}, rute={plan.route_ids}",
            )

        self.turning_on_departure = False
        self.state = "NAVIGATING"
        return (
            self._issue(CMD_FOLLOW_LINE),
            f"Target CP {target_id}: berangkat lurus, rute={plan.route_ids}",
        )

    def abort(self) -> Tuple[MotionOrder, str]:
        self.route_mgr.clear_route()
        self.planned_headings = []
        self.transit_resume_at = None
        self.pending_creep_action = None
        self.pending_creep_marker_id = None
        self.turning_on_departure = False
        self.state = "IDLE"
        return self._issue(CMD_STOP), "Misi dibatalkan (ABORT) -> IDLE."

    def on_marker(
        self,
        marker_id: int,
        distance_m: float,
        lateral_offset_m: float,
        pose_valid: bool,
        now: float,
    ) -> Tuple[Optional[MotionOrder], Optional[str]]:
        if self.state in ("ARRIVED", "ERROR", "IDLE", "CREEPING", "TURNING"):
            return None, None
        if self.route_mgr.is_completed:
            return self._arrive()

        offset_x = lateral_offset_m if pose_valid else None
        event, action = self.route_mgr.process_detection(
            marker_id, distance_m, offset_x=offset_x, now=now
        )

        if event == "NEED_CENTERING":
            return None, None

        if event == "SLOW":
            if self.cfg.slow_down_on_approach and self.state == "NAVIGATING":
                self.state = "APPROACHING"
                cmd = CMD_FOLLOW_SLOW if self.cfg.creep_with_slow_speed else CMD_FOLLOW_LINE
                return self._issue(cmd), f"CP {marker_id} terdeteksi ({distance_m:.2f} m) -> APPROACHING"
            return None, None

        if event == "TRIGGER" and action is not None:
            if self.cfg.use_dynamic_creep and distance_m > 0.0:
                floor_dist = distance_m * math.cos(math.radians(self.cfg.camera_pitch_deg))
                target_creep = max(0.0, floor_dist + self.cfg.camera_offset_m)
            else:
                target_creep = self.cfg.creep_distance_m

            if target_creep > 0.0:
                self.state = "CREEPING"
                self.pending_creep_action = action
                self.pending_creep_marker_id = marker_id
                return (
                    self._issue(
                        CMD_CREEP_LINE,
                        target_distance_m=target_creep,
                        use_slow_speed=self.cfg.creep_with_slow_speed,
                    ),
                    f"CP {marker_id} terpicu ({distance_m:.2f} m) -> CREEP {target_creep:.2f} m sebelum '{action}'",
                )
            return self._execute_checkpoint_action(marker_id, action, now)

        return None, None

    def on_motion_status(
        self, command_id: int, state_code: int, detail: str, now: float
    ) -> Tuple[Optional[MotionOrder], Optional[str]]:
        if command_id != self.active_cmd_id:
            return None, None

        if self.state == "CREEPING" and state_code == STATUS_COMPLETED:
            action = self.pending_creep_action or "stop"
            marker_id = (
                self.pending_creep_marker_id
                if self.pending_creep_marker_id is not None
                else self.current_checkpoint
            )
            self.pending_creep_action = None
            self.pending_creep_marker_id = None
            return self._execute_checkpoint_action(marker_id, action, now)

        if self.state == "TURNING":
            if state_code == STATUS_COMPLETED:
                if self.turning_on_departure:
                    self.turning_on_departure = False
                    self.state = "NAVIGATING"
                    return (
                        self._issue(CMD_FOLLOW_LINE),
                        f"Belok awal selesai -> menuju CP {self.route_mgr.current_waypoint}",
                    )
                return self._advance_route()
            if state_code == STATUS_FAILED:
                self.turning_on_departure = False
                return self._fail(detail or "Manuver belok gagal")

        if (
            state_code == STATUS_LINE_LOST
            and self.cfg.fail_on_line_lost
            and self.state in ("NAVIGATING", "APPROACHING", "TRANSIT", "CREEPING")
        ):
            return self._fail("Garis hilang saat mengikuti lintasan")

        return None, None

    def tick(self, now: float) -> Tuple[Optional[MotionOrder], Optional[str]]:
        self.route_mgr.check_timeout(now)
        if self.transit_resume_at is not None and now >= self.transit_resume_at:
            self.transit_resume_at = None
            return self._advance_route()
        return None, None

    def _execute_checkpoint_action(
        self, marker_id: int, action: str, now: float
    ) -> Tuple[MotionOrder, str]:
        self.current_checkpoint = int(marker_id)
        if self.planned_headings and self.route_mgr.route_idx < len(self.planned_headings):
            self.current_heading = self.planned_headings[self.route_mgr.route_idx]

        if action == "stop":
            return self._arrive()

        if action in ACTION_TO_TURN_CMD:
            self.turning_on_departure = False
            self.state = "TURNING"
            return (
                self._issue(ACTION_TO_TURN_CMD[action]),
                f"CP {marker_id} tercapai (arah '{self.current_heading}') -> belok {action}",
            )

        if self.cfg.transit_hold_sec > 0.0:
            self.state = "TRANSIT"
            self.transit_resume_at = now + self.cfg.transit_hold_sec
            return (
                self._issue(CMD_FOLLOW_SLOW),
                f"CP {marker_id} tercapai -> TRANSIT {self.cfg.transit_hold_sec:.1f}s",
            )
        return self._advance_route()

    def _advance_route(self) -> Tuple[MotionOrder, str]:
        has_next = self.route_mgr.advance()
        self.transit_resume_at = None
        if not has_next:
            return self._arrive()
        self.state = "NAVIGATING"
        return (
            self._issue(CMD_FOLLOW_LINE),
            f"Lanjut ke CP {self.route_mgr.current_waypoint} ({self.route_mgr.current_action})",
        )

    def _arrive(self) -> Tuple[MotionOrder, str]:
        self.state = "IDLE" if self.cfg.topological_mode else "ARRIVED"
        self.transit_resume_at = None
        self.pending_creep_action = None
        self.turning_on_departure = False
        return (
            self._issue(CMD_STOP),
            f"Tiba di CP {self.current_checkpoint} (arah '{self.current_heading}') -> {self.state}",
        )

    def _fail(self, reason: str) -> Tuple[MotionOrder, str]:
        self.state = "ERROR"
        self.transit_resume_at = None
        self.pending_creep_action = None
        return self._issue(CMD_STOP), f"ERROR: {reason}"
