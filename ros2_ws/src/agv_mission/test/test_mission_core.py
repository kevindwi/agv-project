"""Unit tests untuk TrackGraphPlanner, RouteManager, dan MissionFSM (tanpa ROS 2)."""

from agv_mission.core.graph_planner import TrackGraphPlanner
from agv_mission.core.mission_fsm import (
    CMD_CREEP_LINE,
    CMD_FOLLOW_LINE,
    CMD_STOP,
    CMD_TURN_LEFT,
    MissionConfig,
    MissionFSM,
    STATUS_COMPLETED,
)
from agv_mission.core.route_manager import RouteManager

SAMPLE_GRAPH = {
    1: {2: {"heading": "S", "distance_m": 1.5}},
    2: {
        1: {"heading": "N", "distance_m": 1.5},
        3: {"heading": "E", "distance_m": 2.0},
        5: {"heading": "S", "distance_m": 1.5},
    },
    3: {
        2: {"heading": "W", "distance_m": 2.0},
        4: {"heading": "N", "distance_m": 1.5},
        6: {"heading": "S", "distance_m": 1.5},
    },
    4: {3: {"heading": "S", "distance_m": 1.5}},
    5: {
        2: {"heading": "N", "distance_m": 1.5},
        6: {"heading": "E", "distance_m": 2.0},
    },
    6: {
        5: {"heading": "W", "distance_m": 2.0},
        3: {"heading": "N", "distance_m": 1.5},
    },
}


def test_graph_planner_cp1_to_cp3():
    planner = TrackGraphPlanner(SAMPLE_GRAPH)
    plan = planner.plan_path(1, 3, start_heading="S")
    assert plan is not None
    assert plan.departure_action == "straight"
    assert plan.route_ids == [2, 3]
    assert plan.route_actions == ["left", "stop"]


def test_mission_fsm_full_route_with_command_id_guard_and_abort():
    planner = TrackGraphPlanner(SAMPLE_GRAPH)
    route_mgr = RouteManager([], [], confirm_frames=2, trigger_distance_m=0.70, center_tolerance_m=0.05)
    fsm = MissionFSM(
        MissionConfig(topological_mode=True, initial_checkpoint=1, initial_heading="S"),
        route_mgr,
        planner,
    )
    assert fsm.state == "IDLE"

    # 1. Minta target CP 3 -> NAVIGATING (FOLLOW_LINE menuju CP 2)
    order, _ = fsm.request_goal(3)
    assert order is not None and order.command == CMD_FOLLOW_LINE
    assert fsm.state == "NAVIGATING"

    # 2. Deteksi CP 2 dengan lateral offset terlalu jauh -> NEED_CENTERING (tidak trigger)
    o1, _ = fsm.on_marker(2, 0.50, lateral_offset_m=0.12, pose_valid=True, now=1.0)
    o2, _ = fsm.on_marker(2, 0.50, lateral_offset_m=0.12, pose_valid=True, now=1.1)
    assert o1 is None and o2 is None and fsm.state == "NAVIGATING"

    # 3. Deteksi CP 2 centered -> TRIGGER -> CREEP_LINE
    creep_order, _ = fsm.on_marker(2, 0.50, lateral_offset_m=0.01, pose_valid=True, now=1.2)
    assert creep_order is not None and creep_order.command == CMD_CREEP_LINE
    assert fsm.state == "CREEPING"

    # 4. Status COMPLETED dengan command_id lama harus diabaikan!
    stale_order, _ = fsm.on_motion_status(creep_order.command_id - 1, STATUS_COMPLETED, "", now=2.0)
    assert stale_order is None and fsm.state == "CREEPING"

    # 5. Status COMPLETED dengan command_id cocok -> TURN_LEFT
    turn_order, _ = fsm.on_motion_status(creep_order.command_id, STATUS_COMPLETED, "", now=2.1)
    assert turn_order is not None and turn_order.command == CMD_TURN_LEFT
    assert fsm.state == "TURNING"

    # 6. Abort di tengah belok -> kembali IDLE + CMD_STOP
    abort_order, _ = fsm.abort()
    assert abort_order.command == CMD_STOP
    assert fsm.state == "IDLE"
