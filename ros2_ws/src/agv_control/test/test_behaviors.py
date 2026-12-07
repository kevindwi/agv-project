"""Unit tests untuk FollowLineBehavior, CreepLineBehavior, dan TurnManeuverController."""

import math
from agv_control.core.behaviors.creep_line import CreepLineBehavior
from agv_control.core.behaviors.follow_line import FollowLineBehavior, FollowLineConfig
from agv_control.core.behaviors.turn_maneuver import TurnManeuverController


def test_follow_line_and_coasting_then_line_lost():
    behavior = FollowLineBehavior(FollowLineConfig(linear_speed=0.4, max_lost_frames=2))
    phase, lin, ang = behavior.step(True, 0.5, dt=0.1)
    assert phase == "FOLLOWING"
    assert lin > 0.0 and ang < 0.0  # Garis di kanan (+0.5) -> belok kanan (ang < 0)

    # 2 frame hilang -> COASTING
    phase, _, _ = behavior.step(False, 0.0, dt=0.1)
    assert phase == "COASTING"
    phase, _, _ = behavior.step(False, 0.0, dt=0.1)
    assert phase == "COASTING"

    # Frame ke-3 hilang -> LINE_LOST dan berhenti
    phase, lin, ang = behavior.step(False, 0.0, dt=0.1)
    assert phase == "LINE_LOST"
    assert lin == 0.0 and ang == 0.0


def test_creep_line_completes_at_target_distance():
    follower = FollowLineBehavior(FollowLineConfig(linear_speed=0.2))
    creep = CreepLineBehavior(follower)
    creep.start(start_x=1.0, start_y=2.0, target_distance_m=0.66)

    ev, lin, _, prog = creep.step(1.33, 2.0, True, 0.0, dt=0.1)
    assert ev == "CREEPING"
    assert math.isclose(prog, 0.5, abs_tol=0.02)
    assert lin > 0.0

    ev, lin, ang, prog = creep.step(1.67, 2.0, True, 0.0, dt=0.1)
    assert ev == "COMPLETED"
    assert lin == 0.0 and ang == 0.0 and prog == 1.0


def test_turn_maneuver_u_turn_wrap_around_and_lctt():
    ctrl = TurnManeuverController(
        turn_angle_rad=1.55,
        turn_speed_radps=0.45,
        min_turn_speed_radps=0.22,
        reacquire_frames=2,
        reacquire_error_threshold=0.25,
    )
    ctrl.start_turn(direction=1, current_yaw=2.0, turn_angle=3.10, now=10.0)
    # Simulasi rotasi CCW melewati +pi ke -pi (wrap-around)
    yaw = 2.0
    event = "TURNING"
    t = 10.0
    for _ in range(40):
        t += 0.1
        yaw = math.atan2(math.sin(yaw + 0.1), math.cos(yaw + 0.1))
        event, _ = ctrl.update_turn(yaw, odom_received=True, now=t)
        if event == "REACHED_TARGET":
            break
    assert event == "REACHED_TARGET"

    # Fase LCTT: 2 frame dalam deadband -> COMPLETE
    ev1, ang1 = ctrl.update_seek(yaw, True, True, 0.10, now=t + 0.1)
    assert ev1 == "SEEKING" and ang1 == 0.0  # active deadband brake!
    ev2, ang2 = ctrl.update_seek(yaw, True, True, 0.05, now=t + 0.2)
    assert ev2 == "COMPLETE" and ang2 == 0.0
