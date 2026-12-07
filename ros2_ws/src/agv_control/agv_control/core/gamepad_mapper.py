"""Pemetaan tunggal gamepad Rexus Asta GX150 V2 (auto-detect HID 15-tombol vs XInput 11-tombol)."""

from dataclasses import dataclass
from typing import List, Optional, Sequence


@dataclass(frozen=True)
class GamepadEvent:
    action: Optional[str]  # "estop_on" | "estop_off" | "mode_auto" | "mode_idle" | "mode_manual" | None
    deadman_active: bool
    turbo: bool
    linear_norm: float   # [-1.0, +1.0], + maju
    angular_norm: float  # [-1.0, +1.0], + CCW/kiri


class GamepadMapper:
    """Satu-satunya penerjemah input `/joy` di seluruh sistem AGV."""

    AXIS_ANGULAR = 0
    AXIS_LINEAR = 1
    AXIS_DPAD_X = 6
    AXIS_DPAD_Y = 7

    def __init__(self, deadzone: float = 0.05):
        self.deadzone = abs(float(deadzone))
        self._prev_buttons: List[int] = []

    def reset(self):
        self._prev_buttons = []

    def process(self, buttons: Sequence[int], axes: Sequence[float]) -> GamepadEvent:
        btns = [int(b) for b in buttons]
        ax = [float(a) for a in axes]

        # Auto-detect layout: HID/Android (>=14 tombol) vs XInput (11 tombol)
        if len(btns) >= 14:
            btn_b, btn_x, btn_y = 1, 3, 4
            btn_lb, btn_rb = 6, 7
            btn_back, btn_start = 10, 11
        else:
            btn_b, btn_x, btn_y = 1, 2, 3
            btn_lb, btn_rb = 4, 5
            btn_back, btn_start = 6, 7

        def pressed(idx: int) -> bool:
            cur = btns[idx] if idx < len(btns) else 0
            prv = self._prev_buttons[idx] if idx < len(self._prev_buttons) else 0
            return cur == 1 and prv == 0

        action: Optional[str] = None
        if pressed(btn_b):
            action = "estop_on"
        elif pressed(btn_x):
            action = "estop_off"
        elif pressed(btn_y):
            action = "mode_auto"
        elif pressed(btn_back):
            action = "mode_idle"
        elif pressed(btn_start):
            action = "mode_manual"

        lb = (btns[btn_lb] == 1) if len(btns) > btn_lb else False
        rb = (btns[btn_rb] == 1) if len(btns) > btn_rb else False
        deadman = lb or rb

        lin = 0.0
        ang = 0.0
        if deadman:
            lin = ax[self.AXIS_LINEAR] if len(ax) > self.AXIS_LINEAR else 0.0
            ang = ax[self.AXIS_ANGULAR] if len(ax) > self.AXIS_ANGULAR else 0.0
            if abs(lin) < self.deadzone and len(ax) > self.AXIS_DPAD_Y:
                lin = ax[self.AXIS_DPAD_Y]
            if abs(ang) < self.deadzone and len(ax) > self.AXIS_DPAD_X:
                ang = ax[self.AXIS_DPAD_X]

        self._prev_buttons = btns
        return GamepadEvent(
            action=action,
            deadman_active=deadman,
            turbo=rb,
            linear_norm=max(-1.0, min(1.0, lin)),
            angular_norm=max(-1.0, min(1.0, ang)),
        )
