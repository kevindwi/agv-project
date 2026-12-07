"""Unit tests untuk GamepadMapper (Rexus Asta GX150 V2 HID 15-tombol & XInput 11-tombol)."""

from agv_control.core.gamepad_mapper import GamepadMapper


def test_xinput_11_button_mapping_and_deadman():
    mapper = GamepadMapper()
    # 11 tombol: B=1, X=2, Y=3, LB=4, RB=5, Back=6, Start=7
    btns = [0] * 11
    axes = [0.5, 0.8, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    # Tanpa deadman -> kecepatan nol
    ev = mapper.process(btns, axes)
    assert ev.deadman_active is False
    assert ev.linear_norm == 0.0 and ev.angular_norm == 0.0

    # Tekan LB (idx 4) -> deadman aktif
    btns[4] = 1
    ev = mapper.process(btns, axes)
    assert ev.deadman_active is True
    assert ev.turbo is False
    assert ev.linear_norm == 0.8 and ev.angular_norm == 0.5

    # Tekan B (idx 1) -> edge estop_on
    btns[1] = 1
    ev = mapper.process(btns, axes)
    assert ev.action == "estop_on"

    # Tetap tahan B -> edge tidak terpicu dua kali
    ev = mapper.process(btns, axes)
    assert ev.action is None


def test_hid_15_button_mapping():
    mapper = GamepadMapper()
    # 15 tombol: B=1, X=3, Y=4, LB=6, RB=7, Back=10, Start=11
    btns = [0] * 15
    btns[7] = 1  # RB turbo
    axes = [-0.4, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    ev = mapper.process(btns, axes)
    assert ev.deadman_active is True
    assert ev.turbo is True
    assert ev.linear_norm == 1.0 and ev.angular_norm == -0.4

    btns[4] = 1  # Y -> mode_auto
    ev = mapper.process(btns, axes)
    assert ev.action == "mode_auto"
